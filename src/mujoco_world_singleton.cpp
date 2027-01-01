#include "mujoco_ros_hardware/mujoco_world_singleton.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <exception>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <pthread.h>
#include <regex>
#include <sched.h>
#include <sstream>
#include <sys/mman.h>
#include <unordered_set>
#include <unistd.h>

#include <yaml-cpp/yaml.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/parameter_client.hpp"

namespace mujoco_ros_hardware
{

namespace
{

struct CameraTopicConfig
{
    std::string topic_name;
    bool publish_rgb = true;
    bool publish_depth = true;
};

bool endsWith(const std::string & value, const std::string & suffix)
{
    return value.size() >= suffix.size() &&
           value.compare(value.size() - suffix.size(), suffix.size(), suffix) == 0;
}

CameraTopicConfig resolveCameraTopicConfig(const std::string & camera_name)
{
    CameraTopicConfig config;
    config.topic_name = camera_name;

    auto strip_suffix = [&](const std::string & suffix, bool publish_rgb, bool publish_depth)
    {
        config.publish_rgb = publish_rgb;
        config.publish_depth = publish_depth;
        config.topic_name.resize(camera_name.size() - suffix.size());
        while (!config.topic_name.empty() && config.topic_name.back() == '_') {
            config.topic_name.pop_back();
        }
        if (config.topic_name.empty()) {
            config.topic_name = camera_name;
        }
    };

    if (endsWith(camera_name, "color")) {
        strip_suffix("color", true, false);
    } else if (endsWith(camera_name, "depth")) {
        strip_suffix("depth", false, true);
    }

    return config;
}

void maybeInitializeX11Threads()
{
#ifndef __APPLE__
    static const bool initialized = []()
    {
        void * libx11 = dlopen("libX11.so.6", RTLD_LAZY | RTLD_LOCAL);
        if (!libx11) return true;

        using XInitThreadsFn = int (*)();
        auto * x_init_threads = reinterpret_cast<XInitThreadsFn>(dlsym(libx11, "XInitThreads"));
        if (x_init_threads) x_init_threads();
        return true;
    }();
    (void)initialized;
#endif
}

std::optional<int> extractMjcfLineNumber(const std::string & error)
{
    static const std::regex line_regex(R"(line\s+([0-9]+))");
    std::smatch match;
    if (!std::regex_search(error, match, line_regex) || match.size() < 2) {
        return std::nullopt;
    }

    try {
        return std::stoi(match[1].str());
    } catch (...) {
        return std::nullopt;
    }
}

std::string buildMjcfContext(const std::string & xml, int line, int radius = 2)
{
    if (line <= 0) return {};

    const int first_line = std::max(1, line - radius);
    const int last_line = line + radius;

    std::istringstream stream(xml);
    std::ostringstream out;
    std::string current;
    int current_line = 1;

    while (std::getline(stream, current)) {
        if (current_line > last_line) break;
        if (current_line >= first_line) {
            out << ((current_line == line) ? ">> " : "   ")
                << current_line << " | " << current << '\n';
        }
        ++current_line;
    }

    return out.str();
}

std::string readFileOrEmpty(const std::string & path)
{
    std::ifstream file(path);
    if (!file) return {};

    std::ostringstream buffer;
    buffer << file.rdbuf();
    return buffer.str();
}

std::string normalizeRosNamespace(std::string value)
{
    while (!value.empty() && value.back() == '/') value.pop_back();
    if (value.empty() || value == "/") return {};
    if (value.front() != '/') value.insert(value.begin(), '/');
    return value;
}

std::string normalizeFramePrefix(std::string value)
{
    while (!value.empty() && value.front() == '/') value.erase(value.begin());
    if (!value.empty() && value.back() != '/') value.push_back('/');
    return value;
}

std::string relativeRosName(std::string value)
{
    while (!value.empty() && value.front() == '/') value.erase(value.begin());
    return value;
}

std::string dumpExpandedMjcfToTmp(const std::string & xml, const char * stage)
{
    const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();

    const auto path = std::filesystem::temp_directory_path() /
        ("mujoco_" + std::string(stage) + "_failed_" +
         std::to_string(getpid()) + "_" + std::to_string(now_ms) + ".xml");

    std::ofstream out(path);
    if (!out) return {};

    out << xml;
    return path.string();
}

void logMjcfFailure(
    const std::string & stage,
    const std::string & detail,
    const std::optional<std::string> & xml = std::nullopt,
    const std::optional<std::string> & dumped_path = std::nullopt)
{
    const auto logger = rclcpp::get_logger("MujocoWorldSingleton");
    RCLCPP_ERROR_STREAM(logger, "\033[31m" << stage << " failed:\n" << detail << "\033[0m");

    if (xml) {
        if (const auto line = extractMjcfLineNumber(detail)) {
            const std::string context = buildMjcfContext(*xml, *line);
            if (!context.empty()) {
                RCLCPP_ERROR_STREAM(
                    logger,
                    "\033[31mMJCF context around line " << *line << ":\n" << context << "\033[0m");
            }
        }
    }

    if (dumped_path && !dumped_path->empty()) {
        RCLCPP_ERROR_STREAM(
            logger,
            "\033[31mExpanded MJCF saved to: " << *dumped_path << "\033[0m");
    }
}

}  // namespace

MujocoWorldSingleton & MujocoWorldSingleton::get()
{
    static MujocoWorldSingleton instance;
    return instance;
}

std::string MujocoWorldSingleton::prefixedFrame(const std::string & frame) const
{
    if (frame.empty() || frame_prefix_.empty() || frame.rfind(frame_prefix_, 0) == 0) {
        return frame;
    }
    return frame_prefix_ + frame;
}

MujocoWorldSingleton::~MujocoWorldSingleton()
{
    shutdown();
}

void MujocoWorldSingleton::shutdown()
{
    bool expected = false;
    if (!shutdown_started_.compare_exchange_strong(expected, true)) return;

    stopJointStateService();
    stopGhostOverlay();
    stopSimulation();
    stopImuThread();
    stopCameraThread();   // must stop before stopViewer destroys offscreen_window_
    stopViewer();

    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (data_)  { mj_deleteData(data_);   data_  = nullptr; }
        if (model_) { mj_deleteModel(model_); model_ = nullptr; }
        scene_loaded_ = false;
    }

    initialized_ = false;
}

void MujocoWorldSingleton::registerPlugin(int priority)
{
    ++total_plugins_;
    if (priority > max_priority_) max_priority_ = priority;
    RCLCPP_INFO(
        rclcpp::get_logger("MujocoWorldSingleton"),
        "Plugin registered (total: %d, priority: %d, max: %d)",
        total_plugins_, priority, max_priority_);
}

void MujocoWorldSingleton::primeGraphicsRuntime()
{
#ifndef __APPLE__
    static const bool primed = []()
    {
        maybeInitializeX11Threads();
        return true;
    }();
    (void)primed;
#endif
}

void MujocoWorldSingleton::unlockRealtimeMemoryForGraphics()
{
#ifndef __APPLE__
    static const bool unlocked = []()
    {
        if (munlockall() != 0) {
            RCLCPP_DEBUG(
                rclcpp::get_logger("MujocoWorldSingleton"),
                "munlockall() before MuJoCo graphics setup returned errno=%d (%s)",
                errno, std::strerror(errno));
        } else {
            RCLCPP_INFO(
                rclcpp::get_logger("MujocoWorldSingleton"),
                "Released process memory lock before MuJoCo graphics setup");
        }
        return true;
    }();
    (void)unlocked;
#endif
}

bool MujocoWorldSingleton::init()
{
    if (initialized_) return true;

    // Create a temporary node to read parameters from controller_manager
    rclcpp::NodeOptions opts;
    opts.allow_undeclared_parameters(true);
    auto tmp = rclcpp::Node::make_shared("_mujoco_singleton_init", opts);
    rclcpp::SyncParametersClient cli(tmp, "controller_manager");

    // Internal publishers follow the ros2_control process namespace.  Explicit
    // controller-manager parameters below make this stable and testable.
    ros_namespace_ = normalizeRosNamespace(tmp->get_namespace());
    if (!ros_namespace_.empty()) {
        frame_prefix_ = normalizeFramePrefix(ros_namespace_.substr(1));
    }

    if (!cli.wait_for_service(std::chrono::seconds(5)))
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("MujocoWorldSingleton"),
            "\033[31mcontroller_manager parameter service not available within 5s\033[0m");
        return false;
    }

    // Load IMU config from this package's own imu.yaml (independent of launch files).
    try {
        const std::string imu_yaml_path =
            ament_index_cpp::get_package_share_directory("mujoco_ros_hardware") +
            "/config/imu.yaml";
        const YAML::Node cfg = YAML::LoadFile(imu_yaml_path);

        auto load_cov_yaml = [](const YAML::Node & node, std::array<double, 9> & dst)
        {
            if (!node || !node.IsSequence() || node.size() != 9) return;
            for (std::size_t i = 0; i < 9; ++i)
                dst[i] = node[i].as<double>();
        };

        if (cfg["imu_topic"])        imu_topic_override_    = cfg["imu_topic"].as<std::string>();
        if (cfg["imu_frame_id"])     imu_frame_id_override_ = cfg["imu_frame_id"].as<std::string>();
        if (cfg["imu_publish_rate"]) imu_publish_rate_hz_   = cfg["imu_publish_rate"].as<double>();
        load_cov_yaml(cfg["imu_orientation_cov"], imu_orientation_cov_default_);
        load_cov_yaml(cfg["imu_linear_cov"],      imu_linear_cov_default_);
        load_cov_yaml(cfg["imu_angular_cov"],     imu_angular_cov_default_);
    } catch (const std::exception & e) {
        RCLCPP_WARN(rclcpp::get_logger("MujocoWorldSingleton"),
            "\033[33mFailed to load imu.yaml: %s — using defaults\033[0m", e.what());
    }

    const auto params = cli.get_parameters({
        "mujoco_scene_path",
        "mujoco_scene_xacro_path",
        "mujoco_scene_xacro_args",
        "mujoco_enable_camera_publishing",
        "mujoco_camera_publish_rate",
        "mujoco_camera_publish_pointcloud",
        "mujoco_enable_viewer",
        "mujoco_ros_namespace",
        "mujoco_frame_prefix",
        "mujoco_physics_thread_priority",
        "mujoco_physics_cpu_affinity",
        "mujoco_ghost_overlay_enabled",
        "mujoco_ghost_joint_state_topic",
        "mujoco_ghost_update_rate_hz",
        "mujoco_ghost_state_timeout_ms",
        "mujoco_ghost_color_rgba",
    });

    for (const auto & p : params)
    {
        if (p.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) continue;
        if      (p.get_name() == "mujoco_scene_path")                xml_path_               = p.as_string();
        else if (p.get_name() == "mujoco_scene_xacro_path")          xacro_path_             = p.as_string();
        else if (p.get_name() == "mujoco_scene_xacro_args")          xacro_base_args_        = p.as_string();
        else if (p.get_name() == "mujoco_enable_camera_publishing")  camera_publishing_enabled_ = p.as_bool();
        else if (p.get_name() == "mujoco_camera_publish_rate")       camera_publish_rate_hz_ = p.as_double();
        else if (p.get_name() == "mujoco_camera_publish_pointcloud") publish_pointcloud_     = p.as_bool();
        else if (p.get_name() == "mujoco_enable_viewer")             viewer_enabled_          = p.as_bool();
        else if (p.get_name() == "mujoco_ros_namespace")             ros_namespace_          = normalizeRosNamespace(p.as_string());
        else if (p.get_name() == "mujoco_frame_prefix")              frame_prefix_           = normalizeFramePrefix(p.as_string());
        else if (p.get_name() == "mujoco_physics_thread_priority")   physics_thread_priority_ = static_cast<int>(p.as_int());
        else if (p.get_name() == "mujoco_physics_cpu_affinity")      physics_cpu_affinity_   = static_cast<int>(p.as_int());
        else if (p.get_name() == "mujoco_ghost_overlay_enabled")     ghost_overlay_enabled_  = p.as_bool();
        else if (p.get_name() == "mujoco_ghost_joint_state_topic")   ghost_joint_state_topic_ = p.as_string();
        else if (p.get_name() == "mujoco_ghost_update_rate_hz")      ghost_update_rate_hz_ = p.as_double();
        else if (p.get_name() == "mujoco_ghost_state_timeout_ms")    ghost_state_timeout_ms_ = p.as_double();
        else if (p.get_name() == "mujoco_ghost_color_rgba")
        {
            const auto values = p.as_double_array();
            if (values.size() == ghost_color_rgba_.size())
            {
                for (std::size_t index = 0; index < values.size(); ++index)
                    ghost_color_rgba_[index] = static_cast<float>(values[index]);
            }
            else
            {
                RCLCPP_WARN(
                    rclcpp::get_logger("MujocoWorldSingleton"),
                    "mujoco_ghost_color_rgba must contain four values; using default");
            }
        }
    }

    if (xml_path_.empty() && xacro_path_.empty())
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("MujocoWorldSingleton"),
            "\033[31mROS param 'mujoco_scene_path' and 'mujoco_scene_xacro_path' not set on controller_manager\033[0m");
        return false;
    }

    if (!xml_path_.empty() && (access(xml_path_.c_str(), F_OK) == -1))
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("MujocoWorldSingleton"),
            "\033[31mXML file (mujoco_scene_path) not found: '%s'\033[0m", xml_path_.c_str());
        return false;
    }

    if (!xacro_path_.empty() && (access(xacro_path_.c_str(), F_OK) == -1))
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("MujocoWorldSingleton"),
            "\033[31mXML.xacro file (mujoco_scene_xacro_path) not found: '%s'\033[0m", xacro_path_.c_str());
        return false;
    }

    initialized_ = true;
    if (!xml_path_.empty())
    {
        RCLCPP_INFO(
            rclcpp::get_logger("MujocoWorldSingleton"),
            "\033[34mInit: xml_path=%s\033[0m", xml_path_.c_str());
        return true;
    }
    RCLCPP_INFO(
        rclcpp::get_logger("MujocoWorldSingleton"),
        "\033[34mInit: xacro_path=%s  base_args=[%s] namespace=%s frame_prefix=%s\033[0m",
        xacro_path_.c_str(), xacro_base_args_.c_str(),
        ros_namespace_.empty() ? "/" : ros_namespace_.c_str(),
        frame_prefix_.empty() ? "<none>" : frame_prefix_.c_str());
    return true;
}

bool MujocoWorldSingleton::loadSceneFromPath(const std::string & xml_path)
{
    {
        std::lock_guard<std::mutex> lock(data_mutex_);

        if (data_)  { mj_deleteData(data_);   data_  = nullptr; }
        if (model_) { mj_deleteModel(model_); model_ = nullptr; }
        scene_loaded_ = false;

        char err[1000] = {};
        model_ = mj_loadXML(xml_path.c_str(), nullptr, err, sizeof(err));
        if (!model_)
        {
            const std::string xml = readFileOrEmpty(xml_path);
            logMjcfFailure(
                "mj_loadXML(" + xml_path + ")",
                err,
                xml.empty() ? std::nullopt : std::make_optional(xml));
            return false;
        }

        // The MJCF <option timestep="..."> is the single source of truth for
        // both integration and wall-clock pacing. Do not overwrite it with a
        // ROS parameter: that silently changes the physical model being run.
        data_ = mj_makeData(model_);
        mj_forward(model_, data_);
        scene_loaded_ = true;
        initializeRealtimeExchange();
    }

    RCLCPP_INFO(
        rclcpp::get_logger("MujocoWorldSingleton"),
        "\033[34mScene loaded: nq=%lld nv=%lld nu=%lld njnt=%lld ncam=%lld nsensor=%lld\033[0m",
        static_cast<long long>(model_->nq),
        static_cast<long long>(model_->nv),
        static_cast<long long>(model_->nu),
        static_cast<long long>(model_->njnt),
        static_cast<long long>(model_->ncam),
        static_cast<long long>(model_->nsensor));

    prepareRenderOptions();
    if (camera_publishing_enabled_) discoverCameras();
    else RCLCPP_INFO(rclcpp::get_logger("MujocoWorldSingleton"),
        "MuJoCo camera publishing disabled; camera geometry remains in the model.");
    discoverImus();
    if (viewer_enabled_) startViewer();
    else                 startOffscreenContext();
    startGhostOverlay();
    startCameraThread();
    startImuThread();
    startJointStateService();
    startSimulation();
    return true;
}

bool MujocoWorldSingleton::loadSceneFromXML(const std::string & xml_string)
{
    {
        std::lock_guard<std::mutex> lock(data_mutex_);

        if (data_)  { mj_deleteData(data_);   data_  = nullptr; }
        if (model_) { mj_deleteModel(model_); model_ = nullptr; }
        scene_loaded_ = false;

        char err[1000] = {};
        mjSpec * spec = mj_parseXMLString(xml_string.c_str(), nullptr, err, sizeof(err));
        if (!spec)
        {
            const std::string dumped_path = dumpExpandedMjcfToTmp(xml_string, "parse");
            logMjcfFailure(
                "mj_parseXMLString",
                err,
                xml_string,
                dumped_path.empty() ? std::nullopt : std::make_optional(dumped_path));
            return false;
        }

        model_ = mj_compile(spec, nullptr);
        if (!model_)
        {
            const char * compile_err = mjs_getError(spec);
            const std::string dumped_path = dumpExpandedMjcfToTmp(xml_string, "compile");
            logMjcfFailure(
                "mj_compile",
                compile_err ? compile_err : "unknown compiler error",
                xml_string,
                dumped_path.empty() ? std::nullopt : std::make_optional(dumped_path));
            mj_deleteSpec(spec);
            return false;
        }
        mj_deleteSpec(spec);

        data_ = mj_makeData(model_);
        mj_forward(model_, data_);
        scene_loaded_ = true;
        initializeRealtimeExchange();
    }

    RCLCPP_INFO(
        rclcpp::get_logger("MujocoWorldSingleton"),
        "\033[34mScene loaded: nq=%lld nv=%lld nu=%lld njnt=%lld ncam=%lld nsensor=%lld\033[0m",
        static_cast<long long>(model_->nq),
        static_cast<long long>(model_->nv),
        static_cast<long long>(model_->nu),
        static_cast<long long>(model_->njnt),
        static_cast<long long>(model_->ncam),
        static_cast<long long>(model_->nsensor));

    prepareRenderOptions();
    if (camera_publishing_enabled_) discoverCameras();
    else RCLCPP_INFO(rclcpp::get_logger("MujocoWorldSingleton"),
        "MuJoCo camera publishing disabled; camera geometry remains in the model.");
    discoverImus();
    if (viewer_enabled_) startViewer();
    else                 startOffscreenContext();
    startGhostOverlay();
    startCameraThread();
    startImuThread();
    startJointStateService();
    startSimulation();
    return true;
}

// ---------------------------------------------------------------------------
// Lock-free real-time exchange
// ---------------------------------------------------------------------------

void MujocoWorldSingleton::initializeRealtimeExchange()
{
    if (!model_ || !data_) return;

    const auto integration_size = mj_stateSize(model_, mjSTATE_INTEGRATION);
    mjtSize sensor_data_size = 0;
    for (mjtSize sensor = 0; sensor < model_->nsensor; ++sensor)
    {
        const auto end = static_cast<mjtSize>(model_->sensor_adr[sensor]) +
            static_cast<mjtSize>(model_->sensor_dim[sensor]);
        sensor_data_size = std::max(sensor_data_size, end);
    }
    RCLCPP_INFO(
        rclcpp::get_logger("MujocoWorldSingleton"),
        "Preparing asynchronous exchange: nq=%lld nv=%lld nu=%lld sensor=%lld integration=%lld",
        static_cast<long long>(model_->nq), static_cast<long long>(model_->nv),
        static_cast<long long>(model_->nu), static_cast<long long>(sensor_data_size),
        static_cast<long long>(integration_size));
    if (model_->nq < 0 || model_->nv < 0 || model_->nu < 0 ||
        sensor_data_size < 0 || integration_size < 0)
    {
        throw std::runtime_error("MuJoCo returned a negative state dimension");
    }
    snapshot_nq_ = static_cast<std::size_t>(model_->nq);
    snapshot_nv_ = static_cast<std::size_t>(model_->nv);
    snapshot_nu_ = static_cast<std::size_t>(model_->nu);
    snapshot_nsensordata_ = static_cast<std::size_t>(sensor_data_size);
    snapshot_nintegration_ = static_cast<std::size_t>(integration_size);

    snapshot_qpos_.reset(new std::atomic<mjtNum>[snapshot_nq_]);
    snapshot_qvel_.reset(new std::atomic<mjtNum>[snapshot_nv_]);
    snapshot_actuator_force_.reset(new std::atomic<mjtNum>[snapshot_nu_]);
    snapshot_sensordata_.reset(
        new std::atomic<mjtNum>[snapshot_nsensordata_]);
    snapshot_integration_state_.reset(
        new std::atomic<mjtNum>[snapshot_nintegration_]);
    snapshot_integration_scratch_.assign(snapshot_nintegration_, 0.0);


    command_nu_ = snapshot_nu_;
    command_values_.reset(new std::atomic<mjtNum>[command_nu_]);
    for (std::size_t i = 0; i < command_nu_; ++i)
        command_values_[i].store(data_->ctrl[i], std::memory_order_relaxed);
    command_version_.store(0, std::memory_order_relaxed);
    command_writer_lock_.clear(std::memory_order_release);

    snapshot_version_.store(0, std::memory_order_relaxed);
    snapshot_physics_step_.store(0, std::memory_order_relaxed);
    physics_steps_.store(0, std::memory_order_relaxed);
    physics_overruns_.store(0, std::memory_order_relaxed);
    physics_max_lateness_ns_.store(0, std::memory_order_relaxed);
    controller_reads_.store(0, std::memory_order_relaxed);
    controller_duplicate_steps_.store(0, std::memory_order_relaxed);
    controller_last_step_.store(
        std::numeric_limits<std::uint64_t>::max(), std::memory_order_relaxed);
    controller_state_age_sum_ns_.store(0, std::memory_order_relaxed);
    controller_state_age_max_ns_.store(0, std::memory_order_relaxed);

    publishStateSnapshotLocked();

    RCLCPP_INFO(
        rclcpp::get_logger("MujocoWorldSingleton"),
        "Asynchronous exchange ready: qpos=%zu qvel=%zu ctrl=%zu sensor=%zu "
        "integration=%zu atomic_double_lock_free=%s",
        snapshot_nq_, snapshot_nv_, snapshot_nu_, snapshot_nsensordata_,
        snapshot_nintegration_,
        snapshot_sim_time_.is_lock_free() ? "yes" : "no");
}

void MujocoWorldSingleton::publishStateSnapshotLocked()
{
    if (!model_ || !data_ || !snapshot_qpos_) return;

    snapshot_version_.fetch_add(1, std::memory_order_acq_rel);  // odd

    for (std::size_t i = 0; i < snapshot_nq_; ++i)
        snapshot_qpos_[i].store(data_->qpos[i], std::memory_order_relaxed);
    for (std::size_t i = 0; i < snapshot_nv_; ++i)
        snapshot_qvel_[i].store(data_->qvel[i], std::memory_order_relaxed);
    for (std::size_t i = 0; i < snapshot_nu_; ++i)
        snapshot_actuator_force_[i].store(
            data_->actuator_force[i], std::memory_order_relaxed);
    for (std::size_t i = 0; i < snapshot_nsensordata_; ++i)
        snapshot_sensordata_[i].store(
            data_->sensordata[i], std::memory_order_relaxed);

    mj_getState(
        model_, data_, snapshot_integration_scratch_.data(),
        mjSTATE_INTEGRATION);
    for (std::size_t i = 0; i < snapshot_nintegration_; ++i)
        snapshot_integration_state_[i].store(
            snapshot_integration_scratch_[i], std::memory_order_relaxed);

    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    snapshot_sim_time_.store(data_->time, std::memory_order_relaxed);
    snapshot_physics_step_.store(
        physics_steps_.load(std::memory_order_relaxed),
        std::memory_order_relaxed);
    snapshot_publish_steady_ns_.store(now_ns, std::memory_order_relaxed);

    snapshot_version_.fetch_add(1, std::memory_order_release);  // even
}

void MujocoWorldSingleton::refreshStateSnapshot()
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    publishStateSnapshotLocked();
}

bool MujocoWorldSingleton::copyJointStateSnapshot(
    MujocoJointStateSnapshot & snapshot) const
{
    if (!snapshot_qpos_) return false;
    snapshot.qpos.resize(snapshot_nq_);
    snapshot.qvel.resize(snapshot_nv_);
    snapshot.actuator_force.resize(snapshot_nu_);

    for (int attempt = 0; attempt < 8; ++attempt)
    {
        const auto before = snapshot_version_.load(std::memory_order_acquire);
        if (before & 1U) continue;

        for (std::size_t i = 0; i < snapshot_nq_; ++i)
            snapshot.qpos[i] = snapshot_qpos_[i].load(std::memory_order_relaxed);
        for (std::size_t i = 0; i < snapshot_nv_; ++i)
            snapshot.qvel[i] = snapshot_qvel_[i].load(std::memory_order_relaxed);
        for (std::size_t i = 0; i < snapshot_nu_; ++i)
            snapshot.actuator_force[i] =
                snapshot_actuator_force_[i].load(std::memory_order_relaxed);
        snapshot.sim_time = snapshot_sim_time_.load(std::memory_order_relaxed);
        snapshot.physics_step =
            snapshot_physics_step_.load(std::memory_order_relaxed);
        snapshot.publish_steady_ns =
            snapshot_publish_steady_ns_.load(std::memory_order_relaxed);

        const auto after = snapshot_version_.load(std::memory_order_acquire);
        if (before != after || (after & 1U)) continue;

        controller_reads_.fetch_add(1, std::memory_order_relaxed);
        const auto previous = controller_last_step_.exchange(
            snapshot.physics_step, std::memory_order_relaxed);
        if (previous == snapshot.physics_step)
            controller_duplicate_steps_.fetch_add(1, std::memory_order_relaxed);

        const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        const auto age_ns = static_cast<std::uint64_t>(
            std::max<std::int64_t>(0, now_ns - snapshot.publish_steady_ns));
        controller_state_age_sum_ns_.fetch_add(age_ns, std::memory_order_relaxed);
        auto maximum = controller_state_age_max_ns_.load(std::memory_order_relaxed);
        while (age_ns > maximum &&
               !controller_state_age_max_ns_.compare_exchange_weak(
                   maximum, age_ns, std::memory_order_relaxed)) {}
        return true;
    }
    return false;
}

bool MujocoWorldSingleton::copyIntegrationStateSnapshot(
    std::vector<mjtNum> & state) const
{
    if (!snapshot_integration_state_) return false;
    state.resize(snapshot_nintegration_);
    for (int attempt = 0; attempt < 8; ++attempt)
    {
        const auto before = snapshot_version_.load(std::memory_order_acquire);
        if (before & 1U) continue;
        for (std::size_t i = 0; i < snapshot_nintegration_; ++i)
            state[i] = snapshot_integration_state_[i].load(
                std::memory_order_relaxed);
        const auto after = snapshot_version_.load(std::memory_order_acquire);
        if (before == after && !(after & 1U)) return true;
    }
    return false;
}

bool MujocoWorldSingleton::copySensorDataSnapshot(
    std::vector<mjtNum> & sensor_data) const
{
    if (!snapshot_sensordata_ && snapshot_nsensordata_ != 0) return false;
    sensor_data.resize(snapshot_nsensordata_);
    for (int attempt = 0; attempt < 8; ++attempt)
    {
        const auto before = snapshot_version_.load(std::memory_order_acquire);
        if (before & 1U) continue;
        for (std::size_t i = 0; i < snapshot_nsensordata_; ++i)
            sensor_data[i] = snapshot_sensordata_[i].load(
                std::memory_order_relaxed);
        const auto after = snapshot_version_.load(std::memory_order_acquire);
        if (before == after && !(after & 1U)) return true;
    }
    return false;
}

void MujocoWorldSingleton::writeControls(
    const std::vector<int> & actuator_indices,
    const std::vector<mjtNum> & values)
{
    if (!command_values_ || actuator_indices.size() != values.size()) return;

    while (command_writer_lock_.test_and_set(std::memory_order_acquire))
        std::this_thread::yield();
    command_version_.fetch_add(1, std::memory_order_acq_rel);  // odd
    for (std::size_t i = 0; i < actuator_indices.size(); ++i)
    {
        const int index = actuator_indices[i];
        if (index >= 0 && static_cast<std::size_t>(index) < command_nu_)
            command_values_[index].store(values[i], std::memory_order_relaxed);
    }
    command_version_.fetch_add(1, std::memory_order_release);  // even
    command_writer_lock_.clear(std::memory_order_release);
}

bool MujocoWorldSingleton::tryCopyControls(std::vector<mjtNum> & controls) const
{
    if (!command_values_) return false;
    controls.resize(command_nu_);
    const auto before = command_version_.load(std::memory_order_acquire);
    if (before & 1U) return false;
    for (std::size_t i = 0; i < command_nu_; ++i)
        controls[i] = command_values_[i].load(std::memory_order_relaxed);
    const auto after = command_version_.load(std::memory_order_acquire);
    return before == after && !(after & 1U);
}

// ---------------------------------------------------------------------------
// IMU publishing
// ---------------------------------------------------------------------------

void MujocoWorldSingleton::discoverImus()
{
    imus_.clear();

    if (!model_ || model_->nsensor == 0)
    {
        RCLCPP_INFO(rclcpp::get_logger("MujocoWorldSingleton"), "No sensors in MJCF.");
        return;
    }

    // Group accelerometer + gyro by site id.
    // sensors.xml.xacro convention:
    //   accelerometer name="${prefix}imu_acc"  site="${prefix}imu"
    //   gyro           name="${prefix}imu_gyro" site="${prefix}imu"
    std::map<int, ImuDesc> by_site;

    for (int i = 0; i < model_->nsensor; ++i)
    {
        const int type = model_->sensor_type[i];
        if (type != mjSENS_ACCELEROMETER && type != mjSENS_GYRO && type != mjSENS_MAGNETOMETER)
            continue;

        const int site_id = model_->sensor_objid[i];
        auto & desc = by_site[site_id];

        if (desc.frame_id.empty())
        {
            const char * site_name = mj_id2name(model_, mjOBJ_SITE, site_id);
            const std::string raw_frame = !imu_frame_id_override_.empty()
                ? imu_frame_id_override_
                : (site_name ? site_name : ("site_" + std::to_string(site_id)));
            desc.frame_id = prefixedFrame(raw_frame);
        }

        if (type == mjSENS_ACCELEROMETER)
            desc.acc_adr  = model_->sensor_adr[i];
        else if (type == mjSENS_GYRO)
            desc.gyro_adr = model_->sensor_adr[i];
        else
            desc.mag_adr  = model_->sensor_adr[i];
    }

    // Only publish IMUs that have both acc and gyro.
    if (by_site.empty()) return;

    rclcpp::NodeOptions node_options;
    node_options.use_global_arguments(false);
    imu_node_ = rclcpp::Node::make_shared(
        "mujoco_imu_publisher", ros_namespace_.empty() ? "/" : ros_namespace_, node_options);

    for (auto & [site_id, desc] : by_site)
    {
        if (desc.acc_adr < 0 || desc.gyro_adr < 0) continue;

        desc.orientation_cov = imu_orientation_cov_default_;
        desc.linear_cov      = imu_linear_cov_default_;
        desc.angular_cov     = imu_angular_cov_default_;

        const std::string topic = !imu_topic_override_.empty()
            ? relativeRosName(imu_topic_override_)
            : ("mujoco_ros_hardware/" + relativeRosName(desc.frame_id) + "/imu");
        desc.pub = imu_node_->create_publisher<sensor_msgs::msg::Imu>(topic, 10);

        if (desc.mag_adr >= 0)
        {
            const std::string mag_topic =
                "mujoco_ros_hardware/" + relativeRosName(desc.frame_id) + "/mag";
            desc.mag_pub = imu_node_->create_publisher<sensor_msgs::msg::MagneticField>(mag_topic, 10);
        }

        RCLCPP_INFO(rclcpp::get_logger("MujocoWorldSingleton"),
            "\033[34mIMU discovered: frame_id=%s  acc_adr=%d  gyro_adr=%d  mag_adr=%d  -> %s\033[0m",
            desc.frame_id.c_str(), desc.acc_adr, desc.gyro_adr, desc.mag_adr, topic.c_str());

        imus_.push_back(std::move(desc));
    }
}

void MujocoWorldSingleton::startImuThread()
{
    if (imus_.empty())
    {
        RCLCPP_INFO(rclcpp::get_logger("MujocoWorldSingleton"),
            "No IMUs found - IMU thread not started.");
        return;
    }
    if (imu_running_.load()) return;

    imu_running_.store(true);

    imu_thread_ = std::thread([this]()
    {
        const auto period = std::chrono::duration<double>(1.0 / imu_publish_rate_hz_);
        auto next = std::chrono::steady_clock::now();
        std::vector<mjtNum> sensor_snapshot;
        sensor_snapshot.reserve(snapshot_nsensordata_);

        while (imu_running_.load())
        {
            next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);

            if (copySensorDataSnapshot(sensor_snapshot))
            {
                const auto stamp = imu_node_->now();
                for (const auto & imu : imus_)
                {
                    sensor_msgs::msg::Imu msg;
                    msg.header.stamp    = stamp;
                    msg.header.frame_id = imu.frame_id;

                    msg.linear_acceleration.x = sensor_snapshot[imu.acc_adr + 0];
                    msg.linear_acceleration.y = sensor_snapshot[imu.acc_adr + 1];
                    msg.linear_acceleration.z = sensor_snapshot[imu.acc_adr + 2];

                    msg.angular_velocity.x = sensor_snapshot[imu.gyro_adr + 0];
                    msg.angular_velocity.y = sensor_snapshot[imu.gyro_adr + 1];
                    msg.angular_velocity.z = sensor_snapshot[imu.gyro_adr + 2];

                    for (int k = 0; k < 9; ++k)
                    {
                        msg.orientation_covariance[k]         = imu.orientation_cov[k];
                        msg.angular_velocity_covariance[k]    = imu.angular_cov[k];
                        msg.linear_acceleration_covariance[k] = imu.linear_cov[k];
                    }

                    imu.pub->publish(msg);

                    if (imu.mag_adr >= 0 && imu.mag_pub)
                    {
                        sensor_msgs::msg::MagneticField mag_msg;
                        mag_msg.header.stamp    = stamp;
                        mag_msg.header.frame_id = imu.frame_id;

                        mag_msg.magnetic_field.x = sensor_snapshot[imu.mag_adr + 0];
                        mag_msg.magnetic_field.y = sensor_snapshot[imu.mag_adr + 1];
                        mag_msg.magnetic_field.z = sensor_snapshot[imu.mag_adr + 2];

                        mag_msg.magnetic_field_covariance[0] = 1e-9;
                        mag_msg.magnetic_field_covariance[4] = 1e-9;
                        mag_msg.magnetic_field_covariance[8] = 1e-9;

                        imu.mag_pub->publish(mag_msg);
                    }
                }
            }

            std::this_thread::sleep_until(next);
        }
    });

    RCLCPP_INFO(rclcpp::get_logger("MujocoWorldSingleton"),
        "\033[34mIMU thread started (%.1f Hz, %zu IMU(s))\033[0m",
        imu_publish_rate_hz_, imus_.size());
}

void MujocoWorldSingleton::stopImuThread()
{
    if (!imu_running_.load()) return;
    imu_running_.store(false);
    if (imu_thread_.joinable()) imu_thread_.join();
}

// ---------------------------------------------------------------------------
// Camera RGBD publishing
// ---------------------------------------------------------------------------

void MujocoWorldSingleton::prepareRenderOptions()
{
    if (!model_) return;

    model_->vis.global.offwidth = std::max(model_->vis.global.offwidth, 640);
    model_->vis.global.offheight = std::max(model_->vis.global.offheight, 480);

    if (model_->vis.quality.offsamples != 0)
    {
        RCLCPP_INFO(
            rclcpp::get_logger("MujocoWorldSingleton"),
            "\033[34mMuJoCo offscreen samples: %d -> 0\033[0m",
            model_->vis.quality.offsamples);
        model_->vis.quality.offsamples = 0;
    }

    if (model_->vis.quality.shadowsize != 0)
    {
        RCLCPP_INFO(
            rclcpp::get_logger("MujocoWorldSingleton"),
            "\033[34mMuJoCo shadow map size: %d -> 0\033[0m",
            model_->vis.quality.shadowsize);
        model_->vis.quality.shadowsize = 0;
    }
}

void MujocoWorldSingleton::discoverCameras()
{
    cameras_.clear();

    if (!model_ || model_->ncam == 0)
    {
        RCLCPP_INFO(rclcpp::get_logger("MujocoWorldSingleton"), "No cameras in MJCF.");
        return;
    }

    rclcpp::NodeOptions node_options;
    node_options.use_global_arguments(false);
    cam_node_ = rclcpp::Node::make_shared(
        "mujoco_camera_publisher", ros_namespace_.empty() ? "/" : ros_namespace_, node_options);

    int max_w = 0, max_h = 0;

    for (int i = 0; i < model_->ncam; ++i)
    {
        const char * raw_name = mj_id2name(model_, mjOBJ_CAMERA, i);
        if (!raw_name) continue;

        CameraDesc cam;
        cam.id       = i;
        cam.name     = raw_name;
        const auto topic_config = resolveCameraTopicConfig(cam.name);
        cam.topic_name = topic_config.topic_name;
        cam.publish_rgb = topic_config.publish_rgb;
        cam.publish_depth = topic_config.publish_depth;
        // cam_resolution[2*i] / [2*i+1]: set by <sensor type="camera" width/height>;
        // default to 640×480 when not specified (value is 0).
        cam.width    = (model_->cam_resolution[2 * i]     > 0) ? model_->cam_resolution[2 * i]     : 640;
        cam.height   = (model_->cam_resolution[2 * i + 1] > 0) ? model_->cam_resolution[2 * i + 1] : 480;
        cam.fovy_deg = model_->cam_fovy[i];

        max_w = std::max(max_w, cam.width);
        max_h = std::max(max_h, cam.height);

        // Topic layout mirrors RealSense / standard ROS2 camera drivers:
        //   /mujoco_ros_hardware/<name>/color/image_raw
        //   /mujoco_ros_hardware/<name>/color/camera_info
        //   /mujoco_ros_hardware/<name>/depth/image_rect_raw   (32FC1, meters)
        //   /mujoco_ros_hardware/<name>/depth/camera_info
        //   /mujoco_ros_hardware/<name>/depth/points           (optional)
        const std::string base = "mujoco_ros_hardware/" + cam.topic_name;
        const auto qos = rclcpp::QoS(1).best_effort();

        if (cam.publish_rgb) {
            cam.rgb_pub      = cam_node_->create_publisher<sensor_msgs::msg::Image>     (base + "/color/image_raw",      qos);
            cam.rgb_info_pub = cam_node_->create_publisher<sensor_msgs::msg::CameraInfo>(base + "/color/camera_info",    qos);
        }
        if (cam.publish_depth) {
            cam.depth_pub      = cam_node_->create_publisher<sensor_msgs::msg::Image>     (base + "/depth/image_rect_raw", qos);
            cam.depth_info_pub = cam_node_->create_publisher<sensor_msgs::msg::CameraInfo>(base + "/depth/camera_info",   qos);
        }

        if (publish_pointcloud_ && cam.publish_rgb && cam.publish_depth)
            cam.cloud_pub = cam_node_->create_publisher<sensor_msgs::msg::PointCloud2>(base + "/depth/points", qos);

        cam.camera_info_msg = buildCameraInfoMsg(cam);

        RCLCPP_INFO(rclcpp::get_logger("MujocoWorldSingleton"),
            "\033[34mCamera '%s' -> topic '%s' (id=%d): %dx%d  fovy=%.1f°  rgb=%s depth=%s\033[0m",
            cam.name.c_str(), cam.topic_name.c_str(), cam.id, cam.width, cam.height, cam.fovy_deg,
            cam.publish_rgb ? "yes" : "no", cam.publish_depth ? "yes" : "no");

        cameras_.push_back(std::move(cam));
    }

    if (!cameras_.empty())
    {
        offscreen_width_  = max_w;
        offscreen_height_ = max_h;

        RCLCPP_INFO(rclcpp::get_logger("MujocoWorldSingleton"),
            "\033[34mCamera offscreen FBO: %dx%d for %zu camera(s)  |  rate=%.1f Hz  pointcloud=%s\033[0m",
            max_w, max_h, cameras_.size(),
            camera_publish_rate_hz_, publish_pointcloud_ ? "yes" : "no");
    }
}

sensor_msgs::msg::CameraInfo
MujocoWorldSingleton::buildCameraInfoMsg(const CameraDesc & cam) const
{
    // MuJoCo cameras are pinhole with square pixels.
    // fy = (height/2) / tan(fovy/2),  fx = fy
    const double fovy_rad = cam.fovy_deg * M_PI / 180.0;
    const double fy       = (cam.height / 2.0) / std::tan(fovy_rad / 2.0);
    const double fx       = fy;
    const double cx       = cam.width  / 2.0;
    const double cy       = cam.height / 2.0;

    sensor_msgs::msg::CameraInfo info;
    info.width  = static_cast<uint32_t>(cam.width);
    info.height = static_cast<uint32_t>(cam.height);
    info.distortion_model = "plumb_bob";
    info.d = {0.0, 0.0, 0.0, 0.0, 0.0};
    info.k = {fx,  0.0, cx,
              0.0, fy,  cy,
              0.0, 0.0, 1.0};
    info.r = {1.0, 0.0, 0.0,
              0.0, 1.0, 0.0,
              0.0, 0.0, 1.0};
    info.p = {fx,  0.0, cx,  0.0,
              0.0, fy,  cy,  0.0,
              0.0, 0.0, 1.0, 0.0};
    info.header.frame_id = prefixedFrame(cam.name);// + "_optical_frame";
    return info;
}

void MujocoWorldSingleton::startCameraThread()
{
    if (cameras_.empty())
    {
        RCLCPP_INFO(rclcpp::get_logger("MujocoWorldSingleton"),
            "No cameras found – camera thread not started.");
        return;
    }
    if (cam_running_.load()) return;

    cam_running_.store(true);

    model_->vis.global.offwidth = offscreen_width_;
    model_->vis.global.offheight = offscreen_height_;

    camera_thread_ = std::thread([this]()
    {
        // Create an independent GL context for camera rendering.  Do not share
        // it with the viewer context; MuJoCo will upload resources for this
        // context when mjr_makeContext() is called below.
        glfwWindowHint(GLFW_DECORATED, GLFW_FALSE);
        glfwWindowHint(GLFW_SAMPLES, 0);
        offscreen_window_ = glfwCreateWindow(1, 1, "mujoco_offscreen", nullptr, nullptr);
        glfwDefaultWindowHints();

        if (!offscreen_window_)
        {
            RCLCPP_WARN(rclcpp::get_logger("MujocoWorldSingleton"),
                "\033[33mglfwCreateWindow (offscreen) failed – camera publishing disabled\033[0m");
            cam_running_.store(false);
            return;
        }

        glfwHideWindow(offscreen_window_);

        // Claim the offscreen OpenGL context on this thread.
        glfwMakeContextCurrent(offscreen_window_);

        // ---- MuJoCo rendering objects ----
        mjvScene   scn;
        mjvOption  vopt;
        mjvPerturb pert;
        mjrContext con;

        mjv_defaultScene(&scn);
        mjv_makeScene(model_, &scn, 20000);
        mjv_defaultOption(&vopt);
        mjv_defaultPerturb(&pert);
        mjr_defaultContext(&con);
        mjr_makeContext(model_, &con, mjFONTSCALE_100);

        // Switch to MuJoCo's offscreen FBO. startCameraThread() set
        // model->vis.global.offwidth/offheight before this context was made.
        mjr_setBuffer(mjFB_OFFSCREEN, &con);

        RCLCPP_INFO(rclcpp::get_logger("MujocoWorldSingleton"),
            "\033[34mCamera thread ready (offscreen FBO %dx%d, offFBO=%u)\033[0m",
            con.offWidth, con.offHeight, con.offFBO);

        // ---- Depth buffer → metric distance ----
        // MuJoCo depth values are normalised [0,1] in the hyperbolic z-buffer.
        // Formula: dist = znear*zfar / (zfar - buf*(zfar-znear))
        const double znear = model_->vis.map.znear * model_->stat.extent;
        const double zfar  = model_->vis.map.zfar  * model_->stat.extent;

        const auto period = std::chrono::duration<double>(1.0 / camera_publish_rate_hz_);
        auto next = std::chrono::steady_clock::now();

        // Reuse a camera-only mjData and transfer just the integration state.
        // Allocating and copying the complete mjData under data_mutex_ every
        // frame can block a 1 kHz ros2_control/physics loop for several
        // milliseconds.  mj_forward reconstructs the derived quantities
        // needed by mjv_updateScene after the short state snapshot.
        mjData * d_snap = mj_makeData(model_);
        std::vector<mjtNum> integration_state;
        integration_state.reserve(snapshot_nintegration_);

        while (cam_running_.load())
        {
            next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);

            // ---- Consume the latest physics snapshot without touching mjData ----
            if (!copyIntegrationStateSnapshot(integration_state))
            {
                std::this_thread::yield();
                continue;
            }
            mj_setState(model_, d_snap, integration_state.data(), mjSTATE_INTEGRATION);
            mj_forward(model_, d_snap);

            const auto stamp = cam_node_->now();

            for (auto & cam : cameras_)
            {
                const int npixels = cam.width * cam.height;

                // ---- Render ----
                mjvCamera mjcam;
                mjv_defaultCamera(&mjcam);
                mjcam.type       = mjCAMERA_FIXED;
                mjcam.fixedcamid = cam.id;

                const mjrRect vp = {0, 0, cam.width, cam.height};
                mjv_updateScene(model_, d_snap, &vopt, &pert, &mjcam, mjCAT_ALL, &scn);
                mjr_render(vp, &scn, &con);

                // ---- Read pixels (OpenGL: origin at bottom-left) ----
                std::vector<uint8_t> rgb_buf(npixels * 3);
                std::vector<float>   depth_buf(npixels);
                mjr_readPixels(rgb_buf.data(), depth_buf.data(), vp, &con);

                // ---- Flip vertically: OpenGL bottom-up → ROS top-down ----
                for (int row = 0; row < cam.height / 2; ++row)
                {
                    uint8_t * top_rgb = rgb_buf.data()   + row                       * cam.width * 3;
                    uint8_t * bot_rgb = rgb_buf.data()   + (cam.height - 1 - row)    * cam.width * 3;
                    std::swap_ranges(top_rgb, top_rgb + cam.width * 3, bot_rgb);

                    float * top_d = depth_buf.data() + row                    * cam.width;
                    float * bot_d = depth_buf.data() + (cam.height - 1 - row) * cam.width;
                    std::swap_ranges(top_d, top_d + cam.width, bot_d);
                }

                // ---- Convert depth buffer [0,1] → metric distance (meters, float32) ----
                std::vector<float> depth_m(npixels);
                for (int k = 0; k < npixels; ++k)
                {
                    const float buf = depth_buf[k];
                    depth_m[k] = (buf >= 1.0f - 1e-6f)
                        ? std::numeric_limits<float>::quiet_NaN()
                        : static_cast<float>(znear * zfar / (zfar - buf * (zfar - znear)));
                }

                // ---- Build header ----
                std_msgs::msg::Header hdr;
                hdr.stamp    = stamp;
                hdr.frame_id = prefixedFrame(cam.name);// + "_optical_frame";

                // ---- PointCloud2 (optional, before moving rgb_buf) ----
                if (publish_pointcloud_ && cam.cloud_pub)
                {
                    const double fovy_rad = cam.fovy_deg * M_PI / 180.0;
                    const double fy_px    = (cam.height / 2.0) / std::tan(fovy_rad / 2.0);
                    const double fx_px    = fy_px;
                    const double cx_px    = cam.width  / 2.0;
                    const double cy_px    = cam.height / 2.0;

                    // Organised cloud (height × width) with NaN for invalid pixels.
                    sensor_msgs::msg::PointCloud2 cloud;
                    cloud.header     = hdr;
                    cloud.height     = static_cast<uint32_t>(cam.height);
                    cloud.width      = static_cast<uint32_t>(cam.width);
                    cloud.is_dense   = false;
                    cloud.is_bigendian = false;

                    // Fields: x(4) y(4) z(4) rgb(4)  → 16 bytes/point
                    auto make_field = [](const std::string & name, uint32_t offset, uint8_t type) {
                        sensor_msgs::msg::PointField f;
                        f.name     = name;
                        f.offset   = offset;
                        f.datatype = type;
                        f.count    = 1;
                        return f;
                    };
                    cloud.fields = {
                        make_field("x",   0,  sensor_msgs::msg::PointField::FLOAT32),
                        make_field("y",   4,  sensor_msgs::msg::PointField::FLOAT32),
                        make_field("z",   8,  sensor_msgs::msg::PointField::FLOAT32),
                        make_field("rgb", 12, sensor_msgs::msg::PointField::FLOAT32),
                    };
                    cloud.point_step = 16;
                    cloud.row_step   = cloud.point_step * cloud.width;
                    cloud.data.resize(static_cast<std::size_t>(cloud.row_step) * cloud.height);

                    for (int v = 0; v < cam.height; ++v)
                    {
                        for (int u = 0; u < cam.width; ++u)
                        {
                            float * pt = reinterpret_cast<float *>(
                                cloud.data.data() + (v * cam.width + u) * 16);

                            const float z = depth_m[v * cam.width + u];
                            if (!std::isfinite(z) || z <= 0.0f)
                            {
                                const float nan = std::numeric_limits<float>::quiet_NaN();
                                pt[0] = pt[1] = pt[2] = nan;
                                pt[3] = 0.0f;
                            }
                            else
                            {
                                pt[0] = static_cast<float>((u - cx_px) * z / fx_px);
                                pt[1] = static_cast<float>((v - cy_px) * z / fy_px);
                                pt[2] = z;

                                // Pack R,G,B into the float's bits (ROS convention)
                                const uint8_t r = rgb_buf[(v * cam.width + u) * 3 + 0];
                                const uint8_t g = rgb_buf[(v * cam.width + u) * 3 + 1];
                                const uint8_t b = rgb_buf[(v * cam.width + u) * 3 + 2];
                                const uint32_t rgb_packed =
                                    (static_cast<uint32_t>(r) << 16) |
                                    (static_cast<uint32_t>(g) <<  8) |
                                     static_cast<uint32_t>(b);
                                std::memcpy(&pt[3], &rgb_packed, sizeof(float));
                            }
                        }
                    }
                    cam.cloud_pub->publish(cloud);
                }

                // ---- Publish RGB image (move buffer – do after point cloud use) ----
                if (cam.publish_rgb && cam.rgb_pub)
                {
                    sensor_msgs::msg::Image img;
                    img.header   = hdr;
                    img.width    = static_cast<uint32_t>(cam.width);
                    img.height   = static_cast<uint32_t>(cam.height);
                    img.encoding = "rgb8";
                    img.step     = static_cast<uint32_t>(cam.width * 3);
                    img.data     = std::move(rgb_buf);
                    cam.rgb_pub->publish(img);
                }

                // ---- Publish Depth image (32FC1, meters) ----
                if (cam.publish_depth && cam.depth_pub)
                {
                    sensor_msgs::msg::Image img;
                    img.header   = hdr;
                    img.width    = static_cast<uint32_t>(cam.width);
                    img.height   = static_cast<uint32_t>(cam.height);
                    img.encoding = "32FC1";
                    img.step     = static_cast<uint32_t>(cam.width * sizeof(float));
                    img.data.resize(static_cast<std::size_t>(npixels) * sizeof(float));
                    std::memcpy(img.data.data(), depth_m.data(), img.data.size());
                    cam.depth_pub->publish(img);
                }

                // ---- Publish CameraInfo (same intrinsics for colour and depth) ----
                if (cam.publish_rgb && cam.rgb_info_pub)
                {
                    auto info    = cam.camera_info_msg;
                    info.header  = hdr;
                    cam.rgb_info_pub->publish(info);
                }
                if (cam.publish_depth && cam.depth_info_pub)
                {
                    auto info    = cam.camera_info_msg;
                    info.header  = hdr;
                    cam.depth_info_pub->publish(info);
                }
            }  // for cameras_

            std::this_thread::sleep_until(next);
        }  // while cam_running_

        // ---- Cleanup ----
        mj_deleteData(d_snap);
        mjv_freeScene(&scn);
        mjr_freeContext(&con);
        glfwMakeContextCurrent(nullptr);
        glfwDestroyWindow(offscreen_window_);
        offscreen_window_ = nullptr;
    });

    RCLCPP_INFO(rclcpp::get_logger("MujocoWorldSingleton"),
        "\033[34mCamera thread started (%.1f Hz, %zu camera(s))\033[0m",
        camera_publish_rate_hz_, cameras_.size());
}

void MujocoWorldSingleton::stopCameraThread()
{
    if (!cam_running_.load() && !camera_thread_.joinable()) return;
    cam_running_.store(false);
    if (camera_thread_.joinable()) camera_thread_.join();
}

// ---------------------------------------------------------------------------
// Simulation thread
// ---------------------------------------------------------------------------

void MujocoWorldSingleton::applyPendingDynamicsUpdateLocked()
{
    std::lock_guard<std::mutex> update_lock(dynamics_update_mutex_);
    auto & update = pending_dynamics_update_;
    if (!update.active || !model_) return;

    const auto next_step = std::min(
        update.completed_steps + 1U, std::max(1U, update.total_steps));
    const mjtNum ratio = static_cast<mjtNum>(next_step) /
        static_cast<mjtNum>(std::max(1U, update.total_steps));
    // Quintic smoothstep has zero first and second derivatives at both ends.
    // This avoids a dynamics/acceleration corner when parameters are changed
    // while a controller remains active.
    const mjtNum alpha = ratio * ratio * ratio *
        (10.0 + ratio * (-15.0 + 6.0 * ratio));

    for (const auto & joint : update.joints)
    {
        model_->dof_armature[joint.dof] =
            joint.start_armature + alpha *
            (joint.target_armature - joint.start_armature);
        model_->dof_damping[joint.dof] =
            joint.start_damping + alpha *
            (joint.target_damping - joint.start_damping);
        model_->dof_frictionloss[joint.dof] =
            joint.start_frictionloss + alpha *
            (joint.target_frictionloss - joint.start_frictionloss);
    }
    for (const auto & actuator : update.actuators)
    {
        model_->actuator_delay[actuator.actuator] =
            actuator.start_delay + alpha *
            (actuator.target_delay - actuator.start_delay);
    }

    update.completed_steps = next_step;
    dynamics_completed_steps_.store(next_step, std::memory_order_release);
    if (next_step >= std::max(1U, update.total_steps))
    {
        applied_dynamics_generation_.store(
            update.generation, std::memory_order_release);
        update.active = false;
    }
}

bool MujocoWorldSingleton::buildDynamicsUpdateLocked(
    std::uint64_t requested_generation,
    const std::vector<std::string> & joint_names,
    const std::vector<double> & armature,
    const std::vector<double> & damping,
    const std::vector<double> & frictionloss,
    const std::vector<std::string> & actuator_names,
    const std::vector<double> & actuator_delay,
    std::uint32_t total_steps,
    PendingDynamicsUpdate & candidate,
    std::string & error)
{
    if (!model_)
    {
        error = "MuJoCo scene is not loaded";
        return false;
    }
    if (joint_names.empty() && actuator_names.empty())
    {
        error = "at least one joint or actuator name is required";
        return false;
    }
    if (armature.size() != joint_names.size() ||
        damping.size() != joint_names.size() ||
        frictionloss.size() != joint_names.size())
    {
        error = "armature/damping/frictionloss must match joint_names size";
        return false;
    }
    if (actuator_delay.size() != actuator_names.size())
    {
        error = "actuator_delay must match actuator_names size";
        return false;
    }
    if (pending_dynamics_update_.active)
    {
        error = "another dynamics update is still blending";
        return false;
    }

    candidate = PendingDynamicsUpdate{};
    candidate.active = true;
    candidate.total_steps = std::max(1U, total_steps);
    candidate.joints.reserve(joint_names.size());
    candidate.actuators.reserve(actuator_names.size());

    std::unordered_set<std::string> unique_names;
    for (std::size_t i = 0; i < joint_names.size(); ++i)
    {
        const auto & name = joint_names[i];
        if (!unique_names.insert("joint:" + name).second)
        {
            error = "duplicate joint name: " + name;
            return false;
        }
        const int joint_id = mj_name2id(model_, mjOBJ_JOINT, name.c_str());
        if (joint_id < 0)
        {
            error = "joint not found in MJCF: " + name;
            return false;
        }
        if (model_->jnt_type[joint_id] != mjJNT_HINGE &&
            model_->jnt_type[joint_id] != mjJNT_SLIDE)
        {
            error = "dynamics update supports only hinge/slide joints: " + name;
            return false;
        }
        const double values[] = {armature[i], damping[i], frictionloss[i]};
        if (!std::all_of(std::begin(values), std::end(values),
            [](double value) { return std::isfinite(value) && value >= 0.0; }))
        {
            error = "joint dynamics values must be finite and non-negative: " + name;
            return false;
        }
        const int dof = model_->jnt_dofadr[joint_id];
        candidate.joints.push_back({
            dof,
            model_->dof_armature[dof], armature[i],
            model_->dof_damping[dof], damping[i],
            model_->dof_frictionloss[dof], frictionloss[i]});
    }

    for (std::size_t i = 0; i < actuator_names.size(); ++i)
    {
        const auto & name = actuator_names[i];
        if (!unique_names.insert("actuator:" + name).second)
        {
            error = "duplicate actuator name: " + name;
            return false;
        }
        const int actuator_id = mj_name2id(model_, mjOBJ_ACTUATOR, name.c_str());
        if (actuator_id < 0)
        {
            error = "actuator not found in MJCF: " + name;
            return false;
        }
        const double delay = actuator_delay[i];
        if (!std::isfinite(delay) || delay < 0.0)
        {
            error = "actuator delay must be finite and non-negative: " + name;
            return false;
        }
        const int samples = model_->actuator_history[2 * actuator_id];
        const double max_delay = model_->actuator_historyadr[actuator_id] >= 0
            ? std::max(0, samples - 1) * model_->opt.timestep : 0.0;
        if (delay > max_delay + 1e-12)
        {
            error = "actuator history is too short for " + name +
                ": requested=" + std::to_string(delay) +
                " max=" + std::to_string(max_delay);
            return false;
        }
        candidate.actuators.push_back({
            actuator_id, model_->actuator_delay[actuator_id], delay});
    }

    const auto applied = applied_dynamics_generation_.load(
        std::memory_order_acquire);
    candidate.generation = requested_generation == 0
        ? applied + 1 : requested_generation;
    if (candidate.generation <= applied)
    {
        error = "stale dynamics generation";
        return false;
    }
    return true;
}

void MujocoWorldSingleton::startSimulation()
{
    if (sim_running_.load() || !model_ || !data_) return;
    sim_running_.store(true);

    sim_thread_ = std::thread([this]()
    {
        const double step_sec =
            (model_->opt.timestep > 0.0) ? model_->opt.timestep : 0.001;

        auto next      = std::chrono::steady_clock::now();
        auto last_sync = next;
        const auto sync_period = std::chrono::duration<double>(1.0 / 60.0);

        std::vector<mjtNum> latest_controls(
            static_cast<std::size_t>(model_->nu), 0.0);
        std::vector<mjtNum> candidate_controls(
            static_cast<std::size_t>(model_->nu), 0.0);
        if (data_ && model_->nu > 0)
            std::copy_n(data_->ctrl, model_->nu, latest_controls.begin());

        while (sim_running_.load())
        {
            next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(step_sec));

            // A failed non-blocking read simply retains the last complete
            // command vector, rather than exposing a partially written one.
            if (tryCopyControls(candidate_controls))
                std::copy(
                    candidate_controls.begin(), candidate_controls.end(),
                    latest_controls.begin());

            auto step_locked = [this, &latest_controls]()
            {
                if (model_->nu > 0 &&
                    latest_controls.size() == static_cast<std::size_t>(model_->nu))
                    std::copy(latest_controls.begin(), latest_controls.end(), data_->ctrl);
                applyPendingDynamicsUpdateLocked();
                mj_step(model_, data_);
                physics_steps_.fetch_add(1, std::memory_order_relaxed);
                publishStateSnapshotLocked();
            };

            if (sim_)
            {
                const std::unique_lock<std::recursive_mutex> sim_lk(sim_->mtx);
                {
                    std::lock_guard<std::mutex> data_lk(data_mutex_);
                    step_locked();
                }
                const auto now = std::chrono::steady_clock::now();
                if (now - last_sync >= sync_period)
                {
                    // The passive viewer only needs the integration state for
                    // regular frame updates.  A full sync copies mjModel and
                    // all of mjData and can stall a 1 kHz physics loop for
                    // several milliseconds.  Keep data_mutex_ held because
                    // Sync also reads/writes model_ and data_ while ros2_control
                    // read()/write() access the same objects from another
                    // thread.
                    std::lock_guard<std::mutex> data_lk(data_mutex_);
                    sim_->Sync(true);
                    last_sync = now;
                }
            }
            else
            {
                std::lock_guard<std::mutex> lk(data_mutex_);
                step_locked();
            }

            const auto wake_time = std::chrono::steady_clock::now();
            if (wake_time > next)
            {
                const auto lateness = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    wake_time - next).count();
                physics_overruns_.fetch_add(1, std::memory_order_relaxed);
                auto maximum = physics_max_lateness_ns_.load(std::memory_order_relaxed);
                while (lateness > maximum &&
                       !physics_max_lateness_ns_.compare_exchange_weak(
                           maximum, lateness, std::memory_order_relaxed)) {}
            }
            std::this_thread::sleep_until(next);
        }
    });

    RCLCPP_INFO(rclcpp::get_logger("MujocoWorldSingleton"),
        "\033[34mSimulation thread started (dt=%.4f s)\033[0m", model_->opt.timestep);
}

void MujocoWorldSingleton::stopSimulation()
{
    if (!sim_running_.load()) return;
    sim_running_.store(false);
    if (sim_thread_.joinable()) sim_thread_.join();
}

void MujocoWorldSingleton::startGhostOverlay()
{
    if (!ghost_overlay_enabled_) return;
    if (!sim_)
    {
        RCLCPP_WARN(
            rclcpp::get_logger("MujocoWorldSingleton"),
            "Kinematic ghost requested but the interactive viewer is disabled");
        return;
    }
    if (ghost_joint_state_topic_.empty())
    {
        RCLCPP_WARN(
            rclcpp::get_logger("MujocoWorldSingleton"),
            "Kinematic ghost requested without a JointState topic");
        return;
    }

    ghost_overlay_ = std::make_unique<KinematicGhostOverlay>();
    const bool initialized = ghost_overlay_->initialize(
        model_, sim_.get(),
        [this](std::vector<mjtNum> & state)
        {
            return copyIntegrationStateSnapshot(state);
        },
        ghost_update_rate_hz_, ghost_state_timeout_ms_, ghost_color_rgba_);
    if (!initialized)
    {
        ghost_overlay_.reset();
        RCLCPP_ERROR(
            rclcpp::get_logger("MujocoWorldSingleton"),
            "Failed to initialize the render-only kinematic ghost");
        return;
    }
    ghost_overlay_->start();
    RCLCPP_INFO(
        rclcpp::get_logger("MujocoWorldSingleton"),
        "Kinematic ghost enabled: topic=%s rate=%.1f Hz timeout=%.1f ms "
        "rgba=[%.2f %.2f %.2f %.2f]",
        ghost_joint_state_topic_.c_str(), ghost_update_rate_hz_,
        ghost_state_timeout_ms_, ghost_color_rgba_[0], ghost_color_rgba_[1],
        ghost_color_rgba_[2], ghost_color_rgba_[3]);
}

void MujocoWorldSingleton::stopGhostOverlay()
{
    if (!ghost_overlay_) return;
    ghost_overlay_->stop();
    ghost_overlay_.reset();
}

double MujocoWorldSingleton::maximumDynamicsActionVelocityLocked(
    const ApplyDynamicsParameters::Goal & goal) const
{
    if (!model_ || !data_) return std::numeric_limits<double>::infinity();
    double maximum = 0.0;
    if (goal.joint_names.empty())
    {
        for (int dof = 0; dof < model_->nv; ++dof)
            maximum = std::max(maximum, std::abs(data_->qvel[dof]));
        return maximum;
    }
    for (const auto & name : goal.joint_names)
    {
        const int id = mj_name2id(model_, mjOBJ_JOINT, name.c_str());
        if (id < 0) return std::numeric_limits<double>::infinity();
        maximum = std::max(
            maximum, std::abs(data_->qvel[model_->jnt_dofadr[id]]));
    }
    return maximum;
}

void MujocoWorldSingleton::finishDynamicsAction(
    bool success, bool canceled, const std::string & message)
{
    std::unique_ptr<ActiveDynamicsAction> action;
    {
        std::lock_guard<std::mutex> action_lock(dynamics_action_mutex_);
        if (!active_dynamics_action_) return;
        action = std::move(active_dynamics_action_);
    }

    const auto goal = action->goal_handle->get_goal();
    auto result = std::make_shared<ApplyDynamicsParameters::Result>();
    result->success = success;
    result->applied_generation = applied_dynamics_generation_.load(
        std::memory_order_acquire);
    result->message = message;

    {
        std::lock_guard<std::mutex> data_lock(data_mutex_);
        if (model_)
        {
            for (const auto & name : goal->joint_names)
            {
                const int id = mj_name2id(model_, mjOBJ_JOINT, name.c_str());
                if (id < 0) continue;
                const int dof = model_->jnt_dofadr[id];
                result->joint_names.push_back(name);
                result->armature.push_back(model_->dof_armature[dof]);
                result->damping.push_back(model_->dof_damping[dof]);
                result->frictionloss.push_back(model_->dof_frictionloss[dof]);
            }
            for (const auto & name : goal->actuator_names)
            {
                const int id = mj_name2id(model_, mjOBJ_ACTUATOR, name.c_str());
                if (id < 0) continue;
                result->actuator_names.push_back(name);
                result->actuator_delay.push_back(model_->actuator_delay[id]);
            }
        }
    }

    // The controller manager may call hardware shutdown after rclcpp has
    // already invalidated its context.  In that case the active action still
    // needs to be released, but attempting a goal-state transition throws and
    // would otherwise interrupt the remaining MuJoCo thread cleanup.
    if (!rclcpp::ok())
    {
        RCLCPP_WARN(
            rclcpp::get_logger("MujocoWorldSingleton"),
            "Skipping dynamics action result because ROS is shutting down");
        return;
    }

    try
    {
        if (canceled) action->goal_handle->canceled(result);
        else if (success) action->goal_handle->succeed(result);
        else action->goal_handle->abort(result);
    }
    catch (const std::exception & exception)
    {
        // rclcpp shutdown can race the validity check above.  Cleanup must
        // continue even if the goal can no longer accept a terminal state.
        RCLCPP_WARN(
            rclcpp::get_logger("MujocoWorldSingleton"),
            "Unable to finish dynamics action during shutdown: %s",
            exception.what());
    }
}

void MujocoWorldSingleton::processDynamicsAction()
{
    std::shared_ptr<ApplyDynamicsGoalHandle> handle;
    bool finish = false;
    bool success = false;
    bool canceled = false;
    std::string finish_message;
    const auto now = std::chrono::steady_clock::now();

    {
        std::lock_guard<std::mutex> action_lock(dynamics_action_mutex_);
        if (!active_dynamics_action_) return;
        auto & action = *active_dynamics_action_;
        handle = action.goal_handle;
        const auto goal = handle->get_goal();

        if (action.cancel_requested || handle->is_canceling())
        {
            if (action.phase == ApplyDynamicsParameters::Feedback::BLENDING)
            {
                std::lock_guard<std::mutex> update_lock(dynamics_update_mutex_);
                if (pending_dynamics_update_.active &&
                    pending_dynamics_update_.generation == action.generation)
                {
                    // Freeze at the current smoothly reached value.  An
                    // instantaneous rollback would itself create a dynamics
                    // discontinuity; callers can submit a new smooth goal.
                    pending_dynamics_update_.active = false;
                    applied_dynamics_generation_.store(
                        action.generation, std::memory_order_release);
                }
            }
            finish = true;
            canceled = true;
            finish_message = "dynamics update canceled at the current blended value";
        }
        else if (action.phase == ApplyDynamicsParameters::Feedback::WAITING)
        {
            if (goal->start_timeout_sec > 0.0 &&
                std::chrono::duration<double>(now - action.accepted_at).count() >
                    goal->start_timeout_sec)
            {
                finish = true;
                finish_message = "timed out waiting to start dynamics update";
            }
            else
            {
                double maximum_velocity = 0.0;
                {
                    std::lock_guard<std::mutex> data_lock(data_mutex_);
                    maximum_velocity = maximumDynamicsActionVelocityLocked(*goal);
                }
                bool start = goal->apply_policy ==
                    ApplyDynamicsParameters::Goal::BLEND_LIVE;
                if (goal->apply_policy ==
                    ApplyDynamicsParameters::Goal::REJECT_IF_MOVING)
                {
                    if (maximum_velocity > goal->maximum_joint_velocity)
                    {
                        finish = true;
                        finish_message = "joint velocity exceeds REJECT_IF_MOVING threshold";
                    }
                    else
                    {
                        start = true;
                    }
                }
                else if (goal->apply_policy ==
                    ApplyDynamicsParameters::Goal::WAIT_FOR_QUIESCENT)
                {
                    if (maximum_velocity <= goal->maximum_joint_velocity)
                    {
                        if (!action.quiet_timer_active)
                        {
                            action.quiet_since = now;
                            action.quiet_timer_active = true;
                        }
                        start = std::chrono::duration<double>(
                            now - action.quiet_since).count() >= goal->quiet_duration_sec;
                    }
                    else
                    {
                        action.quiet_timer_active = false;
                    }
                }

                if (start && !finish)
                {
                    std::lock_guard<std::mutex> data_lock(data_mutex_);
                    std::lock_guard<std::mutex> update_lock(dynamics_update_mutex_);
                    const double timestep = model_ ? model_->opt.timestep : 0.001;
                    const auto steps = static_cast<std::uint32_t>(std::max(
                        1.0, std::ceil(goal->transition_duration_sec /
                            std::max(timestep, 1.0e-9))));
                    PendingDynamicsUpdate candidate;
                    std::string error;
                    if (!buildDynamicsUpdateLocked(
                        goal->generation,
                        goal->joint_names,
                        goal->armature,
                        goal->damping,
                        goal->frictionloss,
                        goal->actuator_names,
                        goal->actuator_delay,
                        steps,
                        candidate,
                        error))
                    {
                        finish = true;
                        finish_message = error;
                    }
                    else
                    {
                        action.generation = candidate.generation;
                        action.phase = ApplyDynamicsParameters::Feedback::BLENDING;
                        dynamics_completed_steps_.store(0, std::memory_order_release);
                        dynamics_total_steps_.store(
                            candidate.total_steps, std::memory_order_release);
                        pending_dynamics_update_ = std::move(candidate);
                    }
                }
            }
        }
        else if (action.phase == ApplyDynamicsParameters::Feedback::BLENDING)
        {
            if (action.generation != 0 &&
                applied_dynamics_generation_.load(std::memory_order_acquire) ==
                    action.generation)
            {
                action.phase = ApplyDynamicsParameters::Feedback::SETTLING;
                action.settling_until = now + std::chrono::duration_cast<
                    std::chrono::steady_clock::duration>(
                        std::chrono::duration<double>(
                            std::max(0.0, goal->settling_duration_sec)));
            }
        }
        else if (action.phase == ApplyDynamicsParameters::Feedback::SETTLING &&
                 now >= action.settling_until)
        {
            action.phase = ApplyDynamicsParameters::Feedback::STABLE;
            finish = true;
            success = true;
            finish_message = "dynamics update applied and settling interval completed";
        }

        if (!finish)
        {
            auto feedback = std::make_shared<ApplyDynamicsParameters::Feedback>();
            feedback->generation = action.generation;
            feedback->phase = action.phase;
            feedback->completed_steps = dynamics_completed_steps_.load(
                std::memory_order_acquire);
            feedback->total_steps = dynamics_total_steps_.load(
                std::memory_order_acquire);
            feedback->progress = feedback->total_steps == 0 ? 0.0F :
                static_cast<float>(feedback->completed_steps) /
                    static_cast<float>(feedback->total_steps);
            feedback->message = action.phase ==
                ApplyDynamicsParameters::Feedback::WAITING
                ? "waiting for start condition" :
                action.phase == ApplyDynamicsParameters::Feedback::BLENDING
                ? "smoothly blending dynamics" : "settling";
            handle->publish_feedback(feedback);
        }
    }

    if (finish)
        finishDynamicsAction(success, canceled, finish_message);
}

void MujocoWorldSingleton::startJointStateService()
{
    if (joint_state_service_running_.load() || !model_ || !data_) return;

    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    joint_state_service_node_ = rclcpp::Node::make_shared(
        "joint_state_setter", ros_namespace_.empty() ? "/" : ros_namespace_, options);
    joint_state_service_ =
        joint_state_service_node_->create_service<mujoco_ros_hardware::srv::SetJointState>(
        "set_joint_state",
        [this](
            const std::shared_ptr<
                mujoco_ros_hardware::srv::SetJointState::Request> request,
            std::shared_ptr<
                mujoco_ros_hardware::srv::SetJointState::Response> response)
        {
            if (request->joint_names.empty())
            {
                response->success = false;
                response->message = "joint_names must not be empty";
                return;
            }

            struct JointAddress
            {
                std::string name;
                int qpos;
                int dof;
                int type;
                std::size_t qpos_size;
                std::size_t qvel_size;
                std::size_t qpos_offset;
                std::size_t qvel_offset;
            };
            std::vector<JointAddress> addresses;
            addresses.reserve(request->joint_names.size());
            std::unordered_set<std::string> unique_names;
            std::size_t expected_qpos_size = 0;
            std::size_t expected_qvel_size = 0;

            std::lock_guard<std::mutex> lock(data_mutex_);
            if (!model_ || !data_)
            {
                response->success = false;
                response->message = "MuJoCo scene is not loaded";
                return;
            }

            for (std::size_t i = 0; i < request->joint_names.size(); ++i)
            {
                const auto & joint_name = request->joint_names[i];
                if (!unique_names.insert(joint_name).second)
                {
                    response->success = false;
                    response->message = "duplicate joint name: " + joint_name;
                    return;
                }
                const int id = mj_name2id(model_, mjOBJ_JOINT, joint_name.c_str());
                if (id < 0)
                {
                    response->success = false;
                    response->message = "joint not found in MJCF: " + joint_name;
                    return;
                }

                std::size_t qpos_size = 0;
                std::size_t qvel_size = 0;
                switch (model_->jnt_type[id])
                {
                    case mjJNT_FREE:
                        qpos_size = 7;
                        qvel_size = 6;
                        break;
                    case mjJNT_BALL:
                        qpos_size = 4;
                        qvel_size = 3;
                        break;
                    case mjJNT_SLIDE:
                    case mjJNT_HINGE:
                        qpos_size = 1;
                        qvel_size = 1;
                        break;
                    default:
                        response->success = false;
                        response->message = "unsupported MuJoCo joint type: " + joint_name;
                        return;
                }

                addresses.push_back({
                    joint_name, model_->jnt_qposadr[id], model_->jnt_dofadr[id],
                    model_->jnt_type[id],
                    qpos_size, qvel_size, expected_qpos_size, expected_qvel_size});
                expected_qpos_size += qpos_size;
                expected_qvel_size += qvel_size;
            }

            if (request->qpos.size() != expected_qpos_size ||
                request->qvel.size() != expected_qvel_size)
            {
                response->success = false;
                response->message =
                    "flattened qpos/qvel size mismatch: expected " +
                    std::to_string(expected_qpos_size) + "/" +
                    std::to_string(expected_qvel_size) + ", received " +
                    std::to_string(request->qpos.size()) + "/" +
                    std::to_string(request->qvel.size());
                return;
            }

            for (std::size_t i = 0; i < request->qpos.size(); ++i)
            {
                if (!std::isfinite(request->qpos[i]))
                {
                    response->success = false;
                    response->message = "non-finite qpos at flattened index " + std::to_string(i);
                    return;
                }
            }
            for (std::size_t i = 0; i < request->qvel.size(); ++i)
            {
                if (!std::isfinite(request->qvel[i]))
                {
                    response->success = false;
                    response->message = "non-finite qvel at flattened index " + std::to_string(i);
                    return;
                }
            }

            // MuJoCo requires unit quaternions for ball/free joint qpos.  A
            // non-zero input is normalized on application; a zero quaternion
            // is rejected before any model state is changed.
            for (const auto & address : addresses)
            {
                if (address.type != mjJNT_FREE && address.type != mjJNT_BALL) continue;
                const auto quaternion_offset =
                    address.qpos_offset + (address.type == mjJNT_FREE ? 3U : 0U);
                double squared_norm = 0.0;
                for (std::size_t component = 0; component < 4; ++component)
                {
                    const double value = request->qpos[quaternion_offset + component];
                    squared_norm += value * value;
                }
                if (squared_norm <= std::numeric_limits<double>::epsilon())
                {
                    response->success = false;
                    response->message = "zero quaternion for joint " + address.name;
                    return;
                }
            }

            for (const auto & address : addresses)
            {
                std::copy_n(
                    request->qpos.begin() + address.qpos_offset,
                    address.qpos_size,
                    data_->qpos + address.qpos);
                std::copy_n(
                    request->qvel.begin() + address.qvel_offset,
                    address.qvel_size,
                    data_->qvel + address.dof);

                if (address.type == mjJNT_FREE || address.type == mjJNT_BALL)
                {
                    auto * quaternion = data_->qpos + address.qpos +
                        (address.type == mjJNT_FREE ? 3 : 0);
                    double norm = 0.0;
                    for (int component = 0; component < 4; ++component)
                    {
                        norm += quaternion[component] * quaternion[component];
                    }
                    norm = std::sqrt(norm);
                    for (int component = 0; component < 4; ++component)
                    {
                        quaternion[component] /= norm;
                    }
                }
            }
            mj_forward(model_, data_);

            response->applied_qpos.reserve(expected_qpos_size);
            response->applied_qvel.reserve(expected_qvel_size);
            for (const auto & address : addresses)
            {
                response->applied_qpos.insert(
                    response->applied_qpos.end(),
                    data_->qpos + address.qpos,
                    data_->qpos + address.qpos + address.qpos_size);
                response->applied_qvel.insert(
                    response->applied_qvel.end(),
                    data_->qvel + address.dof,
                    data_->qvel + address.dof + address.qvel_size);
            }
            response->success = true;
            response->joints_applied = static_cast<std::uint32_t>(addresses.size());
            response->message = "MuJoCo joint state set successfully";
        });

    set_dynamics_service_ = joint_state_service_node_->create_service<
        mujoco_ros_hardware::srv::SetDynamicsParameters>(
        "set_dynamics_parameters",
        [this](
            const std::shared_ptr<
                mujoco_ros_hardware::srv::SetDynamicsParameters::Request> request,
            std::shared_ptr<
                mujoco_ros_hardware::srv::SetDynamicsParameters::Response> response)
        {
            const auto fail = [&response](const std::string & message)
            {
                response->accepted = false;
                response->message = message;
            };

            std::lock_guard<std::mutex> data_lock(data_mutex_);
            std::lock_guard<std::mutex> update_lock(dynamics_update_mutex_);
            PendingDynamicsUpdate candidate;
            std::string error;
            if (!buildDynamicsUpdateLocked(
                request->generation,
                request->joint_names,
                request->armature,
                request->damping,
                request->frictionloss,
                request->actuator_names,
                request->actuator_delay,
                request->blend_steps,
                candidate,
                error))
            {
                fail(error);
                return;
            }

            response->accepted = true;
            response->generation = candidate.generation;
            response->joints_accepted = static_cast<std::uint32_t>(
                candidate.joints.size());
            response->actuators_accepted = static_cast<std::uint32_t>(
                candidate.actuators.size());
            response->message = "update queued for a physics-step boundary";
            dynamics_completed_steps_.store(0, std::memory_order_release);
            dynamics_total_steps_.store(candidate.total_steps, std::memory_order_release);
            pending_dynamics_update_ = std::move(candidate);
        });

    get_dynamics_service_ = joint_state_service_node_->create_service<
        mujoco_ros_hardware::srv::GetDynamicsParameters>(
        "get_dynamics_parameters",
        [this](
            const std::shared_ptr<
                mujoco_ros_hardware::srv::GetDynamicsParameters::Request> request,
            std::shared_ptr<
                mujoco_ros_hardware::srv::GetDynamicsParameters::Response> response)
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            if (!model_)
            {
                response->success = false;
                response->message = "MuJoCo scene is not loaded";
                return;
            }

            std::vector<std::string> joint_names = request->joint_names;
            if (joint_names.empty())
            {
                for (int id = 0; id < model_->njnt; ++id)
                {
                    if (model_->jnt_type[id] != mjJNT_HINGE &&
                        model_->jnt_type[id] != mjJNT_SLIDE) continue;
                    const char * name = mj_id2name(model_, mjOBJ_JOINT, id);
                    if (name) joint_names.emplace_back(name);
                }
            }
            std::unordered_set<std::string> unique_names;
            for (const auto & name : joint_names)
            {
                if (!unique_names.insert("joint:" + name).second)
                {
                    response->success = false;
                    response->message = "duplicate joint name: " + name;
                    return;
                }
                const int id = mj_name2id(model_, mjOBJ_JOINT, name.c_str());
                if (id < 0 || (model_->jnt_type[id] != mjJNT_HINGE &&
                    model_->jnt_type[id] != mjJNT_SLIDE))
                {
                    response->success = false;
                    response->message = "unsupported or unknown joint: " + name;
                    return;
                }
                const int dof = model_->jnt_dofadr[id];
                response->joint_names.push_back(name);
                response->armature.push_back(model_->dof_armature[dof]);
                response->damping.push_back(model_->dof_damping[dof]);
                response->frictionloss.push_back(model_->dof_frictionloss[dof]);
            }

            std::vector<std::string> actuator_names = request->actuator_names;
            if (actuator_names.empty())
            {
                for (int id = 0; id < model_->nu; ++id)
                {
                    const char * name = mj_id2name(model_, mjOBJ_ACTUATOR, id);
                    if (name) actuator_names.emplace_back(name);
                }
            }
            for (const auto & name : actuator_names)
            {
                if (!unique_names.insert("actuator:" + name).second)
                {
                    response->success = false;
                    response->message = "duplicate actuator name: " + name;
                    return;
                }
                const int id = mj_name2id(model_, mjOBJ_ACTUATOR, name.c_str());
                if (id < 0)
                {
                    response->success = false;
                    response->message = "unknown actuator: " + name;
                    return;
                }
                const int samples = model_->actuator_history[2 * id];
                const double max_delay = model_->actuator_historyadr[id] >= 0
                    ? std::max(0, samples - 1) * model_->opt.timestep
                    : 0.0;
                response->actuator_names.push_back(name);
                response->actuator_delay.push_back(model_->actuator_delay[id]);
                response->actuator_max_delay.push_back(max_delay);
            }
            response->applied_generation = applied_dynamics_generation_.load(
                std::memory_order_acquire);
            response->success = true;
            response->message = "current compiled-model dynamics returned";
        });

    apply_dynamics_action_server_ = rclcpp_action::create_server<
        ApplyDynamicsParameters>(
        joint_state_service_node_,
        "apply_dynamics_parameters",
        [this](
            const rclcpp_action::GoalUUID &,
            std::shared_ptr<const ApplyDynamicsParameters::Goal> goal)
        {
            if (goal->apply_policy > ApplyDynamicsParameters::Goal::BLEND_LIVE ||
                !std::isfinite(goal->transition_duration_sec) ||
                !std::isfinite(goal->settling_duration_sec) ||
                !std::isfinite(goal->maximum_joint_velocity) ||
                !std::isfinite(goal->quiet_duration_sec) ||
                !std::isfinite(goal->start_timeout_sec) ||
                goal->transition_duration_sec < 0.0 ||
                goal->settling_duration_sec < 0.0 ||
                goal->maximum_joint_velocity < 0.0 ||
                goal->quiet_duration_sec < 0.0 ||
                goal->start_timeout_sec < 0.0)
            {
                return rclcpp_action::GoalResponse::REJECT;
            }
            if (goal->joint_names.empty() && goal->actuator_names.empty())
                return rclcpp_action::GoalResponse::REJECT;
            if (goal->joint_names.size() != goal->armature.size() ||
                goal->joint_names.size() != goal->damping.size() ||
                goal->joint_names.size() != goal->frictionloss.size() ||
                goal->actuator_names.size() != goal->actuator_delay.size())
            {
                return rclcpp_action::GoalResponse::REJECT;
            }
            {
                std::lock_guard<std::mutex> action_lock(dynamics_action_mutex_);
                if (active_dynamics_action_)
                    return rclcpp_action::GoalResponse::REJECT;
            }
            {
                std::lock_guard<std::mutex> update_lock(dynamics_update_mutex_);
                if (pending_dynamics_update_.active)
                    return rclcpp_action::GoalResponse::REJECT;
            }
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<ApplyDynamicsGoalHandle> goal_handle)
        {
            std::lock_guard<std::mutex> action_lock(dynamics_action_mutex_);
            if (!active_dynamics_action_ ||
                active_dynamics_action_->goal_handle == goal_handle)
            {
                if (active_dynamics_action_)
                    active_dynamics_action_->cancel_requested = true;
                return rclcpp_action::CancelResponse::ACCEPT;
            }
            return rclcpp_action::CancelResponse::REJECT;
        },
        [this](const std::shared_ptr<ApplyDynamicsGoalHandle> goal_handle)
        {
            auto action = std::make_unique<ActiveDynamicsAction>();
            action->goal_handle = goal_handle;
            action->phase = ApplyDynamicsParameters::Feedback::WAITING;
            action->accepted_at = std::chrono::steady_clock::now();
            std::lock_guard<std::mutex> action_lock(dynamics_action_mutex_);
            if (active_dynamics_action_)
            {
                auto result = std::make_shared<ApplyDynamicsParameters::Result>();
                result->success = false;
                result->message = "another dynamics action is active";
                goal_handle->abort(result);
                return;
            }
            active_dynamics_action_ = std::move(action);
        });
    dynamics_action_timer_ = joint_state_service_node_->create_wall_timer(
        std::chrono::milliseconds(10),
        [this]() { processDynamicsAction(); });

    if (ghost_overlay_)
    {
        const auto qos = rclcpp::QoS(rclcpp::KeepLast(1))
            .best_effort().durability_volatile();
        ghost_joint_state_subscription_ =
            joint_state_service_node_->create_subscription<sensor_msgs::msg::JointState>(
                ghost_joint_state_topic_, qos,
                [this](sensor_msgs::msg::JointState::ConstSharedPtr message)
                {
                    if (ghost_overlay_) ghost_overlay_->acceptJointState(*message);
                });
    }

    joint_state_service_running_.store(true);
    joint_state_service_thread_ = std::thread([this]()
    {
        while (joint_state_service_running_.load() && rclcpp::ok())
        {
            rclcpp::spin_some(joint_state_service_node_);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    });
    RCLCPP_INFO(
        rclcpp::get_logger("MujocoWorldSingleton"),
        "MuJoCo admin services ready at %s/{set_joint_state,"
        "set_dynamics_parameters,get_dynamics_parameters}; action at "
        "%s/apply_dynamics_parameters",
        ros_namespace_.empty() ? "" : ros_namespace_.c_str(),
        ros_namespace_.empty() ? "" : ros_namespace_.c_str());
}

void MujocoWorldSingleton::stopJointStateService()
{
    if (!joint_state_service_running_.exchange(false)) return;
    if (joint_state_service_thread_.joinable()) joint_state_service_thread_.join();
    dynamics_action_timer_.reset();
    finishDynamicsAction(
        false, true, "MuJoCo administration node is shutting down");
    apply_dynamics_action_server_.reset();
    ghost_joint_state_subscription_.reset();
    get_dynamics_service_.reset();
    set_dynamics_service_.reset();
    joint_state_service_.reset();
    joint_state_service_node_.reset();
}

// ---------------------------------------------------------------------------
// Viewer (GLFW window)
// ---------------------------------------------------------------------------

void MujocoWorldSingleton::startViewer()
{
    mjv_defaultCamera(&cam_);
    mjv_defaultOption(&opt_);
    mjv_defaultPerturb(&pert_);

    {
        std::lock_guard<std::mutex> lk(sim_ready_mtx_);
        sim_ready_ = false;
    }

    render_thread_ = std::thread([this]()
    {
        auto sim = std::make_unique<mujoco::Simulate>(
            std::make_unique<mujoco::GlfwAdapter>(),
            &cam_, &opt_, &pert_, /*is_passive=*/false);

        {
            std::lock_guard<std::mutex> lk(sim_ready_mtx_);
            sim_ = std::move(sim);
            sim_ready_ = true;
        }
        sim_ready_cv_.notify_one();

        sim_->RenderLoop();

        // GlfwAdapter owns the viewer window. Destroy it on the same thread
        // that created it, before GLFW's process-level atexit cleanup runs.
        {
            std::lock_guard<std::mutex> lk(sim_ready_mtx_);
            sim_.reset();
            sim_ready_ = false;
        }
    });

    {
        std::unique_lock<std::mutex> lk(sim_ready_mtx_);
        sim_ready_cv_.wait(lk, [this]() { return sim_ready_; });
    }

    sim_->Load(model_, data_, "mujoco_scene");
    RCLCPP_INFO(rclcpp::get_logger("MujocoWorldSingleton"), "\033[34mViewer started\033[0m");
}

void MujocoWorldSingleton::startOffscreenContext()
{
    if (cameras_.empty())
    {
        RCLCPP_INFO(rclcpp::get_logger("MujocoWorldSingleton"),
            "Viewer disabled; no camera context required.");
        return;
    }

    if (!glfwInit())
    {
        RCLCPP_WARN(rclcpp::get_logger("MujocoWorldSingleton"),
            "\033[33mglfwInit failed - camera publishing disabled\033[0m");
        return;
    }
    owns_glfw_ = true;

    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    offscreen_window_ = glfwCreateWindow(1, 1, "mujoco_offscreen", nullptr, nullptr);
    glfwDefaultWindowHints();
    if (!offscreen_window_)
    {
        RCLCPP_WARN(rclcpp::get_logger("MujocoWorldSingleton"),
            "\033[33mHeadless GLFW context creation failed - camera publishing disabled\033[0m");
        glfwTerminate();
        owns_glfw_ = false;
        return;
    }

    // The camera thread claims this context after scene loading.
    glfwMakeContextCurrent(nullptr);
    RCLCPP_INFO(rclcpp::get_logger("MujocoWorldSingleton"),
        "\033[34mInteractive viewer disabled; offscreen camera context ready\033[0m");
}

void MujocoWorldSingleton::stopViewer()
{
    {
        std::lock_guard<std::mutex> lk(sim_ready_mtx_);
        if (sim_) sim_->exitrequest.store(1);
    }
    if (render_thread_.joinable()) {
        if (render_thread_.get_id() == std::this_thread::get_id()) {
            // mju_error called exit() from inside the render thread.
            // We must not join ourselves (undefined behaviour), and we must
            // not call ~GlfwAdapter() either: glfwTerminate() was already
            // registered as an atexit handler and ran before this C++ static
            // destructor, so GLFW's TLS is gone and any subsequent GLFW call
            // (glfwMakeContextCurrent, glfwDestroyWindow) will assert.
            // The process is already dying via exit(), so orphaning the
            // Simulate+GlfwAdapter object is safe — the OS reclaims everything.
            render_thread_.detach();
            {
                std::lock_guard<std::mutex> lk(sim_ready_mtx_);
                (void)sim_.release();
                sim_ready_ = false;
            }
            return;
        }
        render_thread_.join();
    }
}

}  // namespace mujoco_ros_hardware
