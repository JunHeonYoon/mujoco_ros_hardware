#include "mujoco_ros_hardware/mujoco_world_singleton.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <regex>
#include <sstream>
#include <sys/mman.h>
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

void loadMujocoDecoderPlugin(const std::string & path)
{
    int flags = RTLD_NOW | RTLD_GLOBAL;
#ifdef RTLD_NODELETE
    flags |= RTLD_NODELETE;
#endif

    dlerror();
    void * handle = dlopen(path.c_str(), flags);
    if (!handle)
    {
        const char * err = dlerror();
        RCLCPP_WARN(
            rclcpp::get_logger("MujocoWorldSingleton"),
            "Could not load MuJoCo decoder plugin '%s': %s",
            path.c_str(), err ? err : "unknown error");
    }
    else
    {
        RCLCPP_INFO(
            rclcpp::get_logger("MujocoWorldSingleton"),
            "Loaded MuJoCo decoder plugin: %s",
            path.c_str());
    }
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

MujocoWorldSingleton::~MujocoWorldSingleton()
{
    shutdown();
}

void MujocoWorldSingleton::shutdown()
{
    bool expected = false;
    if (!shutdown_started_.compare_exchange_strong(expected, true)) return;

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

    // Load MuJoCo decoder plugins (e.g. obj_decoder for .obj mesh support in MuJoCo 3.5+).
    {
        Dl_info dl_info;
        if (dladdr(reinterpret_cast<void*>(mj_version), &dl_info) && dl_info.dli_fname) {
            std::string mujoco_lib_dir(dl_info.dli_fname);
            mujoco_lib_dir = mujoco_lib_dir.substr(0, mujoco_lib_dir.find_last_of('/'));
            const std::string plugin_dir = mujoco_lib_dir + "/../bin/mujoco_plugin";
            loadMujocoDecoderPlugin(plugin_dir + "/libobj_decoder.so");
            loadMujocoDecoderPlugin(plugin_dir + "/libstl_decoder.so");
            mj_loadAllPluginLibraries(plugin_dir.c_str(), nullptr);
        }
    }

    // Create a temporary node to read parameters from controller_manager
    rclcpp::NodeOptions opts;
    opts.allow_undeclared_parameters(true);
    auto tmp = rclcpp::Node::make_shared("_mujoco_singleton_init", opts);
    rclcpp::SyncParametersClient cli(tmp, "controller_manager");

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
        "mujoco_camera_publish_rate",
        "mujoco_camera_publish_pointcloud",
    });

    for (const auto & p : params)
    {
        if (p.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) continue;
        if      (p.get_name() == "mujoco_scene_path")                xml_path_               = p.as_string();
        else if (p.get_name() == "mujoco_scene_xacro_path")          xacro_path_             = p.as_string();
        else if (p.get_name() == "mujoco_scene_xacro_args")          xacro_base_args_        = p.as_string();
        else if (p.get_name() == "mujoco_camera_publish_rate")       camera_publish_rate_hz_ = p.as_double();
        else if (p.get_name() == "mujoco_camera_publish_pointcloud") publish_pointcloud_     = p.as_bool();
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
        "\033[34mInit: xacro_path=%s  base_args=[%s]\033[0m",
        xacro_path_.c_str(), xacro_base_args_.c_str());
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

        data_ = mj_makeData(model_);
        mj_forward(model_, data_);
        scene_loaded_ = true;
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
    discoverCameras();
    discoverImus();
    startViewer();
    startCameraThread();
    startImuThread();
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
    discoverCameras();
    discoverImus();
    startViewer();
    startCameraThread();
    startImuThread();
    startSimulation();
    return true;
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
            desc.frame_id = !imu_frame_id_override_.empty()
                ? imu_frame_id_override_
                : (site_name ? site_name : ("site_" + std::to_string(site_id)));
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

    imu_node_ = rclcpp::Node::make_shared("mujoco_imu_publisher");

    for (auto & [site_id, desc] : by_site)
    {
        if (desc.acc_adr < 0 || desc.gyro_adr < 0) continue;

        desc.orientation_cov = imu_orientation_cov_default_;
        desc.linear_cov      = imu_linear_cov_default_;
        desc.angular_cov     = imu_angular_cov_default_;

        const std::string topic = !imu_topic_override_.empty()
            ? imu_topic_override_
            : ("/mujoco_ros_hardware/" + desc.frame_id + "/imu");
        desc.pub = imu_node_->create_publisher<sensor_msgs::msg::Imu>(topic, 10);

        if (desc.mag_adr >= 0)
        {
            const std::string mag_topic = "/mujoco_ros_hardware/" + desc.frame_id + "/mag";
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

        while (imu_running_.load())
        {
            next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);

            {
                std::lock_guard<std::mutex> lock(data_mutex_);
                if (data_)
                {
                    const auto stamp = imu_node_->now();
                    for (const auto & imu : imus_)
                    {
                        sensor_msgs::msg::Imu msg;
                        msg.header.stamp    = stamp;
                        msg.header.frame_id = imu.frame_id;

                        msg.linear_acceleration.x = data_->sensordata[imu.acc_adr + 0];
                        msg.linear_acceleration.y = data_->sensordata[imu.acc_adr + 1];
                        msg.linear_acceleration.z = data_->sensordata[imu.acc_adr + 2];

                        msg.angular_velocity.x = data_->sensordata[imu.gyro_adr + 0];
                        msg.angular_velocity.y = data_->sensordata[imu.gyro_adr + 1];
                        msg.angular_velocity.z = data_->sensordata[imu.gyro_adr + 2];

                        for (int k = 0; k < 9; ++k)
                        {
                            msg.orientation_covariance[k]         = imu.orientation_cov[k];
                            msg.angular_velocity_covariance[k]    = imu.angular_cov[k];
                            msg.linear_acceleration_covariance[k] = imu.linear_cov[k];
                        }

                        imu.pub->publish(msg);

                        // Publish magnetometer if available.
                        if (imu.mag_adr >= 0 && imu.mag_pub)
                        {
                            sensor_msgs::msg::MagneticField mag_msg;
                            mag_msg.header.stamp    = stamp;
                            mag_msg.header.frame_id = imu.frame_id;

                            mag_msg.magnetic_field.x = data_->sensordata[imu.mag_adr + 0];
                            mag_msg.magnetic_field.y = data_->sensordata[imu.mag_adr + 1];
                            mag_msg.magnetic_field.z = data_->sensordata[imu.mag_adr + 2];

                            // Small covariance — MuJoCo mag is noise-free.
                            mag_msg.magnetic_field_covariance[0] = 1e-9;
                            mag_msg.magnetic_field_covariance[4] = 1e-9;
                            mag_msg.magnetic_field_covariance[8] = 1e-9;

                            imu.mag_pub->publish(mag_msg);
                        }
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

    cam_node_ = rclcpp::Node::make_shared("mujoco_camera_publisher");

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
        const std::string base = "/mujoco_ros_hardware/" + cam.topic_name;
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
    info.header.frame_id = cam.name;// + "_optical_frame";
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

        while (cam_running_.load())
        {
            next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);

            // ---- Snapshot mjData (brief lock; rendering happens without lock) ----
            mjData * d_snap = nullptr;
            {
                std::lock_guard<std::mutex> lk(data_mutex_);
                d_snap = mj_copyData(nullptr, model_, data_);
            }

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
                hdr.frame_id = cam.name;// + "_optical_frame";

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

            mj_deleteData(d_snap);

            std::this_thread::sleep_until(next);
        }  // while cam_running_

        // ---- Cleanup ----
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

        while (sim_running_.load())
        {
            next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(step_sec));

            if (sim_)
            {
                const std::unique_lock<std::recursive_mutex> sim_lk(sim_->mtx);
                {
                    std::lock_guard<std::mutex> data_lk(data_mutex_);
                    mj_step(model_, data_);
                }
                const auto now = std::chrono::steady_clock::now();
                if (now - last_sync >= sync_period)
                {
                    sim_->Sync(false);
                    last_sync = now;
                }
            }
            else
            {
                std::lock_guard<std::mutex> lk(data_mutex_);
                mj_step(model_, data_);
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
