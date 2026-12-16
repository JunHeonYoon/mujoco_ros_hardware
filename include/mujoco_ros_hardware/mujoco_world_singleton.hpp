#pragma once

#include <array>
#include <atomic>
#include <condition_variable>
#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include <mujoco/mujoco.h>
#include <GLFW/glfw3.h>
#include "simulate.h"
#include "glfw_adapter.h"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <mujoco_ros_hardware/srv/set_joint_state.hpp>
#include <mujoco_ros_hardware/srv/set_dynamics_parameters.hpp>
#include <mujoco_ros_hardware/srv/get_dynamics_parameters.hpp>
#include <mujoco_ros_hardware/action/apply_dynamics_parameters.hpp>
#include "mujoco_ros_hardware/kinematic_ghost_overlay.hpp"

namespace mujoco_ros_hardware
{

/**
 * Coherent controller-facing snapshot published by the physics thread.
 * Storage is allocated by the caller once and reused on every read.
 */
struct MujocoJointStateSnapshot
{
    std::vector<mjtNum> qpos;
    std::vector<mjtNum> qvel;
    std::vector<mjtNum> actuator_force;
    mjtNum sim_time = 0.0;
    std::uint64_t physics_step = 0;
    std::int64_t publish_steady_ns = 0;
};

/**
 * Process-level singleton that owns the single MuJoCo world shared across
 * all MujocoHardwareInterface plugin instances.
 *
 * Lifecycle:
 *  1. Each plugin calls registerPlugin() in on_init().
 *  2. The highest-priority plugin calls loadScene() from perform_command_mode_switch().
 *  3. loadScene() starts the viewer and the simulation thread.
 *  4. The simulation thread is the normal-operation owner of mjData and runs
 *     mj_step() independently at the configured physics rate.
 *  5. ros2_control exchanges commands and state through preallocated atomic
 *     buffers; it never waits for the physics, viewer, camera, or IMU threads.
 *  6. Camera/IMU threads consume immutable snapshots rather than mjData.
 */
class MujocoWorldSingleton
{
public:
    using ApplyDynamicsParameters =
        mujoco_ros_hardware::action::ApplyDynamicsParameters;
    using ApplyDynamicsGoalHandle =
        rclcpp_action::ServerGoalHandle<ApplyDynamicsParameters>;

    static MujocoWorldSingleton & get();

    // ---- Registration (called from on_init of each plugin) ----
    void registerPlugin(int priority = 0);
    int  totalPlugins() const { return total_plugins_; }
    int  maxPriority()  const { return max_priority_; }

    // Prepare process-wide graphics state before GLFW starts.
    void primeGraphicsRuntime();
    void unlockRealtimeMemoryForGraphics();

    // ---- Init: reads mujoco_scene_xacro_path and mujoco_scene_xacro_args
    //      from controller_manager ROS params (like robot_description).
    //      Called once by the first plugin's on_init(). ----
    bool init();
    bool isInitialized() const { return initialized_; }

    // Stop all worker/rendering threads while ROS and GLFW are still alive.
    // This is called from the ros2_control hardware lifecycle shutdown path;
    // relying only on the process-static destructor is too late for GLFW.
    void shutdown();

    const std::string & xmlPath()       const { return xml_path_; }
    const std::string & xacroPath()     const { return xacro_path_; }
    const std::string & xacroBaseArgs() const { return xacro_base_args_; }
    const std::string & rosNamespace()  const { return ros_namespace_; }
    const std::string & framePrefix()   const { return frame_prefix_; }

    /** Prefix a MuJoCo frame so it cannot collide with the real robot TF tree. */
    std::string prefixedFrame(const std::string & frame) const;

    // ---- Scene loading (called by MujocoHardwareInterface after xacro processing) ----
    bool loadSceneFromPath(const std::string & xml_path);
    bool loadSceneFromXML(const std::string & xml_string);
    bool isSceneLoaded() const { return scene_loaded_; }


    // ---- MuJoCo model/data accessors ----
    mjModel * model() const { return model_; }
    mjData  * data()  const { return data_;  }

    // ---- Asynchronous controller/physics exchange ----
    bool copyJointStateSnapshot(MujocoJointStateSnapshot & snapshot) const;
    bool copyIntegrationStateSnapshot(std::vector<mjtNum> & state) const;
    bool copySensorDataSnapshot(std::vector<mjtNum> & sensor_data) const;
    void writeControls(
        const std::vector<int> & actuator_indices,
        const std::vector<mjtNum> & values);

    // Republish state after a rare, explicitly synchronized administrative
    // update (initial joint placement or /set_joint_state).
    void refreshStateSnapshot();

    // ---- Data mutex (SubHandlers must hold this while accessing model/data) ----
    std::mutex & dataMutex() { return data_mutex_; }

private:
    struct PendingDynamicsUpdate;

    MujocoWorldSingleton() = default;
    ~MujocoWorldSingleton();

    MujocoWorldSingleton(const MujocoWorldSingleton &)            = delete;
    MujocoWorldSingleton & operator=(const MujocoWorldSingleton &) = delete;

    void startViewer();
    void startOffscreenContext();
    void stopViewer();
    void startSimulation();
    void stopSimulation();
    void startJointStateService();
    void stopJointStateService();
    void startGhostOverlay();
    void stopGhostOverlay();
    void initializeRealtimeExchange();
    void publishStateSnapshotLocked();
    bool tryCopyControls(std::vector<mjtNum> & controls) const;
    void applyPendingDynamicsUpdateLocked();
    bool buildDynamicsUpdateLocked(
        std::uint64_t requested_generation,
        const std::vector<std::string> & joint_names,
        const std::vector<double> & armature,
        const std::vector<double> & damping,
        const std::vector<double> & frictionloss,
        const std::vector<std::string> & actuator_names,
        const std::vector<double> & actuator_delay,
        std::uint32_t total_steps,
        PendingDynamicsUpdate & candidate,
        std::string & error);
    void processDynamicsAction();
    void finishDynamicsAction(
        bool success, bool canceled, const std::string & message);
    double maximumDynamicsActionVelocityLocked(
        const ApplyDynamicsParameters::Goal & goal) const;

    // ---- Camera RGBD publishing ----
    struct CameraDesc {
        int         id;
        std::string name;
        std::string topic_name;
        int         width;
        int         height;
        double      fovy_deg;
        bool        publish_rgb = true;
        bool        publish_depth = true;

        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr      rgb_pub;
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr      depth_pub;
        rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr rgb_info_pub;
        rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_pub;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub;  // optional

        // Pre-computed, stamp updated per frame
        sensor_msgs::msg::CameraInfo camera_info_msg;
    };

    void discoverCameras();
    void prepareRenderOptions();
    sensor_msgs::msg::CameraInfo buildCameraInfoMsg(const CameraDesc & cam) const;
    void startCameraThread();
    void stopCameraThread();

    // ---- IMU publishing ----
    struct ImuDesc {
        std::string frame_id;   // frame_id written to message header
        int acc_adr  = -1;      // sensordata index for accelerometer (3 values)
        int gyro_adr = -1;      // sensordata index for gyro (3 values)
        int mag_adr  = -1;      // sensordata index for magnetometer (3 values), -1 if absent
        std::array<double, 9> orientation_cov = {0.01,0,0, 0,0.01,0, 0,0,0.01};
        std::array<double, 9> linear_cov      = {0.01,0,0, 0,0.01,0, 0,0,0.01};
        std::array<double, 9> angular_cov     = {0.01,0,0, 0,0.01,0, 0,0,0.01};
        rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub;
        rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub;
    };

    void discoverImus();
    void startImuThread();
    void stopImuThread();

    // ---- Registration state ----
    int total_plugins_ = 0;
    int max_priority_  = 0;

    // ---- Init state (read from controller_manager ROS params) ----
    std::atomic<bool> shutdown_started_ {false};
    bool        initialized_     = false;
    bool        viewer_enabled_  = true;
    std::string xml_path_;
    std::string xacro_path_;
    std::string xacro_base_args_;
    std::string ros_namespace_;  // empty or absolute, e.g. "/mujoco"
    std::string frame_prefix_;   // empty or trailing '/', e.g. "mujoco/"

    // ---- Camera config (from controller_manager params) ----
    bool   camera_publishing_enabled_ = true;
    double camera_publish_rate_hz_ = 30.0;
    bool   publish_pointcloud_     = false;

    // ---- MuJoCo world ----
    mjModel * model_        = nullptr;
    mjData  * data_         = nullptr;
    bool      scene_loaded_ = false;

    // ---- Independent physics-thread configuration ----
    // Integration dt and wall-clock step pacing both come from
    // model_->opt.timestep loaded from the MJCF.
    int physics_thread_priority_ = 80;
    int physics_cpu_affinity_ = -1;

    // ---- Render-only real-robot ghost overlay ----
    bool ghost_overlay_enabled_ = false;
    std::string ghost_joint_state_topic_;
    double ghost_update_rate_hz_ = 60.0;
    double ghost_state_timeout_ms_ = 100.0;
    std::array<float, 4> ghost_color_rgba_{1.0F, 0.1F, 0.05F, 0.28F};
    std::unique_ptr<KinematicGhostOverlay> ghost_overlay_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr
        ghost_joint_state_subscription_;

    // ---- Simulation thread ----
    std::atomic<bool> sim_running_ {false};
    std::thread       sim_thread_;

    // Physics-to-consumer snapshot. Every scalar is atomic so the sequence
    // check is valid under the C++ memory model (not merely a seqlock around
    // non-atomic memory).
    std::unique_ptr<std::atomic<mjtNum>[]> snapshot_qpos_;
    std::unique_ptr<std::atomic<mjtNum>[]> snapshot_qvel_;
    std::unique_ptr<std::atomic<mjtNum>[]> snapshot_actuator_force_;
    std::unique_ptr<std::atomic<mjtNum>[]> snapshot_sensordata_;
    std::unique_ptr<std::atomic<mjtNum>[]> snapshot_integration_state_;
    std::vector<mjtNum> snapshot_integration_scratch_;
    std::size_t snapshot_nq_ = 0;
    std::size_t snapshot_nv_ = 0;
    std::size_t snapshot_nu_ = 0;
    std::size_t snapshot_nsensordata_ = 0;
    std::size_t snapshot_nintegration_ = 0;
    std::atomic<std::uint64_t> snapshot_version_{0};
    std::atomic<std::uint64_t> snapshot_physics_step_{0};
    std::atomic<mjtNum> snapshot_sim_time_{0.0};
    std::atomic<std::int64_t> snapshot_publish_steady_ns_{0};

    // Controller-to-physics latest-command exchange. Writers are serialized
    // only for the few nanoseconds required to publish one coherent command
    // vector; the physics reader never waits and retains its previous command
    // if it observes an in-progress update.
    std::unique_ptr<std::atomic<mjtNum>[]> command_values_;
    std::size_t command_nu_ = 0;
    std::atomic<std::uint64_t> command_version_{0};
    std::atomic_flag command_writer_lock_ = ATOMIC_FLAG_INIT;

    // Timing diagnostics, emitted once during shutdown.
    std::atomic<std::uint64_t> physics_steps_{0};
    std::atomic<std::uint64_t> physics_overruns_{0};
    std::atomic<std::int64_t> physics_max_lateness_ns_{0};
    mutable std::atomic<std::uint64_t> controller_reads_{0};
    mutable std::atomic<std::uint64_t> controller_duplicate_steps_{0};
    mutable std::atomic<std::uint64_t> controller_last_step_{
        std::numeric_limits<std::uint64_t>::max()};
    mutable std::atomic<std::uint64_t> controller_state_age_sum_ns_{0};
    mutable std::atomic<std::uint64_t> controller_state_age_max_ns_{0};

    // ---- Generic atomic MuJoCo joint-state setter (non-real-time) ----
    rclcpp::Node::SharedPtr joint_state_service_node_;
    rclcpp::Service<mujoco_ros_hardware::srv::SetJointState>::SharedPtr
        joint_state_service_;
    rclcpp::Service<mujoco_ros_hardware::srv::SetDynamicsParameters>::SharedPtr
        set_dynamics_service_;
    rclcpp::Service<mujoco_ros_hardware::srv::GetDynamicsParameters>::SharedPtr
        get_dynamics_service_;
    rclcpp_action::Server<ApplyDynamicsParameters>::SharedPtr
        apply_dynamics_action_server_;
    rclcpp::TimerBase::SharedPtr dynamics_action_timer_;
    std::thread joint_state_service_thread_;
    std::atomic<bool> joint_state_service_running_{false};

    struct DynamicsJointUpdate
    {
        int dof = -1;
        mjtNum start_armature = 0.0;
        mjtNum target_armature = 0.0;
        mjtNum start_damping = 0.0;
        mjtNum target_damping = 0.0;
        mjtNum start_frictionloss = 0.0;
        mjtNum target_frictionloss = 0.0;
    };
    struct DynamicsActuatorUpdate
    {
        int actuator = -1;
        mjtNum start_delay = 0.0;
        mjtNum target_delay = 0.0;
    };
    struct PendingDynamicsUpdate
    {
        bool active = false;
        std::uint64_t generation = 0;
        std::uint32_t total_steps = 1;
        std::uint32_t completed_steps = 0;
        std::vector<DynamicsJointUpdate> joints;
        std::vector<DynamicsActuatorUpdate> actuators;
    };
    std::mutex dynamics_update_mutex_;
    PendingDynamicsUpdate pending_dynamics_update_;
    std::atomic<std::uint64_t> applied_dynamics_generation_{0};
    std::atomic<std::uint32_t> dynamics_completed_steps_{0};
    std::atomic<std::uint32_t> dynamics_total_steps_{0};

    struct ActiveDynamicsAction
    {
        std::shared_ptr<ApplyDynamicsGoalHandle> goal_handle;
        std::uint8_t phase = ApplyDynamicsParameters::Feedback::WAITING;
        std::uint64_t generation = 0;
        std::chrono::steady_clock::time_point accepted_at;
        std::chrono::steady_clock::time_point quiet_since;
        std::chrono::steady_clock::time_point settling_until;
        bool quiet_timer_active = false;
        bool cancel_requested = false;
    };
    std::mutex dynamics_action_mutex_;
    std::unique_ptr<ActiveDynamicsAction> active_dynamics_action_;

    // ---- Viewer (passive) ----
    mjvCamera cam_;
    mjvOption opt_;
    mjvPerturb pert_;
    std::unique_ptr<mujoco::Simulate> sim_;
    std::thread render_thread_;
    std::mutex  sim_ready_mtx_;
    bool        sim_ready_ = false;
    std::condition_variable sim_ready_cv_;
    bool        owns_glfw_ = false;

    // ---- Camera publishing ----
    std::vector<CameraDesc> cameras_;
    rclcpp::Node::SharedPtr cam_node_;
    std::thread             camera_thread_;
    std::atomic<bool>       cam_running_ {false};
    // Hidden window for the camera thread's OpenGL context. MuJoCo renders to
    // an offscreen FBO sized from the discovered camera resolutions.
    GLFWwindow *            offscreen_window_ = nullptr;
    // ---- IMU config (read from controller_manager params via imu.yaml) ----
    std::string           imu_topic_override_;     // if set: overrides the auto-generated topic
    std::string           imu_frame_id_override_;  // if set: overrides the site name as frame_id
    std::array<double, 9> imu_orientation_cov_default_ = {0.01,0,0, 0,0.01,0, 0,0,0.01};
    std::array<double, 9> imu_linear_cov_default_      = {0.01,0,0, 0,0.01,0, 0,0,0.01};
    std::array<double, 9> imu_angular_cov_default_     = {0.01,0,0, 0,0.01,0, 0,0,0.01};

    // ---- IMU publishing ----
    std::vector<ImuDesc>    imus_;
    rclcpp::Node::SharedPtr imu_node_;
    std::thread             imu_thread_;
    std::atomic<bool>       imu_running_ {false};
    double                  imu_publish_rate_hz_ = 100.0;
    int                     offscreen_width_  = 640;
    int                     offscreen_height_ = 480;

    // Administrative updates and physics stepping are serialized here. Normal
    // controller/camera/IMU paths do not take this mutex.
    std::mutex data_mutex_;
};

}  // namespace mujoco_ros_hardware
