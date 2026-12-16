#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <mujoco/mujoco.h>
#include <sensor_msgs/msg/joint_state.hpp>

#include "simulate.h"

namespace mujoco_ros_hardware
{

/**
 * Render-only copy of the loaded MuJoCo robot driven by an external JointState.
 *
 * The copied model/data are never stepped and never participate in contacts.
 * Only resolved mjvGeom objects are appended to Simulate::user_scn, so enabling
 * this overlay cannot change nq/nv, actuator dynamics, or the physics result.
 */
class KinematicGhostOverlay
{
public:
    using IntegrationSnapshot =
        std::function<bool(std::vector<mjtNum> &)>;

    KinematicGhostOverlay() = default;
    ~KinematicGhostOverlay();

    KinematicGhostOverlay(const KinematicGhostOverlay &) = delete;
    KinematicGhostOverlay & operator=(const KinematicGhostOverlay &) = delete;

    bool initialize(
        const mjModel * source_model,
        mujoco::Simulate * simulate,
        IntegrationSnapshot integration_snapshot,
        double update_rate_hz,
        double state_timeout_ms,
        const std::array<float, 4> & color_rgba);
    void start();
    void stop();
    void acceptJointState(const sensor_msgs::msg::JointState & message);

private:
    struct JointSample
    {
        std::size_t message_index = 0;
        int joint_id = -1;
        int qpos_address = -1;
        int dof_address = -1;
        mjtNum position = 0.0;
        mjtNum velocity = 0.0;
        bool has_velocity = false;
    };

    void rebuildMappingLocked(const sensor_msgs::msg::JointState & message);
    void rebuildBodyMaskLocked();
    void run();
    void publishGeoms(const std::vector<mjvGeom> & geoms);
    void clearGeoms();

    mjModel * model_ = nullptr;
    mjData * data_ = nullptr;
    mujoco::Simulate * simulate_ = nullptr;
    mjvScene full_scene_{};
    mjvScene user_scene_{};
    mjvOption option_{};
    mjvPerturb perturb_{};
    mjvCamera camera_{};
    bool scenes_initialized_ = false;

    IntegrationSnapshot integration_snapshot_;
    std::vector<mjtNum> integration_state_;
    double update_rate_hz_ = 60.0;
    std::chrono::milliseconds state_timeout_{100};
    std::array<float, 4> color_rgba_{1.0F, 0.1F, 0.05F, 0.28F};

    std::mutex state_mutex_;
    std::vector<std::string> message_joint_names_;
    std::vector<JointSample> latest_joints_;
    std::vector<bool> body_mask_;
    std::chrono::steady_clock::time_point latest_state_time_{};
    std::uint64_t state_version_ = 0;

    std::atomic<bool> running_{false};
    std::thread worker_;
};

}  // namespace mujoco_ros_hardware
