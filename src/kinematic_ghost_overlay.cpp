#include "mujoco_ros_hardware/kinematic_ghost_overlay.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <unordered_set>

#include <rclcpp/rclcpp.hpp>

namespace mujoco_ros_hardware
{

KinematicGhostOverlay::~KinematicGhostOverlay()
{
    stop();
}

bool KinematicGhostOverlay::initialize(
    const mjModel * source_model,
    mujoco::Simulate * simulate,
    IntegrationSnapshot integration_snapshot,
    double update_rate_hz,
    double state_timeout_ms,
    const std::array<float, 4> & color_rgba)
{
    if (!source_model || !simulate || !integration_snapshot) return false;

    model_ = mj_copyModel(nullptr, source_model);
    if (!model_) return false;
    data_ = mj_makeData(model_);
    if (!data_)
    {
        mj_deleteModel(model_);
        model_ = nullptr;
        return false;
    }

    simulate_ = simulate;
    integration_snapshot_ = std::move(integration_snapshot);
    update_rate_hz_ = std::max(1.0, update_rate_hz);
    state_timeout_ = std::chrono::milliseconds(
        std::max(1, static_cast<int>(std::lround(state_timeout_ms))));
    color_rgba_ = color_rgba;
    color_rgba_[3] = std::clamp(color_rgba_[3], 0.0F, 1.0F);

    mjv_defaultOption(&option_);
    mjv_defaultPerturb(&perturb_);
    mjv_defaultCamera(&camera_);
    mjv_defaultScene(&full_scene_);
    mjv_defaultScene(&user_scene_);
    const int max_geoms = static_cast<int>(
        std::max<mjtSize>(1000, 2 * model_->ngeom + 100));
    mjv_makeScene(model_, &full_scene_, max_geoms);
    mjv_makeScene(model_, &user_scene_, max_geoms);
    scenes_initialized_ = true;
    body_mask_.assign(static_cast<std::size_t>(model_->nbody), false);
    integration_state_.resize(static_cast<std::size_t>(
        mj_stateSize(model_, mjSTATE_INTEGRATION)));

    {
        const std::unique_lock<std::recursive_mutex> lock(simulate_->mtx);
        std::copy_n(simulate_->scn.flags, mjNRNDFLAG, user_scene_.flags);
        user_scene_.ngeom = 0;
        simulate_->user_scn = &user_scene_;
    }
    return true;
}

void KinematicGhostOverlay::start()
{
    if (running_.exchange(true) || !model_ || !data_ || !simulate_) return;
    worker_ = std::thread([this]() { run(); });
}

void KinematicGhostOverlay::stop()
{
    running_.store(false);
    if (worker_.joinable()) worker_.join();

    if (simulate_)
    {
        const std::unique_lock<std::recursive_mutex> lock(simulate_->mtx);
        if (simulate_->user_scn == &user_scene_) simulate_->user_scn = nullptr;
    }
    simulate_ = nullptr;

    if (scenes_initialized_)
    {
        mjv_freeScene(&user_scene_);
        mjv_freeScene(&full_scene_);
        scenes_initialized_ = false;
    }
    if (data_)
    {
        mj_deleteData(data_);
        data_ = nullptr;
    }
    if (model_)
    {
        mj_deleteModel(model_);
        model_ = nullptr;
    }
}

void KinematicGhostOverlay::acceptJointState(
    const sensor_msgs::msg::JointState & message)
{
    if (!model_ || message.name.empty() ||
        message.position.size() != message.name.size()) return;

    std::lock_guard<std::mutex> lock(state_mutex_);
    if (message.name != message_joint_names_) rebuildMappingLocked(message);

    for (auto & joint : latest_joints_)
    {
        const std::size_t index = joint.message_index;
        const double position = message.position[index];
        if (!std::isfinite(position)) continue;
        joint.position = position;
        joint.has_velocity = index < message.velocity.size() &&
            std::isfinite(message.velocity[index]);
        if (joint.has_velocity) joint.velocity = message.velocity[index];
    }
    latest_state_time_ = std::chrono::steady_clock::now();
    ++state_version_;
}

void KinematicGhostOverlay::rebuildMappingLocked(
    const sensor_msgs::msg::JointState & message)
{
    message_joint_names_ = message.name;
    latest_joints_.clear();
    for (std::size_t index = 0; index < message.name.size(); ++index)
    {
        const int joint_id = mj_name2id(
            model_, mjOBJ_JOINT, message.name[index].c_str());
        if (joint_id < 0) continue;
        const int type = model_->jnt_type[joint_id];
        if (type != mjJNT_HINGE && type != mjJNT_SLIDE) continue;
        latest_joints_.push_back({
            index,
            joint_id,
            model_->jnt_qposadr[joint_id],
            model_->jnt_dofadr[joint_id],
            0.0,
            0.0,
            false});
    }
    rebuildBodyMaskLocked();
    RCLCPP_INFO(
        rclcpp::get_logger("KinematicGhostOverlay"),
        "Ghost JointState layout mapped: %zu/%zu joints",
        latest_joints_.size(), message.name.size());
}

void KinematicGhostOverlay::rebuildBodyMaskLocked()
{
    body_mask_.assign(static_cast<std::size_t>(model_->nbody), false);
    std::unordered_set<int> mapped_joint_bodies;
    for (const auto & joint : latest_joints_)
        mapped_joint_bodies.insert(model_->jnt_bodyid[joint.joint_id]);

    std::vector<int> roots;
    for (const int body : mapped_joint_bodies)
    {
        bool has_mapped_ancestor = false;
        for (int parent = model_->body_parentid[body]; parent > 0;
             parent = model_->body_parentid[parent])
        {
            if (mapped_joint_bodies.count(parent))
            {
                has_mapped_ancestor = true;
                break;
            }
        }
        if (!has_mapped_ancestor)
        {
            const int parent = model_->body_parentid[body];
            roots.push_back(parent > 0 ? parent : body);
        }
    }

    for (int body = 1; body < model_->nbody; ++body)
    {
        int cursor = body;
        while (cursor > 0)
        {
            if (std::find(roots.begin(), roots.end(), cursor) != roots.end())
            {
                body_mask_[static_cast<std::size_t>(body)] = true;
                break;
            }
            cursor = model_->body_parentid[cursor];
        }
    }
}

void KinematicGhostOverlay::publishGeoms(const std::vector<mjvGeom> & geoms)
{
    if (!simulate_) return;
    const std::unique_lock<std::recursive_mutex> lock(simulate_->mtx);
    const int count = std::min(
        static_cast<int>(geoms.size()), user_scene_.maxgeom);
    if (count > 0)
        std::memcpy(user_scene_.geoms, geoms.data(), count * sizeof(mjvGeom));
    user_scene_.ngeom = count;
}

void KinematicGhostOverlay::clearGeoms()
{
    if (!simulate_) return;
    const std::unique_lock<std::recursive_mutex> lock(simulate_->mtx);
    user_scene_.ngeom = 0;
}

void KinematicGhostOverlay::run()
{
    const auto period = std::chrono::duration<double>(1.0 / update_rate_hz_);
    auto next = std::chrono::steady_clock::now();
    std::uint64_t last_version = 0;
    std::vector<JointSample> joints;
    std::vector<bool> body_mask;
    std::vector<mjvGeom> geoms;
    geoms.reserve(static_cast<std::size_t>(model_->ngeom));

    while (running_.load())
    {
        next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
        std::chrono::steady_clock::time_point state_time;
        std::uint64_t version = 0;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            version = state_version_;
            state_time = latest_state_time_;
            if (version != last_version)
            {
                joints = latest_joints_;
                body_mask = body_mask_;
                last_version = version;
            }
        }

        const auto now = std::chrono::steady_clock::now();
        if (version == 0 || now - state_time > state_timeout_ || joints.empty())
        {
            clearGeoms();
            std::this_thread::sleep_until(next);
            continue;
        }

        if (integration_snapshot_(integration_state_))
            mj_setState(
                model_, data_, integration_state_.data(), mjSTATE_INTEGRATION);
        for (const auto & joint : joints)
        {
            data_->qpos[joint.qpos_address] = joint.position;
            if (joint.has_velocity)
                data_->qvel[joint.dof_address] = joint.velocity;
        }
        mj_forward(model_, data_);
        mjv_updateScene(
            model_, data_, &option_, &perturb_, &camera_, mjCAT_ALL,
            &full_scene_);

        geoms.clear();
        for (int index = 0; index < full_scene_.ngeom; ++index)
        {
            mjvGeom geom = full_scene_.geoms[index];
            if (geom.objtype != mjOBJ_GEOM || geom.objid < 0 ||
                geom.objid >= model_->ngeom) continue;
            const int body = model_->geom_bodyid[geom.objid];
            if (body <= 0 || body >= static_cast<int>(body_mask.size()) ||
                !body_mask[static_cast<std::size_t>(body)]) continue;
            std::copy(color_rgba_.begin(), color_rgba_.end(), geom.rgba);
            geoms.push_back(geom);
        }
        publishGeoms(geoms);
        std::this_thread::sleep_until(next);
    }
    clearGeoms();
}

}  // namespace mujoco_ros_hardware
