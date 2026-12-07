#include "swinger_kinematics/kinematics.hpp"

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/kinematics_base/kinematics_base.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <algorithm>
#include <cmath>
#include <exception>
#include <utility>

namespace swinger_kinematics
{
namespace
{
using Pose = geometry_msgs::msg::Pose;
using Error = moveit_msgs::msg::MoveItErrorCodes;
using Options = kinematics::KinematicsQueryOptions;
}  // namespace

class MoveItPlugin : public kinematics::KinematicsBase
{
public:
  bool initialize(
    const rclcpp::Node::SharedPtr & node, const moveit::core::RobotModel & model,
    const std::string & group_name, const std::string & base_frame,
    const std::vector<std::string> & tips, double search_discretization) override
  {
    solver_.reset();
    storeValues(model, group_name, base_frame, tips, search_discretization);
    const auto * group = model.getJointModelGroup(group_name);
    if (!group || !group->isChain() || getBaseFrame() != "base_link" ||
      getTipFrames() != std::vector<std::string>{"tcp_link"} || !model.getURDF())
    {
      RCLCPP_ERROR(node->get_logger(), "Swinger IK requires the base_link to tcp_link chain");
      return false;
    }

    try {
      Kinematics solver(*model.getURDF());
      if (group->getVariableNames() != solver.jointNames()) {
        RCLCPP_ERROR(node->get_logger(), "Unexpected joint order for Swinger group %s",
          group_name.c_str());
        return false;
      }

      const auto prefix = "robot_description_kinematics." + group_name + ".";
      const auto tolerance = [&](const std::string & name, double fallback) {
          const auto parameter = prefix + name;
          if (node->has_parameter(parameter)) {
            return node->get_parameter(parameter).as_double();
          }
          return node->declare_parameter<double>(parameter, fallback);
        };
      options_ = IkOptions{};
      options_.position_tolerance = tolerance("position_tolerance", options_.position_tolerance);
      options_.rotation_tolerance = tolerance("rotation_tolerance", options_.rotation_tolerance);
      if (!std::isfinite(options_.position_tolerance) || options_.position_tolerance <= 0.0 ||
        !std::isfinite(options_.rotation_tolerance) || options_.rotation_tolerance <= 0.0)
      {
        RCLCPP_ERROR(node->get_logger(), "Swinger IK tolerances must be finite and positive");
        return false;
      }

      solver_.emplace(std::move(solver));
    } catch (const std::exception & exception) {
      RCLCPP_ERROR(node->get_logger(), "Could not initialize Swinger IK: %s", exception.what());
      return false;
    }
    return true;
  }

  const std::vector<std::string> & getJointNames() const override
  {
    static const std::vector<std::string> empty;
    return solver_ ? solver_->jointNames() : empty;
  }

  const std::vector<std::string> & getLinkNames() const override
  {
    static const std::vector<std::string> empty;
    return solver_ ? solver_->linkNames() : empty;
  }

  bool getPositionFK(
    const std::vector<std::string> & links, const JointPositions & joints,
    std::vector<Pose> & poses) const override
  {
    if (!solver_) {
      return false;
    }
    std::vector<Pose> result;
    result.reserve(links.size());
    for (const auto & link : links) {
      const auto transform = solver_->forward(joints, link);
      if (!transform) {
        return false;
      }
      const Eigen::Quaterniond rotation(transform->linear());
      Pose pose;
      pose.position.x = transform->translation().x();
      pose.position.y = transform->translation().y();
      pose.position.z = transform->translation().z();
      pose.orientation.x = rotation.x();
      pose.orientation.y = rotation.y();
      pose.orientation.z = rotation.z();
      pose.orientation.w = rotation.w();
      result.push_back(pose);
    }
    poses = std::move(result);
    return true;
  }

  bool getPositionIK(
    const Pose & pose, const JointPositions & seed, JointPositions & solution,
    Error & error, const Options &) const override
  {
    // MoveIt's single-seed interface prohibits restarts.
    return solve(pose, seed, getDefaultTimeout(), {}, solution, {}, error, false);
  }

  bool searchPositionIK(
    const Pose & pose, const JointPositions & seed, double timeout, JointPositions & solution,
    Error & error, const Options &) const override
  {
    return solve(pose, seed, timeout, {}, solution, {}, error);
  }

  bool searchPositionIK(
    const Pose & pose, const JointPositions & seed, double timeout,
    const JointPositions & consistency, JointPositions & solution, Error & error,
    const Options &) const override
  {
    return solve(pose, seed, timeout, consistency, solution, {}, error);
  }

  bool searchPositionIK(
    const Pose & pose, const JointPositions & seed, double timeout, JointPositions & solution,
    const IKCallbackFn & callback, Error & error, const Options &) const override
  {
    return solve(pose, seed, timeout, {}, solution, callback, error);
  }

  bool searchPositionIK(
    const Pose & pose, const JointPositions & seed, double timeout,
    const JointPositions & consistency, JointPositions & solution,
    const IKCallbackFn & callback, Error & error, const Options &) const override
  {
    return solve(pose, seed, timeout, consistency, solution, callback, error);
  }

private:
  bool solve(
    const Pose & pose, const JointPositions & seed, double timeout,
    const JointPositions & consistency, JointPositions & solution,
    const IKCallbackFn & callback, Error & error, bool restart = true) const
  {
    error.val = Error::FAILURE;
    if (!solver_) {
      return false;
    }
    if (!consistency.empty() && (consistency.size() != seed.size() || std::any_of(
        consistency.begin(), consistency.end(),
        [](double limit) {return !std::isfinite(limit) || limit < 0.0;})))
    {
      error.val = Error::INVALID_ROBOT_STATE;
      return false;
    }

    Eigen::Quaterniond rotation(
      pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    const double norm = rotation.coeffs().stableNorm();
    if (!std::isfinite(norm) || norm < 1e-12) {
      error.val = Error::INVALID_GOAL_CONSTRAINTS;
      return false;
    }
    rotation.coeffs() /= norm;
    Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
    target.linear() = rotation.toRotationMatrix();
    target.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
    if (!target.translation().allFinite()) {
      error.val = Error::INVALID_GOAL_CONSTRAINTS;
      return false;
    }

    const auto valid = [&](const JointPositions & candidate) {
        for (std::size_t i = 0; i < consistency.size(); ++i) {
          if (std::abs(candidate[i] - seed[i]) > consistency[i]) {
            return false;
          }
        }
        if (!callback) {
          return true;
        }
        Error candidate_error;
        candidate_error.val = Error::NO_IK_SOLUTION;
        callback(pose, candidate, candidate_error);
        return candidate_error.val == Error::SUCCESS;
      };

    auto options = options_;
    options.timeout = std::chrono::duration<double>(timeout);
    if (!restart) {
      options.max_attempts = 1;
    }
    auto result = solver_->inverse(target, seed, options, valid);
    switch (result.status) {
      case IkStatus::success:
        solution = std::move(*result.joints);
        error.val = Error::SUCCESS;
        return true;
      case IkStatus::invalid_input:
        error.val = Error::INVALID_ROBOT_STATE;
        break;
      case IkStatus::timed_out:
        error.val = Error::TIMED_OUT;
        break;
      case IkStatus::outside_workspace:
      case IkStatus::search_exhausted:
        error.val = Error::NO_IK_SOLUTION;
        break;
    }
    return false;
  }

  std::optional<Kinematics> solver_;
  IkOptions options_;
};
}  // namespace swinger_kinematics

PLUGINLIB_EXPORT_CLASS(swinger_kinematics::MoveItPlugin, kinematics::KinematicsBase)
