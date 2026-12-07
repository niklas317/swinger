#include "swinger_kinematics/kinematics.hpp"

#include <Eigen/Cholesky>
#include <urdf_parser/urdf_parser.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace swinger_kinematics
{
namespace
{
using TaskVector = Eigen::Matrix<double, 6, 1>;
using Clock = std::chrono::steady_clock;
constexpr double rotation_weight = 0.25;  // Metres per radian in the least-squares objective.

urdf::ModelInterfaceSharedPtr parseModel(const std::string & xml)
{
  auto model = urdf::parseURDF(xml);
  if (!model) {
    throw std::invalid_argument("Could not parse Swinger URDF");
  }
  return model;
}

bool validJoints(const JointPositions & joints, std::size_t count)
{
  return joints.size() == count && std::all_of(
    joints.begin(), joints.end(), [](double value) {return std::isfinite(value);});
}

bool rigidTransform(const Eigen::Isometry3d & pose)
{
  const auto rotation = pose.linear();
  return pose.matrix().allFinite() &&
         pose.matrix().row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1), 1e-8) &&
         (rotation.transpose() * rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-8) &&
         std::abs(rotation.determinant() - 1.0) < 1e-8;
}

TaskVector poseError(const Eigen::Isometry3d & target, const Eigen::Isometry3d & actual)
{
  const Eigen::AngleAxisd rotation(target.linear() * actual.linear().transpose());
  TaskVector error;
  error.head<3>() = target.translation() - actual.translation();
  error.tail<3>() = rotation.axis() * rotation.angle();
  return error;
}

double halton(unsigned int index, unsigned int base)
{
  double value = 0.0;
  double factor = 1.0;
  while (index > 0) {
    factor /= base;
    value += factor * (index % base);
    index /= base;
  }
  return value;
}
}  // namespace

Kinematics::Kinematics(const std::string & urdf_xml)
: Kinematics(*parseModel(urdf_xml))
{
}

Kinematics::Kinematics(const urdf::ModelInterface & model)
{
  link_names_ = {"base_link"};
  const auto tip = model.getLink("tcp_link");
  if (!tip || !tip->parent_joint || tip->parent_joint->type != urdf::Joint::FIXED ||
    tip->parent_joint->parent_link_name != "flagpole_link")
  {
    throw std::invalid_argument("Expected a fixed tcp_link on flagpole_link");
  }

  std::vector<urdf::LinkConstSharedPtr> chain;
  auto link = tip;
  for (; link && link->name != link_names_.front(); link = link->getParent()) {
    if (!link->parent_joint) {
      throw std::invalid_argument("tcp_link is not a descendant of base_link");
    }
    chain.push_back(link);
  }
  if (!link) {
    throw std::invalid_argument("tcp_link is not a descendant of base_link");
  }

  const std::array<std::string, dof> expected{
    "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"};
  for (auto it = chain.rbegin(); it != chain.rend(); ++it) {
    const auto & joint = *(*it)->parent_joint;
    const auto & offset = joint.parent_to_joint_origin_transform;
    const Eigen::Quaterniond rotation(
      offset.rotation.w, offset.rotation.x, offset.rotation.y, offset.rotation.z);
    const Eigen::Vector3d translation(offset.position.x, offset.position.y, offset.position.z);
    if (!translation.allFinite() || !rotation.coeffs().allFinite() || rotation.norm() < 1e-12) {
      throw std::invalid_argument("Invalid URDF origin for " + joint.name);
    }

    Segment segment{Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), -1};
    segment.origin.linear() = rotation.normalized().toRotationMatrix();
    segment.origin.translation() = translation;
    if (joint.type != urdf::Joint::FIXED) {
      const auto i = joint_names_.size();
      if (i >= expected.size() || joint.name != expected[i] ||
        joint.type != urdf::Joint::REVOLUTE || joint.mimic || !joint.limits ||
        !std::isfinite(joint.limits->lower) || !std::isfinite(joint.limits->upper) ||
        joint.limits->lower >= joint.limits->upper)
      {
        throw std::invalid_argument("Unexpected active Swinger joint: " + joint.name);
      }

      segment.axis = Eigen::Vector3d(joint.axis.x, joint.axis.y, joint.axis.z);
      if (!segment.axis.allFinite() || segment.axis.norm() < 1e-12) {
        throw std::invalid_argument("Invalid URDF axis for " + joint.name);
      }
      segment.axis.normalize();
      segment.joint_index = static_cast<int>(i);
      joint_names_.push_back(joint.name);
      lower_[i] = joint.limits->lower;
      upper_[i] = joint.limits->upper;
    }
    workspace_radius_ += translation.norm();
    segments_.push_back(segment);
    link_names_.push_back((*it)->name);
  }
  if (joint_names_.size() != expected.size() || !std::isfinite(workspace_radius_)) {
    throw std::invalid_argument("Invalid Swinger kinematic chain");
  }
}

Eigen::Isometry3d Kinematics::evaluate(
  const JointVector & joints, std::size_t link_index, Jacobian * jacobian) const
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  std::array<Eigen::Vector3d, dof> origins;
  for (std::size_t i = 0; i < link_index; ++i) {
    const auto & segment = segments_[i];
    pose = pose * segment.origin;
    const int j = segment.joint_index;
    if (j >= 0) {
      if (jacobian) {
        origins[j] = pose.translation();
        jacobian->col(j).tail<3>() = pose.linear() * segment.axis;
      }
      pose.rotate(Eigen::AngleAxisd(joints[j], segment.axis));
    }
  }
  // The Jacobian is requested only for the full chain, where every joint contributes.
  if (jacobian) {
    for (int j = 0; j < dof; ++j) {
      jacobian->col(j).head<3>() =
        jacobian->col(j).tail<3>().cross(pose.translation() - origins[j]);
    }
  }
  return pose;
}

std::optional<Eigen::Isometry3d> Kinematics::forward(
  const JointPositions & joints, const std::string & link) const
{
  const auto it = std::find(link_names_.begin(), link_names_.end(), link);
  if (it == link_names_.end() || !validJoints(joints, joint_names_.size())) {
    return std::nullopt;
  }
  return evaluate(Eigen::Map<const JointVector>(joints.data()), it - link_names_.begin());
}

IkResult Kinematics::inverse(
  const Eigen::Isometry3d & target, const JointPositions & seed, const IkOptions & options,
  const ValidityCallback & valid) const
{
  const auto start = Clock::now();
  IkResult result;
  if (!validJoints(seed, joint_names_.size()) || !rigidTransform(target) ||
    !std::isfinite(options.position_tolerance) || options.position_tolerance <= 0.0 ||
    !std::isfinite(options.rotation_tolerance) || options.rotation_tolerance <= 0.0 ||
    !std::isfinite(options.timeout.count()) || options.timeout.count() < 0.0 ||
    options.max_attempts == 0 || options.iterations_per_attempt == 0)
  {
    return result;
  }
  if (target.translation().stableNorm() - workspace_radius_ > options.position_tolerance) {
    result.status = IkStatus::outside_workspace;
    return result;
  }

  const auto expired = [&]() {return Clock::now() - start >= options.timeout;};
  const JointVector initial = Eigen::Map<const JointVector>(seed.data());
  const std::array<unsigned int, dof> primes{2, 3, 5, 7, 11};
  double best_cost = std::numeric_limits<double>::infinity();
  const auto tip_index = segments_.size();
  for (unsigned int attempt = 0; attempt < options.max_attempts; ++attempt) {
    JointVector joints = initial.cwiseMax(lower_).cwiseMin(upper_);
    if (attempt > 0) {
      for (int j = 0; j < dof; ++j) {
        joints[j] = lower_[j] + halton(attempt, primes[j]) * (upper_[j] - lower_[j]);
      }
    }

    for (unsigned int iteration = 0; iteration < options.iterations_per_attempt; ++iteration) {
      if (expired()) {
        result.status = IkStatus::timed_out;
        return result;
      }
      Jacobian jacobian;
      auto error = poseError(target, evaluate(joints, tip_index, &jacobian));
      const double position_error = error.head<3>().norm();
      const double rotation_error = error.tail<3>().norm();
      error.tail<3>() *= rotation_weight;
      const double cost = error.squaredNorm();
      if (cost < best_cost) {
        best_cost = cost;
        result.position_error = position_error;
        result.rotation_error = rotation_error;
      }
      if (position_error <= options.position_tolerance &&
        rotation_error <= options.rotation_tolerance)
      {
        JointPositions candidate(joints.data(), joints.data() + dof);
        const bool accepted = !valid || valid(candidate);
        if (expired()) {
          result.status = IkStatus::timed_out;
          return result;
        }
        if (accepted) {
          return {IkStatus::success, std::move(candidate), position_error, rotation_error};
        }
        break;
      }

      jacobian.bottomRows<3>() *= rotation_weight;
      JointVector step;
      // Recompute the damped step in the remaining joints when a bound blocks motion.
      for (int active_set_pass = 0; active_set_pass <= dof; ++active_set_pass) {
        Eigen::Matrix<double, dof, dof> normal = jacobian.transpose() * jacobian;
        normal.diagonal().array() += 1e-6;
        step = normal.ldlt().solve(jacobian.transpose() * error);
        bool removed_joint = false;
        for (int j = 0; j < dof; ++j) {
          if ((joints[j] <= lower_[j] && step[j] < 0.0) ||
            (joints[j] >= upper_[j] && step[j] > 0.0))
          {
            jacobian.col(j).setZero();
            removed_joint = true;
          }
        }
        if (!removed_joint) {
          break;
        }
      }
      const double magnitude = step.cwiseAbs().maxCoeff();
      if (magnitude < 1e-9) {
        break;
      }
      double scale = std::min(1.0, 0.35 / magnitude);
      bool advanced = false;
      for (int backtrack = 0; backtrack < 8; ++backtrack, scale *= 0.5) {
        const JointVector next = (joints + scale * step).cwiseMax(lower_).cwiseMin(upper_);
        auto next_error = poseError(target, evaluate(next, tip_index));
        next_error.tail<3>() *= rotation_weight;
        if (next_error.squaredNorm() < cost) {
          joints = next;
          advanced = true;
          break;
        }
      }
      if (!advanced) {
        break;
      }
    }
  }
  result.status = expired() ? IkStatus::timed_out : IkStatus::search_exhausted;
  return result;
}
}  // namespace swinger_kinematics
