#ifndef SWINGER_KINEMATICS__KINEMATICS_HPP_
#define SWINGER_KINEMATICS__KINEMATICS_HPP_

#include <Eigen/Geometry>

#include <chrono>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace urdf
{
class ModelInterface;
}

namespace swinger_kinematics
{
using JointPositions = std::vector<double>;

enum class IkStatus { success, invalid_input, outside_workspace, search_exhausted, timed_out };

struct IkOptions
{
  double position_tolerance = 0.0005;
  double rotation_tolerance = 0.008726646259971648;
  std::chrono::duration<double> timeout{0.05};
  unsigned int max_attempts = 64;
  unsigned int iterations_per_attempt = 48;
};

struct IkResult
{
  IkStatus status = IkStatus::invalid_input;
  std::optional<JointPositions> joints;
  // On failure these describe the best evaluated pose, or infinity if none was evaluated.
  double position_error = std::numeric_limits<double>::infinity();
  double rotation_error = std::numeric_limits<double>::infinity();
};

class Kinematics
{
public:
  using ValidityCallback = std::function<bool(const JointPositions &)>;

  // The XML must already be expanded. Throws std::invalid_argument for an invalid chain.
  explicit Kinematics(const std::string & urdf_xml);
  explicit Kinematics(const urdf::ModelInterface & model);

  const std::vector<std::string> & jointNames() const noexcept {return joint_names_;}
  const std::vector<std::string> & linkNames() const noexcept {return link_names_;}
  double workspaceRadius() const noexcept {return workspace_radius_;}

  // Angles are in radians, translations are in metres, and poses are relative to base_link.
  std::optional<Eigen::Isometry3d> forward(
    const JointPositions & joints, const std::string & link = "tcp_link") const;
  IkResult inverse(
    const Eigen::Isometry3d & target, const JointPositions & seed,
    const IkOptions & options = {}, const ValidityCallback & valid = {}) const;

private:
  static constexpr int dof = 5;
  using JointVector = Eigen::Matrix<double, dof, 1>;
  using Jacobian = Eigen::Matrix<double, 6, dof>;

  struct Segment
  {
    Eigen::Isometry3d origin;
    Eigen::Vector3d axis;
    int joint_index;
  };

  Eigen::Isometry3d evaluate(
    const JointVector & joints, std::size_t link_index, Jacobian * jacobian = nullptr) const;

  std::vector<Segment> segments_;
  std::vector<std::string> joint_names_;
  std::vector<std::string> link_names_;
  JointVector lower_;
  JointVector upper_;
  double workspace_radius_ = 0.0;
};
}  // namespace swinger_kinematics

#endif  // SWINGER_KINEMATICS__KINEMATICS_HPP_
