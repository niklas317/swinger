#include "swinger_kinematics/kinematics.hpp"

#include <gtest/gtest.h>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl_parser/kdl_parser.hpp>

#include <fstream>
#include <sstream>

namespace swinger_kinematics
{
namespace
{
const JointPositions home{0.0, -0.7703, 1.4972, -0.7125, -0.3275};
const JointPositions ready{0.0, -1.0158, 1.5527, -1.6006, 0.0};

std::string readModel(const char * path)
{
  std::ifstream file(path);
  std::ostringstream xml;
  xml << file.rdbuf();
  return xml.str();
}

class SwingerTest : public testing::Test
{
protected:
  Kinematics solver{readModel(SWINGER_EXPANDED_URDF)};
};

TEST_F(SwingerTest, ForwardMatchesKdlAndBothDescriptions)
{
  const Kinematics standalone(readModel(SWINGER_URDF));
  const std::vector<std::string> joint_order{
    "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"};
  EXPECT_EQ(solver.jointNames(), joint_order);
  KDL::Tree tree;
  ASSERT_TRUE(kdl_parser::treeFromFile(SWINGER_URDF, tree));
  KDL::Chain chain;
  ASSERT_TRUE(tree.getChain("base_link", "tcp_link", chain));
  KDL::ChainFkSolverPos_recursive reference(chain);
  ASSERT_EQ(solver.linkNames().size(), chain.getNrOfSegments() + 1);
  EXPECT_LT((solver.forward(home, "base_link")->matrix() -
    Eigen::Matrix4d::Identity()).norm(), 1e-12);

  for (const auto & joints : {home, ready, JointPositions{1.4, -2.2, 0.8, -2.4, 2.8}}) {
    KDL::JntArray q(chain.getNrOfJoints());
    for (unsigned int j = 0; j < q.rows(); ++j) {
      q(j) = joints[j];
    }

    for (unsigned int i = 0; i < chain.getNrOfSegments(); ++i) {
      const auto & link = chain.getSegment(i).getName();
      KDL::Frame expected;
      ASSERT_GE(reference.JntToCart(q, expected, i + 1), 0);
      const auto actual = solver.forward(joints, link);
      ASSERT_TRUE(actual);
      for (int row = 0; row < 3; ++row) {
        EXPECT_NEAR(actual->translation()[row], expected.p[row], 1e-9);
        for (int col = 0; col < 3; ++col) {
          EXPECT_NEAR(actual->linear()(row, col), expected.M(row, col), 1e-9);
        }
      }
      EXPECT_TRUE(actual->isApprox(*standalone.forward(joints, link), 1e-12));
    }
  }

  const auto flagpole_from_tcp =
    solver.forward(home, "flagpole_link")->inverse() * *solver.forward(home);
  EXPECT_TRUE(flagpole_from_tcp.translation().isApprox(
    Eigen::Vector3d(-0.003562, 0.003943, 0.207927), 1e-12));
}

TEST_F(SwingerTest, InverseRoundTripsAcrossSeeds)
{
  const IkOptions options;
  for (const auto & joints : {home, ready, JointPositions{1.4, -2.2, 0.8, -2.4, 2.8}}) {
    const auto target = *solver.forward(joints);
    for (const auto & seed : {home, ready, JointPositions{8.0, -0.1, 0.5, 0.3, 0.4}}) {
      const auto result = solver.inverse(target, seed);
      ASSERT_EQ(result.status, IkStatus::success);
      ASSERT_TRUE(result.joints);
      const auto actual = *solver.forward(*result.joints);
      EXPECT_LE((target.translation() - actual.translation()).norm(), options.position_tolerance);
      EXPECT_LE(Eigen::AngleAxisd(target.linear() * actual.linear().transpose()).angle(),
        options.rotation_tolerance);
      const JointPositions lower{-1.92, -3.2628, 0.0, -2.8716, -3.0870};
      const JointPositions upper{1.92, 0.1549, 3.3456, -0.1, 3.0793};
      for (std::size_t j = 0; j < lower.size(); ++j) {
        EXPECT_GE((*result.joints)[j], lower[j]);
        EXPECT_LE((*result.joints)[j], upper[j]);
      }
    }
  }
}

TEST_F(SwingerTest, RestartsWhenCallbackRejectsFirstCandidate)
{
  unsigned int calls = 0;
  const auto result = solver.inverse(*solver.forward(home), home, {},
      [&calls](const JointPositions & candidate) {
        return ++calls > 1 && candidate != home;
    });
  EXPECT_EQ(result.status, IkStatus::success);
  EXPECT_GE(calls, 2u);
}

TEST_F(SwingerTest, FindsDifficultPoseNearElbowLimit)
{
  const JointPositions joints{
    -1.07093440009, -0.33138691962, 3.30060464308, -2.14015833914, 1.9047822731};
  const auto target = *solver.forward(joints);
  IkOptions options;
  options.timeout = std::chrono::seconds(1);
  const auto result = solver.inverse(target, home, options);
  ASSERT_EQ(result.status, IkStatus::success);
  ASSERT_TRUE(result.joints);
  const auto actual = *solver.forward(*result.joints);
  EXPECT_LE((target.translation() - actual.translation()).norm(), options.position_tolerance);
  EXPECT_LE(Eigen::AngleAxisd(target.linear() * actual.linear().transpose()).angle(),
    options.rotation_tolerance);
}

TEST_F(SwingerTest, DistinguishesInputWorkspaceAndSearchFailures)
{
  const auto target = *solver.forward(home);
  EXPECT_FALSE(solver.forward({}));
  EXPECT_FALSE(solver.forward(home, "missing_link"));
  auto seed = home;
  seed[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(solver.forward(seed));
  EXPECT_EQ(solver.inverse(target, seed).status, IkStatus::invalid_input);
  EXPECT_TRUE(solver.forward(JointPositions(5, 0.0)));
  auto malformed = target;
  malformed.linear()(0, 0) = 2.0;
  EXPECT_EQ(solver.inverse(malformed, home).status, IkStatus::invalid_input);

  auto outside = target;
  outside.translation() = Eigen::Vector3d(solver.workspaceRadius() + 0.1, 0, 0);
  const auto rejected = solver.inverse(outside, home);
  EXPECT_EQ(rejected.status, IkStatus::outside_workspace);
  EXPECT_FALSE(rejected.joints);

  auto inconsistent = target;
  inconsistent.rotate(Eigen::AngleAxisd(1.0, Eigen::Vector3d::UnitX()));
  ASSERT_LT(inconsistent.translation().norm(), solver.workspaceRadius());
  IkOptions options;
  options.timeout = std::chrono::seconds(1);
  const auto failed = solver.inverse(inconsistent, home, options);
  EXPECT_EQ(failed.status, IkStatus::search_exhausted);
  EXPECT_FALSE(failed.joints);
  EXPECT_TRUE(std::isfinite(failed.rotation_error));
  options.timeout = std::chrono::seconds(0);
  EXPECT_EQ(solver.inverse(target, home, options).status, IkStatus::timed_out);
}
}  // namespace
}  // namespace swinger_kinematics
