// Tests of the controller plugin on small hand-made costmaps.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <angles/angles.h>
#include <nav2_core/exceptions.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav2_costmap_2d/inflation_layer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2_ros/buffer.h>

#include <eband_local_planner/conversions_and_types.hpp>
#include <eband_local_planner/eband_local_planner.hpp>
#include <eband_local_planner/eband_local_planner_ros.hpp>

using eband_local_planner::Bubble;
using eband_local_planner::EBandConfig;
using eband_local_planner::EBandPlanner;
using eband_local_planner::EBandPlannerROS;

namespace
{

// all maps are MAP_SIZE x MAP_SIZE metres with the origin in the lower left corner
constexpr int MAP_SIZE = 6;
constexpr double RESOLUTION = 0.05;
constexpr double PERIOD = 0.1;  // matches the default ctrl_rate

struct Pose
{
  double x, y, yaw;
};

struct World
{
  std::string footprint;  // empty: circular robot with a radius of 0.2 m
  bool inflation{true};
  double cost_scaling_factor{10.0};
  bool track_unknown{false};
};

geometry_msgs::msg::PoseStamped toMsg(const Pose & pose)
{
  geometry_msgs::msg::PoseStamped msg;
  msg.header.frame_id = "odom";
  geometry_msgs::msg::Pose2D pose2D;
  pose2D.x = pose.x;
  pose2D.y = pose.y;
  pose2D.theta = pose.yaw;
  eband_local_planner::Pose2DToPose(msg.pose, pose2D);
  return msg;
}

nav_msgs::msg::Path toPath(const std::vector<Pose> & poses)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "odom";
  for (const auto & pose : poses) {
    path.poses.push_back(toMsg(pose));
  }
  return path;
}

// poses every 0.1 m from start to end, all with the given yaw
nav_msgs::msg::Path line(const Pose & start, const Pose & end, double yaw)
{
  const int steps = std::max(1,
      static_cast<int>(std::ceil(std::hypot(end.x - start.x, end.y - start.y) / 0.1)));
  std::vector<Pose> poses;
  for (int i = 0; i <= steps; ++i) {
    const double ratio = static_cast<double>(i) / steps;
    poses.push_back(
      {start.x + ratio * (end.x - start.x), start.y + ratio * (end.y - start.y), yaw});
  }
  poses.back().yaw = end.yaw;
  return toPath(poses);
}

class EBandTest : public ::testing::Test
{
protected:
  void TearDown() override
  {
    if (planner_) {
      planner_->deactivate();
      planner_->cleanup();
    }
    planner_.reset();
    if (costmap_ros_) {
      costmap_ros_->cleanup();
    }
    costmap_ros_.reset();
    node_.reset();
  }

  void createCostmap(const World & world)
  {
    costmap_ros_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>("test_costmap");
    auto set = [this](const std::string & name, const auto & value) {
        costmap_ros_->set_parameter(rclcpp::Parameter(name, value));
      };
    set("global_frame", std::string("odom"));
    set("robot_base_frame", std::string("base_link"));
    set("width", MAP_SIZE);
    set("height", MAP_SIZE);
    set("resolution", RESOLUTION);
    set("track_unknown_space", world.track_unknown);
    set("footprint_padding", 0.0);
    if (world.footprint.empty()) {
      set("robot_radius", 0.2);
    } else {
      set("footprint", world.footprint);
    }
    if (world.inflation) {
      costmap_ros_->declare_parameter(
        "inflation.plugin", std::string("nav2_costmap_2d::InflationLayer"));
      costmap_ros_->declare_parameter("inflation.cost_scaling_factor", world.cost_scaling_factor);
      costmap_ros_->declare_parameter("inflation.inflation_radius", 2.0);
      set("plugins", std::vector<std::string>{"inflation"});
    } else {
      set("plugins", std::vector<std::string>{});
    }
    costmap_ros_->configure();
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_controller");
    fill(0.0, 0.0, MAP_SIZE, MAP_SIZE, nav2_costmap_2d::FREE_SPACE);
  }

  void createPlanner(
    const World & world, bool differential_drive,
    const std::vector<rclcpp::Parameter> & parameters = {})
  {
    createCostmap(world);
    node_->declare_parameter("eband.differential_drive", differential_drive);
    for (const auto & parameter : parameters) {
      node_->declare_parameter(parameter.get_name(), parameter.get_parameter_value());
    }
    planner_ = std::make_shared<EBandPlannerROS>();
    planner_->configure(node_, "eband", costmap_ros_->getTfBuffer(), costmap_ros_);
    planner_->activate();
  }

  // set all cells of an area to one cost
  void fill(double min_x, double min_y, double max_x, double max_y, unsigned char cost)
  {
    auto * costmap = costmap_ros_->getCostmap();
    for (unsigned int i = 0; i < costmap->getSizeInCellsX(); ++i) {
      for (unsigned int j = 0; j < costmap->getSizeInCellsY(); ++j) {
        double x, y;
        costmap->mapToWorld(i, j, x, y);
        if (x >= min_x && x <= max_x && y >= min_y && y <= max_y) {
          costmap->setCost(i, j, cost);
        }
      }
    }
  }

  // let the real inflation layer inflate the painted obstacles
  void inflate()
  {
    auto * costmap = costmap_ros_->getCostmap();
    for (auto & layer : *costmap_ros_->getLayeredCostmap()->getPlugins()) {
      layer->updateCosts(*costmap, 0, 0, costmap->getSizeInCellsX(), costmap->getSizeInCellsY());
    }
  }

  void moveRobot(const Pose & pose)
  {
    robot_ = pose;
    const auto msg = toMsg(pose);
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "odom";
    transform.child_frame_id = "base_link";
    transform.transform.translation.x = pose.x;
    transform.transform.translation.y = pose.y;
    transform.transform.rotation = msg.pose.orientation;
    costmap_ros_->getTfBuffer()->setTransform(transform, "test", true);
  }

  geometry_msgs::msg::Twist compute()
  {
    return planner_->computeVelocityCommands(toMsg(robot_), velocity_, nullptr).twist;
  }

  // drive one control period with the command of the controller
  void step()
  {
    velocity_ = compute();
    const double yaw = robot_.yaw + 0.5 * PERIOD * velocity_.angular.z;
    moveRobot(
      {robot_.x + PERIOD * (velocity_.linear.x * cos(yaw) - velocity_.linear.y * sin(yaw)),
        robot_.y + PERIOD * (velocity_.linear.x * sin(yaw) + velocity_.linear.y * cos(yaw)),
        robot_.yaw + PERIOD * velocity_.angular.z});
  }

  double distanceTo(const Pose & pose) const
  {
    return std::hypot(robot_.x - pose.x, robot_.y - pose.y);
  }

  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<EBandPlannerROS> planner_;
  Pose robot_{0.0, 0.0, 0.0};
  geometry_msgs::msg::Twist velocity_;
};

// runs with differential_drive true and false
class EBandDriveTest : public EBandTest, public ::testing::WithParamInterface<bool>
{
};

INSTANTIATE_TEST_SUITE_P(
  Drive, EBandDriveTest, ::testing::Bool(),
  [](const ::testing::TestParamInfo<bool> & info) {
    return info.param ? "Differential" : "Holonomic";
  });

TEST_P(EBandDriveTest, reachesGoalInFreeSpace)
{
  createPlanner(World{}, GetParam());
  const Pose goal{4.0, 3.0, 0.0};
  moveRobot({2.0, 3.0, 0.0});
  planner_->setPlan(line(robot_, goal, 0.0));
  for (int i = 0; i < 200 && distanceTo(goal) > 0.15; ++i) {
    ASSERT_NO_THROW(step()) << "at " << robot_.x << ", " << robot_.y;
  }
  EXPECT_LE(distanceTo(goal), 0.15);
}

TEST_P(EBandDriveTest, circularRobotPassesNarrowGap)
{
  // 0.5 m between the walls for a robot with a diameter of 0.4 m
  createPlanner(World{}, GetParam());
  fill(2.8, 0.0, 3.2, 2.73, nav2_costmap_2d::LETHAL_OBSTACLE);
  fill(2.8, 3.27, 3.2, 6.0, nav2_costmap_2d::LETHAL_OBSTACLE);
  inflate();
  const Pose goal{4.0, 3.0, 0.0};
  moveRobot({2.0, 3.0, 0.0});
  planner_->setPlan(line(robot_, goal, 0.0));
  for (int i = 0; i < 400 && distanceTo(goal) > 0.15; ++i) {
    ASSERT_NO_THROW(step()) << "at " << robot_.x << ", " << robot_.y;
  }
  EXPECT_LE(distanceTo(goal), 0.15);
}

TEST_P(EBandDriveTest, acceptsPlanWithOnlyTheGoal)
{
  createPlanner(World{}, GetParam());
  moveRobot({2.0, 3.0, 0.0});
  EXPECT_NO_THROW(planner_->setPlan(toPath({{2.05, 3.0, 1.0}})));
  EXPECT_NO_THROW(compute());
}

TEST_P(EBandDriveTest, acceptsPlanWithOnlyTheGoalInsideTheWindow)
{
  // long enough not to be interpolated, but only the goal is close to the robot
  createPlanner(World{}, GetParam());
  moveRobot({2.0, 3.0, 0.0});
  const auto path = toPath(
    {{-9.0, 3.0, 0.0}, {-8.0, 3.0, 0.0}, {-7.0, 3.0, 0.0}, {-6.0, 3.0, 0.0}, {-5.0, 3.0, 0.0},
      {2.05, 3.0, 1.0}});
  EXPECT_NO_THROW(planner_->setPlan(path));
  EXPECT_NO_THROW(compute());
}

// ---- distance to obstacles ----

class EBandDistanceTest : public EBandTest
{
protected:
  // expansion of a bubble 1.0 m away from a wall
  double expansion(EBandPlanner & band_planner)
  {
    std::vector<Bubble> band;
    EXPECT_TRUE(band_planner.setPlan(line({3.0, 2.0, 0.0}, {3.0, 3.0, 0.0}, 0.0).poses));
    EXPECT_TRUE(band_planner.getBand(band));
    return band.empty() ? 0.0 : band.front().expansion;
  }

  void paintWall()
  {
    fill(0.0, 0.0, MAP_SIZE, MAP_SIZE, nav2_costmap_2d::FREE_SPACE);
    fill(4.0, 0.0, MAP_SIZE, MAP_SIZE, nav2_costmap_2d::LETHAL_OBSTACLE);
    inflate();
  }
};

TEST_F(EBandDistanceTest, usesCostScalingFactorOfInflationLayer)
{
  World world;
  world.cost_scaling_factor = 3.0;
  createCostmap(world);
  paintWall();
  EBandPlanner band_planner;
  band_planner.initialize(node_, costmap_ros_);
  band_planner.setParameters(EBandConfig{});
  // 1.0 m to the wall minus the radius of the robot
  EXPECT_NEAR(expansion(band_planner), 0.8, 1.5 * RESOLUTION);

  // the factor may change at runtime
  costmap_ros_->set_parameter(rclcpp::Parameter("inflation.cost_scaling_factor", 5.0));
  paintWall();
  band_planner.updateCostScalingFactor();
  EXPECT_NEAR(expansion(band_planner), 0.8, 1.5 * RESOLUTION);
}

TEST_F(EBandDistanceTest, usesCostmapWeightWithoutInflationLayer)
{
  World world;
  world.inflation = false;
  createCostmap(world);
  fill(0.0, 0.0, MAP_SIZE, MAP_SIZE, 100);
  EBandPlanner band_planner;
  band_planner.initialize(node_, costmap_ros_);
  EBandConfig config;
  config.costmap_weight = 4.0;
  band_planner.setParameters(config);
  EXPECT_NEAR(expansion(band_planner), -std::log(100.0 / 252.0) / 4.0, 1e-6);
}

// ---- unknown space ----

class EBandUnknownTest : public EBandTest
{
protected:
  // plan through a stripe of unknown space
  void planThroughUnknown()
  {
    fill(3.0, 0.0, 3.3, MAP_SIZE, nav2_costmap_2d::NO_INFORMATION);
    moveRobot({2.0, 3.0, 0.0});
    planner_->setPlan(line(robot_, {4.0, 3.0, 0.0}, 0.0));
    compute();
  }
};

TEST_F(EBandUnknownTest, unknownSpaceIsBlockedByDefault)
{
  World world;
  world.track_unknown = true;
  createPlanner(world, true);
  EXPECT_THROW(planThroughUnknown(), nav2_core::PlannerException);
}

TEST_F(EBandUnknownTest, unknownSpaceCanBeAllowed)
{
  World world;
  world.track_unknown = true;
  createPlanner(world, true, {rclcpp::Parameter("eband.allow_unknown", true)});
  EXPECT_NO_THROW(planThroughUnknown());
}

TEST_F(EBandUnknownTest, costmapWithoutUnknownSpaceIsNotAffected)
{
  createPlanner(World{}, true);
  EXPECT_NO_THROW(planThroughUnknown());
}

TEST_F(EBandUnknownTest, planMayLeaveTheCostmap)
{
  World world;
  world.track_unknown = true;
  createPlanner(world, true);
  moveRobot({4.0, 3.0, 0.0});
  EXPECT_NO_THROW(planner_->setPlan(line(robot_, {9.0, 3.0, 0.0}, 0.0)));
  EXPECT_NO_THROW(compute());
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
