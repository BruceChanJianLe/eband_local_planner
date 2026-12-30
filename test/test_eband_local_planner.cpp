// Tests of the controller plugin on small hand-made costmaps.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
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
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2/utils.h>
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

// 1.0 m long, 0.4 m wide
const char LONG_FOOTPRINT[] = "[[0.5, 0.2], [0.5, -0.2], [-0.5, -0.2], [-0.5, 0.2]]";

// 0.49 m long, 0.38 m wide
const char SMALL_FOOTPRINT[] =
  "[[0.245, 0.19], [0.245, -0.19], [-0.245, -0.19], [-0.245, 0.19]]";

struct Pose
{
  double x, y, yaw;
};

struct World
{
  std::string footprint;  // empty: circular robot with a radius of 0.2 m
  bool inflation{true};
  double cost_scaling_factor{10.0};
  double inflation_radius{2.0};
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
      costmap_ros_->declare_parameter("inflation.inflation_radius", world.inflation_radius);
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

  // the robot pose is known in the map frame, but not in the odom frame of the costmap: the two
  // transforms on the way have no common time. moveRobot() makes it available again.
  void loseRobotPose()
  {
    auto set = [this](
      const std::string & parent, const std::string & child, int stamp, bool is_static) {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.frame_id = parent;
        transform.header.stamp.sec = stamp;
        transform.child_frame_id = child;
        transform.transform.rotation.w = 1.0;
        costmap_ros_->getTfBuffer()->setTransform(transform, "test", is_static);
      };
    set("odom", "map", 2, false);
    set("map", "robot", 1, false);
    set("robot", "base_link", 0, true);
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

  // is an obstacle cell inside the rectangle of LONG_FOOTPRINT? - independent of the planner
  bool longRobotHitsObstacle() const
  {
    return robotHitsObstacle(0.5, 0.2);
  }

  bool robotHitsObstacle(double half_length, double half_width) const
  {
    auto * costmap = costmap_ros_->getCostmap();
    for (unsigned int i = 0; i < costmap->getSizeInCellsX(); ++i) {
      for (unsigned int j = 0; j < costmap->getSizeInCellsY(); ++j) {
        if (costmap->getCost(i, j) != nav2_costmap_2d::LETHAL_OBSTACLE) {
          continue;
        }
        double x, y;
        costmap->mapToWorld(i, j, x, y);
        const double dx = x - robot_.x, dy = y - robot_.y;
        const double along = dx * cos(robot_.yaw) + dy * sin(robot_.yaw);
        const double across = -dx * sin(robot_.yaw) + dy * cos(robot_.yaw);
        if (std::fabs(along) < half_length && std::fabs(across) < half_width) {
          return true;
        }
      }
    }
    return false;
  }

  // drive until the planner refuses to go on, true if it did
  bool drivesUntilRefusal()
  {
    for (int i = 0; i < 200; ++i) {
      try {
        step();
      } catch (const nav2_core::PlannerException &) {
        return true;
      }
      EXPECT_FALSE(longRobotHitsObstacle()) <<
        "hit at " << robot_.x << ", " << robot_.y << ", " << robot_.yaw;
      if (HasFailure()) {
        return false;
      }
    }
    return false;
  }

  void drivesTo(const Pose & goal)
  {
    for (int i = 0; i < 400 && distanceTo(goal) > 0.1; ++i) {
      ASSERT_NO_THROW(step()) << "at " << robot_.x << ", " << robot_.y << ", " << robot_.yaw;
    }
    EXPECT_LE(distanceTo(goal), 0.1);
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

TEST_P(EBandDriveTest, refusesPlanReducedToTheGoalWithoutRobotPose)
{
  createPlanner(World{}, GetParam());
  const Pose previous_goal{4.0, 3.0, 0.0};
  moveRobot({2.0, 3.0, 0.0});
  planner_->setPlan(line(robot_, previous_goal, 0.0));

  // long enough not to be interpolated, but only the new goal is close to the robot
  auto path = toPath(
    {{-9.0, 1.0, 0.0}, {-8.0, 1.0, 0.0}, {-7.0, 1.0, 0.0}, {-6.0, 1.0, 0.0}, {-5.0, 1.0, 0.0},
      {0.5, 1.0, 0.0}});
  for (auto & pose : path.poses) {
    pose.header.frame_id = "map";
  }
  loseRobotPose();
  geometry_msgs::msg::PoseStamped robot_pose;
  ASSERT_FALSE(costmap_ros_->getRobotPose(robot_pose));
  EXPECT_THROW(planner_->setPlan(path), nav2_core::PlannerException);

  // the previous plan is still valid
  moveRobot(robot_);
  drivesTo(previous_goal);
}

TEST_P(EBandDriveTest, refusesPlanThroughObstacleAndKeepsTheCostmap)
{
  for (const bool track_unknown : {false, true}) {
    World world;
    world.track_unknown = track_unknown;
    createPlanner(world, GetParam());
    moveRobot({2.0, 3.0, 0.0});
    planner_->setPlan(line(robot_, {4.0, 4.5, 0.0}, 0.0));
    ASSERT_NO_THROW(step());

    fill(3.2, 1.5, 3.4, 3.2, nav2_costmap_2d::LETHAL_OBSTACLE);
    inflate();
    const auto * costmap = costmap_ros_->getCostmap();
    const size_t size = costmap->getSizeInCellsX() * costmap->getSizeInCellsY();
    const std::vector<unsigned char> before(costmap->getCharMap(), costmap->getCharMap() + size);
    const Pose goal{4.0, 3.0, 0.0};
    EXPECT_THROW(planner_->setPlan(line(robot_, goal, 0.0)), nav2_core::PlannerException);
    const std::vector<unsigned char> after(costmap->getCharMap(), costmap->getCharMap() + size);
    EXPECT_TRUE(before == after);

    // the band of the old plan is free, but the robot must not follow it any longer
    EXPECT_THROW(compute(), nav2_core::PlannerException);

    // the next good plan is accepted at once
    const Pose corner{3.3, 4.0, 0.0};
    auto path = line(robot_, corner, 0.0);
    const auto second_half = line(corner, goal, 0.0);
    path.poses.insert(path.poses.end(), second_half.poses.begin() + 1, second_half.poses.end());
    velocity_ = geometry_msgs::msg::Twist();
    ASSERT_NO_THROW(planner_->setPlan(path));
    drivesTo(goal);
    TearDown();
  }
}

TEST_P(EBandDriveTest, stopsAtTheGoalBehindNarrowDoor)
{
  // the bubbles in the door are smaller than the goal tolerance
  for (const double goal_x : {3.3, 3.4, 3.5, 3.6}) {
    World world;
    world.footprint = SMALL_FOOTPRINT;
    world.inflation_radius = 1.0;
    createPlanner(world, GetParam());
    fill(2.9, 0.0, 3.1, 2.71, nav2_costmap_2d::LETHAL_OBSTACLE);
    fill(2.9, 3.29, 3.1, MAP_SIZE, nav2_costmap_2d::LETHAL_OBSTACLE);
    inflate();
    const Pose goal{goal_x, 3.0, 0.0};
    moveRobot({1.5, 3.0, 0.0});
    planner_->setPlan(line(robot_, goal, 0.0));

    bool stopped = false;
    for (int i = 0; i < 600 && !stopped; ++i) {
      ASSERT_NO_THROW(step()) << "at " << robot_.x << ", " << robot_.y;
      stopped = std::hypot(velocity_.linear.x, velocity_.linear.y) < 1e-6 &&
        std::fabs(velocity_.angular.z) < 1e-6;
    }
    EXPECT_TRUE(stopped);
    // the robot stays inside of the default tolerance
    for (int i = 0; i < 20; ++i) {
      ASSERT_NEAR(robot_.x, goal.x, 0.1);
      ASSERT_NEAR(robot_.y, goal.y, 0.1);
      ASSERT_NEAR(robot_.yaw, goal.yaw, 0.05);
      ASSERT_NO_THROW(step());
    }
    TearDown();
  }
}

TEST_F(EBandTest, holonomicAccelerationStaysBelowTheLimits)
{
  // defaults of max_translational_acceleration and max_rotational_acceleration
  const double max_trans = 0.5 * PERIOD + 1e-6, max_rot = 1.5 * PERIOD + 1e-6;
  for (const double side : {1.0, -1.0}) {
    // the minimum velocity is reached at once, whatever the limit is
    createPlanner(World{}, false, {rclcpp::Parameter("eband.min_vel_lin", 0.0)});
    // the robot has to turn by 90 degrees into the direction of travel
    moveRobot({3.0, 3.0, 0.0});
    planner_->setPlan(line(robot_, {3.0, 3.0 + side * 2.0, side * M_PI_2}, side * M_PI_2));
    geometry_msgs::msg::Twist last;
    for (int i = 0; i < 10; ++i) {
      const double yaw = robot_.yaw;
      ASSERT_NO_THROW(step());
      // the limit holds in the frame of the costmap
      geometry_msgs::msg::Twist now = velocity_;
      now.linear.x = velocity_.linear.x * cos(yaw) - velocity_.linear.y * sin(yaw);
      now.linear.y = velocity_.linear.x * sin(yaw) + velocity_.linear.y * cos(yaw);
      EXPECT_LE(std::fabs(now.angular.z - last.angular.z), max_rot) << "in cycle " << i;
      EXPECT_LE(
        std::hypot(now.linear.x - last.linear.x, now.linear.y - last.linear.y), max_trans)
        << "in cycle " << i;
      if (i == 0) {
        // as fast as allowed, to the right side
        EXPECT_NEAR(now.angular.z, side * 1.5 * PERIOD, 1e-6);
      }
      last = now;
    }
    TearDown();
  }
}

// ---- plans with few poses ----

TEST_P(EBandDriveTest, shortPlanLeadsAroundTheWall)
{
  createPlanner(World{}, GetParam());
  fill(2.8, 0.0, 3.2, 3.5, nav2_costmap_2d::LETHAL_OBSTACLE);
  inflate();
  const Pose goal{4.0, 3.0, 0.0};
  moveRobot({2.0, 3.0, 0.0});
  planner_->setPlan(toPath({robot_, {3.0, 4.5, 0.0}, goal}));
  for (int i = 0; i < 400 && distanceTo(goal) > 0.1; ++i) {
    ASSERT_NO_THROW(step()) << "at " << robot_.x << ", " << robot_.y;
    // measured to the painted wall
    const double dx = std::max({2.8 - robot_.x, 0.0, robot_.x - 3.2});
    const double dy = std::max(robot_.y - 3.5, 0.0);
    ASSERT_GT(std::hypot(dx, dy), 0.2) << "hit at " << robot_.x << ", " << robot_.y;
  }
  EXPECT_LE(distanceTo(goal), 0.1);
}

class EBandShortPlanTest : public EBandTest
{
protected:
  // The plan the band is built from, as published. It is cut to the poses within 3 m of the
  // robot, half the size of the map.
  std::vector<Pose> followedPlan(const std::vector<Pose> & plan)
  {
    planner_->setPlan(toPath(plan));

    std::vector<Pose> followed;
    auto listener = std::make_shared<rclcpp::Node>("test_listener");
    auto subscription = listener->create_subscription<nav_msgs::msg::Path>(
      "eband/local_plan", 1, [&followed](nav_msgs::msg::Path::ConstSharedPtr path) {
        followed.clear();
        for (const auto & pose : path->poses) {
          EXPECT_EQ(pose.header.frame_id, "odom");
          followed.push_back(
            {pose.pose.position.x, pose.pose.position.y, tf2::getYaw(pose.pose.orientation)});
        }
      });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(listener);
    // the first messages are lost until the subscription is discovered
    for (int i = 0; i < 200 && followed.empty(); ++i) {
      compute();
      executor.spin_once(std::chrono::milliseconds(50));
    }
    EXPECT_FALSE(followed.empty());
    return followed;
  }

  static double distance(const Pose & a, const Pose & b)
  {
    return std::hypot(b.x - a.x, b.y - a.y);
  }

  static double turn(const Pose & a, const Pose & b)
  {
    return std::fabs(angles::shortest_angular_distance(a.yaw, b.yaw));
  }

  static bool same(const Pose & a, const Pose & b)
  {
    return distance(a, b) < 1e-6 && turn(a, b) < 1e-6;
  }

  // all poses of the plan are followed in order, and all others are on the way between them
  static void expectFollows(const std::vector<Pose> & followed, const std::vector<Pose> & plan)
  {
    ASSERT_GE(followed.size(), plan.size());
    ASSERT_TRUE(same(followed.front(), plan.front()));
    size_t i = 0;
    for (size_t k = 0; k + 1 < plan.size(); ++k) {
      for (++i; i < followed.size() && !same(followed[i], plan[k + 1]); ++i) {
        EXPECT_NEAR(
          distance(plan[k], followed[i]) + distance(followed[i], plan[k + 1]),
          distance(plan[k], plan[k + 1]), 1e-6) << "pose " << i;
        EXPECT_NEAR(
          turn(plan[k], followed[i]) + turn(followed[i], plan[k + 1]),
          turn(plan[k], plan[k + 1]), 1e-6) << "pose " << i;
      }
      ASSERT_LT(i, followed.size()) << "pose " << k + 1 << " of the plan is missing";
    }
    EXPECT_EQ(i, followed.size() - 1);
  }

  static double largestSpacing(const std::vector<Pose> & poses)
  {
    double spacing = 0.0;
    for (size_t i = 0; i + 1 < poses.size(); ++i) {
      spacing = std::max(spacing, distance(poses[i], poses[i + 1]));
    }
    return spacing;
  }
};

TEST_F(EBandShortPlanTest, planAroundCornerKeepsItsPoses)
{
  createPlanner(World{}, true);
  // the robot is not exactly at the start: its pose does not become part of the plan
  moveRobot({2.0, 2.9, 0.0});
  const std::vector<Pose> plan{{2.0, 3.0, 0.5}, {3.0, 4.5, 0.0}, {4.0, 3.0, -1.0}};
  const auto followed = followedPlan(plan);
  expectFollows(followed, plan);
  EXPECT_GE(followed.size(), 6u);
}

TEST_F(EBandShortPlanTest, planWithOnePoseStartsAtTheRobot)
{
  createPlanner(World{}, true);
  moveRobot({2.0, 3.0, 0.5});
  const Pose goal{4.0, 4.0, -0.5};
  const auto followed = followedPlan({goal});
  expectFollows(followed, {robot_, goal});
  EXPECT_GE(followed.size(), 6u);
}

TEST_F(EBandShortPlanTest, planWithTwoPosesTurnsTheShortWay)
{
  createPlanner(World{}, true);
  moveRobot({4.0, 2.9, M_PI});
  const std::vector<Pose> plan{{4.0, 3.0, 3.0}, {2.0, 3.0, -3.0}};
  const auto followed = followedPlan(plan);
  expectFollows(followed, plan);
  EXPECT_GE(followed.size(), 6u);
}

TEST_F(EBandShortPlanTest, planWithRepeatedPosesIsAccepted)
{
  createPlanner(World{}, true);
  const Pose start{2.0, 3.0, 0.0};
  const Pose goal{4.0, 3.0, 0.0};
  moveRobot(start);

  auto followed = followedPlan({start, start, goal, goal});
  expectFollows(followed, {start, start, goal, goal});
  EXPECT_GE(followed.size(), 6u);

  followed = followedPlan({start, start, start});
  EXPECT_GE(followed.size(), 6u);
  for (const auto & pose : followed) {
    EXPECT_TRUE(same(pose, start));
  }
}

TEST_F(EBandShortPlanTest, posesAreCloseOnEverySegment)
{
  // half of the window radius of 3 m
  createPlanner(World{}, true, {rclcpp::Parameter("eband.min_plan_poses", 4)});
  moveRobot({3.0, 3.0, 0.0});
  const std::vector<Pose> plan{{0.5, 3.0, 0.0}, {1.0, 3.0, 0.0}, {5.5, 3.0, 0.0}};
  const auto followed = followedPlan(plan);
  expectFollows(followed, plan);
  EXPECT_LE(largestSpacing(followed), 1.5 + 1e-6);
}

TEST_F(EBandShortPlanTest, planWithEnoughPosesIsNotChanged)
{
  createPlanner(World{}, true);
  moveRobot({2.0, 3.0, 0.0});
  const std::vector<Pose> plan{
    {2.0, 3.0, 0.0}, {2.5, 3.8, 0.0}, {3.0, 4.5, 0.0}, {3.5, 3.8, 0.0}, {4.0, 3.0, 0.0}};
  const auto followed = followedPlan(plan);
  expectFollows(followed, plan);
  EXPECT_EQ(followed.size(), plan.size());
}

TEST_P(EBandDriveTest, refusesShortPlanThroughObstacle)
{
  createPlanner(World{}, GetParam());
  moveRobot({2.0, 3.0, 0.0});
  // the controller fills up this plan and keeps the result
  planner_->setPlan(toPath({robot_, {4.0, 4.5, 0.0}}));
  ASSERT_NO_THROW(step());

  fill(3.2, 1.5, 3.4, 3.2, nav2_costmap_2d::LETHAL_OBSTACLE);
  inflate();
  const Pose goal{4.0, 3.0, 0.0};
  EXPECT_THROW(planner_->setPlan(toPath({robot_, goal})), nav2_core::PlannerException);
  // neither the refused plan nor the filled up old one is followed
  for (int i = 0; i < 5; ++i) {
    EXPECT_THROW(compute(), nav2_core::PlannerException);
  }

  // the next good plan is accepted at once
  velocity_ = geometry_msgs::msg::Twist();
  ASSERT_NO_THROW(planner_->setPlan(toPath({robot_, {3.3, 4.0, 0.0}, goal})));
  drivesTo(goal);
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
  band_planner.updateInflationParameters();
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

TEST_F(EBandDistanceTest, freeSpaceIsLimitedByInflationRadius)
{
  World world;
  world.cost_scaling_factor = 3.0;
  world.inflation_radius = 0.55;
  world.track_unknown = true;
  createCostmap(world);
  EBandPlanner band_planner;
  band_planner.initialize(node_, costmap_ros_);
  EBandConfig config;
  config.allow_unknown = true;
  band_planner.setParameters(config);

  // inflation radius minus the radius of the robot
  EXPECT_NEAR(expansion(band_planner), 0.35, 0.01);
  fill(0.0, 0.0, MAP_SIZE, MAP_SIZE, nav2_costmap_2d::NO_INFORMATION);
  EXPECT_NEAR(expansion(band_planner), 0.35, 0.01);

  std::vector<Bubble> band;
  ASSERT_TRUE(band_planner.setPlan(line({7.0, 3.0, 0.0}, {8.0, 3.0, 0.0}, 0.0).poses));
  ASSERT_TRUE(band_planner.getBand(band));
  EXPECT_NEAR(band.front().expansion, 0.35, 0.01);
}

TEST_F(EBandDistanceTest, bandKeepsDetourAroundObstacle)
{
  World world;
  world.cost_scaling_factor = 3.0;
  world.inflation_radius = 0.55;
  createCostmap(world);
  fill(2.95, 2.95, 3.05, 3.05, nav2_costmap_2d::LETHAL_OBSTACLE);
  inflate();
  EBandPlanner band_planner;
  band_planner.initialize(node_, costmap_ros_);
  band_planner.setParameters(EBandConfig{});

  auto plan = line({1.8, 3.0, 0.0}, {3.0, 3.8, 0.0}, 0.0).poses;
  const auto second_half = line({3.0, 3.8, 0.0}, {4.2, 3.0, 0.0}, 0.0).poses;
  plan.insert(plan.end(), second_half.begin() + 1, second_half.end());
  std::vector<Bubble> band;
  ASSERT_TRUE(band_planner.setPlan(plan));
  ASSERT_TRUE(band_planner.getBand(band));

  for (size_t i = 0; i + 1 < band.size(); ++i) {
    const auto & start = band[i].center.pose.position;
    const auto & end = band[i + 1].center.pose.position;
    for (int j = 0; j <= 100; ++j) {
      const double x = start.x + j / 100.0 * (end.x - start.x);
      const double y = start.y + j / 100.0 * (end.y - start.y);
      ASSERT_GT(std::hypot(x - 3.0, y - 3.0), 0.2) << "at " << x << ", " << y;
    }
  }
}

// ---- following the plan ----

class EBandFollowTest : public EBandDriveTest
{
protected:
  static std::vector<rclcpp::Parameter> followParameters()
  {
    return {rclcpp::Parameter("eband.eband_obstacle_clearance", 0.3),
      rclcpp::Parameter("eband.eband_plan_force_gain", 2.0),
      rclcpp::Parameter("eband.eband_internal_force_gain", 0.5)};
  }

  void createFollower(const std::vector<rclcpp::Parameter> & parameters)
  {
    World world;
    world.footprint = SMALL_FOOTPRINT;
    world.inflation_radius = 1.0;
    createPlanner(world, GetParam(), parameters);
  }

  // drive along y = 3 to the goal without a collision, returns the largest distance to that line
  double driveAlongLine(const Pose & goal)
  {
    double deviation = 0.0;
    for (int i = 0; i < 600 && distanceTo(goal) > 0.15; ++i) {
      EXPECT_NO_THROW(step()) << "at " << robot_.x << ", " << robot_.y << ", " << robot_.yaw;
      EXPECT_FALSE(robotHitsObstacle(0.245, 0.19)) << "at " << robot_.x << ", " << robot_.y;
      if (HasFailure()) {
        break;
      }
      deviation = std::max(deviation, std::fabs(robot_.y - 3.0));
    }
    EXPECT_LE(distanceTo(goal), 0.15);
    return deviation;
  }
};

INSTANTIATE_TEST_SUITE_P(
  Drive, EBandFollowTest, ::testing::Bool(),
  [](const ::testing::TestParamInfo<bool> & info) {
    return info.param ? "Differential" : "Holonomic";
  });

TEST_P(EBandFollowTest, robotStaysOnThePlanBesideWall)
{
  const Pose goal{5.0, 3.0, 0.0};
  for (const bool follow : {false, true}) {
    // the settings may change at runtime
    createFollower({});
    if (follow) {
      node_->set_parameters(followParameters());
    }
    fill(0.0, 3.6, MAP_SIZE, 4.0, nav2_costmap_2d::LETHAL_OBSTACLE);
    inflate();
    moveRobot({1.0, 3.0, 0.0});
    planner_->setPlan(line(robot_, goal, 0.0));
    const double deviation = driveAlongLine(goal);
    if (follow) {
      EXPECT_LT(deviation, 0.03);
    } else {
      EXPECT_GT(deviation, 0.2);
    }
    TearDown();
  }
}

TEST_P(EBandFollowTest, robotStaysOnShortPlanAroundTheWall)
{
  // the plan has only its corners, all poses in between are filled in by the controller
  const Pose start{2.0, 1.5, M_PI_2}, corner{2.0, 4.4, 0.0}, goal{4.0, 4.4, 0.0};
  for (const bool follow : {false, true}) {
    createFollower(follow ? followParameters() : std::vector<rclcpp::Parameter>{});
    fill(2.8, 0.0, 3.2, 3.5, nav2_costmap_2d::LETHAL_OBSTACLE);
    inflate();
    moveRobot(start);
    planner_->setPlan(toPath({start, corner, goal}));
    double deviation = 0.0;
    for (int i = 0; i < 600 && distanceTo(goal) > 0.15; ++i) {
      ASSERT_NO_THROW(step()) << "at " << robot_.x << ", " << robot_.y;
      ASSERT_FALSE(robotHitsObstacle(0.245, 0.19)) << "at " << robot_.x << ", " << robot_.y;
      if (robot_.y < 3.0) {
        deviation = std::max(deviation, std::fabs(robot_.x - 2.0));
      }
    }
    EXPECT_LE(distanceTo(goal), 0.15);
    if (follow) {
      EXPECT_LT(deviation, 0.1);
    } else {
      EXPECT_GT(deviation, 0.2);
    }
    TearDown();
  }
}

TEST_P(EBandFollowTest, robotBendsAroundNewObstacleBesideThePlan)
{
  createFollower(followParameters());
  const Pose goal{5.0, 3.0, 0.0};
  moveRobot({1.0, 3.0, 0.0});
  planner_->setPlan(line(robot_, goal, 0.0));
  for (int i = 0; i < 10; ++i) {
    ASSERT_NO_THROW(step());
  }
  // less than the robot needs
  fill(2.8, 3.22, 3.2, 3.6, nav2_costmap_2d::LETHAL_OBSTACLE);
  inflate();
  const double deviation = driveAlongLine(goal);
  EXPECT_GT(deviation, 0.05);
  EXPECT_LT(deviation, 0.3);
  EXPECT_NEAR(robot_.y, 3.0, 0.1);
}

TEST_P(EBandFollowTest, robotStopsForNewObstacleOnThePlanUntilThereIsANewPlan)
{
  createFollower(followParameters());
  const Pose goal{5.0, 3.0, 0.0};
  moveRobot({1.0, 3.0, 0.0});
  planner_->setPlan(line(robot_, goal, 0.0));
  for (int i = 0; i < 10; ++i) {
    ASSERT_NO_THROW(step());
  }
  fill(2.8, 2.9, 3.2, 3.3, nav2_costmap_2d::LETHAL_OBSTACLE);
  inflate();
  bool refused = false;
  for (int i = 0; i < 300 && !refused; ++i) {
    try {
      step();
    } catch (const nav2_core::PlannerException &) {
      refused = true;
    }
    ASSERT_FALSE(robotHitsObstacle(0.245, 0.19));
  }
  EXPECT_TRUE(refused);

  velocity_ = geometry_msgs::msg::Twist();
  auto path = line(robot_, {2.8, 2.4, 0.0}, 0.0);
  for (const auto & part : {line({2.8, 2.4, 0.0}, {3.2, 2.4, 0.0}, 0.0),
      line({3.2, 2.4, 0.0}, goal, 0.0)})
  {
    path.poses.insert(path.poses.end(), part.poses.begin() + 1, part.poses.end());
  }
  planner_->setPlan(path);
  driveAlongLine(goal);
}

TEST_P(EBandFollowTest, newPlanReplacesTheOldOne)
{
  createFollower(followParameters());
  moveRobot({1.0, 3.0, 0.0});
  planner_->setPlan(line(robot_, {5.0, 3.0, 0.0}, 0.0));
  for (int i = 0; i < 15; ++i) {
    ASSERT_NO_THROW(step());
  }
  const Pose start = robot_, goal{robot_.x + 2.0, 5.0, 0.0};
  planner_->setPlan(line(start, goal, 0.0));
  const double length = distanceTo(goal);
  for (int i = 0; i < 400 && distanceTo(goal) > 0.15; ++i) {
    ASSERT_NO_THROW(step());
    const double across = ((goal.x - start.x) * (robot_.y - start.y) -
      (goal.y - start.y) * (robot_.x - start.x)) / length;
    ASSERT_LT(std::fabs(across), 0.15) << "at " << robot_.x << ", " << robot_.y;
  }
  EXPECT_LE(distanceTo(goal), 0.15);
}

class EBandForceTest : public EBandTest
{
protected:
  // y of the band at x = 3 after one optimization, for a plan along y = plan_y below a wall at y = 4
  double optimizedY(const EBandConfig & config, double plan_y, double reference_y)
  {
    EBandPlanner band_planner;
    band_planner.initialize(node_, costmap_ros_);
    band_planner.setParameters(config);
    std::vector<Bubble> band;
    EXPECT_TRUE(band_planner.setPlan(line({1.0, plan_y, 0.0}, {5.0, plan_y, 0.0}, 0.0).poses));
    // only two poses, far away from the bubbles in between
    band_planner.setReferencePlan(toPath({{1.0, reference_y, 0.0}, {5.0, reference_y, 0.0}}).poses);
    EXPECT_TRUE(band_planner.optimizeBand(true));
    EXPECT_TRUE(band_planner.getBand(band));
    for (size_t i = 0; i + 1 < band.size(); ++i) {
      const auto & start = band[i].center.pose.position;
      const auto & end = band[i + 1].center.pose.position;
      if (start.x <= 3.0 && end.x > 3.0) {
        return start.y + (3.0 - start.x) / (end.x - start.x) * (end.y - start.y);
      }
    }
    ADD_FAILURE() << "band does not pass x = 3";
    return 0.0;
  }

  void createWall()
  {
    World world;
    world.cost_scaling_factor = 3.0;
    world.inflation_radius = 1.5;
    createCostmap(world);
    fill(0.0, 4.0, MAP_SIZE, MAP_SIZE, nav2_costmap_2d::LETHAL_OBSTACLE);
    inflate();
  }
};

TEST_F(EBandForceTest, pushStartsSteadilyAtTheClearance)
{
  createWall();
  EBandConfig config;
  config.eband_obstacle_clearance = 0.5;
  // 0.2 m of the distance to the wall is the radius of the robot
  EXPECT_DOUBLE_EQ(optimizedY(config, 3.2, 3.2), 3.2);
  double last_push = 0.0;
  // the costmap shows the distance with the accuracy of one cell
  for (const double distance : {0.42, 0.36, 0.3, 0.24}) {
    const double plan_y = 3.8 - distance;
    const double push = plan_y - optimizedY(config, plan_y, plan_y);
    EXPECT_GT(push, last_push) << "at " << distance;
    EXPECT_LT(push, last_push + 0.1) << "at " << distance;
    last_push = push;
  }

  // without a clearance the push is strong everywhere in the inflated area
  EXPECT_GT(3.2 - optimizedY(EBandConfig{}, 3.2, 3.2), 0.2);
}

TEST_F(EBandForceTest, bandIsPulledTowardsTheSegmentsOfThePlan)
{
  createWall();
  EBandConfig config;
  config.eband_obstacle_clearance = 0.3;
  EXPECT_DOUBLE_EQ(optimizedY(config, 3.0, 3.2), 3.0);
  config.eband_plan_force_gain = 2.0;
  EXPECT_NEAR(optimizedY(config, 3.0, 3.2), 3.2, 0.05);
  EXPECT_NEAR(optimizedY(config, 3.0, 2.8), 2.8, 0.05);
}

TEST_F(EBandForceTest, planGainAloneLeavesTheBandUnchanged)
{
  createWall();
  EBandConfig config;
  config.eband_plan_force_gain = 2.0;
  for (const double reference_y : {2.8, 3.2, 3.4}) {
    EXPECT_DOUBLE_EQ(
      optimizedY(config, 3.2, reference_y), optimizedY(EBandConfig{}, 3.2, reference_y))
      << "at " << reference_y;
  }
}

TEST_F(EBandForceTest, pullDoesNotWinCloseToAnObstacle)
{
  createWall();
  EBandConfig config;
  config.eband_obstacle_clearance = 0.3;
  config.eband_plan_force_gain = 2.0;
  const double y = optimizedY(config, 3.4, 3.55);
  EXPECT_GT(y, 3.4);
  EXPECT_LT(y, 3.7);
  // the plan touches the wall and the band is already close to it
  EXPECT_LT(optimizedY(config, 3.7, 3.8), 3.7);
  // no gain is high enough to change that
  config.eband_plan_force_gain = 100.0;
  EXPECT_LT(optimizedY(config, 3.7, 3.8), 3.7);
}

TEST_F(EBandForceTest, bandIsUnchangedByDefault)
{
  createWall();
  // recorded before the settings existed
  EXPECT_NEAR(optimizedY(EBandConfig{}, 3.2, 3.2), 1.85996, 1e-4);
  EXPECT_NEAR(optimizedY(EBandConfig{}, 3.5, 3.5), 1.95898, 1e-4);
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

// ---- footprint ----

TEST_P(EBandDriveTest, longRobotDoesNotDriveIntoWallWithItsFront)
{
  World world;
  world.footprint = LONG_FOOTPRINT;
  createPlanner(world, GetParam());
  fill(3.4, 0.0, 3.6, MAP_SIZE, nav2_costmap_2d::LETHAL_OBSTACLE);
  inflate();
  moveRobot({1.5, 3.0, 0.0});
  // the centre of the robot fits at the goal, its front does not
  planner_->setPlan(line(robot_, {3.0, 3.0, 0.0}, 0.0));
  EXPECT_TRUE(drivesUntilRefusal());
}

TEST_P(EBandDriveTest, longRobotDoesNotTurnItsCornerIntoPost)
{
  World world;
  world.footprint = LONG_FOOTPRINT;
  createPlanner(world, GetParam());
  // free at the current heading and at the heading of the plan, but not in between
  fill(2.42, 3.32, 2.48, 3.38, nav2_costmap_2d::LETHAL_OBSTACLE);
  inflate();
  moveRobot({2.0, 3.0, 0.0});
  planner_->setPlan(line(robot_, {2.0, 5.0, M_PI_2}, M_PI_2));
  EXPECT_TRUE(drivesUntilRefusal());
}

TEST_F(EBandTest, commandIsCheckedWithTheFootprintOnTheWay)
{
  World world;
  world.footprint = LONG_FOOTPRINT;
  createCostmap(world);
  // next to the front left corner of the robot, which does not touch it yet
  fill(2.42, 3.32, 2.48, 3.38, nav2_costmap_2d::LETHAL_OBSTACLE);
  inflate();
  EBandPlanner band_planner;
  band_planner.initialize(node_, costmap_ros_);
  band_planner.setParameters(EBandConfig{});
  const auto pose = toMsg({2.0, 3.0, 0.0}).pose;

  geometry_msgs::msg::Twist command;
  EXPECT_TRUE(band_planner.isCommandCollisionFree(pose, command, false));
  command.angular.z = 1.0;
  EXPECT_FALSE(band_planner.isCommandCollisionFree(pose, command, false));
  command.angular.z = -1.0;
  EXPECT_TRUE(band_planner.isCommandCollisionFree(pose, command, false));

  command.angular.z = 0.0;
  command.linear.y = 1.5;
  EXPECT_FALSE(band_planner.isCommandCollisionFree(pose, command, false));
  command.linear.y = -1.5;
  EXPECT_TRUE(band_planner.isCommandCollisionFree(pose, command, false));
}

class EBandPostTest : public EBandTest
{
protected:
  // is a command accepted next to a post, which the long robot at (3, 3) touches at a yaw between 1.0 and 1.2?
  bool commandIsFree(
    const std::vector<Pose> & plan, const geometry_msgs::msg::Twist & command,
    bool differential_drive, bool in_final_goal_turn)
  {
    World world;
    world.footprint = LONG_FOOTPRINT;
    createCostmap(world);
    fill(3.01, 3.51, 3.04, 3.54, nav2_costmap_2d::LETHAL_OBSTACLE);
    inflate();
    EBandPlanner band_planner;
    band_planner.initialize(node_, costmap_ros_);
    EBandConfig config;
    config.differential_drive = differential_drive;
    band_planner.setParameters(config);
    EXPECT_TRUE(band_planner.setPlan(toPath(plan).poses));
    const bool free = band_planner.isCommandCollisionFree(
      toMsg(plan.front()).pose, command, in_final_goal_turn);
    TearDown();
    return free;
  }
};

// the robot turns in place, either to the yaw of the goal or towards the next bubble
class EBandTurnTest : public EBandPostTest, public ::testing::WithParamInterface<bool>
{
protected:
  bool turnIsFree(double yaw, double target_yaw, double velocity)
  {
    const Pose robot{3.0, 3.0, yaw};
    const Pose target = GetParam() ? Pose{3.0, 3.0, target_yaw} :
      Pose{3.0 + 0.2 * cos(target_yaw), 3.0 + 0.2 * sin(target_yaw), 0.0};
    geometry_msgs::msg::Twist command;
    command.angular.z = velocity;
    return commandIsFree({robot, target}, command, true, GetParam());
  }
};

INSTANTIATE_TEST_SUITE_P(
  Turn, EBandTurnTest, ::testing::Bool(),
  [](const ::testing::TestParamInfo<bool> & info) {
    return info.param ? "ToGoalYaw" : "ToNextBubble";
  });

TEST_P(EBandTurnTest, postPastTheTargetHeadingDoesNotBlockTheTurn)
{
  EXPECT_TRUE(turnIsFree(0.8, 1.0, 1.0));
}

TEST_P(EBandTurnTest, postInsideTheTurnBlocksIt)
{
  EXPECT_FALSE(turnIsFree(0.8, 1.3, 1.0));
  // the target heading does not limit the check of the coming control period
  EXPECT_FALSE(turnIsFree(0.95, 1.0, 3.0));
}

TEST_F(EBandPostTest, holonomicTurnWithSmallTranslationIsChecked)
{
  // 1 cm away from the goal
  const Pose robot{3.0, 3.0, 0.8};
  Pose goal{3.0 + 0.01 * cos(0.8), 3.0 + 0.01 * sin(0.8), 1.3};
  geometry_msgs::msg::Twist command;
  command.linear.x = 0.1;
  command.angular.z = 1.0;
  EXPECT_FALSE(commandIsFree({robot, goal}, command, false, false));
  goal.yaw = 1.0;
  EXPECT_TRUE(commandIsFree({robot, goal}, command, false, false));
}

TEST_F(EBandPostTest, holonomicTurnFarFromTheGoalIsChecked)
{
  // the robot turns into the direction of travel, although the plan has another heading
  const Pose robot{3.0, 3.0, 0.8};
  const Pose goal{3.0 + 0.8 * cos(2.4), 3.0 + 0.8 * sin(2.4), 0.8};
  geometry_msgs::msg::Twist command;
  command.angular.z = 1.0;
  EXPECT_FALSE(commandIsFree({robot, goal}, command, false, false));
}

TEST_F(EBandTest, footprintPartlyOutsideOfTheCostmapIsChecked)
{
  World world;
  world.footprint = LONG_FOOTPRINT;
  createCostmap(world);
  // next to the left side of the robot, close to the corner which is still inside the costmap
  fill(0.72, 3.27, 0.78, 3.33, nav2_costmap_2d::LETHAL_OBSTACLE);
  fill(5.26, 3.27, 5.29, 3.33, nav2_costmap_2d::LETHAL_OBSTACLE);
  inflate();
  EBandPlanner band_planner;
  band_planner.initialize(node_, costmap_ros_);
  band_planner.setParameters(EBandConfig{});

  for (const double x : {0.35, 5.7}) {
    const auto pose = toMsg({x, 3.0, 0.0}).pose;
    geometry_msgs::msg::Twist command;
    command.linear.y = 1.5;
    EXPECT_FALSE(band_planner.isCommandCollisionFree(pose, command, false)) << "at " << x;
    command.linear.y = -1.5;
    EXPECT_TRUE(band_planner.isCommandCollisionFree(pose, command, false)) << "at " << x;
  }
}

TEST_P(EBandDriveTest, longRobotDoesNotPlanToGoalYawInCollision)
{
  World world;
  world.footprint = LONG_FOOTPRINT;
  createPlanner(world, GetParam());
  fill(0.0, 3.4, MAP_SIZE, 3.6, nav2_costmap_2d::LETHAL_OBSTACLE);
  inflate();
  moveRobot({2.0, 3.0, 0.0});
  planner_->setPlan(line(robot_, {4.0, 3.0, M_PI_2}, 0.0));
  EXPECT_THROW(compute(), nav2_core::PlannerException);
}

TEST_P(EBandDriveTest, longRobotPassesCorridorWithPlanWithoutHeadings)
{
  // NavFn leaves the heading of all poses but the last at zero
  World world;
  world.footprint = LONG_FOOTPRINT;
  createPlanner(world, GetParam());
  fill(0.0, 0.0, 2.55, MAP_SIZE, nav2_costmap_2d::LETHAL_OBSTACLE);
  fill(3.45, 0.0, MAP_SIZE, MAP_SIZE, nav2_costmap_2d::LETHAL_OBSTACLE);
  inflate();
  const Pose goal{3.0, 5.0, M_PI_2};
  moveRobot({3.0, 1.0, M_PI_2});
  planner_->setPlan(line(robot_, goal, 0.0));
  drivesTo(goal);
}

TEST_F(EBandTest, longHolonomicRobotMovesSidewaysToWall)
{
  World world;
  world.footprint = LONG_FOOTPRINT;
  createPlanner(world, false);
  fill(0.0, 3.7, MAP_SIZE, 3.9, nav2_costmap_2d::LETHAL_OBSTACLE);
  inflate();
  const Pose goal{3.0, 3.4, 0.0};
  moveRobot({3.0, 3.0, 0.0});
  planner_->setPlan(line(robot_, goal, 0.0));
  drivesTo(goal);
}

TEST_P(EBandDriveTest, commandIntoUnknownSpaceIsRefused)
{
  // only the front of the robot reaches the unknown space
  for (const bool allow_unknown : {false, true}) {
    World world;
    world.footprint = LONG_FOOTPRINT;
    world.track_unknown = true;
    createPlanner(world, GetParam(), {rclcpp::Parameter("eband.allow_unknown", allow_unknown)});
    fill(3.4, 0.0, MAP_SIZE, MAP_SIZE, nav2_costmap_2d::NO_INFORMATION);
    moveRobot({2.0, 3.0, 0.0});
    planner_->setPlan(line(robot_, {3.0, 3.0, 0.0}, 0.0));
    EXPECT_EQ(drivesUntilRefusal(), !allow_unknown);
    TearDown();
  }
}

TEST_P(EBandDriveTest, obstacleBehindUnknownSpaceIsSeen)
{
  World world;
  world.footprint = LONG_FOOTPRINT;
  world.track_unknown = true;
  createPlanner(world, GetParam(), {rclcpp::Parameter("eband.allow_unknown", true)});
  fill(3.4, 0.0, 3.6, MAP_SIZE, nav2_costmap_2d::LETHAL_OBSTACLE);
  inflate();
  fill(0.0, 3.1, MAP_SIZE, 3.3, nav2_costmap_2d::NO_INFORMATION);
  moveRobot({1.5, 3.0, 0.0});
  planner_->setPlan(line(robot_, {3.0, 3.0, 0.0}, 0.0));
  EXPECT_TRUE(drivesUntilRefusal());
}

TEST_P(EBandDriveTest, robotStopsAtTheEdgeOfTheCostmap)
{
  for (const bool track_unknown : {true, false}) {
    World world;
    world.footprint = LONG_FOOTPRINT;
    world.track_unknown = track_unknown;
    createPlanner(world, GetParam());
    moveRobot({5.0, 3.0, 0.0});
    planner_->setPlan(line(robot_, {5.8, 3.0, 0.0}, 0.0));
    EXPECT_EQ(drivesUntilRefusal(), track_unknown);
    if (track_unknown) {
      EXPECT_LE(robot_.x + 0.5, MAP_SIZE);
    }
    TearDown();
  }
}

TEST_F(EBandTest, holonomicRobotStartsSlowlyAfterRefusal)
{
  World world;
  world.footprint = LONG_FOOTPRINT;
  createPlanner(world, false);
  fill(3.0, 0.0, 3.2, MAP_SIZE, nav2_costmap_2d::LETHAL_OBSTACLE);
  inflate();
  moveRobot({2.44, 3.0, 0.0});
  planner_->setPlan(line(robot_, {2.6, 3.0, 0.0}, 0.0));
  for (int i = 0; i < 20; ++i) {
    EXPECT_THROW(compute(), nav2_core::PlannerException);
  }
  // the robot stood still all the time
  fill(0.0, 0.0, MAP_SIZE, MAP_SIZE, nav2_costmap_2d::FREE_SPACE);
  planner_->setPlan(line(robot_, {4.5, 3.0, 0.0}, 0.0));
  EXPECT_LE(compute().linear.x, 0.1 + 1e-6);
}

TEST_F(EBandTest, holonomicRobotStartsSlowlyAfterEveryRefusal)
{
  createPlanner(World{}, false);
  moveRobot({1.0, 3.0, 0.0});
  planner_->setPlan(line(robot_, {5.0, 3.0, 0.0}, 0.0));

  for (int i = 0; i < 10; ++i) {
    ASSERT_NO_THROW(step());
  }
  ASSERT_GT(velocity_.linear.x, 0.2);
  fill(
    robot_.x - 0.1, robot_.y - 0.1, robot_.x + 0.1, robot_.y + 0.1,
    nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_THROW(compute(), nav2_core::PlannerException);
  fill(0.0, 0.0, MAP_SIZE, MAP_SIZE, nav2_costmap_2d::FREE_SPACE);
  EXPECT_LE(compute().linear.x, 0.1 + 1e-6);

  for (int i = 0; i < 10; ++i) {
    ASSERT_NO_THROW(step());
  }
  ASSERT_GT(velocity_.linear.x, 0.2);
  EXPECT_THROW(planner_->setPlan(nav_msgs::msg::Path{}), nav2_core::PlannerException);
  // the previous plan is still valid
  ASSERT_NO_THROW(velocity_ = compute());
  EXPECT_LE(velocity_.linear.x, 0.1 + 1e-6);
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
