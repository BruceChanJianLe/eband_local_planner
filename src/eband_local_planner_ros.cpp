/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2010, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * Author: Christian Connette
 *********************************************************************/

#include <eband_local_planner/eband_local_planner_ros.hpp>

#include <algorithm>
#include <cmath>

#include <angles/angles.h>
#include <nav2_core/exceptions.hpp>
#include <nav2_costmap_2d/costmap_filters/filter_values.hpp>
#include <nav2_util/node_utils.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// pluginlib macros (defines, ...)
#include <pluginlib/class_list_macros.hpp>

namespace eband_local_planner{

  void EBandPlannerROS::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
  {
    auto node = parent.lock();
    if (!node) {
      // note: Humble's nav2_core only provides PlannerException (the split
      // controller exception hierarchy was introduced after Humble)
      throw nav2_core::PlannerException("Unable to lock node - EBandPlannerROS::configure failed!");
    }

    node_ = parent;
    name_ = name;
    tf_ = tf;
    costmap_ros_ = costmap_ros;
    logger_ = node->get_logger();
    clock_ = node->get_clock();

    // declare and read all parameters
    loadParameters(node);

    // advertise topics (adapted global plan and predicted local trajectory)
    g_plan_pub_ = node->create_publisher<nav_msgs::msg::Path>("eband/global_plan", 1);
    l_plan_pub_ = node->create_publisher<nav_msgs::msg::Path>("eband/local_plan", 1);

    // create the actual planner that we'll use. Pass name of plugin and pointer to local costmap to it.
    eband_ = std::make_shared<EBandPlanner>();
    eband_->initialize(node, costmap_ros_);

    // create the according controller
    eband_trj_ctrl_ = std::make_shared<EBandTrajectoryCtrl>();
    eband_trj_ctrl_->initialize(node, costmap_ros_);

    // create object for visualization
    eband_visual_ = std::make_shared<EBandVisualization>();
    eband_visual_->initialize(node, costmap_ros_);

    // pass visualization object to elastic band and to controller
    eband_->setVisualization(eband_visual_);
    eband_trj_ctrl_->setVisualization(eband_visual_);

    // pass parameters to the components
    distributeParameters();

    // subscribe to dynamic parameter updates (replaces the ROS1 dynamic_reconfigure server)
    dyn_params_handler_ = node->add_on_set_parameters_callback(
      std::bind(&EBandPlannerROS::dynamicParametersCallback, this, std::placeholders::_1));

    RCLCPP_DEBUG(logger_, "Elastic Band plugin configured.");
  }


  void EBandPlannerROS::loadParameters(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
  {
    using nav2_util::declare_parameter_if_not_declared;

    auto declare_and_get_double = [&](const std::string & param, double & value) {
      declare_parameter_if_not_declared(node, name_ + "." + param, rclcpp::ParameterValue(value));
      node->get_parameter(name_ + "." + param, value);
    };
    auto declare_and_get_int = [&](const std::string & param, int & value) {
      declare_parameter_if_not_declared(node, name_ + "." + param, rclcpp::ParameterValue(value));
      node->get_parameter(name_ + "." + param, value);
    };
    auto declare_and_get_bool = [&](const std::string & param, bool & value) {
      declare_parameter_if_not_declared(node, name_ + "." + param, rclcpp::ParameterValue(value));
      node->get_parameter(name_ + "." + param, value);
    };

    std::lock_guard<std::mutex> lock(config_mutex_);

    declare_and_get_double("xy_goal_tolerance", config_.xy_goal_tolerance);
    declare_and_get_double("yaw_goal_tolerance", config_.yaw_goal_tolerance);
    declare_and_get_double("max_vel_lin", config_.max_vel_lin);
    declare_and_get_double("max_vel_th", config_.max_vel_th);
    declare_and_get_double("min_vel_lin", config_.min_vel_lin);
    declare_and_get_double("min_vel_th", config_.min_vel_th);
    declare_and_get_double("min_in_place_vel_th", config_.min_in_place_vel_th);
    declare_and_get_double("in_place_trans_vel", config_.in_place_trans_vel);
    declare_and_get_double("k_prop", config_.k_prop);
    declare_and_get_double("k_damp", config_.k_damp);
    declare_and_get_double("ctrl_rate", config_.ctrl_rate);
    declare_and_get_double("max_acceleration", config_.max_acceleration);
    declare_and_get_double("virtual_mass", config_.virtual_mass);
    declare_and_get_double("max_translational_acceleration", config_.max_translational_acceleration);
    declare_and_get_double("max_rotational_acceleration", config_.max_rotational_acceleration);
    declare_and_get_double("rotation_correction_threshold", config_.rotation_correction_threshold);
    declare_and_get_bool("differential_drive", config_.differential_drive);
    declare_and_get_double("bubble_velocity_multiplier", config_.bubble_velocity_multiplier);
    declare_and_get_double("rotation_threshold_multiplier", config_.rotation_threshold_multiplier);
    declare_and_get_bool("disallow_hysteresis", config_.disallow_hysteresis);

    declare_and_get_double("eband_min_relative_overlap", config_.eband_min_relative_overlap);
    declare_and_get_double("eband_tiny_bubble_distance", config_.eband_tiny_bubble_distance);
    declare_and_get_double("eband_tiny_bubble_expansion", config_.eband_tiny_bubble_expansion);
    declare_and_get_double("eband_internal_force_gain", config_.eband_internal_force_gain);
    declare_and_get_double("eband_external_force_gain", config_.eband_external_force_gain);
    declare_and_get_double("eband_obstacle_clearance", config_.eband_obstacle_clearance);
    declare_and_get_double("eband_plan_force_gain", config_.eband_plan_force_gain);
    declare_and_get_int("num_iterations_eband_optimization", config_.num_iterations_eband_optimization);
    declare_and_get_int("eband_equilibrium_approx_max_recursion_depth", config_.eband_equilibrium_approx_max_recursion_depth);
    declare_and_get_double("eband_equilibrium_relative_overshoot", config_.eband_equilibrium_relative_overshoot);
    declare_and_get_double("eband_significant_force_lower_bound", config_.eband_significant_force_lower_bound);
    declare_and_get_double("costmap_weight", config_.costmap_weight);
    declare_and_get_bool("allow_unknown", config_.allow_unknown);

    declare_and_get_double("marker_lifetime", config_.marker_lifetime);

    // setPlan-side parameters (not distributed to the eband components)
    declare_and_get_int("min_plan_poses", min_plan_poses_);

    // remember the configured velocity bounds for setSpeedLimit
    base_max_vel_lin_ = config_.max_vel_lin;
    base_max_vel_th_ = config_.max_vel_th;
  }


  void EBandPlannerROS::distributeParameters()
  {
    EBandConfig config;
    {
      std::lock_guard<std::mutex> lock(config_mutex_);
      config = config_;
    }

    if (eband_)
      eband_->setParameters(config);
    if (eband_trj_ctrl_)
      eband_trj_ctrl_->setParameters(config);
    if (eband_visual_)
      eband_visual_->setParameters(config);
  }


  rcl_interfaces::msg::SetParametersResult EBandPlannerROS::dynamicParametersCallback(
    std::vector<rclcpp::Parameter> parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    {
      std::lock_guard<std::mutex> lock(config_mutex_);

      for (const auto & parameter : parameters) {
        const std::string & full_name = parameter.get_name();
        if (full_name.find(name_ + ".") != 0) {
          continue;
        }
        const std::string param = full_name.substr(name_.size() + 1);

        if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
          const double value = parameter.as_double();
          if (param == "xy_goal_tolerance") config_.xy_goal_tolerance = value;
          else if (param == "yaw_goal_tolerance") config_.yaw_goal_tolerance = value;
          else if (param == "max_vel_lin") { config_.max_vel_lin = value; base_max_vel_lin_ = value; }
          else if (param == "max_vel_th") { config_.max_vel_th = value; base_max_vel_th_ = value; }
          else if (param == "min_vel_lin") config_.min_vel_lin = value;
          else if (param == "min_vel_th") config_.min_vel_th = value;
          else if (param == "min_in_place_vel_th") config_.min_in_place_vel_th = value;
          else if (param == "in_place_trans_vel") config_.in_place_trans_vel = value;
          else if (param == "k_prop") config_.k_prop = value;
          else if (param == "k_damp") config_.k_damp = value;
          else if (param == "ctrl_rate") config_.ctrl_rate = value;
          else if (param == "max_acceleration") config_.max_acceleration = value;
          else if (param == "virtual_mass") config_.virtual_mass = value;
          else if (param == "max_translational_acceleration") config_.max_translational_acceleration = value;
          else if (param == "max_rotational_acceleration") config_.max_rotational_acceleration = value;
          else if (param == "rotation_correction_threshold") config_.rotation_correction_threshold = value;
          else if (param == "bubble_velocity_multiplier") config_.bubble_velocity_multiplier = value;
          else if (param == "rotation_threshold_multiplier") config_.rotation_threshold_multiplier = value;
          else if (param == "eband_min_relative_overlap") config_.eband_min_relative_overlap = value;
          else if (param == "eband_tiny_bubble_distance") config_.eband_tiny_bubble_distance = value;
          else if (param == "eband_tiny_bubble_expansion") config_.eband_tiny_bubble_expansion = value;
          else if (param == "eband_internal_force_gain") config_.eband_internal_force_gain = value;
          else if (param == "eband_external_force_gain") config_.eband_external_force_gain = value;
          else if (param == "eband_obstacle_clearance") config_.eband_obstacle_clearance = value;
          else if (param == "eband_plan_force_gain") config_.eband_plan_force_gain = value;
          else if (param == "eband_equilibrium_relative_overshoot") config_.eband_equilibrium_relative_overshoot = value;
          else if (param == "eband_significant_force_lower_bound") config_.eband_significant_force_lower_bound = value;
          else if (param == "costmap_weight") config_.costmap_weight = value;
          else if (param == "marker_lifetime") config_.marker_lifetime = value;
        } else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
          const int value = parameter.as_int();
          if (param == "num_iterations_eband_optimization") config_.num_iterations_eband_optimization = value;
          else if (param == "eband_equilibrium_approx_max_recursion_depth") config_.eband_equilibrium_approx_max_recursion_depth = value;
          else if (param == "min_plan_poses") min_plan_poses_ = value;
        } else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
          const bool value = parameter.as_bool();
          if (param == "differential_drive") config_.differential_drive = value;
          else if (param == "disallow_hysteresis") config_.disallow_hysteresis = value;
          else if (param == "allow_unknown") config_.allow_unknown = value;
        }
      }
    }

    distributeParameters();

    return result;
  }


  void EBandPlannerROS::activate()
  {
    g_plan_pub_->on_activate();
    l_plan_pub_->on_activate();
    eband_visual_->activate();
  }


  void EBandPlannerROS::deactivate()
  {
    g_plan_pub_->on_deactivate();
    l_plan_pub_->on_deactivate();
    eband_visual_->deactivate();
  }


  void EBandPlannerROS::cleanup()
  {
    dyn_params_handler_.reset();
    g_plan_pub_.reset();
    l_plan_pub_.reset();
    eband_.reset();
    eband_trj_ctrl_.reset();
    eband_visual_.reset();
  }


  void EBandPlannerROS::publishPlan(const std::vector<geometry_msgs::msg::PoseStamped> & plan,
    const rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr & pub)
  {
    if (plan.empty() || !pub || !pub->is_activated()) {
      return;
    }

    nav_msgs::msg::Path path_msg;
    path_msg.header = plan.front().header;
    path_msg.poses = plan;
    pub->publish(path_msg);
  }


  bool EBandPlannerROS::getRobotPoseInFrame(const std::string & frame,
    geometry_msgs::msg::PoseStamped & pose)
  {
    geometry_msgs::msg::PoseStamped robot_pose;
    if (!costmap_ros_->getRobotPose(robot_pose)) {
      return false;
    }

    if (robot_pose.header.frame_id == frame) {
      pose = robot_pose;
      return true;
    }

    try {
      pose = tf_->transform(robot_pose, frame, tf2::durationFromSec(0.5));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(logger_, "Could not transform the robot pose from %s to %s: %s",
        robot_pose.header.frame_id.c_str(), frame.c_str(), ex.what());
      return false;
    }
    return true;
  }


  void EBandPlannerROS::interpolateShortPlan(int min_poses)
  {
    if (min_poses < 2) {
      // a single-pose plan gives the optimizer no band at all - always interpolate a real segment
      RCLCPP_WARN_ONCE(logger_, "min_plan_poses %d is below 2 - clamping to 2", min_poses);
      min_poses = 2;
    }

    if (static_cast<int>(global_plan_.size()) >= min_poses) {
      return;
    }

    const size_t received_poses = global_plan_.size();
    if (received_poses == 1) {
      const geometry_msgs::msg::PoseStamped goal = global_plan_.back();
      geometry_msgs::msg::PoseStamped start;
      if (!getRobotPoseInFrame(goal.header.frame_id, start)) {
        // Fall back to the previous stopgap: pad the plan with a duplicate so eband still gets the
        // two frames it needs to build a (zero-length) band, rather than failing the whole goal.
        RCLCPP_WARN(logger_,
          "Plan has only one pose but the robot pose is unavailable - padding with a duplicate "
          "pose instead of interpolating");
        global_plan_.push_back(goal);
        return;
      }
      // stamp the robot pose with the goal's frame so transformGlobalPlan can look it up
      start.header = goal.header;
      global_plan_.insert(global_plan_.begin(), start);
    }

    // A short plan can still span a long distance (some global planners return just start and
    // goal), and transformGlobalPlan cuts the plan down to the local moving window - poses
    // spaced wider than that window would leave a single-pose window, which the eband optimizer
    // rejects. So bound the spacing on every segment by the window size.
    const double window_radius = std::max(
      costmap_ros_->getCostmap()->getSizeInMetersX(),
      costmap_ros_->getCostmap()->getSizeInMetersY()) / 2.0;
    std::vector<double> lengths;  // of the segments between the poses of the plan
    std::vector<int> steps;  // number of parts each segment is divided into
    int total_steps = 0;
    double plan_length = 0.0;
    for (size_t i = 0; i + 1 < global_plan_.size(); ++i) {
      const auto & from = global_plan_[i].pose.position;
      const auto & to = global_plan_[i + 1].pose.position;
      lengths.push_back(std::hypot(to.x - from.x, to.y - from.y));
      steps.push_back(1);
      if (window_radius > 1e-6) {
        // half the window radius keeps at least a couple of poses inside the window at all times
        steps.back() = std::max(1,
          static_cast<int>(std::ceil(lengths.back() / (0.5 * window_radius))));
      }
      total_steps += steps.back();
      plan_length += lengths.back();
    }

    // Interpolate over at least min_poses steps, i.e. min_poses + 1 poses including both
    // endpoints. Always divide the segment with the widest spacing further.
    for (; total_steps < min_poses; ++total_steps) {
      size_t widest = 0;
      for (size_t i = 1; i < steps.size(); ++i) {
        if (lengths[i] / steps[i] > lengths[widest] / steps[widest]) {
          widest = i;
        }
      }
      ++steps[widest];
    }

    std::vector<geometry_msgs::msg::PoseStamped> interpolated;
    interpolated.reserve(total_steps + 1);
    for (size_t i = 0; i < steps.size(); ++i) {
      const auto & from = global_plan_[i];
      const auto & to = global_plan_[i + 1];
      const double from_yaw = tf2::getYaw(from.pose.orientation);
      // shortest angular path - a naive linear interpolation of the yaw values would take the
      // long way round whenever the two straddle +-pi
      const double diff_yaw =
        angles::shortest_angular_distance(from_yaw, tf2::getYaw(to.pose.orientation));

      // the poses of the plan stay exactly as they are - no quaternion round trip
      interpolated.push_back(from);
      for (int step = 1; step < steps[i]; ++step) {
        const double ratio = static_cast<double>(step) / static_cast<double>(steps[i]);

        geometry_msgs::msg::Pose2D pose2D;
        pose2D.x = from.pose.position.x + ratio * (to.pose.position.x - from.pose.position.x);
        pose2D.y = from.pose.position.y + ratio * (to.pose.position.y - from.pose.position.y);
        pose2D.theta = angles::normalize_angle(from_yaw + ratio * diff_yaw);

        geometry_msgs::msg::PoseStamped pose;
        pose.header = to.header;
        Pose2DToPose(pose.pose, pose2D);
        interpolated.push_back(pose);
      }
    }
    interpolated.push_back(global_plan_.back());

    // the length is logged so it is possible to see at what range
    // planner_server starts returning too few poses to build a band from
    RCLCPP_INFO(logger_,
      "Plan had only %zu pose(s) - interpolated to %zu poses (length %.3f m)",
      received_poses, interpolated.size(), plan_length);
    global_plan_ = interpolated;
  }


  // set global plan to wrapper and pass it to eband
  void EBandPlannerROS::setPlan(const nav_msgs::msg::Path & path)
  {
    const std::vector<geometry_msgs::msg::PoseStamped> previous_plan = global_plan_;
    try {
      acceptPlan(path);
    } catch (...) {
      global_plan_ = previous_plan;
      eband_trj_ctrl_->resetVelocity();
      throw;
    }
  }


  void EBandPlannerROS::acceptPlan(const nav_msgs::msg::Path & path)
  {
    //reset the global plan
    global_plan_ = path.poses;

    if (global_plan_.empty()) {
      throw nav2_core::PlannerException("Received an empty plan");
    }

    // Defensive: transformGlobalPlan uses global_plan_[0].header.frame_id as the
    // source frame for its tf2 lookup, so an empty per-pose frame_id would throw.
    // Nav2's stock planners (NavFn, Smac) do stamp every pose, but some upstream
    // sources (certain planners, path-editing BT nodes, externally published
    // paths) only fill the Path header; backfill from it so the lookup is safe.
    for (auto & pose : global_plan_) {
      if (pose.header.frame_id.empty()) {
        pose.header.frame_id = path.header.frame_id;
      }
    }

    // snapshot the setPlan-side parameters (they can be changed at runtime)
    int min_plan_poses;
    {
      std::lock_guard<std::mutex> lock(config_mutex_);
      min_plan_poses = min_plan_poses_;
    }

    // interpolateShortPlan operates on global_plan_, not transformed_plan_:
    // computeVelocityCommands re-runs transformGlobalPlan on every control cycle, so anything
    // written to transformed_plan_ here would be overwritten on the very next tick.
    interpolateShortPlan(min_plan_poses);

    // transform global plan to the map frame we are working in
    // this also cuts the plan off (reduces it to local window)
    std::vector<int> start_end_counts (2, (int) global_plan_.size()); // counts from the end() of the plan
    if(!eband_local_planner::transformGlobalPlan(*tf_, global_plan_, *costmap_ros_, costmap_ros_->getGlobalFrameID(), transformed_plan_, start_end_counts))
    {
      // if plan could not be tranformed abort control and local planning
      throw nav2_core::PlannerException("Could not transform the global plan to the frame of the controller");
    }

    // also check if there really is a plan
    if(transformed_plan_.empty())
    {
      // if global plan passed in is empty... we won't do anything
      throw nav2_core::PlannerException("Transformed plan is empty. Aborting local planner!");
    }

    // A single-pose plan means the global planner considers the robot to be at
    // the goal already: once the robot is inside the goal cell it returns just
    // that cell. The band optimizer needs at least two poses, and failing here
    // aborts the ENTIRE navigation action from inside the goal tolerance --
    // controller_server propagates the exception before the goal checker gets
    // to run, so a navigation that actually succeeded is reported as failed
    // ("Attempt to pass empty path to optimization. Valid path needs to have
    // at least 2 Frames. This one has 1."). Prepending the robot's current
    // pose makes the band valid and still lets the trajectory controller
    // perform the final in-place rotation onto the goal yaw.
    if (transformed_plan_.size() < 2) {
      geometry_msgs::msg::PoseStamped robot_pose;
      if (!costmap_ros_->getRobotPose(robot_pose)) {
        // keeping the previous band would silently ignore a new goal
        throw nav2_core::PlannerException(
          "Plan reduced to a single pose and the robot pose is unavailable");
      }
      robot_pose.header.frame_id = costmap_ros_->getGlobalFrameID();
      robot_pose.header.stamp = transformed_plan_.front().header.stamp;
      transformed_plan_.insert(transformed_plan_.begin(), robot_pose);
      RCLCPP_DEBUG(logger_,
        "Plan reduced to the goal pose only; prepended the robot pose so the "
        "elastic band stays valid at goal");
    }

    // follow the inflation layer - before the costmap is locked
    eband_->updateInflationParameters();

    // lock the costmap while the band is (re)built from it
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(
      *(costmap_ros_->getCostmap()->getMutex()));

    // set plan - as this is fresh from the global planner robot pose should be identical to start frame
    if(!eband_->setPlan(transformed_plan_))
    {
      // We've had some difficulty where the global planner keeps returning a valid path that runs through an obstacle
      // in the local costmap. See issue #5. Here we clear the local costmap and try one more time.
      const bool retry = !eband_->isUnknownBlocked();
      if (retry) {
        costmap_ros_->resetLayers();
      }
      if (!retry || !eband_->setPlan(transformed_plan_)) {
        throw nav2_core::PlannerException("Setting plan to Elastic Band method failed!");
      }
    }
    RCLCPP_DEBUG(logger_, "Global plan set to elastic band for optimization");

    // plan transformed and set to elastic band successfully - set counters to global variable
    plan_start_end_counter_ = start_end_counts;

    // let eband refine the plan before starting continuous operation (to smooth sampling based plans)
    eband_->optimizeBand(plan_start_end_counter_.at(1) <= 1);

    costmap_lock.unlock();

    // display result
    std::vector<eband_local_planner::Bubble> current_band;
    if(eband_->getBand(current_band))
      eband_visual_->publishBand("bubbles", current_band);

    // set goal as not reached
    goal_reached_ = false;
  }


  geometry_msgs::msg::TwistStamped EBandPlannerROS::computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker)
  {
    (void) goal_checker;  // eband has its own internal goal handling for the final in-place rotation

    try {
      return calculateCommand(pose, velocity);
    } catch (...) {
      // the robot will be stopped - do not go on accelerating from the last command
      eband_trj_ctrl_->resetVelocity();
      throw;
    }
  }


  geometry_msgs::msg::TwistStamped EBandPlannerROS::calculateCommand(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity)
  {
    geometry_msgs::msg::TwistStamped cmd_vel;
    cmd_vel.header.stamp = clock_->now();
    cmd_vel.header.frame_id = costmap_ros_->getBaseFrameID();

    // make sure the robot pose is in the frame the elastic band works in
    geometry_msgs::msg::PoseStamped global_pose = pose;
    if (pose.header.frame_id != costmap_ros_->getGlobalFrameID()) {
      try {
        global_pose = tf_->transform(pose, costmap_ros_->getGlobalFrameID(),
          tf2::durationFromSec(0.5));
      } catch (tf2::TransformException & ex) {
        throw nav2_core::PlannerException(
          std::string("Could not transform the robot pose to the frame of the controller: ") + ex.what());
      }
    }

    // convert robot pose to frame in plan and set position in band at which to append
    std::vector<geometry_msgs::msg::PoseStamped> tmp_plan;
    tmp_plan.assign(1, global_pose);
    eband_local_planner::AddAtPosition add_frames_at = add_front;

    // follow the inflation layer - before the costmap is locked
    eband_->updateInflationParameters();

    // lock the costmap during band optimization - the nav2 costmap is updated concurrently
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(
      *(costmap_ros_->getCostmap()->getMutex()));

    // set it to elastic band and let eband connect it
    if(!eband_->addFrames(tmp_plan, add_frames_at))
    {
      throw nav2_core::PlannerException("Could not connect robot pose to existing elastic band.");
    }

    // get additional path-frames which are now in moving window
    RCLCPP_DEBUG(logger_, "Checking for new path frames in moving window");
    std::vector<int> plan_start_end_counter = plan_start_end_counter_;
    std::vector<geometry_msgs::msg::PoseStamped> append_transformed_plan;
    // transform global plan to the map frame we are working in - careful this also cuts the plan off (reduces it to local window)
    if(!eband_local_planner::transformGlobalPlan(*tf_, global_plan_, *costmap_ros_, costmap_ros_->getGlobalFrameID(), transformed_plan_, plan_start_end_counter))
    {
      // if plan could not be tranformed abort control and local planning
      throw nav2_core::PlannerException("Could not transform the global plan to the frame of the controller");
    }

    // also check if there really is a plan
    if(transformed_plan_.empty())
    {
      // if global plan passed in is empty... we won't do anything
      throw nav2_core::PlannerException("Transformed plan is empty. Aborting local planner!");
    }

    // the band is pulled towards the plan as it is now seen in the frame of the costmap
    eband_->setReferencePlan(transformed_plan_);

    RCLCPP_DEBUG(logger_, "Retrieved start-end-counts are: (%d, %d)", plan_start_end_counter.at(0), plan_start_end_counter.at(1));
    RCLCPP_DEBUG(logger_, "Current start-end-counts are: (%d, %d)", plan_start_end_counter_.at(0), plan_start_end_counter_.at(1));

    // identify new frames - if there are any
    append_transformed_plan.clear();
    // did last transformed plan end futher away from end of complete plan than this transformed plan?
    if(plan_start_end_counter_.at(1) > plan_start_end_counter.at(1)) // counting from the back (as start might be pruned)
    {
      // new frames in moving window
      if(plan_start_end_counter_.at(1) > plan_start_end_counter.at(0)) // counting from the back (as start might be pruned)
      {
        // append everything
        append_transformed_plan = transformed_plan_;
      }
      else
      {
        // append only the new portion of the plan
        int discarded_frames = plan_start_end_counter.at(0) - plan_start_end_counter_.at(1);
        assert(transformed_plan_.begin() + discarded_frames + 1 >= transformed_plan_.begin());
        assert(transformed_plan_.begin() + discarded_frames + 1 < transformed_plan_.end());
        append_transformed_plan.assign(transformed_plan_.begin() + discarded_frames + 1, transformed_plan_.end());
      }

      // set it to elastic band and let eband connect it
      RCLCPP_DEBUG(logger_, "Adding %d new frames to current band", (int) append_transformed_plan.size());
      if(eband_->addFrames(append_transformed_plan, add_back))
      {
        // appended frames succesfully to global plan - set new start-end counts
        RCLCPP_DEBUG(logger_, "Sucessfully added frames to band");
        plan_start_end_counter_ = plan_start_end_counter;
      }
      else {
        throw nav2_core::PlannerException("Failed to add frames to existing band");
      }
    }
    else
      RCLCPP_DEBUG(logger_, "Nothing to add");

    // update Elastic Band (react on obstacle from costmap, ...)
    RCLCPP_DEBUG(logger_, "Calling optimization method for elastic band");
    std::vector<eband_local_planner::Bubble> current_band;
    if(!eband_->optimizeBand(plan_start_end_counter_.at(1) <= 1))
    {
      // display current band
      if(eband_->getBand(current_band))
        eband_visual_->publishBand("bubbles", current_band);
      throw nav2_core::PlannerException("Optimization failed - Band invalid - No controls available");
    }

    costmap_lock.unlock();

    // get current Elastic Band and
    eband_->getBand(current_band);
    // set it to the controller
    if(!eband_trj_ctrl_->setBand(current_band))
    {
      throw nav2_core::PlannerException("Failed to set current band to Trajectory Controller");
    }

    // set current velocity (handed in by the controller server) to controller
    if(!eband_trj_ctrl_->setVelocity(velocity))
    {
      throw nav2_core::PlannerException("Failed to set current velocity to Trajectory Controller");
    }

    // get resulting commands from the controller
    geometry_msgs::msg::Twist cmd_twist;
    if(!eband_trj_ctrl_->getTwist(cmd_twist, goal_reached_))
    {
      throw nav2_core::PlannerException("Failed to calculate Twist from band in Trajectory Controller");
    }

    // never send a command which moves the robot into an obstacle - it does not follow the band exactly
    costmap_lock.lock();
    const bool collision_free = eband_->isCommandCollisionFree(global_pose.pose, cmd_twist,
      eband_trj_ctrl_->isInFinalGoalTurn());
    costmap_lock.unlock();
    if(!collision_free)
    {
      throw nav2_core::PlannerException("Velocity command would move the robot into an obstacle");
    }

    // set retrieved commands to reference variable
    RCLCPP_DEBUG(logger_, "Retrieving velocity command: (%f, %f, %f)", cmd_twist.linear.x, cmd_twist.linear.y, cmd_twist.angular.z);
    cmd_vel.twist = cmd_twist;

    // publish plans
    std::vector<geometry_msgs::msg::PoseStamped> refined_plan;
    if(eband_->getPlan(refined_plan))
      publishPlan(refined_plan, g_plan_pub_);
    publishPlan(transformed_plan_, l_plan_pub_);

    // display current band
    if(eband_->getBand(current_band))
      eband_visual_->publishBand("bubbles", current_band);

    return cmd_vel;
  }


  void EBandPlannerROS::setSpeedLimit(const double & speed_limit, const bool & percentage)
  {
    {
      std::lock_guard<std::mutex> lock(config_mutex_);

      if (speed_limit == nav2_costmap_2d::NO_SPEED_LIMIT) {
        // restore the configured maximum velocities
        config_.max_vel_lin = base_max_vel_lin_;
        config_.max_vel_th = base_max_vel_th_;
      } else if (percentage) {
        // speed limit is expressed in % from maximum robot speed
        config_.max_vel_lin = base_max_vel_lin_ * speed_limit / 100.0;
        config_.max_vel_th = base_max_vel_th_ * speed_limit / 100.0;
      } else {
        // speed limit is expressed in absolute value (m/s) - scale the
        // rotational limit proportionally to keep the turning behavior
        config_.max_vel_lin = std::min(base_max_vel_lin_, speed_limit);
        config_.max_vel_th = base_max_vel_th_ * config_.max_vel_lin / base_max_vel_lin_;
      }
    }

    distributeParameters();
  }

}  // namespace eband_local_planner


// register this planner as a nav2_core::Controller plugin
PLUGINLIB_EXPORT_CLASS(eband_local_planner::EBandPlannerROS, nav2_core::Controller)
