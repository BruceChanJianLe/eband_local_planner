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

#ifndef EBAND_LOCAL_PLANNER__EBAND_LOCAL_PLANNER_ROS_HPP_
#define EBAND_LOCAL_PLANNER__EBAND_LOCAL_PLANNER_ROS_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

// abstract class from which our plugin inherits
#include <nav2_core/controller.hpp>
#include <nav2_core/goal_checker.hpp>

// classes which are part of this package
#include <eband_local_planner/conversions_and_types.hpp>
#include <eband_local_planner/eband_local_planner.hpp>
#include <eband_local_planner/eband_trajectory_controller.hpp>
#include <eband_local_planner/eband_visualization.hpp>

// msgs
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>

// transforms
#include <tf2_ros/buffer.h>

// costmap
#include <nav2_costmap_2d/costmap_2d_ros.hpp>

namespace eband_local_planner{

  /**
   * @class EBandPlannerROS
   * @brief Plugin to the nav2 controller server. Implements a wrapper for the Elastic Band Method
   */
  class EBandPlannerROS : public nav2_core::Controller
  {

    public:
      /**
       * @brief Default constructor
       */
      EBandPlannerROS() = default;

      /**
       * @brief Destructor
       */
      ~EBandPlannerROS() override = default;

      /**
       * @brief Configures the controller plugin - reads parameters and instantiates eband objects
       * @param parent the lifecycle node (controller server)
       * @param name the name of this plugin instance
       * @param tf tf buffer
       * @param costmap_ros the (local) costmap
       */
      void configure(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
        std::string name,
        std::shared_ptr<tf2_ros::Buffer> tf,
        std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

      /**
       * @brief Cleans up resources
       */
      void cleanup() override;

      /**
       * @brief Activates the lifecycle publishers
       */
      void activate() override;

      /**
       * @brief Deactivates the lifecycle publishers
       */
      void deactivate() override;

      /**
       * @brief Set the plan that the controller is following; transforms it and passes it to the elastic band
       * @param path the global plan
       */
      void setPlan(const nav_msgs::msg::Path & path) override;

      /**
       * @brief Given the current position and velocity of the robot, compute velocity commands
       * @param pose current robot pose (in the costmap global frame)
       * @param velocity current robot velocity (in the base frame)
       * @param goal_checker goal checker of the current navigation task (unused - eband has internal goal logic)
       * @return the velocity command
       */
      geometry_msgs::msg::TwistStamped computeVelocityCommands(
        const geometry_msgs::msg::PoseStamped & pose,
        const geometry_msgs::msg::Twist & velocity,
        nav2_core::GoalChecker * goal_checker) override;

      /**
       * @brief Limits the maximum linear speed of the robot
       * @param speed_limit expressed in absolute value (in m/s) or in percentage from maximum robot speed
       * @param percentage setting speed limit in percentage if true or in absolute values in false case
       */
      void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

    private:

      /**
       * @brief Does the work of setPlan(), which restores the previous global plan if this throws
       * @param path the global plan
       */
      void acceptPlan(const nav_msgs::msg::Path & path);

      /**
       * @brief Does the work of computeVelocityCommands(), which resets the controller if this throws
       * @param pose current robot pose
       * @param velocity current robot velocity (in the base frame)
       * @return the velocity command
       */
      geometry_msgs::msg::TwistStamped calculateCommand(
        const geometry_msgs::msg::PoseStamped & pose,
        const geometry_msgs::msg::Twist & velocity);

      /**
       * @brief Callback executed when a parameter of this plugin is changed at runtime
       * @param parameters list of changed parameters
       * @return result of the parameter update
       */
      rcl_interfaces::msg::SetParametersResult dynamicParametersCallback(
        std::vector<rclcpp::Parameter> parameters);

      /**
       * @brief Declares (with defaults) and reads all plugin parameters into config_
       */
      void loadParameters(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node);

      /**
       * @brief Pushes the current config to the eband planner, controller and visualization
       */
      void distributeParameters();

      /**
       * @brief Publishes a plan as a nav_msgs::msg::Path
       */
      void publishPlan(const std::vector<geometry_msgs::msg::PoseStamped> & plan,
        const rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr & pub);

      /**
       * @brief Adds poses between the poses of a too-short global_plan_, so the optimizer gets a
       * real band. The poses of the plan stay as they are, so it keeps its corners. A plan with
       * only the goal becomes a line from the robot pose to the goal. Position is interpolated
       * linearly, yaw along the shortest angular path.
       * Operates on global_plan_ so the change survives the per-cycle re-transform.
       * @param min_poses minimum number of poses to hand to the optimizer
       */
      void interpolateShortPlan(int min_poses);

      /**
       * @brief Looks up the current robot pose, expressed in the requested frame
       * @param frame target frame
       * @param pose the robot pose in that frame
       * @return true on success, false if the pose or the transform is unavailable
       */
      bool getRobotPoseInFrame(const std::string & frame, geometry_msgs::msg::PoseStamped & pose);

      // node, external objects
      rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
      std::string name_;
      std::shared_ptr<tf2_ros::Buffer> tf_;
      std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;

      // logging & time
      rclcpp::Logger logger_{rclcpp::get_logger("eband_local_planner")};
      rclcpp::Clock::SharedPtr clock_;

      // parameters
      EBandConfig config_;
      double base_max_vel_lin_{0.75}; ///<@brief configured max velocities - kept pristine for setSpeedLimit
      double base_max_vel_th_{1.0};
      // setPlan-side parameters - not distributed to the eband components, but read under
      // config_mutex_ as they can be changed at runtime like every other parameter
      int min_plan_poses_{5}; ///<@brief plans with fewer poses than this are filled up by interpolation
      std::mutex config_mutex_;
      rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr dyn_params_handler_;

      // Topics & Services
      rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr g_plan_pub_; ///<@brief publishes the refined (elastic band) plan
      rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr l_plan_pub_; ///<@brief publishes the transformed local plan window

      // data
      std::vector<geometry_msgs::msg::PoseStamped> global_plan_; ///<@brief stores the global plan (in its original frame)
      std::vector<geometry_msgs::msg::PoseStamped> transformed_plan_; ///<@brief stores the global plan, transformed into and cut to the local moving window
      std::vector<int> plan_start_end_counter_; ///<@brief stores which part of the global plan is in the moving window (counted from the end)

      // pointer to the actual eband components
      std::shared_ptr<EBandPlanner> eband_;
      std::shared_ptr<EBandTrajectoryCtrl> eband_trj_ctrl_;
      std::shared_ptr<EBandVisualization> eband_visual_;

      // flags
      bool goal_reached_{false};

  };
}  // namespace eband_local_planner
#endif  // EBAND_LOCAL_PLANNER__EBAND_LOCAL_PLANNER_ROS_HPP_
