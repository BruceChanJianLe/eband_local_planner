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

#ifndef EBAND_LOCAL_PLANNER__EBAND_TRAJECTORY_CONTROLLER_HPP_
#define EBAND_LOCAL_PLANNER__EBAND_TRAJECTORY_CONTROLLER_HPP_

#include <cassert>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

// classes which are part of this package
#include <eband_local_planner/conversions_and_types.hpp>
#include <eband_local_planner/eband_visualization.hpp>

// geometry_msg
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include <geometry_msgs/msg/twist.hpp>

// nav_msgs
#include <nav_msgs/msg/odometry.hpp>

// geometry
#include <angles/angles.h>

namespace eband_local_planner{

  /**
   * @class EBandTrajectoryCtrl
   * @brief Converts an optimized elastic band into a velocity command
   */
  class EBandTrajectoryCtrl{

    public:

      /**
       * @brief Default constructor
       */
      EBandTrajectoryCtrl();

      /**
       * @brief  Destructor
       */
      ~EBandTrajectoryCtrl();

      /**
       * @brief Initializes the trajectory controller by accesing costmap and loading parameters
       * @param node the lifecycle node (used for logging and clock)
       * @param costmap_ros The cost map to use for assigning costs to trajectories
       */
      void initialize(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
          std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros);


      /**
       * @brief Reconfigures the parameters of the controller
       * @param config The new configuration
       */
      void setParameters(const EBandConfig& config);

      /**
       * @brief passes a reference to the eband visualization object which can be used to visualize the band optimization
       * @param pointer to visualization object
       */
      void setVisualization(std::shared_ptr<EBandVisualization> target_visual);

      /**
       * @brief This sets the elastic_band to the trajectory controller
       * @param reference via which the band is passed
       */
      bool setBand(const std::vector<Bubble>& elastic_band);

      /**
       * @brief This sets the current robot velocity (in the base frame)
       * @param reference via which the velocity is passed
       */
      bool setVelocity(const geometry_msgs::msg::Twist& velocity);

      /**
       * @brief Forgets the last command, as the robot was stopped instead of executing it
       */
      void resetVelocity();

      /**
       * @brief Does the last command turn the robot in place to the heading of the goal?
       * @return true if it does, always false for a holonomic robot
       */
      bool isInFinalGoalTurn() const { return in_final_goal_turn_; }

      /**
       * @brief calculates a twist feedforward command from the current band
       * @param refernce to the twist cmd
       */
      bool getTwist(geometry_msgs::msg::Twist& twist_cmd, bool& goal_reached);
      bool getTwistDifferentialDrive(geometry_msgs::msg::Twist& twist_cmd, bool& goal_reached);

    private:

      // pointer to external objects (do NOT delete object)
      std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_; ///<@brief pointer to costmap
      std::shared_ptr<EBandVisualization> target_visual_; // pointer to visualization object

      // logging & time
      rclcpp::Logger logger_{rclcpp::get_logger("eband_trajectory_controller")};
      rclcpp::Clock::SharedPtr clock_;

      // parameters
      bool differential_drive_hack_;
      double k_p_, k_nu_, ctrl_freq_;
      double acc_max_, virt_mass_;
      double max_vel_lin_, max_vel_th_, min_vel_lin_, min_vel_th_;
      double min_in_place_vel_th_;
      double in_place_trans_vel_;
      double tolerance_trans_, tolerance_rot_;
      double acc_max_trans_, acc_max_rot_;
      double rotation_correction_threshold_; // We'll do rotation correction if we're at least this far from the goal

      // diff drive only parameters
      double bubble_velocity_multiplier_;
      double rotation_threshold_multiplier_;
      bool disallow_hysteresis_;
      bool in_final_goal_turn_;

      // flags
      bool initialized_, band_set_, visualization_;

      // data
      std::vector<Bubble> elastic_band_;
      geometry_msgs::msg::Twist odom_vel_;
      geometry_msgs::msg::Twist last_vel_;
      geometry_msgs::msg::Pose ref_frame_band_;

      ///@brief defines sign of a double
      inline double sign(double n)
      {
        return n < 0.0 ? -1.0 : 1.0;
      }

      /**
       * @brief Transforms Pose of frame 1 and 2 into reference frame and gets difference of frame 1 and 2
       * @param refernce to pose of frame1
       * @param reference to pose of frame2
       * @param reference to pose of reference frame
       * @return vector from frame1 to frame2 in coordinates of the reference frame
       */
      geometry_msgs::msg::Twist getFrame1ToFrame2InRefFrame(const geometry_msgs::msg::Pose& frame1, const geometry_msgs::msg::Pose& frame2, const geometry_msgs::msg::Pose& ref_frame);
      geometry_msgs::msg::Twist getFrame1ToFrame2InRefFrameNew(const geometry_msgs::msg::Pose& frame1, const geometry_msgs::msg::Pose& frame2, const geometry_msgs::msg::Pose& ref_frame);

      /**
       * @param Transforms twist into a given reference frame
       * @param Twist that shall be transformed
       * @param refernce to pose of frame1
       * @param reference to pose of frame2
       * @return transformed twist
       */
      geometry_msgs::msg::Twist transformTwistFromFrame1ToFrame2(const geometry_msgs::msg::Twist& curr_twist, const geometry_msgs::msg::Pose& frame1,
          const geometry_msgs::msg::Pose& frame2);

      /**
       * @brief limits the twist to the allowed range
       * @param reference to unconstrained twist
       * @return twist in allowed range
       */
      geometry_msgs::msg::Twist limitTwist(const geometry_msgs::msg::Twist& twist);

      /**
       * @brief gets the max velocity allowed within this bubble depending on size of the bubble and pose and size of the following bubble
       * @param number of the bubble of interest within the band
       * @param band in which the bubble is in
       * @return absolute value of maximum allowed velocity within this bubble
       */
      double getBubbleTargetVel(const int& target_bub_num, const std::vector<Bubble>& band, geometry_msgs::msg::Twist& VelDir);

  };
}  // namespace eband_local_planner
#endif  // EBAND_LOCAL_PLANNER__EBAND_TRAJECTORY_CONTROLLER_HPP_
