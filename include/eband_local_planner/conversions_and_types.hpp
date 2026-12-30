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

#ifndef EBAND_LOCAL_PLANNER__CONVERSIONS_AND_TYPES_HPP_
#define EBAND_LOCAL_PLANNER__CONVERSIONS_AND_TYPES_HPP_

#include <string>
#include <vector>

// msgs
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

// transforms
#include <angles/angles.h>
#include <tf2/convert.h>
#include <tf2/transform_datatypes.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>

// costmap & geometry
#include <nav2_costmap_2d/costmap_2d_ros.hpp>


namespace eband_local_planner{


  // typedefs

  ///<@brief defines a bubble - pose of center & radius of according hypersphere (expansion)
  struct Bubble
  {
    geometry_msgs::msg::PoseStamped center;
    double expansion;
  };

  enum AddAtPosition {add_front, add_back};

  ///<@brief parameters for all eband components - replaces the ROS1 dynamic_reconfigure config
  struct EBandConfig
  {
    // trajectory controller
    double xy_goal_tolerance{0.1};
    double yaw_goal_tolerance{0.05};
    double max_vel_lin{0.75};
    double max_vel_th{1.0};
    double min_vel_lin{0.1};
    double min_vel_th{0.0};
    double min_in_place_vel_th{0.0};
    double in_place_trans_vel{0.0};
    double k_prop{4.0};
    double k_damp{3.5};
    double ctrl_rate{10.0};
    double max_acceleration{0.5};
    double virtual_mass{0.75};
    double max_translational_acceleration{0.5};
    double max_rotational_acceleration{1.5};
    double rotation_correction_threshold{0.5};
    bool differential_drive{true};
    double bubble_velocity_multiplier{2.0};
    double rotation_threshold_multiplier{1.0};
    bool disallow_hysteresis{false};

    // elastic band optimizer
    double eband_min_relative_overlap{0.7};
    double eband_tiny_bubble_distance{0.01};
    double eband_tiny_bubble_expansion{0.01};
    double eband_internal_force_gain{1.0};
    double eband_external_force_gain{2.0};
    double eband_obstacle_clearance{0.0};
    double eband_plan_force_gain{0.0};
    int num_iterations_eband_optimization{3};
    int eband_equilibrium_approx_max_recursion_depth{4};
    double eband_equilibrium_relative_overshoot{0.75};
    double eband_significant_force_lower_bound{0.15};
    double costmap_weight{10.0};
    bool allow_unknown{false};

    // visualization
    double marker_lifetime{0.5};
  };

  // functions

  // pose - Quaternions,pose2D - euler angles
  /**
   * @brief Converts a frame of type Pose to type Pose2D (mainly -> conversion of orientation from quaternions to euler angles)
   * @param Pose which shall be converted
   * @param References to converted ROS Pose2D frmae
   */
  void PoseToPose2D(const geometry_msgs::msg::Pose pose, geometry_msgs::msg::Pose2D& pose2D);


  /**
   * @brief Converts a frame of type Pose to type Pose2D (mainly -> conversion of orientation from euler angles to quaternions, -> z-coordinate is set to zero)
   * @param References to converted ROS Pose2D frame
   * @param Pose2D which shall be converted
   */
  void Pose2DToPose(geometry_msgs::msg::Pose& pose, const geometry_msgs::msg::Pose2D pose2D);


  /**
   * @brief  Transforms the global plan of the robot from the planner frame to the local frame. This replaces the transformGlobalPlan as defined in the base_local_planner/goal_functions.h main difference is that it additionally outputs counter indicating which part of the plan has been transformed.
   * @param tf A reference to a transform listener
   * @param global_plan The plan to be transformed
   * @param costmap A reference to the costmap being used so the window size for transforming can be computed
   * @param global_frame The frame to transform the plan to
   * @param transformed_plan Populated with the transformed plan
   * @param number of start and end frame counted from the end of the global plan
   */
  bool transformGlobalPlan(const tf2_ros::Buffer& tf, const std::vector<geometry_msgs::msg::PoseStamped>& global_plan,
			   nav2_costmap_2d::Costmap2DROS& costmap, const std::string& global_frame,
      std::vector<geometry_msgs::msg::PoseStamped>& transformed_plan, std::vector<int>& start_end_counts_from_end);

  /**
   * @brief Gets the footprint of the robot and computes the circumscribed radius for the eband approach
   * @param costmap A reference to the costmap from which the radius is computed
   * @return radius in meters
   */
  double getCircumscribedRadius(nav2_costmap_2d::Costmap2DROS& costmap);

}  // namespace eband_local_planner
#endif  // EBAND_LOCAL_PLANNER__CONVERSIONS_AND_TYPES_HPP_
