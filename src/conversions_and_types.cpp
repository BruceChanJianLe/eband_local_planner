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

#include <eband_local_planner/conversions_and_types.hpp>

#include <cassert>
#include <cfloat>
#include <cmath>

#include <rclcpp/rclcpp.hpp>

namespace eband_local_planner{

  static rclcpp::Logger conv_logger = rclcpp::get_logger("eband_local_planner");

  void PoseToPose2D(const geometry_msgs::msg::Pose pose, geometry_msgs::msg::Pose2D& pose2D)
  {
    // use tf-pkg to convert angles
    tf2::Transform pose_tf;

    // convert geometry_msgs::msg::PoseStamped to tf2::Transform
    tf2::convert(pose, pose_tf);

    // now get Euler-Angles from pose_tf
    double useless_pitch, useless_roll, yaw;
    pose_tf.getBasis().getEulerYPR(yaw, useless_pitch, useless_roll);

    // normalize angle
    yaw = angles::normalize_angle(yaw);

    // and set to pose2D
    pose2D.x = pose.position.x;
    pose2D.y = pose.position.y;
    pose2D.theta = yaw;

  }


  void Pose2DToPose(geometry_msgs::msg::Pose& pose, const geometry_msgs::msg::Pose2D pose2D)
  {
    // use tf-pkg to convert angles
    tf2::Quaternion frame_quat;

    // transform angle from euler-angle to quaternion representation
    frame_quat.setRPY(0.0, 0.0, pose2D.theta);

    // set position
    pose.position.x = pose2D.x;
    pose.position.y = pose2D.y;
    pose.position.z = 0.0;

    // set quaternion
    pose.orientation.x = frame_quat.x();
    pose.orientation.y = frame_quat.y();
    pose.orientation.z = frame_quat.z();
    pose.orientation.w = frame_quat.w();

  }


  bool transformGlobalPlan(const tf2_ros::Buffer& tf, const std::vector<geometry_msgs::msg::PoseStamped>& global_plan,
			   nav2_costmap_2d::Costmap2DROS& costmap, const std::string& global_frame,
      std::vector<geometry_msgs::msg::PoseStamped>& transformed_plan, std::vector<int>& start_end_counts)
  {
    // initiate refernce variables
    transformed_plan.clear();

    if (global_plan.empty())
    {
      RCLCPP_ERROR(conv_logger, "Received plan with zero length");
      return false;
    }

    const geometry_msgs::msg::PoseStamped& plan_pose = global_plan[0];

    try
    {
      geometry_msgs::msg::TransformStamped transform;
      transform = tf.lookupTransform(global_frame, tf2::TimePointZero,
				     plan_pose.header.frame_id, tf2_ros::fromMsg(plan_pose.header.stamp),
				     plan_pose.header.frame_id);

      //let's get the pose of the robot in the frame of the plan
      geometry_msgs::msg::TransformStamped robot_pose =
        tf.lookupTransform(plan_pose.header.frame_id, costmap.getBaseFrameID(), tf2::TimePointZero);
      //we'll keep points on the plan that are within the window that we're looking at

      double dist_threshold = std::max(
				       costmap.getCostmap()->getSizeInMetersX() / 2.0,
				       costmap.getCostmap()->getSizeInMetersY() / 2.0
				       );

      unsigned int i = 0;
      double sq_dist_threshold = dist_threshold * dist_threshold;
      double sq_dist = DBL_MAX;

      // --- start - modification w.r.t. base_local_planner
      // initiate start_end_count
      std::vector<int> start_end_count;
      start_end_count.assign(2, 0);

      // we know only one direction and that is forward! - initiate search with previous start_end_counts
      // this is neccesserry to work with the sampling based planners - path may severall time enter and leave moving window
      assert( (start_end_counts.at(0) > 0) && (start_end_counts.at(0) <= (int) global_plan.size()) );
      i = (unsigned int) global_plan.size() - (unsigned int) start_end_counts.at(0);
      // --- end - modification w.r.t. base_local_planner

      //we need to loop to a point on the plan that is within a certain distance of the robot
      while(i < (unsigned int)global_plan.size() && sq_dist > sq_dist_threshold)
	 {
	   double x_diff = robot_pose.transform.translation.x - global_plan[i].pose.position.x;
	   double y_diff = robot_pose.transform.translation.y - global_plan[i].pose.position.y;
	   sq_dist = x_diff * x_diff + y_diff * y_diff;

	   // --- start - modification w.r.t. base_local_planner
	   // not yet in reach - get next frame
	   if( sq_dist > sq_dist_threshold )
	     ++i;
	   else
	     // set counter for start of transformed intervall - from back as beginning of plan might be prunned
	     start_end_count.at(0) = (int) (((unsigned int) global_plan.size()) - i);
	   // --- end - modification w.r.t. base_local_planner
	 }

      geometry_msgs::msg::PoseStamped newer_pose;

      //now we'll transform until points are outside of our distance threshold
      while(i < (unsigned int)global_plan.size() && sq_dist < sq_dist_threshold)
	 {
	   double x_diff = robot_pose.transform.translation.x - global_plan[i].pose.position.x;
	   double y_diff = robot_pose.transform.translation.y - global_plan[i].pose.position.y;
	   sq_dist = x_diff * x_diff + y_diff * y_diff;

	   tf2::doTransform(global_plan[i], newer_pose, transform);
	   transformed_plan.push_back(newer_pose);

	   // --- start - modification w.r.t. base_local_planner
	   // set counter for end of transformed intervall - from back as beginning of plan might be prunned
	   start_end_count.at(1) = int (((unsigned int) global_plan.size()) - i);
	   // --- end - modification w.r.t. base_local_planner

	   ++i;
	 }

       // --- start - modification w.r.t. base_local_planner
       // write to reference variable
       start_end_counts = start_end_count;
      // --- end - modification w.r.t. base_local_planner
    }
    catch(tf2::LookupException& ex)
      {
	RCLCPP_ERROR(conv_logger, "No Transform available Error: %s\n", ex.what());
	return false;
      }
    catch(tf2::ConnectivityException& ex)
      {
	RCLCPP_ERROR(conv_logger, "Connectivity Error: %s\n", ex.what());
	return false;
      }
    catch(tf2::ExtrapolationException& ex)
      {
	RCLCPP_ERROR(conv_logger, "Extrapolation Error: %s\n", ex.what());
	if (!global_plan.empty())
	  RCLCPP_ERROR(conv_logger, "Global Frame: %s Plan Frame size %u: %s\n", global_frame.c_str(), (unsigned int)global_plan.size(), global_plan[0].header.frame_id.c_str());

	    return false;
      }

    return true;
  }

  double getCircumscribedRadius(nav2_costmap_2d::Costmap2DROS& costmap) {
    std::vector<geometry_msgs::msg::Point> footprint(costmap.getRobotFootprint());
    double max_distance_sqr = 0;
    for (size_t i = 0; i < footprint.size(); ++i) {
      geometry_msgs::msg::Point& p = footprint[i];
      double distance_sqr = p.x*p.x + p.y*p.y;
      if (distance_sqr > max_distance_sqr) {
        max_distance_sqr = distance_sqr;
      }
    }
    // guard against an empty or degenerate (point) footprint - the radius is
    // used as a divisor throughout the planner and controller
    if (max_distance_sqr < 1e-6) {
      RCLCPP_WARN_ONCE(conv_logger,
        "Robot footprint is empty or degenerate - falling back to a circumscribed radius of 0.3 m");
      return 0.3;
    }
    return sqrt(max_distance_sqr);
  }


}
