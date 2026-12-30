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

#ifndef EBAND_LOCAL_PLANNER__EBAND_LOCAL_PLANNER_HPP_
#define EBAND_LOCAL_PLANNER__EBAND_LOCAL_PLANNER_HPP_

//#define DEBUG_EBAND_ // uncomment to enable additional publishing, visualization and logouts for debug

#include <cassert>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

// classes which are part of this package
#include <eband_local_planner/conversions_and_types.hpp>
#include <eband_local_planner/eband_visualization.hpp>

// msgs
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>

// transforms
#include <angles/angles.h>

// costmap & geometry
#include <nav2_costmap_2d/costmap_2d_ros.hpp>

namespace eband_local_planner{

  /**
   * @class EBandPlanner
   * @brief Implements the Elastic Band Method for SE2-Manifold (mobile Base)
   */
  class EBandPlanner{

    public:
      /**
       * @brief Default constructor
       */
      EBandPlanner();

      /**
       * @brief  Destructor
       */
      ~EBandPlanner();

      /**
       * @brief Initializes the elastic band class by accesing costmap and loading parameters
       * @param node the lifecycle node (used for logging and clock)
       * @param costmap_ros The cost map to use for assigning costs to trajectories
       */
      void initialize(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
          std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros);

      /**
       * @brief Reconfigures the parameters of the planner
       * @param config The new configuration
       */
      void setParameters(const EBandConfig& config);

      /**
       * @brief Reads the cost_scaling_factor and the inflation_radius of the costmap's inflation layer, which are needed to
       * convert costs to distances.
       * Follows changes at runtime when called regularly. Must not be called while the costmap is locked, as it accesses
       * the parameters of the costmap node.
       */
      void updateInflationParameters();

      /**
       * @brief Is unknown space treated as an obstacle?
       * @return true if it is, always false if the costmap does not track unknown space
       */
      bool isUnknownBlocked() const { return unknown_is_blocked_; }

      /**
       * @brief passes a reference to the eband visualization object which can be used to visualize the band optimization
       * @param pointer to visualization object
       */
      void setVisualization(std::shared_ptr<EBandVisualization> eband_visual);

      /**
       * @brief Set plan which shall be optimized to elastic band planner
       * @param global_plan The plan which shall be optimized
       * @return True if the plan was set successfully
       */
      bool setPlan(const std::vector<geometry_msgs::msg::PoseStamped>& global_plan);

      /**
       * @brief Updates the plan the band is pulled towards (eband_plan_force_gain) without changing the band. setPlan() does
       * this as well.
       * @param plan The part of the global plan inside the local window, in the frame of the costmap
       */
      void setReferencePlan(const std::vector<geometry_msgs::msg::PoseStamped>& plan) { global_plan_ = plan; }

      /**
       * @brief This transforms the refined band to a path again and outputs it
       * @param reference via which the path is passed to the caller
       * @return true if path could be handed over
       */
      bool getPlan(std::vector<geometry_msgs::msg::PoseStamped>& global_plan);

      /**
       * @brief This outputs the elastic_band
       * @param reference via which the band is passed to the caller
       * @return true if there was a band to pass
       */
      bool getBand(std::vector<Bubble>& elastic_band);

      /**
       * @brief converts robot_pose to a bubble and tries to connect to the path
       * @param pose of the robot which shall be connected to the band
       * @return true if pose could be connected
       */
      bool addFrames(const std::vector<geometry_msgs::msg::PoseStamped>& robot_pose, const AddAtPosition& add_frames_at);

      /**
       * @brief cycles over the elastic band set before and optimizes it locally by minimizing an energy-function
       * @param band_ends_at_goal true if the last bubble is the goal and not just the end of the local window
       * @return true if band is valid
       */
      bool optimizeBand(bool band_ends_at_goal);

      /**
       * @brief cycles over the elastic band checks it for validity and optimizes it locally by minimizing an energy-function
       * @param reference to band which shall be optimized
       * @return true if band is valid
       */
      bool optimizeBand(std::vector<Bubble>& band);

      /**
       * @brief Simulates a velocity command and checks the footprint on the way. Looks ahead for one control period plus
       * the distance needed to brake, but not further than the next bubble, as the band is checked on its own.
       * A turn in place, and any turn of a holonomic robot, is followed not further than the heading the robot turns to.
       * The control period is always checked in full.
       * @param robot_pose current pose of the robot in the frame of the costmap
       * @param command velocity command in the frame of the robot
       * @param in_final_goal_turn a differential-drive robot turns to the heading of the last bubble, not towards the next one
       * @return true if the robot does not collide
       */
      bool isCommandCollisionFree(const geometry_msgs::msg::Pose& robot_pose, const geometry_msgs::msg::Twist& command,
          bool in_final_goal_turn);

    private:
      // pointer to external objects (do NOT delete object)
      std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_; ///<@brief pointer to costmap

      // logging & time
      rclcpp::Logger logger_{rclcpp::get_logger("eband_planner")};
      rclcpp::Clock::SharedPtr clock_;

      // parameters
      int num_optim_iterations_; ///<@brief maximal number of iteration steps during optimization of band
      double internal_force_gain_; ///<@brief gain for internal forces ("Elasticity of Band")
      double external_force_gain_; ///<@brief gain for external forces ("Penalty on low distance to abstacles")
      double obstacle_clearance_; ///<@brief distance to obstacles from which on there are no external forces, 0 to use them everywhere
      double plan_force_gain_; ///<@brief gain for the forces towards the global plan, 0 for none. Only used with an obstacle clearance
      double tiny_bubble_distance_; ///<@brief internal forces between two bubbles are only calc. if there distance is bigger than this lower bound
      double tiny_bubble_expansion_; ///<@brief lower bound for bubble expansion. below this bound bubble is considered as "in collision"
      double min_bubble_overlap_; ///<@brief minimum relative overlap two bubbles must have to be treated as connected
      int max_recursion_depth_approx_equi_; ///@brief maximum depth for recursive approximation to constrain computational burden
      double equilibrium_relative_overshoot_; ///@brief percentage of old force for which a new force is considered significant when higher as this value
      double significant_force_; ///@brief lower bound for absolute value of force below which it is treated as insignificant (no recursive approximation)
      double costmap_weight_; ///<@brief scaling factor which is used if the costmap has no inflation layer
      double cost_scaling_factor_; ///<@brief scaling factor in use to convert costs to distances
      double free_space_distance_; ///<@brief distance to obstacles which is certain where the costmap is not inflated
      bool differential_drive_; ///<@brief the robot always faces its direction of travel
      double rotation_correction_threshold_; ///<@brief distance to the goal below which a holonomic robot takes the heading of the bubbles
      double xy_goal_tolerance_; ///<@brief distance to the goal below which the robot only turns to the heading of the goal
      double control_period_; ///<@brief time between two commands
      double acc_max_trans_, acc_max_rot_; ///<@brief accelerations used to calculate the braking distance
      bool unknown_is_blocked_; ///<@brief treat unknown space as obstacle - never set if the costmap does not track unknown space

      // pointer to locally created objects (delete - except for smart-ptrs:)
      std::shared_ptr<EBandVisualization> eband_visual_; // pointer to visualization object

      // flags
      bool initialized_, visualization_;
      bool band_ends_at_goal_{false}; ///<@brief the last bubble is the goal and not just the end of the local window

      // data
      std::vector<geometry_msgs::msg::Point> footprint_spec_; // specification of robot footprint as vector of corner points
      nav2_costmap_2d::Costmap2D* costmap_; // pointer to underlying costmap
      std::vector<geometry_msgs::msg::PoseStamped> global_plan_; // plan the band was made from, inside the local window
      std::vector<Bubble> elastic_band_;


      // methods

      /**
       * @brief The largest distance to obstacles which calcObstacleKinematicDistance() can return
       */
      double getVisibleDistance() const;

      // collision checks with the full footprint

      /**
       * @brief Checks the robot at a pose, with its footprint or - if it is circular - with the inflated cost at its center
       * @param x, y, theta pose of the robot
       * @param outside_is_unknown treat the space outside of the costmap like unknown space, otherwise as free
       * @return true if the robot collides
       */
      bool isPoseInCollision(double x, double y, double theta, bool outside_is_unknown);


      /**
       * @brief Moves the footprint along the band with the heading the controller will give to the robot
       * @param band which shall be checked
       * @return true if the robot collides somewhere. Always false for a circular robot, for which the size of the bubbles is sufficient.
       */
      bool isBandInCollision(const std::vector<Bubble>& band);


      // band refinement (filling of gaps & removing redundant bubbles)

      /**
       * @brief Cycles over an band and searches for gaps and redundant bubbles. Tries to close gaps and remove redundant bubbles.
       * @param band is a reference to the band that shall be refined
       * @return true if all gaps could be closed and band is valid
       */
      bool refineBand(std::vector<Bubble>& band);


      /**
       * @brief recursively checks an intervall of a band whether gaps need to be filled or bubbles may be removed and fills or removes if possible. This exploits the sequential structure of the band. Therefore it can not detect redundant cycles which are closed over several on its own not redundant bubbles.
       * @param reference to the elastic band that shall be checked
       * @param reference to the iterator pointing to the start of the intervall that shall be checked
       * @param reference to the iterator pointing to the end of the intervall that shall be checked
       * @return true if segment is valid (all gaps filled), falls if band is broken within this segment
       */
      bool removeAndFill(std::vector<Bubble>& band, std::vector<Bubble>::iterator& start_iter,std::vector<Bubble>::iterator& end_iter);


      /**
       * @brief recursively fills gaps between two bubbles (if possible)
       * @param reference to the elastic band that is worked on
       * @param reference to the iterator pointing to the start of the intervall that shall be filled
       * @param reference to the iterator pointing to the end of the intervall that shall be filled
       * @return true if gap was successfully filled otherwise false (band broken)
       */
      bool fillGap(std::vector<Bubble>& band, std::vector<Bubble>::iterator& start_iter,std::vector<Bubble>::iterator& end_iter);


      // optimization

      /**
       * @brief calculates internal and external forces and applies changes to the band
       * @param reference to band which shall be modified
       * @return true if band could be modified, all steps finished cleanly
       */
      bool modifyBandArtificialForce(std::vector<Bubble>& band);


      /**
       * @brief Applies forces to move bubbles and recalculates expansion of bubbles
       * @param reference to number of bubble which shall be modified - number might be modified if additional bubbles are introduced to fill band
       * @param reference to band which shall be modified
       * @param forces and torques which shall be applied
       * @return true if modified band valid, false if band is broken (one or more bubbles in collision)
       */
      bool applyForces(int bubble_num, std::vector<Bubble>& band, std::vector<geometry_msgs::msg::WrenchStamped> forces);


      /**
       * @brief Checks for zero-crossings and large changes in force-vector after moving of bubble - if detected it tries to approximate the equilibrium point
       * @param position of the checked bubble within the band
       * @param band within which equilibrium position shall be approximated
       * @param force calculated for last bubble pose
       * @param current step width
       * @param current recursion depth to constrain number of recurions
       * @return true if recursion successfully
       */
      bool moveApproximateEquilibrium(const int& bubble_num, const std::vector<Bubble>& band, Bubble& curr_bubble,
          const geometry_msgs::msg::WrenchStamped& curr_bubble_force, geometry_msgs::msg::Twist& curr_step_width,
          const int& curr_recursion_depth);


      // problem (geometry) dependant functions

      /**
       * @brief interpolates between two bubbles by calculating the pose for the center of a bubble in the middle of the path connecting the bubbles [depends kinematics]
       * @param center of first of the two bubbles between which shall be interpolated
       * @param center of second of the two bubbles between which shall be interpolated
       * @param reference to hand back the interpolated bubble's center
       * @return true if interpolation was successful
       */
      bool interpolateBubbles(geometry_msgs::msg::PoseStamped start_center, geometry_msgs::msg::PoseStamped end_center, geometry_msgs::msg::PoseStamped& interpolated_center);


      /**
       * @brief this checks whether two bubbles overlap
       * @param band on which we want to check
       * @param iterator to first bubble
       * @param iterator to second bubble
       * @return true if bubbles overlap
       */
      bool checkOverlap(Bubble bubble1, Bubble bubble2);


      /**
       * @brief This calculates the distance between two bubbles [depends kinematics, shape]
       * @param pose of the center of first bubbles
       * @param pose of the center of second bubbles
       * @param refernce to variable to pass distance to caller function
       * @return true if distance was successfully calculated
       */
      bool calcBubbleDistance(geometry_msgs::msg::Pose start_center_pose, geometry_msgs::msg::Pose end_center_pose, double& distance);


      /**
       * @brief Calculates the difference between the pose of the center of two bubbles and outputs it as Twist (pointing from first to second bubble) [depends kinematic]
       * @param pose of the first bubble
       * @param pose of the second bubble
       * @param reference to variable in wich the difference is stored as twist
       * @return true if difference was successfully calculated
       */
      bool calcBubbleDifference(geometry_msgs::msg::Pose start_center_pose, geometry_msgs::msg::Pose end_center_pose, geometry_msgs::msg::Twist& difference);


      /**
       * @brief Calculates the distance between the inscribed circle of the robot and the closest obstacle from the cost at the
       * center of a bubble.
       * Does not consider the shape of the robot, which isBandInCollision() and isCommandCollisionFree() check. Limited in
       * free space, see updateInflationParameters(). Zero in unknown space if that is blocked.
       * @param center of bubble as Pose
       * @param reference to distance variable
       * @return True if successfully calculated distance false otherwise
       */
      bool calcObstacleKinematicDistance(geometry_msgs::msg::Pose center_pose, double& distance);


      /**
       * @brief Calculates all forces for a certain bubble at a specific position in the band [depends kinematic]
       * @param position in band for which internal forces shall be calculated
       * @param band for which forces shall be calculated
       * @param Bubble for which internal forces shall be calculated
       * @param reference to variable via which forces and torques are given back
       * @return true if forces were calculated successfully
       */
      bool getForcesAt(int bubble_num, std::vector<Bubble> band, Bubble curr_bubble, geometry_msgs::msg::WrenchStamped& forces);


      /**
       * @brief Calculates internal forces for bubbles along the band [depends kinematic]
       * @param position in band for which internal forces shall be calculated
       * @param band for which forces shall be calculated
       * @param Bubble for which internal forces shall be calculated
       * @param reference to variable via which forces and torques are given back
       * @return true if forces were calculated successfully
       */
      bool calcInternalForces(int bubble_num, std::vector<Bubble> band, Bubble curr_bubble, geometry_msgs::msg::WrenchStamped& forces);


      /**
       * @brief Calculates external forces for bubbles along the band [depends shape, environment]
       * @param position in band for which internal forces shall be calculated
       * @param Bubble for which external forces shall be calculated
       * @param reference to variable via which forces and torques are given back
       * @return true if forces were calculated successfully
       */
      bool calcExternalForces(int bubble_num, Bubble curr_bubble, geometry_msgs::msg::WrenchStamped& forces);


      /**
       * @brief Adds the force which pulls a bubble towards the closest point of the global plan. It fades out close to obstacles.
       * @param Bubble for which the force shall be calculated
       * @param reference to the sum of the forces on this bubble
       */
      void addPlanForce(const Bubble& curr_bubble, geometry_msgs::msg::WrenchStamped& forces);


      /**
       * @brief Calculates tangential portion of forces
       * @param number of bubble for which forces shall be recalculated
       * @param reference to variable via which forces and torques are given back
       * @return true if forces were calculated successfully
       */
      bool suppressTangentialForces(int bubble_num, std::vector<Bubble> band, geometry_msgs::msg::WrenchStamped& forces);


      // type conversion

      /**
       * @brief This converts a plan from a sequence of stamped poses into a band, a sequence of bubbles. Therefore it calculates distances to the surrounding obstacles and derives the expansion or radius of the bubble
       * @param plan is the sequence of stamped Poses which shall be converted
       * @param band is the resulting sequence of bubbles
       * @return true if path was successfully converted - band did not break
       */
      bool convertPlanToBand(std::vector<geometry_msgs::msg::PoseStamped> plan, std::vector<Bubble>& band);


      /**
       * @brief This converts a band from a sequence of bubbles into a plan from, a sequence of stamped poses
       * @param band is the sequence of bubbles which shall be converted
       * @param plan is the resulting sequence of stamped Poses
       * @return true if path was successfully converted - band did not break
       */
      bool convertBandToPlan(std::vector<geometry_msgs::msg::PoseStamped>& plan, std::vector<Bubble> band);

  };
}  // namespace eband_local_planner
#endif  // EBAND_LOCAL_PLANNER__EBAND_LOCAL_PLANNER_HPP_
