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

#include <eband_local_planner/eband_local_planner.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

#include <nav2_costmap_2d/footprint.hpp>
#include <nav2_costmap_2d/inflation_layer.hpp>
#include <nav2_util/line_iterator.hpp>

namespace eband_local_planner{


  EBandPlanner::EBandPlanner() : initialized_(false) {}


  EBandPlanner::~EBandPlanner()
  {
  }


  void EBandPlanner::initialize(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
      std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
  {
    // check if the plugin is already initialized
    if(!initialized_)
    {
      logger_ = node->get_logger();
      clock_ = node->get_clock();

      // copy adress of costmap (handed over from the controller server via eband wrapper)
      costmap_ros_ = costmap_ros;

      // get a pointer to the underlying costmap
      costmap_ = costmap_ros_->getCostmap();

      // get footprint of the robot
      footprint_spec_ = costmap_ros_->getRobotFootprint();

      // clean up band
      elastic_band_.clear();

      // set initialized flag
      initialized_ = true;

      // set flag whether visualization availlable to false by default
      visualization_ = false;
    }
    else
    {
      RCLCPP_WARN(logger_, "This planner has already been initialized, doing nothing.");
    }
  }

  void EBandPlanner::setParameters(const EBandConfig& config)
  {
    // connectivity checking
    min_bubble_overlap_ = config.eband_min_relative_overlap;

    // bubble geometric bounds
    tiny_bubble_distance_ = config.eband_tiny_bubble_distance;
    tiny_bubble_expansion_ = config.eband_tiny_bubble_expansion;

    // optimization - force calculation
    internal_force_gain_ = config.eband_internal_force_gain;
    external_force_gain_ = config.eband_external_force_gain;
    obstacle_clearance_ = config.eband_obstacle_clearance;
    plan_force_gain_ = config.eband_plan_force_gain;
    num_optim_iterations_ = config.num_iterations_eband_optimization;

    // recursive approximation of bubble equilibrium position based
    max_recursion_depth_approx_equi_ = config.eband_equilibrium_approx_max_recursion_depth;
    equilibrium_relative_overshoot_ = config.eband_equilibrium_relative_overshoot;
    significant_force_ = config.eband_significant_force_lower_bound;

    // only used if the costmap has no inflation layer
    costmap_weight_ = config.costmap_weight;
    updateInflationParameters();

    if(obstacle_clearance_ > getVisibleDistance())
      RCLCPP_WARN(logger_, "eband_obstacle_clearance (%f) is larger than the distance to obstacles which the inflated costmap can show (%f). "
          "The band is still pushed away at that distance. Increase inflation_radius or lower cost_scaling_factor.",
          obstacle_clearance_, getVisibleDistance());

    // collision checks with the footprint
    differential_drive_ = config.differential_drive;
    rotation_correction_threshold_ = config.rotation_correction_threshold;
    xy_goal_tolerance_ = config.xy_goal_tolerance;
    control_period_ = config.ctrl_rate > 0.0 ? 1.0 / config.ctrl_rate : 0.1;
    acc_max_trans_ = config.max_translational_acceleration;
    acc_max_rot_ = config.max_rotational_acceleration;
    unknown_is_blocked_ = !config.allow_unknown && costmap_ros_->getLayeredCostmap()->isTrackingUnknown();
  }

  void EBandPlanner::updateInflationParameters()
  {
    double factor = costmap_weight_;
    double free_space_distance = std::numeric_limits<double>::infinity();

    for(const auto& layer : *costmap_ros_->getLayeredCostmap()->getPlugins())
    {
      if(!std::dynamic_pointer_cast<nav2_costmap_2d::InflationLayer>(layer))
        continue;

      double layer_factor = 0.0;
      if(costmap_ros_->get_parameter(layer->getName() + ".cost_scaling_factor", layer_factor) && layer_factor > 0.0)
      {
        factor = layer_factor;
        if(factor != costmap_weight_)
          RCLCPP_WARN_ONCE(logger_, "costmap_weight (%f) is ignored, using the cost_scaling_factor (%f) of the inflation layer",
              costmap_weight_, factor);
      }

      double inflation_radius = 0.0;
      if(costmap_ros_->get_parameter(layer->getName() + ".inflation_radius", inflation_radius))
        free_space_distance = std::max(costmap_->getResolution(),
            inflation_radius - costmap_ros_->getLayeredCostmap()->getInscribedRadius());
      break;
    }

    cost_scaling_factor_ = factor;
    free_space_distance_ = free_space_distance;
  }

  double EBandPlanner::getVisibleDistance() const
  {
    // the lowest cost above zero shows the largest distance
    return std::min(free_space_distance_, std::log(nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE - 1) / cost_scaling_factor_);
  }

  void EBandPlanner::setVisualization(std::shared_ptr<EBandVisualization> eband_visual)
  {
    eband_visual_ = eband_visual;

    visualization_ = true;
  }


  bool EBandPlanner::setPlan(const std::vector<geometry_msgs::msg::PoseStamped>& global_plan)
  {
    // check if plugin initialized
    if(!initialized_)
    {
      RCLCPP_ERROR(logger_, "This planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    // the robot must not follow the old band if the new plan is refused
    elastic_band_.clear();

    // check if plan valid (minimum 2 frames)
    if(global_plan.size() < 2)
    {
      RCLCPP_ERROR(logger_, "Attempt to pass empty path to optimization. Valid path needs to have at least 2 Frames. This one has %d.", ((int) global_plan.size()) );
      return false;
    }
    // copy plan to local member variable
    global_plan_ = global_plan;


    // check whether plan and costmap are in the same frame
    if(global_plan.front().header.frame_id != costmap_ros_->getGlobalFrameID())
    {
      RCLCPP_ERROR(logger_, "Elastic Band expects plan for optimization in the %s frame, the plan was sent in the %s frame.",
          costmap_ros_->getGlobalFrameID().c_str(), global_plan.front().header.frame_id.c_str());
      return false;
    }


    // convert frames in path into bubbles in band -> sets center of bubbles and calculates expansion
    RCLCPP_DEBUG(logger_, "Converting Plan to Band");
    std::vector<Bubble> band;
    if(!convertPlanToBand(global_plan_, band))
    {
      RCLCPP_WARN(logger_, "Conversion from plan to elastic band failed. Plan probably not collision free. Plan not set for optimization");
      // TODO try to do local repairs of band
      return false;
    }


    // close gaps and remove redundant bubbles
    RCLCPP_DEBUG(logger_, "Refining Band");
    if(!refineBand(band))
    {
      RCLCPP_WARN(logger_, "Band is broken. Could not close gaps in converted path. Path not set. Global replanning needed");
      return false;
    }

    elastic_band_ = band;

    RCLCPP_DEBUG(logger_, "Refinement done - Band set.");
    return true;
  }


  bool EBandPlanner::getPlan(std::vector<geometry_msgs::msg::PoseStamped>& global_plan)
  {
    // check if plugin initialized
    if(!initialized_)
    {
      RCLCPP_ERROR(logger_, "This planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    // check if there is a band
    if(elastic_band_.empty())
    {
      RCLCPP_WARN(logger_, "Band is empty. There was no path successfully set so far.");
      return false;
    }

    // convert band to plan
    if(!convertBandToPlan(global_plan, elastic_band_))
    {
      RCLCPP_WARN(logger_, "Conversion from Elastic Band to path failed.");
      return false;
    }

    return true;
  }


  bool EBandPlanner::getBand(std::vector<Bubble>& elastic_band)
  {
    // check if plugin initialized
    if(!initialized_)
    {
      RCLCPP_ERROR(logger_, "This planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    elastic_band = elastic_band_;

    // check if there is a band
    if(elastic_band_.empty())
    {
      RCLCPP_WARN(logger_, "Band is empty.");
      return false;
    }

    return true;
  }


  bool EBandPlanner::addFrames(const std::vector<geometry_msgs::msg::PoseStamped>& plan_to_add, const AddAtPosition& add_frames_at)
  {
    // check if plugin initialized
    if(!initialized_)
    {
      RCLCPP_ERROR(logger_, "This planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    // check that there is a plan at all (minimum 1 frame in this case, as robot + goal = plan)
    if(elastic_band_.size() < 1)
    {
      RCLCPP_WARN(logger_, "Attempt to connect path to empty band. path not connected. Use SetPath instead");
      return false;
    }

    //check that plan which shall be added is not empty
    if(plan_to_add.empty())
    {
      RCLCPP_WARN(logger_, "Attempt to connect empty path to band. Nothing to do here.");
      return false;
    }

    // check whether plan and costmap are in the same frame
    if(plan_to_add.at(0).header.frame_id != costmap_ros_->getGlobalFrameID())
    {
      RCLCPP_ERROR(logger_, "Elastic Band expects robot pose for optimization in the %s frame, the pose was sent in the %s frame.",
          costmap_ros_->getGlobalFrameID().c_str(), plan_to_add.at(0).header.frame_id.c_str());
      return false;
    }


    // convert plan to band
    std::vector<Bubble> band_to_add;
    if(!convertPlanToBand(plan_to_add, band_to_add))
    {
      RCLCPP_DEBUG(logger_, "Conversion from plan to elastic band failed. Plan not appended");
      // TODO try to do local repairs of band
      return false;
    }


    // connect frames to existing band
    RCLCPP_DEBUG(logger_, "Checking for connections between current band and new bubbles");
    bool connected = false;
    int bubble_connect = -1;
    if(add_frames_at == add_front)
    {
      // add frames at the front of the current band
      // - for instance to connect band and current robot position
      for(int i = ((int) elastic_band_.size() - 1); i >= 0; i--)
      {
        // cycle over bubbles from End - connect to bubble furthest away but overlapping
        if(checkOverlap(band_to_add.back(), elastic_band_.at(i)))
        {
          bubble_connect = i;
          connected = true;
          break;
        }
      }
    }
    else
    {
      // add frames at the end of the current band
      // - for instance to connect new frames entering the moving window
      for(int i = 0; i < ((int) elastic_band_.size() - 1); i++)
      {
        // cycle over bubbles from Start - connect to bubble furthest away but overlapping
        if(checkOverlap(band_to_add.front(), elastic_band_.at(i)))
        {
          bubble_connect = i;
          connected = true;
          break;
        }
      }
    }

    // intanstiate local copy of band
    std::vector<Bubble> tmp_band;
    std::vector<Bubble>::iterator tmp_iter1, tmp_iter2;
    // copy new frames to tmp_band
    tmp_band.assign(band_to_add.begin(), band_to_add.end());

    if(connected)
    {
      RCLCPP_DEBUG(logger_, "Connections found - composing new band by connecting new frames to bubble %d", bubble_connect);
      if(add_frames_at == add_front)
      {
        // compose new vector by appending elastic_band to new frames
        tmp_iter1 = elastic_band_.begin() + bubble_connect;
        assert( (tmp_iter1 >= elastic_band_.begin()) && (tmp_iter1 < elastic_band_.end()) );
        tmp_band.insert(tmp_band.end(), tmp_iter1, elastic_band_.end());
      }
      else
      {
        // compose new vector by pre-appending elastic_band to new frames
        tmp_iter1 = elastic_band_.begin() + bubble_connect + 1; // +1 - as insert only appends [start, end)
        assert( (tmp_iter1 > elastic_band_.begin()) && (tmp_iter1 <= elastic_band_.end()) );
        tmp_band.insert(tmp_band.begin(), elastic_band_.begin(), tmp_iter1);
      }

      // done
      elastic_band_ = tmp_band;
      return true;
    }

    // otherwise, we need to do some more work - add complete band to tmp_band
    RCLCPP_DEBUG(logger_, "No direct connection found - Composing tmp band and trying to fill gap");
    if(add_frames_at == add_front)
    {
      // compose new vector by appending elastic_band to new frames
      tmp_band.insert(tmp_band.end(), elastic_band_.begin(), elastic_band_.end());
      // and get iterators to connecting bubbles
      tmp_iter1 = tmp_band.begin() + ((int) band_to_add.size()) - 1;
      tmp_iter2 = tmp_iter1 + 1;
    }
    else
    {
      // compose new vector by pre-appending elastic_band to new frames
      tmp_band.insert(tmp_band.begin(), elastic_band_.begin(), elastic_band_.end());
      // and get iterators to connecting bubbles
      tmp_iter1 = tmp_band.begin() + ((int) elastic_band_.size()) - 1;
      tmp_iter2 = tmp_iter1 + 1;
    }

    // just in case
    assert( tmp_iter1 >= tmp_band.begin() );
    assert( tmp_iter2 < tmp_band.end() );
    assert( tmp_iter1 < tmp_iter2 );
    if(!fillGap(tmp_band, tmp_iter1, tmp_iter2))
    {
      // we could not connect band and robot at its current position
      RCLCPP_DEBUG(logger_, "Could not connect robot pose to band - Failed to fill gap.");
      return false;
    }

    // otherwise - done
    elastic_band_ = tmp_band;

    return true;
  }


  bool EBandPlanner::optimizeBand(bool band_ends_at_goal)
  {
    band_ends_at_goal_ = band_ends_at_goal;

    // check if plugin initialized
    if(!initialized_)
    {
      RCLCPP_ERROR(logger_, "This planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    // check if there is a band
    if(elastic_band_.empty())
    {
      RCLCPP_ERROR(logger_, "Band is empty. Probably Band has not been set yet");
      return false;
    }

    // call optimization with member elastic_band_
    RCLCPP_DEBUG(logger_, "Starting optimization of band");
    if(!optimizeBand(elastic_band_))
    {
      RCLCPP_DEBUG(logger_, "Aborting Optimization. Changes discarded.");
      return false;
    }

    RCLCPP_DEBUG(logger_, "Elastic Band - Optimization successfull!");
    return true;
  }


  bool EBandPlanner::optimizeBand(std::vector<Bubble>& band)
  {
    // check if plugin initialized
    if(!initialized_)
    {
      RCLCPP_ERROR(logger_, "This planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    // check whether band and costmap are in the same frame
    if(band.front().center.header.frame_id != costmap_ros_->getGlobalFrameID())
    {
      RCLCPP_ERROR(logger_, "Elastic Band expects plan for optimization in the %s frame, the plan was sent in the %s frame.",
          costmap_ros_->getGlobalFrameID().c_str(), band.front().center.header.frame_id.c_str());
      return false;
    }

    double distance;
    for(int i = 0; i < ((int) band.size()); i++)
    {
      // update Size of Bubbles in band by calculating Dist to nearest Obstacle [depends kinematic, environment]
      if(!calcObstacleKinematicDistance(band.at(i).center.pose, distance))
      {
        RCLCPP_DEBUG(logger_, "Optimization (Elastic Band) - Calculation of Distance failed. Frame %d of %d Probably outside map coordinates.",
            i, ((int) band.size()) );
        return false;
      }

      if(distance == 0.0)
      {
        // frame must not be immediately in collision -> otherwise calculation of gradient will later be invalid
        RCLCPP_DEBUG(logger_, "Optimization (Elastic Band) - Calculation of Distance failed. Frame %d of %d in collision. Plan invalid. Trying to refine band.",
            i, ((int) band.size()) );
        // TODO if frame in collision try to repair band instead of aborting everything
        return false;
      }

      band.at(i).expansion = distance;
    }

    // close gaps and remove redundant bubbles
    if(!refineBand(band))
    {
      RCLCPP_DEBUG(logger_, "Elastic Band is broken. Could not close gaps in band. Global replanning needed.");
      return false;
    }

    // get a copy of current (valid) band
    std::vector<Bubble> tmp_band = band;

    // now optimize iteratively (for instance by miminizing the energy-function of the full system)
    for(int i = 0; i < num_optim_iterations_; i++)
    {
      RCLCPP_DEBUG(logger_, "Inside optimization: Cycle no %d", i);

      // calculate forces and apply changes
      if(!modifyBandArtificialForce(tmp_band))
      {
        RCLCPP_DEBUG(logger_, "Optimization failed while trying to modify Band.");
        // something went wrong -> discard changes and stop process
        return false;
      }

      // check whether band still valid - refine if neccesarry
      if(!refineBand(tmp_band))
      {
        RCLCPP_DEBUG(logger_, "Optimization failed while trying to refine modified band");
        // modified band is not valid anymore -> discard changes and stop process
        return false;
      }
    }

    // the size of the bubbles does not account for the shape of the robot -> check the footprint
    if(isBandInCollision(tmp_band))
    {
      // the optimization might have moved the band too close to an obstacle -> try without it
      if(isBandInCollision(band))
      {
        RCLCPP_DEBUG(logger_, "Footprint collides with an obstacle along the band.");
        return false;
      }
      return true;
    }

    // copy changes back to band
    band = tmp_band;
    return true;
  }


  bool EBandPlanner::isCommandCollisionFree(const geometry_msgs::msg::Pose& robot_pose, const geometry_msgs::msg::Twist& command,
      bool in_final_goal_turn)
  {
    const double vel_trans = std::hypot(command.linear.x, command.linear.y);
    const double vel_rot = std::fabs(command.angular.z);
    if(vel_trans < 1e-6 && vel_rot < 1e-6)
      return true;

    footprint_spec_ = costmap_ros_->getRobotFootprint();

    // time to cover the distance of the next control period and of braking afterwards at the commanded velocity
    double braking_time = 0.0;
    if(acc_max_trans_ > 0.0)
      braking_time = std::max(braking_time, 0.5 * vel_trans / acc_max_trans_);
    if(acc_max_rot_ > 0.0)
      braking_time = std::max(braking_time, 0.5 * vel_rot / acc_max_rot_);

    geometry_msgs::msg::Pose2D pose2D;
    PoseToPose2D(robot_pose, pose2D);

    // the command leads to the next bubble and to a heading, beyond them the robot follows the band
    const bool translates = vel_trans >= 1e-6;
    double trans_time = translates ? std::numeric_limits<double>::infinity() : 0.0;
    double rot_time = vel_rot > 0.0 ? std::numeric_limits<double>::infinity() : 0.0;
    if(elastic_band_.size() > 1)
    {
      geometry_msgs::msg::Pose2D next, last;
      PoseToPose2D(elastic_band_.at(1).center.pose, next);
      PoseToPose2D(elastic_band_.back().center.pose, last);
      const double diff_x = next.x - pose2D.x;
      const double diff_y = next.y - pose2D.y;

      if(translates)
        trans_time = std::hypot(diff_x, diff_y) / vel_trans;

      if(differential_drive_ && translates)
        rot_time = trans_time;
      else if(vel_rot > 0.0)
      {
        double target_theta = atan2(diff_y, diff_x);
        if(differential_drive_ && in_final_goal_turn)
          target_theta = last.theta;
        else if(!differential_drive_ && std::hypot(last.x - pose2D.x, last.y - pose2D.y) <= rotation_correction_threshold_)
          target_theta = next.theta;
        const double diff_theta = target_theta - pose2D.theta;
        rot_time = angles::normalize_angle_positive(command.angular.z > 0.0 ? diff_theta : -diff_theta) / vel_rot;
      }
    }
    trans_time = std::max(control_period_, std::min(control_period_ + braking_time, trans_time));
    rot_time = std::max(control_period_, std::min(control_period_ + braking_time, rot_time));
    const double horizon = std::max(trans_time, rot_time);

    // no part of the robot moves further than one cell per step
    const double vel_max = vel_trans + vel_rot * getCircumscribedRadius(*costmap_ros_);
    const int steps = std::max(1, (int) std::ceil(horizon * vel_max / costmap_->getResolution()));
    const double dt = horizon / steps;

    for(int i = 0; i < steps; i++)
    {
      const double dt_trans = std::max(0.0, std::min(dt, trans_time - i * dt));
      const double dt_rot = std::max(0.0, std::min(dt, rot_time - i * dt));

      const double theta = pose2D.theta + 0.5 * dt_rot * command.angular.z;
      pose2D.x += dt_trans * (command.linear.x * cos(theta) - command.linear.y * sin(theta));
      pose2D.y += dt_trans * (command.linear.x * sin(theta) + command.linear.y * cos(theta));
      pose2D.theta += dt_rot * command.angular.z;

      if(isPoseInCollision(pose2D.x, pose2D.y, pose2D.theta, true))
        return false;
    }

    return true;
  }


  // private methods

  bool EBandPlanner::isPoseInCollision(double x, double y, double theta, bool outside_is_unknown)
  {
    const bool outside_is_blocked = outside_is_unknown && unknown_is_blocked_;
    unsigned int cell_x, cell_y;

    // the inflated cost at the center covers the inscribed circle
    if(!costmap_->worldToMap(x, y, cell_x, cell_y))
    {
      if(outside_is_blocked)
        return true;
    }
    else
    {
      const unsigned char cost = costmap_->getCost(cell_x, cell_y);
      if(cost == nav2_costmap_2d::LETHAL_OBSTACLE || cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE ||
          (cost == nav2_costmap_2d::NO_INFORMATION && unknown_is_blocked_))
        return true;
    }

    // which is all of a circular robot
    if(costmap_ros_->getUseRadius() || footprint_spec_.size() < 3)
      return false;

    std::vector<geometry_msgs::msg::Point> footprint;
    nav2_costmap_2d::transformFootprint(x, y, theta, footprint_spec_, footprint);

    // Check cell by cell instead of with footprintCost(), which returns the highest cost of all edges: unknown space at
    // one edge would hide an obstacle at another one, and a corner outside of the costmap could not be told from an obstacle.
    const auto toCell = [this](double position, double origin) {
        return static_cast<int>(std::floor((position - origin) / costmap_->getResolution()));
      };
    const int size_x = static_cast<int>(costmap_->getSizeInCellsX());
    const int size_y = static_cast<int>(costmap_->getSizeInCellsY());
    for(size_t i = 0; i < footprint.size(); i++)
    {
      const geometry_msgs::msg::Point& start = footprint[i];
      const geometry_msgs::msg::Point& end = footprint[(i + 1) % footprint.size()];

      for(nav2_util::LineIterator line(
            toCell(start.x, costmap_->getOriginX()), toCell(start.y, costmap_->getOriginY()),
            toCell(end.x, costmap_->getOriginX()), toCell(end.y, costmap_->getOriginY()));
          line.isValid(); line.advance())
      {
        if(line.getX() < 0 || line.getY() < 0 || line.getX() >= size_x || line.getY() >= size_y)
        {
          if(outside_is_blocked)
            return true;
          continue;
        }

        const unsigned char cost = costmap_->getCost(line.getX(), line.getY());
        if(cost == nav2_costmap_2d::LETHAL_OBSTACLE || (cost == nav2_costmap_2d::NO_INFORMATION && unknown_is_blocked_))
          return true;
      }
    }

    return false;
  }


  bool EBandPlanner::isBandInCollision(const std::vector<Bubble>& band)
  {
    if(costmap_ros_->getUseRadius())
      return false;

    footprint_spec_ = costmap_ros_->getRobotFootprint();

    std::vector<geometry_msgs::msg::Pose2D> poses(band.size());
    for(size_t i = 0; i < band.size(); i++)
      PoseToPose2D(band[i].center.pose, poses[i]);
    const geometry_msgs::msg::Pose2D& goal = poses.back();

    // the only bubbles with a heading the robot certainly has or gets are the robot itself and the goal - some global
    // planners do not set a heading for the poses in between
    if(isPoseInCollision(poses.front().x, poses.front().y, poses.front().theta, false))
      return true;
    if(band_ends_at_goal_ && isPoseInCollision(goal.x, goal.y, goal.theta, false))
      return true;

    for(size_t i = 0; i + 1 < poses.size(); i++)
    {
      const double diff_x = poses[i + 1].x - poses[i].x;
      const double diff_y = poses[i + 1].y - poses[i].y;
      const double diff_theta = angles::shortest_angular_distance(poses[i].theta, poses[i + 1].theta);
      const double length = std::hypot(diff_x, diff_y);
      if(length <= tiny_bubble_distance_)
        continue;

      const double heading = atan2(diff_y, diff_x);
      const int steps = std::max(1, (int) std::ceil(length / costmap_->getResolution()));
      for(int j = 0; j <= steps; j++)
      {
        const double ratio = ((double) j) / steps;
        const double x = poses[i].x + ratio * diff_x;
        const double y = poses[i].y + ratio * diff_y;
        double theta = heading;

        if(band_ends_at_goal_)
        {
          // close to the goal the controller no longer turns the robot into the direction of travel
          const double goal_distance = std::hypot(goal.x - x, goal.y - y);
          if(!differential_drive_ && goal_distance <= rotation_correction_threshold_)
            theta = poses[i].theta + ratio * diff_theta;
          else if(goal_distance <= xy_goal_tolerance_)
            continue;
        }

        if(isPoseInCollision(x, y, theta, false))
          return true;
      }
    }

    return false;
  }


  bool EBandPlanner::refineBand(std::vector<Bubble>& band)
  {
    // check if plugin initialized
    if(!initialized_)
    {
      RCLCPP_ERROR(logger_, "This planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    // check if band valid (minimum 2 bubbles)
    if(band.size() < 2)
    {
      RCLCPP_WARN(logger_, "Attempt to convert empty band to plan. Valid band needs to have at least 2 Frames. This one has %d.", ((int) band.size()) );
      return false;
    }

    // instantiate local variables
    bool success;
    std::vector<Bubble> tmp_band;
    std::vector<Bubble>::iterator start_iter, end_iter;

    // remove redundant Bubbles and fill gabs recursively
    tmp_band = band;
    start_iter = tmp_band.begin();
    end_iter = (tmp_band.end() - 1); // -1 because .end() points "past the end"!

    success = removeAndFill(tmp_band, start_iter, end_iter);

    if(!success)
      RCLCPP_DEBUG(logger_, "Band is broken. Could not close gaps.");
    else
    {
#ifdef DEBUG_EBAND_
      RCLCPP_DEBUG(logger_, "Recursive filling and removing DONE");
#endif
      band = tmp_band;
    }

    return success;
  }


  bool EBandPlanner::removeAndFill(std::vector<Bubble>& band, std::vector<Bubble>::iterator& start_iter,std::vector<Bubble>::iterator& end_iter)
  {
    // instantiate local variables
    bool overlap;
    std::vector<Bubble>::iterator tmp_iter;
    int mid_int, diff_int;

#ifdef DEBUG_EBAND_
    int debug_dist_start, debug_dist_iters;
    debug_dist_start = std::distance(band.begin(), start_iter);
    debug_dist_iters = std::distance(start_iter, end_iter);
    RCLCPP_DEBUG(logger_, "Refining Recursive - Check if Bubbles %d and %d overlapp. Total size of band %d.", debug_dist_start, (debug_dist_start + debug_dist_iters), ((int) band.size()) );
#endif

    // check that iterators are still valid
    assert( start_iter >= band.begin() );
    assert( end_iter < band.end() ); // "<" because .end() points _behind_ last element of vector
    assert( start_iter < end_iter );

    // check whether start and end bubbles of this intervall overlap
    overlap = checkOverlap(*start_iter, *end_iter);

    if(overlap)
    {

#ifdef DEBUG_EBAND_
      RCLCPP_DEBUG(logger_, "Refining Recursive - Bubbles overlapp, check for redundancies");
#endif

      // if there are bubbles between start and end of intervall remove them (they are redundant as start and end of intervall do overlap)
      if((start_iter + 1) < end_iter)
      {
#ifdef DEBUG_EBAND_
        RCLCPP_DEBUG(logger_, "Refining Recursive - Bubbles overlapp, removing Bubbles %d to %d.", (debug_dist_start + 1), (debug_dist_start + debug_dist_iters -1));
#endif

        // erase bubbles between start and end (but not start and end themself) and get new iterator to end (old one is invalid)
        tmp_iter = band.erase((start_iter+1), end_iter);

        // write back changed iterator pointing to the end of the intervall
        end_iter = tmp_iter;
      }

#ifdef DEBUG_EBAND_
      RCLCPP_DEBUG(logger_, "Refining Recursive - Bubbles overlapp - DONE");
#endif

      // we are done here (leaf of this branch is reached)
      return true;
    }


    // if bubbles do not overlap -> check whether there are still bubbles between start and end
    if((start_iter + 1) < end_iter)
    {
#ifdef DEBUG_EBAND_
      RCLCPP_DEBUG(logger_, "Refining Recursive - Bubbles do not overlapp, go one recursion deeper");
#endif

      // split remaining sequence of bubbles
      // get distance between start and end iterator for this intervall
      mid_int = std::distance(start_iter, end_iter);
      mid_int = mid_int/2; // division by integer implies floor (round down)

      // now get iterator pointing to the middle (roughly)
      tmp_iter = start_iter + mid_int;
      // and realative position of end_iter to tmp_iter
      diff_int = (int) std::distance(tmp_iter, end_iter);

      // after all this arithmetics - check that iterators are still valid
      assert( start_iter >= band.begin() );
      assert( end_iter < band.end() ); // "<" because .end() points _behind_ last element of vector
      assert( start_iter < end_iter );


      // and call removeAndFill recursively for the left intervall
      if(!removeAndFill(band, start_iter, tmp_iter))
      {
        // band is broken in this intervall and could not be fixed
        return false;
      }

      // carefull at this point!!! if we filled in or removed bubbles end_iter is not valid anymore
      // but the relative position towards tmp_iter is still the same and tmp_iter was kept valid in the lower recursion steps
      end_iter = tmp_iter + diff_int;

      // check that iterators are still valid - one more time
      assert( start_iter >= band.begin() );
      assert( end_iter < band.end() ); // "<" because .end() points _behind_ last element of vector
      assert( (start_iter < tmp_iter) && (tmp_iter < end_iter) );


      // o.k. we are done with left hand intervall now do the same for the right hand intervall
      // but first get relative position of start and tmp iter
      diff_int = (int) std::distance(start_iter, tmp_iter);
      if(!removeAndFill(band, tmp_iter, end_iter))
      {
        // band is broken in this intervall and could not be fixed
        return false;
      }

      // if we filled in bubbles vector might have been reallocated -> start_iter might be invalid
      start_iter = tmp_iter - diff_int;

      // check that iterators are still valid - almost done
      assert( start_iter >= band.begin() );
      assert( end_iter < band.end() ); // "<" because .end() points _behind_ last element of vector
      assert( (start_iter < tmp_iter) && (tmp_iter < end_iter) );


      // we reached the leaf but we are not yet done
      // -> we know that there are no redundant elements in the left intervall taken on its own
      // -> and we know the same holds for the right intervall
      // but the middle bubble itself might be redundant -> check it
      if(checkOverlap(*(tmp_iter-1), *(tmp_iter+1)))
      {
#ifdef DEBUG_EBAND_
        RCLCPP_DEBUG(logger_, "Refining Recursive - Removing middle bubble");
#endif

        // again: get distance between (tmp_iter + 1) and end_iter, (+1 because we will erase tmp_iter itself)
        diff_int = (int) std::distance((tmp_iter + 1), end_iter);

        // remove middle bubble and correct end_iter
        tmp_iter = band.erase(tmp_iter);
        end_iter = tmp_iter + diff_int;
      }

      // check that iterators are still valid - almost almost
      assert( start_iter >= band.begin() );
      assert( end_iter < band.end() ); // "<" because .end() points _behind_ last element of vector
      assert( start_iter < end_iter );

#ifdef DEBUG_EBAND_
      RCLCPP_DEBUG(logger_, "Refining Recursive - Bubbles do not overlapp, go one recursion deeper DONE");
#endif

      //now we are done with this case
      return true;
    }


#ifdef DEBUG_EBAND_
    RCLCPP_DEBUG(logger_, "Refining Recursive - Gap detected, fill recursive");
#endif

    // last possible case -> bubbles do not overlap AND there are nor bubbles in between -> try to fill gap recursively
    if(!fillGap(band, start_iter, end_iter))
    {
      // band is broken in this intervall and could not be fixed (this should only be called on a leaf, so we put a log_out here;)
      RCLCPP_DEBUG(logger_, "Failed to fill gap between bubble %d and %d.", (int) distance(band.begin(), start_iter), (int) distance(band.begin(), end_iter) );
      return false;
    }

#ifdef DEBUG_EBAND_
    RCLCPP_DEBUG(logger_, "Refining Recursive - Gap detected, fill recursive DONE");
#endif

    // we could fill the gap (reached leaf of this branch)
    return true;
  }


  bool EBandPlanner::fillGap(std::vector<Bubble>& band, std::vector<Bubble>::iterator& start_iter,std::vector<Bubble>::iterator& end_iter)
  {
    // insert bubbles in the middle between not-overlapping bubbles (e.g. (Dist > Size Bub1) && (Dist > Size Bub2) )
    // repeat until gaps are closed

    // instantiate local variables
    double distance = 0.0;
    Bubble interpolated_bubble;
    geometry_msgs::msg::PoseStamped interpolated_center;
    std::vector<Bubble>::iterator tmp_iter;
    int diff_int, start_num, end_num;

    // make sure this method was called for a valid element in the forces or bubbles vector
    assert( start_iter >= band.begin() );
    assert( end_iter < band.end() ); // "<" because .end() points _behind_ last element of vector
    assert( start_iter < end_iter );


#ifdef DEBUG_EBAND_
    RCLCPP_DEBUG(logger_, "Fill recursive - interpolate");
#endif

    // interpolate between bubbles [depends kinematic]
    if(!interpolateBubbles(start_iter->center, end_iter->center, interpolated_center))
    {
      // interpolation failed (for whatever reason), so return with false
      start_num = std::distance(band.begin(), start_iter);
      end_num = std::distance(band.begin(), end_iter);
      RCLCPP_DEBUG(logger_, "Interpolation failed while trying to fill gap between bubble %d and %d.", start_num, end_num);
      return false;
    }


#ifdef DEBUG_EBAND_
    RCLCPP_DEBUG(logger_, "Fill recursive - calc expansion of interpolated bubble");
#endif

    // calc Size of Bubbles by calculating Dist to nearest Obstacle [depends kinematic, environment]
    if(!calcObstacleKinematicDistance(interpolated_center.pose, distance))
    {
      // pose probably outside map coordinates
      start_num = std::distance(band.begin(), start_iter);
      end_num = std::distance(band.begin(), end_iter);
      RCLCPP_DEBUG(logger_, "Calculation of Distance failed for interpolated bubble - failed to fill gap between bubble %d and %d.", start_num, end_num);
      return false;
    }

    if(distance <= tiny_bubble_expansion_)
    {
      // band broken! frame must not be immediately in collision -> otherwise calculation of gradient will later be invalid
      start_num = std::distance(band.begin(), start_iter);
      end_num = std::distance(band.begin(), end_iter);
      RCLCPP_DEBUG(logger_, "Interpolated Bubble in Collision - failed to fill gap between bubble %d and %d.", start_num, end_num);
      // TODO this means only that there is an obstacle on the direct interconnection between the bubbles - think about repair or rescue strategies -
      return false;
    }


#ifdef DEBUG_EBAND_
    RCLCPP_DEBUG(logger_, "Fill recursive - inserting interpolated bubble at (%f, %f), with expansion %f", interpolated_center.pose.position.x, interpolated_center.pose.position.y, distance);
#endif

    // insert bubble and assign center and expansion
    interpolated_bubble.center = interpolated_center;
    interpolated_bubble.expansion = distance;
    // insert bubble (vector.insert() inserts elements before given iterator) and get iterator pointing to it
    tmp_iter = band.insert(end_iter, interpolated_bubble);
    // insert is a little bit more tricky than erase, as it may require reallocation of the vector -> start and end iter could be invalid
    start_iter = tmp_iter - 1;
    end_iter = tmp_iter + 1;

    // check that iterators are still valid - just in case :)
    assert( start_iter >= band.begin() );
    assert( end_iter < band.end() ); // "<" because .end() points _behind_ last element of vector
    assert( (start_iter < tmp_iter) && (tmp_iter < end_iter) );


#ifdef DEBUG_EBAND_
    RCLCPP_DEBUG(logger_, "Fill recursive - check overlap interpolated bubble and first bubble");
#endif

    // we have now two intervalls (left and right of inserted bubble) which need to be checked again and filled if neccessary
    if(!checkOverlap(*start_iter, *tmp_iter))
    {

#ifdef DEBUG_EBAND
      RCLCPP_DEBUG(logger_, "Fill recursive - gap btw. interpolated and first bubble - fill recursive");
#endif

      // gap in left intervall -> try to fill
      if(!fillGap(band, start_iter, tmp_iter))
      {
        // band is broken in this intervall and could not be fixed
        return false;
      }
      // bubbles were inserted -> make sure to keep end_iter iterator valid
      end_iter = tmp_iter + 1;
    }

    // check that iterators are still valid - just in case :)
    assert( start_iter >= band.begin() );
    assert( end_iter < band.end() ); // "<" because .end() points _behind_ last element of vector
    assert( (start_iter < tmp_iter) && (tmp_iter < end_iter) );


#ifdef DEBUG_EBAND_
    RCLCPP_DEBUG(logger_, "Fill recursive - check overlap interpolated bubble and second bubble");
#endif

    if(!checkOverlap(*tmp_iter, *end_iter))
    {

#ifdef DEBUG_EBAND_
      RCLCPP_DEBUG(logger_, "Fill recursive - gap btw. interpolated and second bubble - fill recursive");
#endif

      // get distance between start_iter and tmp_iter before filling right intervall (in case of reallocation of vector)
      diff_int = (int) std::distance(start_iter, tmp_iter);

      // gap in left intervall -> try to fill
      if(!fillGap(band, tmp_iter, end_iter))
      {
        // band is broken in this intervall and could not be fixed
        return false;
      }
      // bubbles were inserted -> make sure to keep start_iter iterator valid
      start_iter = tmp_iter - diff_int;
    }

    // check that iterators are still valid - just in case :)
    assert( start_iter >= band.begin() );
    assert( end_iter < band.end() ); // "<" because .end() points _behind_ last element of vector
    assert( (start_iter < tmp_iter) && (tmp_iter < end_iter) );


#ifdef DEBUG_EBAND_
    RCLCPP_DEBUG(logger_, "Fill recursive - gap closed");
#endif

    // bubbles overlap, iterators are kept valid -> done
    return true;
  }


  // optimization

  bool EBandPlanner::modifyBandArtificialForce(std::vector<Bubble>& band)
  {
    if(band.empty())
    {
      RCLCPP_ERROR(logger_, "Trying to modify an empty band.");
      return false;
    }

    if(band.size() <= 2)
    {
      // nothing to do here -> we can stop right away
      return true;
    }

    std::vector<geometry_msgs::msg::WrenchStamped> internal_forces, external_forces, forces;
    geometry_msgs::msg::WrenchStamped wrench;

#ifdef DEBUG_EBAND_
    //publish original band
    if(visualization_)
      eband_visual_->publishBand("bubbles", band);
#endif

    // init variables to calm down debug warnings
    wrench.header.stamp = clock_->now();
    wrench.header.frame_id = band[0].center.header.frame_id;
    wrench.wrench.force.x = 0.0;
    wrench.wrench.force.y = 0.0;
    wrench.wrench.force.z = 0.0;
    wrench.wrench.torque.x = 0.0;
    wrench.wrench.torque.y = 0.0;
    wrench.wrench.torque.z = 0.0;
    internal_forces.assign(band.size(), wrench);
    external_forces = internal_forces;
    forces = internal_forces;

    // TODO log timigs of planner
    // instantiate variables for timing
    //ros::Time time_stamp1, time_stamp2;
    //ros::Duration duration;
    //time_stamp1 = clock_->now();

    // due to refinement band might change its size -> use while loop
    int i = 1;
    bool forward = true; // cycle 1xforwards and 1xbackwards through band
    while( (i>0) && (i < ((int) band.size() - 1)) )
    {
      RCLCPP_DEBUG(logger_, "Modifying bubble %d.", i);


#ifdef DEBUG_EBAND_
      RCLCPP_DEBUG(logger_, "Calculating internal force for bubble %d.", i);
#endif

      if(!calcInternalForces(i, band, band.at(i), internal_forces.at(i)))
      {
        // calculation of internal forces failed - stopping optimization
        RCLCPP_DEBUG(logger_, "Calculation of internal forces failed");
        return false;
      }

#ifdef DEBUG_EBAND_
      if(visualization_)
        // publish internal forces
        eband_visual_->publishForce("internal_forces", i, eband_visual_->blue, internal_forces[i], band[i]);
      // Log out debug info about next step
      RCLCPP_DEBUG(logger_, "Calculating external force for bubble %d.", i);
#endif


      //if(!calcExternalForces(i, band, external_forces))
      if(!calcExternalForces(i, band.at(i), external_forces.at(i)))
      {
        // calculation of External Forces failed - stopping optimization
        RCLCPP_DEBUG(logger_, "Calculation of external forces failed");
        return false;
      }

#ifdef DEBUG_EBAND_
      if(visualization_)
        //publish external forces
        eband_visual_->publishForce("external_forces", i, eband_visual_->red, external_forces[i], band[i]);
      // Log out debug info about next step
      RCLCPP_DEBUG(logger_, "Superposing internal and external forces");
#endif


      // sum up external and internal forces over all bubbles
      forces.at(i).wrench.force.x = internal_forces.at(i).wrench.force.x + external_forces.at(i).wrench.force.x;
      forces.at(i).wrench.force.y = internal_forces.at(i).wrench.force.y + external_forces.at(i).wrench.force.y;
      forces.at(i).wrench.force.z = internal_forces.at(i).wrench.force.z + external_forces.at(i).wrench.force.z;

      forces.at(i).wrench.torque.x = internal_forces.at(i).wrench.torque.x + external_forces.at(i).wrench.torque.x;
      forces.at(i).wrench.torque.y = internal_forces.at(i).wrench.torque.y + external_forces.at(i).wrench.torque.y;
      forces.at(i).wrench.torque.z = internal_forces.at(i).wrench.torque.z + external_forces.at(i).wrench.torque.z;

      addPlanForce(band.at(i), forces.at(i));

#ifdef DEBUG_EBAND_
      RCLCPP_DEBUG(logger_, "Superpose forces: (x, y, theta) = (%f, %f, %f)", forces.at(i).wrench.force.x, forces.at(i).wrench.force.y, forces.at(i).wrench.torque.z);
      RCLCPP_DEBUG(logger_, "Supressing tangential forces");
#endif

      if(!suppressTangentialForces(i, band, forces.at(i)))
      {
        // suppression of tangential forces failed
        RCLCPP_DEBUG(logger_, "Supression of tangential forces failed");
        return false;
      }

#ifdef DEBUG_EBAND_
      if(visualization_)
        //publish resulting forces
        eband_visual_->publishForce("resulting_forces", i, eband_visual_->green, forces[i], band[i]);
#endif


      RCLCPP_DEBUG(logger_, "Applying forces to modify band");
      if(!applyForces(i, band, forces))
      {
        // band invalid
        RCLCPP_DEBUG(logger_, "Band is invalid - Stopping Modification");
        return false;
      }

#ifdef DEBUG_EBAND_
      if(visualization_)
      {
        // publish band with changed bubble at resulting position
        eband_visual_->publishBand("bubbles", band);
        rclcpp::sleep_for(std::chrono::milliseconds(10));
      }
#endif


      //next bubble
      if(forward)
      {
        i++;
        if(i == ((int) band.size() - 1))
        {
          // reached end of band - start backwards cycle until at start again - then stop
          forward = false;
          i--;
          RCLCPP_DEBUG(logger_, "Optimization Elastic Band - Forward cycle done, starting backward cycle");
        }
      }
      else
      {
        i--;
      }
    }

    return true;
  }


  bool EBandPlanner::applyForces(int bubble_num, std::vector<Bubble>& band, std::vector<geometry_msgs::msg::WrenchStamped> forces)
  {
    //cycle over all bubbles except first and last (these are fixed)
    if(band.size() <= 2)
    {
      // nothing to do here -> we can stop right away - no forces calculated
      return true;
    }

    geometry_msgs::msg::Pose2D bubble_pose2D, new_bubble_pose2D;
    geometry_msgs::msg::Pose bubble_pose, new_bubble_pose;
    geometry_msgs::msg::Twist bubble_jump;
    Bubble new_bubble = band.at(bubble_num);
    double distance;


    // move bubble
    bubble_pose = band.at(bubble_num).center.pose;
    PoseToPose2D(bubble_pose, bubble_pose2D);

    // move according to bubble_new = bubble_old + alpha*force -> we choose alpha to be the current expansion of the modified bubble
    bubble_jump.linear.x = band.at(bubble_num).expansion*forces.at(bubble_num).wrench.force.x;
    bubble_jump.linear.y = band.at(bubble_num).expansion*forces.at(bubble_num).wrench.force.y;
    bubble_jump.linear.z = 0.0;
    bubble_jump.angular.x = 0.0;
    bubble_jump.angular.y = 0.0;
    bubble_jump.angular.z = band.at(bubble_num).expansion/getCircumscribedRadius(*costmap_ros_) * forces.at(bubble_num).wrench.torque.z;
    bubble_jump.angular.z = angles::normalize_angle(bubble_jump.angular.z);

    // apply changes to calc tmp bubble position
    new_bubble_pose2D.x = bubble_pose2D.x + bubble_jump.linear.x;
    new_bubble_pose2D.y = bubble_pose2D.y + bubble_jump.linear.y;
    new_bubble_pose2D.theta = bubble_pose2D.theta + bubble_jump.angular.z;
    new_bubble_pose2D.theta = angles::normalize_angle(new_bubble_pose2D.theta);

    // apply changes to local copy
    Pose2DToPose(new_bubble_pose, new_bubble_pose2D);
    new_bubble.center.pose = new_bubble_pose;

#ifdef DEBUG_EBAND_
    RCLCPP_DEBUG(logger_, "Try moving bubble %d at (%f, %f, %f) by (%f, %f, %f).", bubble_num, bubble_pose2D.x, bubble_pose2D.y, bubble_pose2D.theta,
        bubble_jump.linear.x, bubble_jump.linear.y, bubble_jump.angular.z);
#endif


    // check validity of moved bubble

    // recalc expansion of bubble -> calc Size of Bubbles by calculating Dist to nearest Obstacle [depends kinematic, environment]
    if(!calcObstacleKinematicDistance(new_bubble_pose, distance))
    {
      RCLCPP_DEBUG(logger_, "Calculation of Distance failed. Frame %d of %d Probably outside map. Discarding Changes", bubble_num, ((int) band.size()) );

#ifdef DEBUG_EBAND_
      if(visualization_)
        eband_visual_->publishBubble("bubble_hypo", bubble_num, eband_visual_->red, new_bubble);
#endif

      // this bubble must not be changed, but band is still valid -> continue with other bubbles
      return true;
    }

    if(distance <= tiny_bubble_expansion_)
    {
      // frame must not be immediately in collision -> otherwise calculation of gradient will later be invalid
      RCLCPP_DEBUG(logger_, "Calculation of Distance failed. Frame %d of %d in collision. Plan invalid. Discarding Changes", bubble_num, ((int) band.size()) );

#ifdef DEBUG_EBAND_
      if(visualization_)
        eband_visual_->publishBubble("bubble_hypo", bubble_num, eband_visual_->red, new_bubble);
#endif

      // this bubble must not be changed, but band is still valid -> continue with other bubbles
      return true;
    }

    // so far o.k. -> assign distance to new bubble
    new_bubble.expansion = distance;


    // check whether step was reasonable

    geometry_msgs::msg::WrenchStamped new_bubble_force = forces.at(bubble_num);

    // check whether we get a valid force calculation here
    if(!getForcesAt(bubble_num, band, new_bubble, new_bubble_force))
    {
      // error during calculation of forces for the new position - discard changes
      RCLCPP_DEBUG(logger_, "Cannot calculate forces on bubble %d at new position - discarding changes", bubble_num);
      return true;
    }

#ifdef DEBUG_EBAND_
    RCLCPP_DEBUG(logger_, "Check for zero-crossings in force on bubble %d", bubble_num);
#endif

    // check for zero-crossings in the force-vector
    double checksum_zero, abs_new_force, abs_old_force;

    // project force-vectors onto each other
    checksum_zero = (new_bubble_force.wrench.force.x * forces.at(bubble_num).wrench.force.x) +
      (new_bubble_force.wrench.force.y * forces.at(bubble_num).wrench.force.y) +
      (new_bubble_force.wrench.torque.z * forces.at(bubble_num).wrench.torque.z);

    // if sign changes and ...
    if(checksum_zero < 0.0)
    {
      RCLCPP_DEBUG(logger_, "Detected zero-crossings in force on bubble %d. Checking total change in force.", bubble_num);
      // check the absolute values of the two vectors
      abs_new_force = sqrt( (new_bubble_force.wrench.force.x * new_bubble_force.wrench.force.x) +
          (new_bubble_force.wrench.force.y * new_bubble_force.wrench.force.y) +
          (new_bubble_force.wrench.torque.z * new_bubble_force.wrench.torque.z) );
      abs_old_force = sqrt( (forces.at(bubble_num).wrench.force.x * forces.at(bubble_num).wrench.force.x) +
          (forces.at(bubble_num).wrench.force.y * forces.at(bubble_num).wrench.force.y) +
          (forces.at(bubble_num).wrench.torque.z * forces.at(bubble_num).wrench.torque.z) );

      // force still has a significant high value (> ~75% of old force by default)
      if( (abs_new_force > equilibrium_relative_overshoot_ * abs_old_force) && (abs_new_force > significant_force_) )
      {
        RCLCPP_DEBUG(logger_, "Detected significante change in force (%f to %f) on bubble %d. Entering Recursive Approximation.", abs_old_force, abs_new_force, bubble_num);
        // o.k. now we really have to take a closer look -> start recursive approximation to equilibrium-point
        int curr_recursion_depth = 0;
        geometry_msgs::msg::Twist new_step_width;
        Bubble curr_bubble = band.at(bubble_num);
        geometry_msgs::msg::WrenchStamped curr_bubble_force = forces.at(bubble_num);

        // half step size
        new_step_width.linear.x = 0.5*bubble_jump.linear.x;
        new_step_width.linear.y = 0.5*bubble_jump.linear.y;
        new_step_width.linear.z = 0.5*bubble_jump.linear.z;
        new_step_width.angular.x = 0.5*bubble_jump.angular.x;
        new_step_width.angular.y = 0.5*bubble_jump.angular.y;
        new_step_width.angular.z = 0.5*bubble_jump.angular.z;

        // one step deeper into the recursion
        if(moveApproximateEquilibrium(bubble_num, band, curr_bubble, curr_bubble_force, new_step_width, curr_recursion_depth))
        {
          // done with recursion - change bubble and hand it back
          new_bubble = curr_bubble;

#ifdef DEBUG_EBAND_
          geometry_msgs::msg::Pose2D curr_bubble_pose2D;
          PoseToPose2D(curr_bubble.center.pose, curr_bubble_pose2D);
          RCLCPP_DEBUG(logger_, "Instead - Try moving bubble %d at (%f, %f, %f) by (%f, %f, %f) to (%f, %f, %f).",
              bubble_num, bubble_pose2D.x, bubble_pose2D.y, bubble_pose2D.theta,
              new_step_width.linear.x, new_step_width.linear.y, new_step_width.angular.z,
              curr_bubble_pose2D.x, curr_bubble_pose2D.y, curr_bubble_pose2D.theta);
#endif
        }
      }
    }


    // check validity of resulting band (given the moved bubble)

    // TODO use this routine not only to check whether gap can be filled but also to fill gap (if possible)
    // get local copy of band, set new position of moved bubble and init iterators
    std::vector<Bubble> tmp_band = band;
    std::vector<Bubble>::iterator start_iter, end_iter;
    tmp_band.at(bubble_num) = new_bubble;
    start_iter = tmp_band.begin();

    // check left connection (bubble and bubble-1)
    start_iter = start_iter + bubble_num - 1;
    end_iter = start_iter + 1;

    // check Overlap - if bubbles do not overlap try to fill gap
    if(!checkOverlap(*start_iter, *end_iter))
    {
      if(!fillGap(tmp_band, start_iter, end_iter))
      {
        RCLCPP_DEBUG(logger_, "Bubble at new position cannot be connected to neighbour. Discarding changes.");
        // this bubble must not be changed, but band is still valid -> continue with other bubbles
        return true;
      }
    }


    // get fresh copy of band, set new position of bubble again and reinit iterators
    tmp_band = band;
    tmp_band.at(bubble_num) = new_bubble;
    start_iter = tmp_band.begin();

    // check right connection (bubble and bubble +1)
    start_iter = start_iter + bubble_num;
    end_iter = start_iter + 1;

    // check Overlap - if bubbles do not overlap try to fill gap
    if(!checkOverlap(*start_iter, *end_iter))
    {
      if(!fillGap(tmp_band, start_iter, end_iter))
      {
        RCLCPP_DEBUG(logger_, "Bubble at new position cannot be connected to neighbour. Discarding changes.");
        // this bubble must not be changed, but band is still valid -> continue with other bubbles
        return true;
      }
    }


    // check successful - bubble and band valid apply changes

#ifdef DEBUG_EBAND_
    RCLCPP_DEBUG(logger_, "Frame %d of %d: Check successful - bubble and band valid. Applying Changes", bubble_num, ((int) band.size()) );
#endif

    band.at(bubble_num) = new_bubble;

    return true;
  }


  bool EBandPlanner::moveApproximateEquilibrium(const int& bubble_num, const std::vector<Bubble>& band, Bubble& curr_bubble,
      const geometry_msgs::msg::WrenchStamped& curr_bubble_force, geometry_msgs::msg::Twist& curr_step_width, const int& curr_recursion_depth)
  {

    double distance;
    Bubble new_bubble = curr_bubble;
    geometry_msgs::msg::Pose2D new_bubble_pose2D, curr_bubble_pose2D;
    geometry_msgs::msg::WrenchStamped new_bubble_force = curr_bubble_force;

    // move bubble
    PoseToPose2D(curr_bubble.center.pose, curr_bubble_pose2D);
    PoseToPose2D(new_bubble.center.pose, new_bubble_pose2D);

    // apply changes to calculate tmp bubble position
    new_bubble_pose2D.x = curr_bubble_pose2D.x + curr_step_width.linear.x;
    new_bubble_pose2D.y = curr_bubble_pose2D.y + curr_step_width.linear.y;
    new_bubble_pose2D.theta = curr_bubble_pose2D.theta + curr_step_width.angular.z;
    new_bubble_pose2D.theta = angles::normalize_angle(new_bubble_pose2D.theta);

    // apply changes to local copy
    Pose2DToPose(new_bubble.center.pose, new_bubble_pose2D);


    // check validity of moved bubble

    // recalc expansion of bubble -> calc Size of Bubbles by calculating Dist to nearest Obstacle [depends kinematic, environment]
    if(!calcObstacleKinematicDistance(new_bubble.center.pose, distance))
      return false;

    // we wont be able to calculate forces later on
    if(distance == 0.0)
      return false;


    // so far o.k. -> assign distance to new bubble
    new_bubble.expansion = distance;

    // check whether we get a valid force calculation here
    if(!getForcesAt(bubble_num, band, new_bubble, new_bubble_force))
      return false;

    // great - lets store this - this is better then what we had so far
    curr_bubble = new_bubble;

    // if everything is fine and we reached our maximum recursion depth
    if(curr_recursion_depth >= max_recursion_depth_approx_equi_)
      // break recursion at this point
      return true;


    // now - let's check for zero-crossing

#ifdef DEBUG_EBAND_
    RCLCPP_DEBUG(logger_, "Check for zero-crossings in force on bubble %d - Recursion %d", bubble_num, curr_recursion_depth);
#endif

    double checksum_zero, abs_new_force, abs_old_force;
    int new_recursion_depth;
    geometry_msgs::msg::Twist new_step_width;

    // check zero-crossing by projecting force-vectors onto each other
    checksum_zero = (new_bubble_force.wrench.force.x * curr_bubble_force.wrench.force.x) +
      (new_bubble_force.wrench.force.y * curr_bubble_force.wrench.force.y) +
      (new_bubble_force.wrench.torque.z * curr_bubble_force.wrench.torque.z);

    if(checksum_zero < 0.0)
    {
#ifdef DEBUG_EBAND_
      RCLCPP_DEBUG(logger_, "Detected zero-crossings in force on bubble %d - Recursion %d. Checking total change in force.", bubble_num, curr_recursion_depth);
#endif

      // check the absolute values of the two vectors
      abs_new_force = sqrt( (new_bubble_force.wrench.force.x * new_bubble_force.wrench.force.x) +
          (new_bubble_force.wrench.force.y * new_bubble_force.wrench.force.y) +
          (new_bubble_force.wrench.torque.z * new_bubble_force.wrench.torque.z) );
      abs_old_force = sqrt( (curr_bubble_force.wrench.force.x * curr_bubble_force.wrench.force.x) +
          (curr_bubble_force.wrench.force.y * curr_bubble_force.wrench.force.y) +
          (curr_bubble_force.wrench.torque.z * curr_bubble_force.wrench.torque.z) );

      if( (abs_new_force > equilibrium_relative_overshoot_ * abs_old_force) && (abs_new_force > significant_force_) )
      {
#ifdef DEBUG_EBAND_
        RCLCPP_DEBUG(logger_, "Detected significant change in force (%f to %f) on bubble %d - Recursion %d. Going one Recursion deeper.", abs_old_force, abs_new_force, bubble_num, curr_recursion_depth);
#endif

        // o.k. now we really have to take a closer look -> start recursive approximation to equilibrium-point
        new_recursion_depth = curr_recursion_depth + 1;
        // half step size - backward direction
        new_step_width.linear.x = -0.5*curr_step_width.linear.x;
        new_step_width.linear.y = -0.5*curr_step_width.linear.y;
        new_step_width.linear.z = -0.5*curr_step_width.linear.z;
        new_step_width.angular.x = -0.5*curr_step_width.angular.x;
        new_step_width.angular.y = -0.5*curr_step_width.angular.y;
        new_step_width.angular.z = -0.5*curr_step_width.angular.z;

        // one step deeper into the recursion
        if(moveApproximateEquilibrium(bubble_num, band, new_bubble, new_bubble_force, new_step_width, new_recursion_depth))
          // done with recursion - change bubble and hand it back
          curr_bubble = new_bubble;

        // otherwise - could not get a better value - return without change (curr_bubble as asigned above)
      }

      // otherwise - this is good enough for us - return with this value (curr_bubble as asigned above)
    }
    else
    {
#ifdef DEBUG_EBAND_
      RCLCPP_DEBUG(logger_, "No zero-crossings in force on bubble %d - Recursion %d. Continue walk in same direction. Going one recursion deeper.", bubble_num, curr_recursion_depth);
#endif

      // continue walk in same direction
      new_recursion_depth = curr_recursion_depth + 1;
      // half step size - backward direction
      new_step_width.linear.x = 0.5*curr_step_width.linear.x;
      new_step_width.linear.y = 0.5*curr_step_width.linear.y;
      new_step_width.linear.z = 0.5*curr_step_width.linear.z;
      new_step_width.angular.x = 0.5*curr_step_width.angular.x;
      new_step_width.angular.y = 0.5*curr_step_width.angular.y;
      new_step_width.angular.z = 0.5*curr_step_width.angular.z;

      // one step deeper into the recursion
      if(moveApproximateEquilibrium(bubble_num, band, new_bubble, new_bubble_force, new_step_width, new_recursion_depth))
        // done with recursion - change bubble and hand it back
        curr_bubble = new_bubble;

      // otherwise - could not get a better value - return without change (curr_bubble as asigned above)
    }

    // done
    return true;
  }


  bool EBandPlanner::getForcesAt(int bubble_num, std::vector<Bubble> band, Bubble curr_bubble, geometry_msgs::msg::WrenchStamped& forces)
  {
    geometry_msgs::msg::WrenchStamped internal_force, external_force;

    if(!calcInternalForces(bubble_num, band, curr_bubble, internal_force))
    {
      // calculation of internal forces failed - stopping optimization
      RCLCPP_DEBUG(logger_, "Calculation of internal forces failed");
      return false;
    }

    if(!calcExternalForces(bubble_num, curr_bubble, external_force))
    {
      // calculation of External Forces failed - stopping optimization
      RCLCPP_DEBUG(logger_, "Calculation of external forces failed");
      return false;
    }

    // sum up external and internal forces over all bubbles
    forces.wrench.force.x = internal_force.wrench.force.x + external_force.wrench.force.x;
    forces.wrench.force.y = internal_force.wrench.force.y + external_force.wrench.force.y;
    forces.wrench.force.z = internal_force.wrench.force.z + external_force.wrench.force.z;

    forces.wrench.torque.x = internal_force.wrench.torque.x + external_force.wrench.torque.x;
    forces.wrench.torque.y = internal_force.wrench.torque.y + external_force.wrench.torque.y;
    forces.wrench.torque.z = internal_force.wrench.torque.z + external_force.wrench.torque.z;

    addPlanForce(curr_bubble, forces);

    if(!suppressTangentialForces(bubble_num, band, forces))
    {
      // suppression of tangential forces failed
      RCLCPP_DEBUG(logger_, "Supression of tangential forces failed");
      return false;
    }

    return true;
  }


  bool EBandPlanner::calcInternalForces(int bubble_num, std::vector<Bubble> band, Bubble curr_bubble, geometry_msgs::msg::WrenchStamped& forces)
  {
    // check if plugin initialized
    if(!initialized_)
    {
      RCLCPP_ERROR(logger_, "This planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    //cycle over all bubbles except first and last (these are fixed)
    if(band.size() <= 2)
    {
      // nothing to do here -> we can stop right away - no forces calculated
      return true;
    }

    // init tmp variables
    double distance1, distance2;
    geometry_msgs::msg::Twist difference1, difference2;
    geometry_msgs::msg::Wrench wrench;

    // make sure this method was called for a valid element in the forces or bubbles vector
    assert( bubble_num > 0 );
    assert( bubble_num < ((int) band.size() - 1) );


    // get distance between bubbles
    if(!calcBubbleDistance(curr_bubble.center.pose, band[bubble_num-1].center.pose, distance1))
    {
      RCLCPP_ERROR(logger_, "Failed to calculate Distance between two bubbles. Aborting calculation of internal forces!");
      return false;
    }

    if(!calcBubbleDistance(curr_bubble.center.pose, band[bubble_num+1].center.pose, distance2))
    {
      RCLCPP_ERROR(logger_, "Failed to calculate Distance between two bubbles. Aborting calculation of internal forces!");
      return false;
    }

    // get (elementwise) difference bewtween bubbles
    if(!calcBubbleDifference(curr_bubble.center.pose, band[bubble_num-1].center.pose, difference1))
    {
      RCLCPP_ERROR(logger_, "Failed to calculate Difference between two bubbles. Aborting calculation of internal forces!");
      return false;
    }

    if(!calcBubbleDifference(curr_bubble.center.pose, band[bubble_num+1].center.pose, difference2))
    {
      RCLCPP_ERROR(logger_, "Failed to calculate Difference between two bubbles. Aborting calculation of internal forces!");
      return false;
    }

    // make sure to avoid division by  (almost) zero during force calculation (avoid numerical problems)
    // -> if difference/distance is (close to) zero then the force in this direction should be zero as well
    if(distance1 <= tiny_bubble_distance_)
      distance1 = 1000000.0;
    if(distance2 <= tiny_bubble_distance_)
      distance2 = 1000000.0;

    // now calculate wrench - forces model an elastic band and are normed (distance) to render forces for small and large bubbles the same
    wrench.force.x = internal_force_gain_*(difference1.linear.x/distance1 + difference2.linear.x/distance2);
    wrench.force.y = internal_force_gain_*(difference1.linear.y/distance1 + difference2.linear.y/distance2);
    wrench.force.z = internal_force_gain_*(difference1.linear.z/distance1 + difference2.linear.z/distance2);
    wrench.torque.x = internal_force_gain_*(difference1.angular.x/distance1 + difference2.angular.x/distance2);
    wrench.torque.y = internal_force_gain_*(difference1.angular.y/distance1 + difference2.angular.y/distance2);
    wrench.torque.z = internal_force_gain_*(difference1.angular.z/distance1 + difference2.angular.z/distance2);

#ifdef DEBUG_EBAND_
    RCLCPP_DEBUG(logger_, "Calculating internal forces: (x, y, theta) = (%f, %f, %f)", wrench.force.x, wrench.force.y, wrench.torque.z);
#endif

    // store wrench in vector
    forces.wrench = wrench;

    return true;
  }


  bool EBandPlanner::calcExternalForces(int bubble_num, Bubble curr_bubble, geometry_msgs::msg::WrenchStamped& forces)
  {
    // check if plugin initialized
    if(!initialized_)
    {
      RCLCPP_ERROR(logger_, "This planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    // init tmp variables
    double distance1, distance2;
    geometry_msgs::msg::Pose edge;
    geometry_msgs::msg::Pose2D edge_pose2D;
    geometry_msgs::msg::Wrench wrench;

    // with a clearance the force grows steadily from zero at the clearance to its full strength at an obstacle
    double gain = external_force_gain_;
    if(obstacle_clearance_ > 0.0)
      gain *= std::max(0.0, 1.0 - curr_bubble.expansion / obstacle_clearance_);


    // calculate delta-poses (on upper edge of bubble) for x-direction
    edge = curr_bubble.center.pose;
    edge.position.x = edge.position.x + curr_bubble.expansion;
    // get expansion on bubble at this point
    if(!calcObstacleKinematicDistance(edge, distance1))
    {
      RCLCPP_DEBUG(logger_, "Bubble %d probably at edge of map - cannot retrieve distance information to calculate external forces", bubble_num);
      // we cannot calculate external forces for this bubble - but still continue for the other bubbles
      return true;
    }
    // calculate delta-poses (on lower edge of bubble) for x-direction
    edge.position.x = edge.position.x - 2.0*curr_bubble.expansion;
    // get expansion on bubble at this point
    if(!calcObstacleKinematicDistance(edge, distance2))
    {
      RCLCPP_DEBUG(logger_, "Bubble %d probably at edge of map - cannot retrieve distance information to calculate external forces", bubble_num);
      // we cannot calculate external forces for this bubble - but still continue for the other bubbles
      return true;
    }

    // calculate difference-quotient (approx. of derivative) in x-direction
    if(curr_bubble.expansion <= tiny_bubble_expansion_)
    {
      // avoid division by (almost) zero to avoid numerical problems
      wrench.force.x = -gain*(distance2 - distance1)/(2.0*tiny_bubble_expansion_);
      // actually we should never end up here - band should have been considered as broken
      RCLCPP_DEBUG(logger_, "Calculating external forces on broken band. Bubble should have been removed. Local Planner probably ill configured");
    }
    else
      wrench.force.x = -gain*(distance2 - distance1)/(2.0*curr_bubble.expansion);
    // TODO above equations skip term to make forces continuous at end of influence region - test to add corresponding term


    // calculate delta-poses (on upper edge of bubble) for y-direction
    edge = curr_bubble.center.pose;
    edge.position.y = edge.position.y + curr_bubble.expansion;
    // get expansion on bubble at this point
    if(!calcObstacleKinematicDistance(edge, distance1))
    {
      RCLCPP_DEBUG(logger_, "Bubble %d probably at edge of map - cannot retrieve distance information to calculate external forces", bubble_num);
      // we cannot calculate external forces for this bubble - but still continue for the other bubbles
      return true;
    }
    // calculate delta-poses (on lower edge of bubble) for x-direction
    edge.position.y = edge.position.y - 2.0*curr_bubble.expansion;
    // get expansion on bubble at this point
    if(!calcObstacleKinematicDistance(edge, distance2))
    {
      RCLCPP_DEBUG(logger_, "Bubble %d probably at edge of map - cannot retrieve distance information to calculate external forces", bubble_num);
      // we cannot calculate external forces for this bubble - but still continue for the other bubbles
      return true;
    }

    // calculate difference-quotient (approx. of derivative) in x-direction
    if(curr_bubble.expansion <= tiny_bubble_expansion_)
    {
      // avoid division by (almost) zero to avoid numerical problems
      wrench.force.y = -gain*(distance2 - distance1)/(2.0*tiny_bubble_expansion_);
      // actually we should never end up here - band should have been considered as broken
      RCLCPP_DEBUG(logger_, "Calculating external forces on broken band. Bubble should have been removed. Local Planner probably ill configured");
    }
    else
      wrench.force.y = -gain*(distance2 - distance1)/(2.0*curr_bubble.expansion);
    // TODO above equations skip term to make forces continuous at end of influence region - test to add corresponsing term


    // no force in z-direction
    wrench.force.z = 0.0;


    // no torque around x and y axis
    wrench.torque.x = 0.0;
    wrench.torque.y = 0.0;


    // calculate delta-poses (on upper edge of bubble) for x-direction
    PoseToPose2D(curr_bubble.center.pose, edge_pose2D);
    edge_pose2D.theta = edge_pose2D.theta + (curr_bubble.expansion/getCircumscribedRadius(*costmap_ros_));
    edge_pose2D.theta = angles::normalize_angle(edge_pose2D.theta);
    PoseToPose2D(edge, edge_pose2D);
    // get expansion on bubble at this point
    if(!calcObstacleKinematicDistance(edge, distance1))
    {
      RCLCPP_DEBUG(logger_, "Bubble %d probably at edge of map - cannot retrieve distance information to calculate external forces", bubble_num);
      // we cannot calculate external forces for this bubble - but still continue for the other bubbles
      return true;
    }
    // calculate delta-poses (on lower edge of bubble) for x-direction
    edge_pose2D.theta = edge_pose2D.theta - 2.0*(curr_bubble.expansion/getCircumscribedRadius(*costmap_ros_));
    edge_pose2D.theta = angles::normalize_angle(edge_pose2D.theta);
    PoseToPose2D(edge, edge_pose2D);
    // get expansion on bubble at this point
    if(!calcObstacleKinematicDistance(edge, distance2))
    {
      RCLCPP_DEBUG(logger_, "Bubble %d probably at edge of map - cannot retrieve distance information to calculate external forces", bubble_num);
      // we cannot calculate external forces for this bubble - but still continue for the other bubbles
      return true;
    }

    // calculate difference-quotient (approx. of derivative) in x-direction
    if(curr_bubble.expansion <= tiny_bubble_expansion_)
    {
      // avoid division by (almost) zero to avoid numerical problems
      wrench.torque.z = -gain*(distance2 - distance1)/(2.0*tiny_bubble_expansion_);
      // actually we should never end up here - band should have been considered as broken
      RCLCPP_DEBUG(logger_, "Calculating external forces on broken band. Bubble should have been removed. Local Planner probably ill configured");
    }
    else
      wrench.torque.z = -gain*(distance2 - distance1)/(2.0*curr_bubble.expansion);
    // TODO above equations skip term to make forces continuous at end of influence region - test to add corresponsing term


#ifdef DEBUG_EBAND_
    RCLCPP_DEBUG(logger_, "Calculating external forces: (x, y, theta) = (%f, %f, %f)", wrench.force.x, wrench.force.y, wrench.torque.z);
#endif

    // assign wrench to forces vector
    forces.wrench = wrench;

    return true;
  }


  void EBandPlanner::addPlanForce(const Bubble& curr_bubble, geometry_msgs::msg::WrenchStamped& forces)
  {
    if(plan_force_gain_ <= 0.0 || obstacle_clearance_ <= 0.0 || global_plan_.size() < 2)
      return;

    // vector to the closest point on the segments of the plan
    const geometry_msgs::msg::Point& center = curr_bubble.center.pose.position;
    double diff_x = 0.0, diff_y = 0.0;
    double distance = std::numeric_limits<double>::infinity();
    for(size_t i = 0; i + 1 < global_plan_.size(); i++)
    {
      const geometry_msgs::msg::Point& start = global_plan_[i].pose.position;
      const geometry_msgs::msg::Point& end = global_plan_[i + 1].pose.position;
      const double seg_x = end.x - start.x;
      const double seg_y = end.y - start.y;
      const double length_sqr = seg_x * seg_x + seg_y * seg_y;
      double ratio = 0.0;
      if(length_sqr > 0.0)
        ratio = std::max(0.0, std::min(1.0, ((center.x - start.x) * seg_x + (center.y - start.y) * seg_y) / length_sqr));

      const double x = start.x + ratio * seg_x - center.x;
      const double y = start.y + ratio * seg_y - center.y;
      if(std::hypot(x, y) < distance)
      {
        distance = std::hypot(x, y);
        diff_x = x;
        diff_y = y;
      }
    }
    if(distance <= 0.0)
      return;

    // applyForces() multiplies with the expansion -> with a gain of one, the force alone moves the bubble onto the plan
    double force = plan_force_gain_ * distance / std::max(curr_bubble.expansion, tiny_bubble_expansion_);

    // the closer the obstacle, the lower the limit, while the external force gets stronger
    force = std::min(force, external_force_gain_ * std::min(1.0, curr_bubble.expansion / obstacle_clearance_));

    forces.wrench.force.x += force * diff_x / distance;
    forces.wrench.force.y += force * diff_y / distance;
  }


  bool EBandPlanner::suppressTangentialForces(int bubble_num, std::vector<Bubble> band, geometry_msgs::msg::WrenchStamped& forces)
  {
    //cycle over all bubbles except first and last (these are fixed)
    if(band.size() <= 2)
    {
      // nothing to do here -> we can stop right away - no forces calculated
      return true;
    }

    double scalar_fd, scalar_dd;
    geometry_msgs::msg::Twist difference;

    // make sure this method was called for a valid element in the forces or bubbles vector
    assert( bubble_num > 0 );
    assert( bubble_num < ((int) band.size() - 1) );


    // get pose-difference from following to preceding bubble -> "direction of the band in this bubble"
    if(!calcBubbleDifference(band[bubble_num+1].center.pose, band[bubble_num-1].center.pose, difference))
      return false;

    // "project wrench" in middle bubble onto connecting vector
    // scalar wrench*difference
    scalar_fd = forces.wrench.force.x*difference.linear.x + forces.wrench.force.y*difference.linear.y +
      forces.wrench.force.z*difference.linear.z + forces.wrench.torque.x*difference.angular.x +
      forces.wrench.torque.y*difference.angular.y + forces.wrench.torque.z*difference.angular.z;

    // abs of difference-vector: scalar difference*difference
    scalar_dd = difference.linear.x*difference.linear.x + difference.linear.y*difference.linear.y + difference.linear.z*difference.linear.z +
      difference.angular.x*difference.angular.x + difference.angular.y*difference.angular.y + difference.angular.z*difference.angular.z;

    // avoid division by (almost) zero -> check if bubbles have (almost) same center-pose
    if(scalar_dd <= tiny_bubble_distance_)
    {
      // there are redundant bubbles, this should normally not hapen -> probably error in band refinement
      RCLCPP_DEBUG(logger_, "Calculating tangential forces for redundant bubbles. Bubble should have been removed. Local Planner probably ill configured");
    }

    // calculate orthogonal components
    forces.wrench.force.x = forces.wrench.force.x - scalar_fd/scalar_dd * difference.linear.x;
    forces.wrench.force.y = forces.wrench.force.y - scalar_fd/scalar_dd * difference.linear.y;
    forces.wrench.force.z = forces.wrench.force.z - scalar_fd/scalar_dd * difference.linear.z;
    forces.wrench.torque.x = forces.wrench.torque.x - scalar_fd/scalar_dd * difference.angular.x;
    forces.wrench.torque.y = forces.wrench.torque.y - scalar_fd/scalar_dd * difference.angular.y;
    forces.wrench.torque.z = forces.wrench.torque.z - scalar_fd/scalar_dd * difference.angular.z;

#ifdef DEBUG_EBAND_
    RCLCPP_DEBUG(logger_, "Supressing tangential forces: (x, y, theta) = (%f, %f, %f)",
        forces.wrench.force.x, forces.wrench.force.y, forces.wrench.torque.z);
#endif

    return true;
  }


  // problem (geometry) dependant functions

  bool EBandPlanner::interpolateBubbles(geometry_msgs::msg::PoseStamped start_center, geometry_msgs::msg::PoseStamped end_center, geometry_msgs::msg::PoseStamped& interpolated_center)
  {
    // check if plugin initialized
    if(!initialized_)
    {
      RCLCPP_ERROR(logger_, "This planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    // instantiate local variables
    geometry_msgs::msg::Pose2D start_pose2D, end_pose2D, interpolated_pose2D;
    double delta_theta;

    // copy header
    interpolated_center.header = start_center.header;

    // interpolate angles
    // TODO make this in a better way
    // - for instance use "slerp" to interpolate directly between quaternions
    // - or work with pose2D right from the beginnning
    // convert quaternions to euler angles - at this point this no longer works in 3D !!
    PoseToPose2D(start_center.pose, start_pose2D);
    PoseToPose2D(end_center.pose, end_pose2D);
    // calc mean of theta angle
    delta_theta = end_pose2D.theta - start_pose2D.theta;
    delta_theta = angles::normalize_angle(delta_theta) / 2.0;
    interpolated_pose2D.theta = start_pose2D.theta + delta_theta;
    interpolated_pose2D.theta = angles::normalize_angle(interpolated_pose2D.theta);
    // convert back to quaternion
    interpolated_pose2D.x = 0.0;
    interpolated_pose2D.y = 0.0;
    Pose2DToPose(interpolated_center.pose, interpolated_pose2D);

    // interpolate positions
    interpolated_center.pose.position.x = (end_center.pose.position.x + start_center.pose.position.x)/2.0;
    interpolated_center.pose.position.y = (end_center.pose.position.y + start_center.pose.position.y)/2.0;
    interpolated_center.pose.position.z = (end_center.pose.position.z + start_center.pose.position.z)/2.0;

    // TODO ideally this would take into account kinematics of the robot and for instance use splines

    return true;
  }


  bool EBandPlanner::checkOverlap(Bubble bubble1, Bubble bubble2)
  {
    // check if plugin initialized
    if(!initialized_)
    {
      RCLCPP_ERROR(logger_, "This planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    // calc (kinematic) Distance between bubbles
    double distance = 0.0;
    if(!calcBubbleDistance(bubble1.center.pose, bubble2.center.pose, distance))
    {
      RCLCPP_ERROR(logger_, "failed to calculate Distance between two bubbles. Aborting check for overlap!");
      return false;
    }

    // compare with size of the two bubbles
    if(distance >= min_bubble_overlap_ * (bubble1.expansion + bubble2.expansion))
      return false;

    // TODO this does not account for kinematic properties -> improve

    // everything fine - bubbles overlap
    return true;
  }


  bool EBandPlanner::calcBubbleDistance(geometry_msgs::msg::Pose start_center_pose, geometry_msgs::msg::Pose end_center_pose, double& distance)
  {
    // check if plugin initialized
    if(!initialized_)
    {
      RCLCPP_ERROR(logger_, "This planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    geometry_msgs::msg::Pose2D start_pose2D, end_pose2D, diff_pose2D;

    // TODO make this in a better way
    // - or work with pose2D right from the beginnning
    // convert quaternions to euler angles - at this point this no longer works in 3D !!
    PoseToPose2D(start_center_pose, start_pose2D);
    PoseToPose2D(end_center_pose, end_pose2D);

    // get rotational difference
    diff_pose2D.theta = end_pose2D.theta - start_pose2D.theta;
    diff_pose2D.theta = angles::normalize_angle(diff_pose2D.theta);
    // get translational difference
    diff_pose2D.x = end_pose2D.x - start_pose2D.x;
    diff_pose2D.y = end_pose2D.y - start_pose2D.y;

    // calc distance
    //double angle_to_pseudo_vel = diff_pose2D.theta * getCircumscribedRadius(*costmap_ros_);
    //distance = sqrt( (diff_pose2D.x * diff_pose2D.x) + (diff_pose2D.y * diff_pose2D.y) + (angle_to_pseudo_vel * angle_to_pseudo_vel) );
    distance = sqrt( (diff_pose2D.x * diff_pose2D.x) + (diff_pose2D.y * diff_pose2D.y));

    // TODO take into account kinematic properties of body

    return true;
  }


  bool EBandPlanner::calcBubbleDifference(geometry_msgs::msg::Pose start_center_pose, geometry_msgs::msg::Pose end_center_pose, geometry_msgs::msg::Twist& difference)
  {
    // check if plugin initialized
    if(!initialized_)
    {
      RCLCPP_ERROR(logger_, "This planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    geometry_msgs::msg::Pose2D start_pose2D, end_pose2D, diff_pose2D;

    // TODO make this in a better way
    // - or work with pose2D right from the beginnning
    // convert quaternions to euler angles - at this point this no longer works in 3D !!
    PoseToPose2D(start_center_pose, start_pose2D);
    PoseToPose2D(end_center_pose, end_pose2D);

    // get rotational difference
    diff_pose2D.theta = end_pose2D.theta - start_pose2D.theta;
    diff_pose2D.theta = angles::normalize_angle(diff_pose2D.theta);
    // get translational difference
    diff_pose2D.x = end_pose2D.x - start_pose2D.x;
    diff_pose2D.y = end_pose2D.y - start_pose2D.y;

    difference.linear.x = diff_pose2D.x;
    difference.linear.y = diff_pose2D.y;
    difference.linear.z = 0.0;
    // multiply by inscribed radius to math calculation of distance
    difference.angular.x = 0.0;
    difference.angular.y = 0.0;
    difference.angular.z = diff_pose2D.theta*getCircumscribedRadius(*costmap_ros_);

    // TODO take into account kinematic properties of body

    return true;
  }


  bool EBandPlanner::calcObstacleKinematicDistance(geometry_msgs::msg::Pose center_pose, double& distance)
  {
    // calculate distance to nearest obstacle [depends kinematic, shape, environment]

    // check if plugin initialized
    if(!initialized_)
    {
      RCLCPP_ERROR(logger_, "This planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    unsigned int cell_x, cell_y;
    unsigned char disc_cost;
    double weight = cost_scaling_factor_;

    // read distance to nearest obstacle directly from costmap
    // (does not take into account shape and kinematic properties)
    // get cell for coordinates of bubble center
    if(!costmap_->worldToMap(center_pose.position.x, center_pose.position.y, cell_x, cell_y)) {
      // outside of the costmap, which the global plan normally leaves - not blocked even if unknown space is,
      // this value should be recovered soon as the costmap moves with the robot
      disc_cost = 1;
    } else {
      // get cost for this cell
      disc_cost = costmap_->getCost(cell_x, cell_y);
    }

    // calculate distance to nearest obstacel from this cost (see costmap_2d in wiki for details)

    // For reference: here comes an excerpt of the cost calculation within the costmap function
    /*if(distance == 0)
      cost = LETHAL_OBSTACLE;
      else if(distance <= cell_inscribed_radius_)
      cost = INSCRIBED_INFLATED_OBSTACLE;
      else {
    //make sure cost falls off by Euclidean distance
    double euclidean_distance = distance * resolution_;
    double factor = exp(-1.0 * weight_ * (euclidean_distance - inscribed_radius_));
    cost = (unsigned char) ((INSCRIBED_INFLATED_OBSTACLE - 1) * factor);
    }*/

    if (disc_cost == nav2_costmap_2d::LETHAL_OBSTACLE) {
      // pose is inside an obstacle - very bad
      distance = 0.0;
    }	else if (disc_cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
      // footprint is definitely inside an obstacle - still bad
      distance = 0.0;
    } else if (disc_cost == nav2_costmap_2d::NO_INFORMATION && unknown_is_blocked_) {
      // there might be an obstacle
      distance = 0.0;
    } else {
      if (disc_cost == 0) { // freespace, no estimate of distance
        disc_cost = 1; // lowest non freespace cost
      } else if (disc_cost == nav2_costmap_2d::NO_INFORMATION) { // unknown space, treated as freespace
        disc_cost = 1;
      }
      double factor = ((double) disc_cost) / (nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE - 1);
      distance = std::min(-log(factor) / weight, free_space_distance_);
    }

    return true;
  }


  // type conversions

  bool EBandPlanner::convertPlanToBand(std::vector<geometry_msgs::msg::PoseStamped> plan, std::vector<Bubble>& band)
  {
    // check if plugin initialized
    if(!initialized_)
    {
      RCLCPP_ERROR(logger_, "This planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    // create local variables
    double distance = 0.0;
    std::vector<Bubble> tmp_band;

    RCLCPP_DEBUG(logger_, "Copying plan to band - Conversion started: %d frames to convert.", ((int) plan.size()) );

    // get local copy of referenced variable
    tmp_band = band;

    // adapt band to plan
    tmp_band.resize(plan.size());
    for(int i = 0; i < ((int) plan.size()); i++)
    {
#ifdef DEBUG_EBAND_
      RCLCPP_DEBUG(logger_, "Checking Frame %d of %d", i, ((int) plan.size()) );
#endif

      // set poses in plan as centers of bubbles
      tmp_band[i].center = plan[i];

      // calc Size of Bubbles by calculating Dist to nearest Obstacle [depends kinematic, environment]
      if(!calcObstacleKinematicDistance(tmp_band[i].center.pose, distance))
      {
        // frame must not be immediately in collision -> otherwise calculation of gradient will later be invalid
        RCLCPP_WARN(logger_, "Calculation of Distance between bubble and nearest obstacle failed. Frame %d of %d outside map", i, ((int) plan.size()) );
        return false;
      }

      if(distance <= 0.0)
      {
        // frame must not be immediately in collision -> otherwise calculation of gradient will later be invalid
        RCLCPP_WARN(logger_, "Calculation of Distance between bubble and nearest obstacle failed. Frame %d of %d in collision. Plan invalid", i, ((int) plan.size()) );
        // TODO if frame in collision try to repair band instaed of aborting averything
        return false;
      }


      // assign to expansion of bubble
      tmp_band[i].expansion = distance;
    }

    // write to referenced variable
    band = tmp_band;

    RCLCPP_DEBUG(logger_, "Successfully converted plan to band");
    return true;
  }


  bool EBandPlanner::convertBandToPlan(std::vector<geometry_msgs::msg::PoseStamped>& plan, std::vector<Bubble> band)
  {
    // check if plugin initialized
    if(!initialized_)
    {
      RCLCPP_ERROR(logger_, "This planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    // create local variables
    std::vector<geometry_msgs::msg::PoseStamped> tmp_plan;

    // adapt plan to band
    tmp_plan.resize(band.size());
    for(int i = 0; i < ((int) band.size()); i++)
    {
      // set centers of bubbles to StampedPose in plan
      tmp_plan[i] = band[i].center;
    }

    //write to referenced variable and done
    plan = tmp_plan;

    return true;
  }


}
