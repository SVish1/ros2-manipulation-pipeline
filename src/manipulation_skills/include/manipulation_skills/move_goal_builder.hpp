#ifndef MANIPULATION_SKILLS__MOVE_GOAL_BUILDER_HPP_
#define MANIPULATION_SKILLS__MOVE_GOAL_BUILDER_HPP_

#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "moveit_msgs/action/move_group.hpp"

namespace manipulation_skills
{

// Settings that stay the same for every goal. They mirror the constants that
// were tuned in pick_place_node.py (see the README, "Engineering challenges").
struct MotionSettings
{
  std::string planning_group{"panda_arm"};
  std::string ee_link{"panda_link8"};
  std::string linear_pipeline{"pilz_industrial_motion_planner"};
  std::string linear_planner{"LIN"};
  double position_tolerance{0.005};
  double orientation_tolerance{0.15};
  double free_space_scaling{0.3};
  // Pilz rejects some straight lines at 0.3 because they need more joint
  // acceleration than the Panda allows.
  double linear_scaling{0.1};
  int num_planning_attempts{5};
  double allowed_planning_time{5.0};
};

// Builds a MoveGroup goal that plans and executes a move of settings.ee_link to
// the target pose. velocity_scaling <= 0 picks the default for the move type.
moveit_msgs::action::MoveGroup::Goal build_move_group_goal(
  const geometry_msgs::msg::PoseStamped & target,
  bool linear,
  double velocity_scaling,
  const MotionSettings & settings);

}  // namespace manipulation_skills

#endif  // MANIPULATION_SKILLS__MOVE_GOAL_BUILDER_HPP_
