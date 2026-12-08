#include "manipulation_skills/move_goal_builder.hpp"

#include "moveit_msgs/msg/bounding_volume.hpp"
#include "moveit_msgs/msg/constraints.hpp"
#include "moveit_msgs/msg/orientation_constraint.hpp"
#include "moveit_msgs/msg/position_constraint.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"

namespace manipulation_skills
{

moveit_msgs::action::MoveGroup::Goal build_move_group_goal(
  const geometry_msgs::msg::PoseStamped & target,
  bool linear,
  double velocity_scaling,
  const MotionSettings & settings)
{
  moveit_msgs::action::MoveGroup::Goal goal;
  auto & request = goal.request;

  request.group_name = settings.planning_group;
  if (linear) {
    request.pipeline_id = settings.linear_pipeline;
    request.planner_id = settings.linear_planner;
  }

  double scaling = velocity_scaling;
  if (scaling <= 0.0) {
    scaling = linear ? settings.linear_scaling : settings.free_space_scaling;
  }
  request.max_velocity_scaling_factor = scaling;
  request.max_acceleration_scaling_factor = scaling;
  request.num_planning_attempts = settings.num_planning_attempts;
  request.allowed_planning_time = settings.allowed_planning_time;

  // position: the flange has to end up inside a small sphere around the target
  shape_msgs::msg::SolidPrimitive sphere;
  sphere.type = shape_msgs::msg::SolidPrimitive::SPHERE;
  sphere.dimensions = {settings.position_tolerance};

  moveit_msgs::msg::BoundingVolume region;
  region.primitives.push_back(sphere);
  region.primitive_poses.push_back(target.pose);

  moveit_msgs::msg::PositionConstraint position;
  position.header = target.header;
  position.link_name = settings.ee_link;
  position.constraint_region = region;
  position.weight = 1.0;

  moveit_msgs::msg::OrientationConstraint orientation;
  orientation.header = target.header;
  orientation.link_name = settings.ee_link;
  orientation.orientation = target.pose.orientation;
  orientation.absolute_x_axis_tolerance = settings.orientation_tolerance;
  orientation.absolute_y_axis_tolerance = settings.orientation_tolerance;
  orientation.absolute_z_axis_tolerance = settings.orientation_tolerance;
  orientation.weight = 1.0;

  moveit_msgs::msg::Constraints constraints;
  constraints.position_constraints.push_back(position);
  constraints.orientation_constraints.push_back(orientation);
  request.goal_constraints.push_back(constraints);

  goal.planning_options.plan_only = false;
  return goal;
}

}  // namespace manipulation_skills
