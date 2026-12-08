#include <gtest/gtest.h>

#include "manipulation_skills/move_goal_builder.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"

using manipulation_skills::MotionSettings;
using manipulation_skills::build_move_group_goal;

namespace
{
geometry_msgs::msg::PoseStamped target_pose()
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "panda_link0";
  pose.pose.position.x = 0.5;
  pose.pose.position.y = -0.1;
  pose.pose.position.z = 0.3;
  pose.pose.orientation.x = 1.0;
  pose.pose.orientation.w = 0.0;
  return pose;
}
}  // namespace

TEST(MoveGoalBuilder, FreeSpaceMoveUsesDefaultPipelineAndScaling)
{
  const MotionSettings settings;
  const auto goal = build_move_group_goal(target_pose(), false, 0.0, settings);

  EXPECT_EQ(goal.request.group_name, "panda_arm");
  EXPECT_TRUE(goal.request.pipeline_id.empty());
  EXPECT_TRUE(goal.request.planner_id.empty());
  EXPECT_DOUBLE_EQ(goal.request.max_velocity_scaling_factor, settings.free_space_scaling);
  EXPECT_DOUBLE_EQ(goal.request.max_acceleration_scaling_factor, settings.free_space_scaling);
  EXPECT_FALSE(goal.planning_options.plan_only);
}

TEST(MoveGoalBuilder, LinearMoveUsesPilzLinWithLowerScaling)
{
  const MotionSettings settings;
  const auto goal = build_move_group_goal(target_pose(), true, 0.0, settings);

  EXPECT_EQ(goal.request.pipeline_id, "pilz_industrial_motion_planner");
  EXPECT_EQ(goal.request.planner_id, "LIN");
  EXPECT_DOUBLE_EQ(goal.request.max_velocity_scaling_factor, settings.linear_scaling);
  EXPECT_LT(settings.linear_scaling, settings.free_space_scaling);
}

TEST(MoveGoalBuilder, ExplicitScalingOverridesDefault)
{
  const auto goal = build_move_group_goal(target_pose(), true, 0.5, MotionSettings{});
  EXPECT_DOUBLE_EQ(goal.request.max_velocity_scaling_factor, 0.5);
  EXPECT_DOUBLE_EQ(goal.request.max_acceleration_scaling_factor, 0.5);
}

TEST(MoveGoalBuilder, ConstraintsTargetTheFlangeWithTightTolerance)
{
  const auto pose = target_pose();
  const auto goal = build_move_group_goal(pose, false, 0.0, MotionSettings{});

  ASSERT_EQ(goal.request.goal_constraints.size(), 1u);
  const auto & constraints = goal.request.goal_constraints[0];

  ASSERT_EQ(constraints.position_constraints.size(), 1u);
  const auto & position = constraints.position_constraints[0];
  EXPECT_EQ(position.link_name, "panda_link8");
  EXPECT_EQ(position.header.frame_id, "panda_link0");
  ASSERT_EQ(position.constraint_region.primitives.size(), 1u);
  EXPECT_EQ(
    position.constraint_region.primitives[0].type, shape_msgs::msg::SolidPrimitive::SPHERE);
  EXPECT_DOUBLE_EQ(position.constraint_region.primitives[0].dimensions[0], 0.005);
  EXPECT_EQ(position.constraint_region.primitive_poses[0], pose.pose);

  ASSERT_EQ(constraints.orientation_constraints.size(), 1u);
  EXPECT_EQ(constraints.orientation_constraints[0].orientation, pose.pose.orientation);
  EXPECT_EQ(constraints.orientation_constraints[0].link_name, "panda_link8");
}

TEST(MoveGoalBuilder, UsesSettingsForGroupAndLink)
{
  MotionSettings settings;
  settings.planning_group = "ur_manipulator";
  settings.ee_link = "tool0";
  const auto goal = build_move_group_goal(target_pose(), false, 0.0, settings);

  EXPECT_EQ(goal.request.group_name, "ur_manipulator");
  EXPECT_EQ(goal.request.goal_constraints[0].position_constraints[0].link_name, "tool0");
}
