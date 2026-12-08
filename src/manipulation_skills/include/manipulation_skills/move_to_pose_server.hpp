#ifndef MANIPULATION_SKILLS__MOVE_TO_POSE_SERVER_HPP_
#define MANIPULATION_SKILLS__MOVE_TO_POSE_SERVER_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "manipulation_interfaces/action/move_to_pose.hpp"
#include "manipulation_skills/move_goal_builder.hpp"
#include "moveit_msgs/action/move_group.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace manipulation_skills
{

// MoveToPose skill: one action that the higher-level skills (Pick, Place) and
// task scripts use for every arm motion. It wraps MoveIt's MoveGroup action and
// adds what the plain MoveIt call does not give me:
//   - a timeout on goal acceptance and on the result
//   - cancellation that is passed on to MoveIt, so the arm stops too
//   - an automatic fallback from a straight-line plan to the free-space planner
//   - feedback with the current state and elapsed time
// Only one goal runs at a time because there is only one arm.
class MoveToPoseServer : public rclcpp::Node
{
public:
  using MoveToPose = manipulation_interfaces::action::MoveToPose;
  using GoalHandle = rclcpp_action::ServerGoalHandle<MoveToPose>;
  using MoveGroup = moveit_msgs::action::MoveGroup;

  explicit MoveToPoseServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~MoveToPoseServer() override;

private:
  enum class Outcome { kSucceeded, kFailed, kTimedOut, kCanceled };

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const MoveToPose::Goal> goal);
  rclcpp_action::CancelResponse handle_cancel(std::shared_ptr<GoalHandle> goal_handle);
  void handle_accepted(std::shared_ptr<GoalHandle> goal_handle);

  void execute(std::shared_ptr<GoalHandle> goal_handle);
  Outcome plan_and_execute(
    const std::shared_ptr<GoalHandle> & goal_handle,
    bool linear,
    const std::string & state,
    std::chrono::steady_clock::time_point start,
    int32_t & moveit_error_code);

  rclcpp_action::Server<MoveToPose>::SharedPtr server_;
  rclcpp_action::Client<MoveGroup>::SharedPtr move_group_client_;
  MotionSettings settings_;
  double default_timeout_sec_;

  std::mutex busy_mutex_;
  bool busy_{false};
  std::thread worker_;
};

}  // namespace manipulation_skills

#endif  // MANIPULATION_SKILLS__MOVE_TO_POSE_SERVER_HPP_
