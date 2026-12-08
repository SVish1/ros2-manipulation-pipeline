#include "manipulation_skills/move_to_pose_server.hpp"

#include <exception>
#include <functional>

#include "moveit_msgs/msg/move_it_error_codes.hpp"

namespace manipulation_skills
{

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

namespace
{
double seconds_since(Clock::time_point start)
{
  return std::chrono::duration<double>(Clock::now() - start).count();
}
}  // namespace

MoveToPoseServer::MoveToPoseServer(const rclcpp::NodeOptions & options)
: Node("move_to_pose_server", options)
{
  settings_.planning_group = declare_parameter("planning_group", settings_.planning_group);
  settings_.ee_link = declare_parameter("ee_link", settings_.ee_link);
  settings_.position_tolerance =
    declare_parameter("position_tolerance", settings_.position_tolerance);
  settings_.free_space_scaling =
    declare_parameter("free_space_scaling", settings_.free_space_scaling);
  settings_.linear_scaling = declare_parameter("linear_scaling", settings_.linear_scaling);
  default_timeout_sec_ = declare_parameter("default_timeout", 8.0);
  const std::string move_group_action =
    declare_parameter<std::string>("move_group_action", "/move_action");

  move_group_client_ = rclcpp_action::create_client<MoveGroup>(this, move_group_action);

  using std::placeholders::_1;
  using std::placeholders::_2;
  server_ = rclcpp_action::create_server<MoveToPose>(
    this, "skills/move_to_pose",
    std::bind(&MoveToPoseServer::handle_goal, this, _1, _2),
    std::bind(&MoveToPoseServer::handle_cancel, this, _1),
    std::bind(&MoveToPoseServer::handle_accepted, this, _1));

  RCLCPP_INFO(
    get_logger(), "MoveToPose skill ready (MoveIt action: %s)", move_group_action.c_str());
}

MoveToPoseServer::~MoveToPoseServer()
{
  if (worker_.joinable()) {
    worker_.join();
  }
}

rclcpp_action::GoalResponse MoveToPoseServer::handle_goal(
  const rclcpp_action::GoalUUID & /*uuid*/,
  std::shared_ptr<const MoveToPose::Goal> goal)
{
  if (goal->target.header.frame_id.empty()) {
    RCLCPP_WARN(get_logger(), "Rejecting goal: target pose has no frame_id");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (!move_group_client_->action_server_is_ready()) {
    RCLCPP_WARN(get_logger(), "Rejecting goal: MoveIt move_group is not available");
    return rclcpp_action::GoalResponse::REJECT;
  }
  std::lock_guard<std::mutex> lock(busy_mutex_);
  if (busy_) {
    RCLCPP_WARN(get_logger(), "Rejecting goal: the arm is already executing a move");
    return rclcpp_action::GoalResponse::REJECT;
  }
  busy_ = true;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse MoveToPoseServer::handle_cancel(
  std::shared_ptr<GoalHandle> /*goal_handle*/)
{
  RCLCPP_INFO(get_logger(), "Cancel requested, stopping the current move");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void MoveToPoseServer::handle_accepted(std::shared_ptr<GoalHandle> goal_handle)
{
  // The previous goal has already reported its result (otherwise this one would
  // have been rejected as busy), so this join only waits for the thread to end.
  if (worker_.joinable()) {
    worker_.join();
  }
  worker_ = std::thread([this, goal_handle]() {execute(goal_handle);});
}

void MoveToPoseServer::execute(std::shared_ptr<GoalHandle> goal_handle)
{
  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<MoveToPose::Result>();
  int32_t error_code = 0;

  Outcome outcome = plan_and_execute(
    goal_handle, goal->linear, "planning_and_executing", Clock::now(), error_code);

  if (outcome == Outcome::kFailed && goal->linear && goal->allow_free_space_fallback) {
    RCLCPP_WARN(
      get_logger(), "Straight-line move failed (MoveIt code %d), trying the free-space planner",
      error_code);
    outcome = plan_and_execute(
      goal_handle, false, "falling_back_to_free_space", Clock::now(), error_code);
  }
  result->moveit_error_code = error_code;

  // Free the arm before reporting, so a client can send the next goal as soon
  // as it gets this result.
  {
    std::lock_guard<std::mutex> lock(busy_mutex_);
    busy_ = false;
  }

  switch (outcome) {
    case Outcome::kSucceeded:
      result->success = true;
      result->message = "target reached";
      goal_handle->succeed(result);
      break;
    case Outcome::kCanceled:
      result->message = "canceled";
      if (goal_handle->is_canceling()) {
        goal_handle->canceled(result);
      } else {
        goal_handle->abort(result);  // shutting down
      }
      break;
    case Outcome::kTimedOut:
      result->message = "timed out";
      goal_handle->abort(result);
      break;
    case Outcome::kFailed:
      result->message = "MoveIt could not plan or execute the move";
      goal_handle->abort(result);
      break;
  }
}

MoveToPoseServer::Outcome MoveToPoseServer::plan_and_execute(
  const std::shared_ptr<GoalHandle> & goal_handle,
  bool linear,
  const std::string & state,
  Clock::time_point start,
  int32_t & moveit_error_code)
{
  const auto goal = goal_handle->get_goal();
  const double timeout_sec = goal->timeout > 0.0f ? goal->timeout : default_timeout_sec_;
  const auto deadline =
    start + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(timeout_sec));

  auto move_goal = build_move_group_goal(goal->target, linear, goal->velocity_scaling, settings_);
  auto goal_future = move_group_client_->async_send_goal(move_goal);

  // Wait for MoveIt to accept the goal. A cancel request is only handled once
  // the MoveIt goal exists, so that it can be cancelled as well and does not
  // start moving after this skill has already returned.
  while (goal_future.wait_for(10ms) != std::future_status::ready) {
    if (!rclcpp::ok()) {
      return Outcome::kCanceled;
    }
    if (Clock::now() > deadline) {
      RCLCPP_ERROR(get_logger(), "[%s] timed out waiting for MoveIt to accept", state.c_str());
      return Outcome::kTimedOut;
    }
  }
  auto move_group_handle = goal_future.get();
  if (!move_group_handle) {
    RCLCPP_ERROR(get_logger(), "[%s] MoveIt rejected the goal", state.c_str());
    return Outcome::kFailed;
  }

  auto result_future = move_group_client_->async_get_result(move_group_handle);
  auto feedback = std::make_shared<MoveToPose::Feedback>();
  feedback->state = state;
  auto next_feedback = Clock::now();

  while (result_future.wait_for(20ms) != std::future_status::ready) {
    const bool cancel = !rclcpp::ok() || goal_handle->is_canceling();
    const bool timed_out = Clock::now() > deadline;
    if (cancel || timed_out) {
      try {
        move_group_client_->async_cancel_goal(move_group_handle);
      } catch (const std::exception & e) {
        // the MoveIt goal can finish between the check and the cancel call
        RCLCPP_WARN(get_logger(), "[%s] could not cancel MoveIt goal: %s", state.c_str(), e.what());
      }
      if (cancel) {
        RCLCPP_INFO(get_logger(), "[%s] canceled, MoveIt goal cancelled too", state.c_str());
        return Outcome::kCanceled;
      }
      RCLCPP_ERROR(
        get_logger(), "[%s] timed out after %.1f s, MoveIt goal cancelled", state.c_str(),
        timeout_sec);
      return Outcome::kTimedOut;
    }
    if (Clock::now() >= next_feedback) {
      feedback->elapsed = static_cast<float>(seconds_since(start));
      goal_handle->publish_feedback(feedback);
      next_feedback = Clock::now() + 100ms;
    }
  }

  const auto wrapped = result_future.get();
  if (wrapped.result) {
    moveit_error_code = wrapped.result->error_code.val;
  }
  if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
    moveit_error_code == moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
  {
    RCLCPP_INFO(
      get_logger(), "[%s] done in %.2f s", state.c_str(), seconds_since(start));
    return Outcome::kSucceeded;
  }
  RCLCPP_ERROR(get_logger(), "[%s] failed, MoveIt error code %d", state.c_str(), moveit_error_code);
  return Outcome::kFailed;
}

}  // namespace manipulation_skills
