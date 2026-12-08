// Runs the MoveToPose skill against a fake MoveIt move_group action server, so
// success, fallback, cancel and timeout can be tested without MoveIt or a robot.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "manipulation_skills/move_to_pose_server.hpp"
#include "moveit_msgs/msg/move_it_error_codes.hpp"

using namespace std::chrono_literals;
using MoveToPose = manipulation_interfaces::action::MoveToPose;
using MoveGroup = moveit_msgs::action::MoveGroup;
using ErrorCodes = moveit_msgs::msg::MoveItErrorCodes;
using ClientGoalHandle = rclcpp_action::ClientGoalHandle<MoveToPose>;

namespace
{

// Stands in for MoveIt. It can fail straight-line plans or hang until it is
// cancelled, and it records every goal it receives.
class FakeMoveGroup : public rclcpp::Node
{
public:
  using GoalHandle = rclcpp_action::ServerGoalHandle<MoveGroup>;

  std::atomic<bool> fail_linear{false};
  std::atomic<bool> hang{false};
  std::atomic<bool> cancel_seen{false};
  std::atomic<int> goal_count{0};

  FakeMoveGroup()
  : Node("fake_move_group")
  {
    server_ = rclcpp_action::create_server<MoveGroup>(
      this, "move_action",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveGroup::Goal> goal) {
        std::lock_guard<std::mutex> lock(mutex_);
        pipelines_.push_back(goal->request.pipeline_id);
        goal_count++;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](std::shared_ptr<GoalHandle> goal_handle) {
        std::lock_guard<std::mutex> lock(mutex_);
        threads_.emplace_back([this, goal_handle]() {run(goal_handle);});
      });
  }

  ~FakeMoveGroup() override
  {
    for (auto & thread : threads_) {
      if (thread.joinable()) {
        thread.join();
      }
    }
  }

  std::vector<std::string> pipelines()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return pipelines_;
  }

private:
  void run(std::shared_ptr<GoalHandle> goal_handle)
  {
    auto result = std::make_shared<MoveGroup::Result>();
    if (hang) {
      while (rclcpp::ok() && !goal_handle->is_canceling()) {
        std::this_thread::sleep_for(10ms);
      }
      result->error_code.val = ErrorCodes::PREEMPTED;
      if (goal_handle->is_canceling()) {
        cancel_seen = true;
        goal_handle->canceled(result);
      } else {
        goal_handle->abort(result);
      }
      return;
    }

    std::this_thread::sleep_for(50ms);  // "executing"
    const bool linear = !goal_handle->get_goal()->request.pipeline_id.empty();
    if (linear && fail_linear) {
      result->error_code.val = ErrorCodes::PLANNING_FAILED;
      goal_handle->abort(result);
      return;
    }
    result->error_code.val = ErrorCodes::SUCCESS;
    goal_handle->succeed(result);
  }

  rclcpp_action::Server<MoveGroup>::SharedPtr server_;
  std::mutex mutex_;
  std::vector<std::string> pipelines_;
  std::vector<std::thread> threads_;
};

MoveToPose::Goal make_goal(bool linear, bool fallback, float timeout = 0.0f)
{
  MoveToPose::Goal goal;
  goal.target.header.frame_id = "panda_link0";
  goal.target.pose.position.x = 0.4;
  goal.target.pose.position.z = 0.5;
  goal.target.pose.orientation.x = 1.0;
  goal.linear = linear;
  goal.allow_free_space_fallback = fallback;
  goal.timeout = timeout;
  return goal;
}

bool wait_until(const std::function<bool()> & condition, std::chrono::milliseconds limit)
{
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (condition()) {
      return true;
    }
    std::this_thread::sleep_for(10ms);
  }
  return condition();
}

}  // namespace

class MoveToPoseServerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    fake_ = std::make_shared<FakeMoveGroup>();

    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("default_timeout", 2.0)});
    server_ = std::make_shared<manipulation_skills::MoveToPoseServer>(options);

    client_node_ = std::make_shared<rclcpp::Node>("test_client");
    client_ = rclcpp_action::create_client<MoveToPose>(client_node_, "skills/move_to_pose");

    executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor_->add_node(fake_);
    executor_->add_node(server_);
    executor_->add_node(client_node_);
    spin_thread_ = std::thread([this]() {executor_->spin();});

    ASSERT_TRUE(client_->wait_for_action_server(5s));
    // The skill rejects goals until it has discovered move_group, so wait for
    // discovery of the fake server too.
    auto probe = rclcpp_action::create_client<MoveGroup>(client_node_, "/move_action");
    ASSERT_TRUE(probe->wait_for_action_server(5s));
    std::this_thread::sleep_for(300ms);
  }

  void TearDown() override
  {
    executor_->cancel();
    spin_thread_.join();
    client_.reset();
    client_node_.reset();
    server_.reset();
    fake_.reset();
    executor_.reset();
  }

  ClientGoalHandle::SharedPtr send(const MoveToPose::Goal & goal)
  {
    auto goal_future = client_->async_send_goal(goal);
    if (goal_future.wait_for(5s) != std::future_status::ready) {
      return nullptr;
    }
    return goal_future.get();
  }

  ClientGoalHandle::WrappedResult result_of(const ClientGoalHandle::SharedPtr & handle)
  {
    auto result_future = client_->async_get_result(handle);
    EXPECT_EQ(result_future.wait_for(10s), std::future_status::ready);
    return result_future.get();
  }

  std::shared_ptr<FakeMoveGroup> fake_;
  std::shared_ptr<manipulation_skills::MoveToPoseServer> server_;
  rclcpp::Node::SharedPtr client_node_;
  rclcpp_action::Client<MoveToPose>::SharedPtr client_;
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spin_thread_;
};

TEST_F(MoveToPoseServerTest, SucceedsWhenMoveItSucceeds)
{
  auto handle = send(make_goal(false, false));
  ASSERT_TRUE(handle);
  const auto result = result_of(handle);

  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(result.result->success);
  EXPECT_EQ(result.result->moveit_error_code, ErrorCodes::SUCCESS);
  EXPECT_EQ(fake_->goal_count, 1);
}

TEST_F(MoveToPoseServerTest, FallsBackToFreeSpacePlannerWhenLinearPlanFails)
{
  fake_->fail_linear = true;
  auto handle = send(make_goal(true, true));
  ASSERT_TRUE(handle);
  const auto result = result_of(handle);

  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  const auto pipelines = fake_->pipelines();
  ASSERT_EQ(pipelines.size(), 2u);
  EXPECT_EQ(pipelines[0], "pilz_industrial_motion_planner");
  EXPECT_TRUE(pipelines[1].empty());
}

TEST_F(MoveToPoseServerTest, NoFallbackWhenNotAllowed)
{
  fake_->fail_linear = true;
  auto handle = send(make_goal(true, false));
  ASSERT_TRUE(handle);
  const auto result = result_of(handle);

  EXPECT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_FALSE(result.result->success);
  EXPECT_EQ(result.result->moveit_error_code, ErrorCodes::PLANNING_FAILED);
  EXPECT_EQ(fake_->goal_count, 1);
}

TEST_F(MoveToPoseServerTest, CancelIsPassedOnToMoveIt)
{
  fake_->hang = true;
  auto handle = send(make_goal(false, false));
  ASSERT_TRUE(handle);
  std::this_thread::sleep_for(300ms);
  client_->async_cancel_goal(handle);
  const auto result = result_of(handle);

  EXPECT_EQ(result.code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_TRUE(wait_until([this]() {return fake_->cancel_seen.load();}, 2000ms));
}

TEST_F(MoveToPoseServerTest, TimesOutAndCancelsMoveIt)
{
  fake_->hang = true;
  auto handle = send(make_goal(false, false, 0.3f));
  ASSERT_TRUE(handle);
  const auto result = result_of(handle);

  EXPECT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.result->message, "timed out");
  EXPECT_TRUE(wait_until([this]() {return fake_->cancel_seen.load();}, 2000ms));
}

TEST_F(MoveToPoseServerTest, RejectsSecondGoalWhileArmIsBusy)
{
  fake_->hang = true;
  auto first = send(make_goal(false, false));
  ASSERT_TRUE(first);

  auto second = send(make_goal(false, false));
  EXPECT_FALSE(second);  // rejected: nullptr handle

  client_->async_cancel_goal(first);
  EXPECT_EQ(result_of(first).code, rclcpp_action::ResultCode::CANCELED);
}

TEST_F(MoveToPoseServerTest, RejectsGoalWithoutFrame)
{
  auto goal = make_goal(false, false);
  goal.target.header.frame_id = "";
  EXPECT_FALSE(send(goal));
  EXPECT_EQ(fake_->goal_count, 0);
}
