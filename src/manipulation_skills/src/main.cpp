#include <memory>

#include "manipulation_skills/move_to_pose_server.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<manipulation_skills::MoveToPoseServer>();

  // Goals run in their own thread; the executor keeps handling the MoveIt
  // client responses and cancel requests in the meantime.
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
