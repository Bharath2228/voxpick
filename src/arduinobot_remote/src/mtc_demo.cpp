#include <rclcpp/rclcpp.hpp>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/stages/current_state.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/solvers/joint_interpolation.h>

#include <thread>

using namespace moveit::task_constructor;

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("mtc_demo");

  // task.plan() blocks, so MTC needs its own thread to keep spinning the node
  std::thread spin_thread([node]() { rclcpp::spin(node); });

  Task task;
  task.stages()->setName("mtc demo");
  task.loadRobotModel(node);
  task.setProperty("group", "arm");

  task.add(std::make_unique<stages::CurrentState>("current state"));

  auto joint_interpolation = std::make_shared<solvers::JointInterpolationPlanner>();
  auto move_to_home = std::make_unique<stages::MoveTo>("move to home", joint_interpolation);
  move_to_home->setGroup("arm");
  move_to_home->setGoal("home");
  task.add(std::move(move_to_home));

  try {
    task.init();
  } catch (const InitStageException& e) {
    RCLCPP_ERROR(node->get_logger(), "Task init failed: %s", e.what());
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }

  if (!task.plan()) {
    RCLCPP_ERROR(node->get_logger(), "Task planning failed");
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }

  task.execute(*task.solutions().front());

  rclcpp::shutdown();
  spin_thread.join();
  return 0;
}