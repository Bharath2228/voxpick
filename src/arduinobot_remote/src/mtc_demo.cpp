#include <rclcpp/rclcpp.hpp>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/stages/current_state.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/solvers/joint_interpolation.h>
#include <moveit/task_constructor/solvers/cartesian_path.h>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/robot_state/cartesian_interpolator.hpp>
#include <moveit/robot_state/robot_state.hpp>

#include <map>
#include <string>
#include <thread>

using namespace moveit::task_constructor;

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("mtc_demo");

  std::thread spin_thread([node]() { rclcpp::spin(node); });

  Task task;
  task.stages()->setName("mtc demo pick sequence");
  task.loadRobotModel(node);
  task.setProperty("group", "arm");

  task.add(std::make_unique<stages::CurrentState>("current state"));

  auto joint_interpolation = std::make_shared<solvers::JointInterpolationPlanner>();
  auto cartesian_path = std::make_shared<solvers::CartesianPath>();
  // The gripper must tilt as this 3-DOF arm moves vertically, so allow any rotation
  // (> pi rad); the default 0.01 rad limit makes descend and lift fail.
  moveit::core::CartesianPrecision precision;
  precision.rotational = 3.2;
  cartesian_path->setPrecision(precision);
  auto pipeline_planner = std::make_shared<solvers::PipelinePlanner>(node);

  // open gripper
  std::map<std::string, double> gripper_open = {{"joint_4", -0.2}, {"joint_5", 0.2}};
  auto open_gripper = std::make_unique<stages::MoveTo>("open gripper", joint_interpolation);
  open_gripper->setGroup("gripper");
  open_gripper->setGoal(gripper_open);
  task.add(std::move(open_gripper));

  // approach: 0.30m above red_block_1 (base_link coincides with the model frame).
  // MTC's Cartesian goals also constrain orientation, which this 3-DOF arm can't
  // satisfy, so solve position-only IK here and plan to the resulting joint values.
  geometry_msgs::msg::Pose approach_pose;
  approach_pose.position.x = -0.386;
  approach_pose.position.y = 1.5;
  approach_pose.position.z = 0.45 + 0.30;
  approach_pose.orientation.w = 1.0;  // ignored: kinematics.yaml sets position_only_ik

  moveit::core::RobotState approach_state(task.getRobotModel());
  approach_state.setToDefaultValues();
  const auto* arm_group = approach_state.getJointModelGroup("arm");
  if (!approach_state.setFromIK(arm_group, approach_pose, "gripper_tcp", 1.0)) {
    RCLCPP_ERROR(node->get_logger(), "No IK solution for the approach position");
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }

  std::map<std::string, double> approach_joints;
  for (const auto& joint : arm_group->getActiveJointModelNames()) {
    approach_joints[joint] = approach_state.getVariablePosition(joint);
  }

  auto approach = std::make_unique<stages::MoveTo>("approach", pipeline_planner);
  approach->setGroup("arm");
  approach->setGoal(approach_joints);
  task.add(std::move(approach));

  // descend: relative move down 0.21m, to 0.09m above the block
  geometry_msgs::msg::Vector3Stamped descend_direction;
  descend_direction.header.frame_id = "base_link";
  descend_direction.vector.z = -0.21;

  auto descend = std::make_unique<stages::MoveRelative>("descend", cartesian_path);
  descend->setGroup("arm");
  descend->setIKFrame("gripper_tcp");
  descend->setDirection(descend_direction);
  task.add(std::move(descend));

  // close gripper
  std::map<std::string, double> gripper_closed = {{"joint_4", -0.102}, {"joint_5", 0.102}};
  auto close_gripper = std::make_unique<stages::MoveTo>("close gripper", joint_interpolation);
  close_gripper->setGroup("gripper");
  close_gripper->setGoal(gripper_closed);
  task.add(std::move(close_gripper));

  // lift: relative move up 0.71m
  geometry_msgs::msg::Vector3Stamped lift_direction;
  lift_direction.header.frame_id = "base_link";
  lift_direction.vector.z = 0.71;

  auto lift = std::make_unique<stages::MoveRelative>("lift", cartesian_path);
  lift->setGroup("arm");
  lift->setIKFrame("gripper_tcp");
  lift->setDirection(lift_direction);
  task.add(std::move(lift));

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