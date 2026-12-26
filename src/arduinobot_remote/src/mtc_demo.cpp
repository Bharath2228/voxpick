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

#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <thread>
#include <vector>

using namespace moveit::task_constructor;

// Motion speed, as a fraction of the limits in joint_limits.yaml (15 rad/s, 7.5 rad/s^2)
constexpr double kVelocityScale = 0.05;
constexpr double kAccelerationScale = 0.1;

// How far (rad) the wrist may bend from straight in the solved IK targets
constexpr double kWristTolerance = 0.02;

// MTC's Cartesian goals also constrain orientation, which this 5-DOF arm can only
// partly choose, so solve position-only IK (position_only_ik in kinematics.yaml) and
// plan to the resulting joint values. Position alone leaves the wrist free, and IK can
// then tilt the gripper up over a bin, so hold the wrist straight (the grasp and release
// heights are tuned for that). The position is in base_link, which coincides with the
// model frame.
std::optional<std::map<std::string, double>> solvePositionIK(
    const moveit::core::RobotModelConstPtr& robot_model, double x, double y, double z)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(x, y, z);

  moveit::core::RobotState state(robot_model);
  state.setToDefaultValues();
  const auto* arm_group = state.getJointModelGroup("arm");
  // How far each joint may end up from its default (0) position
  std::vector<double> max_offsets;
  for (const auto& joint : arm_group->getActiveJointModelNames()) {
    max_offsets.push_back(joint == "wrist_joint" || joint == "gripper_roll_joint" ? kWristTolerance : M_PI);
  }
  if (!state.setFromIK(arm_group, pose, "gripper_tcp", max_offsets, 1.0)) {
    return std::nullopt;
  }

  std::map<std::string, double> joints;
  for (const auto& joint : arm_group->getActiveJointModelNames()) {
    joints[joint] = state.getVariablePosition(joint);
  }
  return joints;
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("mtc_demo");

  std::thread spin_thread([node]() { rclcpp::spin(node); });

  Task task;
  task.stages()->setName("mtc demo pick and place");
  task.loadRobotModel(node);
  task.setProperty("group", "arm");

  task.add(std::make_unique<stages::CurrentState>("current state"));

  auto joint_interpolation = std::make_shared<solvers::JointInterpolationPlanner>();
  auto cartesian_path = std::make_shared<solvers::CartesianPath>();
  // The gripper tilts as the arm moves vertically, so allow any rotation
  // (> pi rad); the default 0.01 rad limit makes descend and lift fail.
  moveit::core::CartesianPrecision precision;
  precision.rotational = 3.2;
  cartesian_path->setPrecision(precision);
  auto pipeline_planner = std::make_shared<solvers::PipelinePlanner>(node);

  // slow every motion down to a fraction of the joint_limits.yaml maximums
  for (const solvers::PlannerInterfacePtr& solver :
       {solvers::PlannerInterfacePtr(joint_interpolation), solvers::PlannerInterfacePtr(cartesian_path),
        solvers::PlannerInterfacePtr(pipeline_planner)}) {
    solver->setMaxVelocityScalingFactor(kVelocityScale);
    solver->setMaxAccelerationScalingFactor(kAccelerationScale);
  }

  // open gripper
  std::map<std::string, double> gripper_open = {{"joint_4", -0.2}, {"joint_5", 0.2}};
  auto open_gripper = std::make_unique<stages::MoveTo>("open gripper", joint_interpolation);
  open_gripper->setGroup("gripper");
  open_gripper->setGoal(gripper_open);
  task.add(std::move(open_gripper));

  // solve every IK target up front, using the same heights as task_server
  const auto approach_joints = solvePositionIK(task.getRobotModel(), -0.386, 1.5, 0.45 + 0.30);  // red_block_1
  const auto above_bin_joints = solvePositionIK(task.getRobotModel(), -1.35, 1.3, 0.1 + 0.72);   // red bin
  const auto release_joints = solvePositionIK(task.getRobotModel(), -1.35, 1.3, 0.1 + 0.32);
  if (!approach_joints || !above_bin_joints || !release_joints) {
    RCLCPP_ERROR(node->get_logger(), "No IK solution for the %s position",
                 !approach_joints ? "approach" : !above_bin_joints ? "above bin" : "release");
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }

  // approach: 0.30m above the block
  auto approach = std::make_unique<stages::MoveTo>("approach", pipeline_planner);
  approach->setGroup("arm");
  approach->setGoal(*approach_joints);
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

  // carry the block above the red bin, then lower it to the release height
  auto move_above_bin = std::make_unique<stages::MoveTo>("move above bin", pipeline_planner);
  move_above_bin->setGroup("arm");
  move_above_bin->setGoal(*above_bin_joints);
  task.add(std::move(move_above_bin));

  auto lower_to_release = std::make_unique<stages::MoveTo>("lower to release", pipeline_planner);
  lower_to_release->setGroup("arm");
  lower_to_release->setGoal(*release_joints);
  task.add(std::move(lower_to_release));

  auto release = std::make_unique<stages::MoveTo>("release block", joint_interpolation);
  release->setGroup("gripper");
  release->setGoal(gripper_open);
  task.add(std::move(release));

  auto return_to_base = std::make_unique<stages::MoveTo>("return to base", pipeline_planner);
  return_to_base->setGroup("arm");
  return_to_base->setGoal("home");
  task.add(std::move(return_to_base));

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