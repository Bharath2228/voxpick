#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include "arduinobot_msgs/action/arduinobot_task.hpp"
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit/robot_state/cartesian_interpolator.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers/cartesian_path.h>
#include <moveit/task_constructor/solvers/joint_interpolation.h>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/task_constructor/stages/current_state.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_task_constructor_msgs/action/execute_task_solution.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <thread>
#include <cmath>
#include <atomic>
#include <functional>
#include <future>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <vector>


using namespace std::placeholders;

namespace mtc = moveit::task_constructor;

namespace arduinobot_remote
{
// Pick-and-place speed, as a fraction of the limits in joint_limits.yaml
constexpr double kVelocityScale = 0.15;
constexpr double kAccelerationScale = 0.3;

// How far (rad) the wrist may bend from straight in the solved IK targets
constexpr double kWristTolerance = 0.02;

// Gripper tilts to try when a neighboring block is in the way of a straight wrist
// (degrees, negative = down), in order
constexpr double kTilts[] = {-20.0, -30.0, -40.0, -50.0};

constexpr int kPlanAttempts = 3;

// Neighboring blocks, as seen by the camera
constexpr double kBlockSize = 0.10;
constexpr double kBlockMargin = 0.01;    // added on every side, covers camera error
// Block centers are at least one block size apart, so closer detections are the same block
constexpr double kSameBlockRadius = 0.08;
// The camera misplaces a block by up to 5 cm while the arm covers part of it, so only
// trust a position that stays put for about a second (the camera runs at 10 Hz)
constexpr double kSteadyRadius = 0.01;
constexpr int kSteadySightings = 10;
// The arm often hides part of the table from the camera, so remember blocks for a while
constexpr auto kDetectionTimeout = std::chrono::seconds(60);

// gripper_tcp heights relative to the block / drop zone position
constexpr double kApproachHeight = 0.30;
constexpr double kGraspHeight = 0.09;
constexpr double kRaiseHeight = 0.80;
constexpr double kAboveBinHeight = 0.72;
constexpr double kReleaseHeight = 0.32;

class TaskServer : public rclcpp::Node
{
public:
  explicit TaskServer(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
    : Node("task_server", options)
  {
    RCLCPP_INFO(get_logger(), "Starting the Server");
    action_server_ = rclcpp_action::create_server<arduinobot_msgs::action::ArduinobotTask>(
        this, "task_server", std::bind(&TaskServer::goalCallback, this, _1, _2),
        std::bind(&TaskServer::cancelCallback, this, _1),
        std::bind(&TaskServer::acceptedCallback, this, _1));

    execute_client_ = rclcpp_action::create_client<ExecuteTaskSolution>(this, "execute_task_solution");

    this->declare_parameter<std::vector<double>>("table_size", {1.5, 1.5, 0.4});
    this->declare_parameter<std::vector<double>>("table_pose", {0.0, 1.5, 0.2});

    auto table_size = this->get_parameter("table_size").as_double_array();
    auto table_pose_values = this->get_parameter("table_pose").as_double_array();

    moveit_msgs::msg::CollisionObject table_object;
    table_object.header.frame_id = "base_link";
    table_object.id = "table";

    shape_msgs::msg::SolidPrimitive table_primitive;
    table_primitive.type = table_primitive.BOX;
    table_primitive.dimensions = {table_size[0], table_size[1], table_size[2]}; 

    geometry_msgs::msg::Pose table_pose;
    table_pose.position.x = table_pose_values[0];
    table_pose.position.y = table_pose_values[1];
    table_pose.position.z = table_pose_values[2];
    table_pose.orientation.w = 1.0;

    table_object.primitives.push_back(table_primitive);
    table_object.primitive_poses.push_back(table_pose);
    table_object.operation = table_object.ADD;

    planning_scene_interface_.applyCollisionObject(table_object);

// Drop zone boxes (red, blue, green, yellow)

    this->declare_parameter<std::vector<double>>("drop_zone_size", {0.5, 0.5, 0.2});
    this->declare_parameter<std::vector<double>>("red_drop_zone_pose", {-1.35, 1.3, 0.1});
    this->declare_parameter<std::vector<double>>("blue_drop_zone_pose", {-1.35, 0.5, 0.1});
    this->declare_parameter<std::vector<double>>("green_drop_zone_pose", {1.35, 1.3, 0.1});
    this->declare_parameter<std::vector<double>>("yellow_drop_zone_pose", {1.35, 0.5, 0.1});

    auto drop_zone_size = this->get_parameter("drop_zone_size").as_double_array();

    std::vector<std::string> drop_zone_colors = {"red", "blue", "green", "yellow"};
    for (const auto& color : drop_zone_colors)
    {
      detection_subs_.push_back(create_subscription<geometry_msgs::msg::PointStamped>(
          "/detected_objects/" + color, 10,
          [this, color](const geometry_msgs::msg::PointStamped& msg) { rememberBlock(color, msg.point); }));

      auto drop_zone_pose_values = this->get_parameter(color + "_drop_zone_pose").as_double_array();
      drop_zone_poses_[color] = drop_zone_pose_values;

      moveit_msgs::msg::CollisionObject drop_zone_object;
      drop_zone_object.header.frame_id = "base_link";
      drop_zone_object.id = color + "_drop_zone";

      shape_msgs::msg::SolidPrimitive drop_zone_primitive;
      drop_zone_primitive.type = drop_zone_primitive.BOX;
      drop_zone_primitive.dimensions = {drop_zone_size[0], drop_zone_size[1], drop_zone_size[2]};

      geometry_msgs::msg::Pose drop_zone_pose;
      drop_zone_pose.position.x = drop_zone_pose_values[0];
      drop_zone_pose.position.y = drop_zone_pose_values[1];
      drop_zone_pose.position.z = drop_zone_pose_values[2];
      drop_zone_pose.orientation.w = 1.0;

      drop_zone_object.primitives.push_back(drop_zone_primitive);
      drop_zone_object.primitive_poses.push_back(drop_zone_pose);
      drop_zone_object.operation = drop_zone_object.ADD;

      planning_scene_interface_.applyCollisionObject(drop_zone_object);
    }
  }

private:
  rclcpp_action::Server<arduinobot_msgs::action::ArduinobotTask>::SharedPtr action_server_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> arm_move_group_, gripper_move_group_;
  moveit::planning_interface::PlanningSceneInterface planning_scene_interface_;
  std::vector<double> arm_joint_goal_, gripper_joint_goal_;
  std::map<std::string, std::vector<double>> drop_zone_poses_;
  mtc::solvers::PipelinePlannerPtr pipeline_planner_;

  using ExecuteTaskSolution = moveit_task_constructor_msgs::action::ExecuteTaskSolution;
  rclcpp_action::Client<ExecuteTaskSolution>::SharedPtr execute_client_;

  struct SeenBlock
  {
    geometry_msgs::msg::Point position;  // last steady position, valid if confirmed
    bool confirmed;
    geometry_msgs::msg::Point candidate;  // where it is being seen now
    int sightings;                        // of the candidate
    std::chrono::steady_clock::time_point time;
  };
  std::vector<rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr> detection_subs_;
  std::mutex seen_blocks_mutex_;
  std::vector<SeenBlock> seen_blocks_;
  std::string carried_color_;  // color being picked right now, empty when idle
  std::atomic<int> running_picks_{ 0 };
  std::atomic<std::chrono::steady_clock::time_point> last_pick_end_{ std::chrono::steady_clock::time_point{} };

  // Also true for a second after a pick, so nothing slips in between the picks of a sort
  bool pickingNow() const
  {
    return running_picks_ > 0 || (last_pick_end_.load() != std::chrono::steady_clock::time_point{} &&
                                  std::chrono::steady_clock::now() - last_pick_end_.load() < std::chrono::seconds(1));
  }

  rclcpp_action::GoalResponse goalCallback(
      const rclcpp_action::GoalUUID& uuid,
      std::shared_ptr<const arduinobot_msgs::action::ArduinobotTask::Goal> goal)
  {
    RCLCPP_INFO(get_logger(), "Received goal request with task_number %d", goal->task_number);
    (void)uuid;
    // A fixed pose would take the arm away in the middle of the pick
    if (goal->task_number != 3 && pickingNow()) {
      RCLCPP_WARN(get_logger(), "Busy picking, ignoring task_number %d", goal->task_number);
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse cancelCallback(
      const std::shared_ptr<rclcpp_action::ServerGoalHandle<arduinobot_msgs::action::ArduinobotTask>> goal_handle)
  {
    RCLCPP_INFO(get_logger(), "Received request to cancel goal");
    if(arm_move_group_){
        arm_move_group_->stop();
    }
    if(gripper_move_group_){
        gripper_move_group_->stop();
    }
    (void)goal_handle;
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void acceptedCallback(
      const std::shared_ptr<rclcpp_action::ServerGoalHandle<arduinobot_msgs::action::ArduinobotTask>> goal_handle)
  {
    if (goal_handle->get_goal()->task_number == 3) {
      ++running_picks_;
    }
    // this needs to return quickly to avoid blocking the executor, so spin up a new thread
    std::thread{ std::bind(&TaskServer::execute, this, _1), goal_handle }.detach();
  }

  static double horizontalDistance(const geometry_msgs::msg::Point& a, double x, double y)
  {
    return std::hypot(a.x - x, a.y - y);
  }

  void rememberBlock(const std::string& color, const geometry_msgs::msg::Point& position)
  {
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(seen_blocks_mutex_);
    if (color == carried_color_) {
      return;  // this could be the block in the gripper, passing over the table
    }
    for (auto& block : seen_blocks_) {
      const auto& known = block.confirmed ? block.position : block.candidate;
      if (horizontalDistance(known, position.x, position.y) >= kSameBlockRadius) {
        continue;
      }
      block.time = now;
      if (horizontalDistance(block.candidate, position.x, position.y) < kSteadyRadius) {
        ++block.sightings;
      } else {
        block.candidate = position;
        block.sightings = 1;
      }
      if (block.sightings >= kSteadySightings) {
        block.position = block.candidate;
        block.confirmed = true;
      }
      return;
    }
    seen_blocks_.push_back({position, false, position, 1, now});
  }

  void setCarriedColor(const std::string& color)
  {
    std::lock_guard<std::mutex> lock(seen_blocks_mutex_);
    carried_color_ = color;
  }

  // If the pick missed, the camera simply sees the block again
  void forgetBlock(double x, double y)
  {
    std::lock_guard<std::mutex> lock(seen_blocks_mutex_);
    seen_blocks_.erase(std::remove_if(seen_blocks_.begin(), seen_blocks_.end(),
                                      [x, y](const SeenBlock& b) {
                                        return horizontalDistance(b.position, x, y) < kSameBlockRadius;
                                      }),
                       seen_blocks_.end());
  }

  // Adds every block the camera saw recently, except the one being picked, to the planning
  // scene so MoveIt plans around them. Returns the ids to remove afterwards.
  std::vector<std::string> addNeighborBlocks(double target_x, double target_y)
  {
    std::vector<moveit_msgs::msg::CollisionObject> objects;
    {
      const auto now = std::chrono::steady_clock::now();
      std::lock_guard<std::mutex> lock(seen_blocks_mutex_);
      seen_blocks_.erase(std::remove_if(seen_blocks_.begin(), seen_blocks_.end(),
                                        [now](const SeenBlock& b) { return now - b.time > kDetectionTimeout; }),
                         seen_blocks_.end());
      for (const auto& block : seen_blocks_) {
        if (!block.confirmed || horizontalDistance(block.position, target_x, target_y) < kSameBlockRadius) {
          continue;
        }
        moveit_msgs::msg::CollisionObject object;
        object.header.frame_id = "base_link";
        object.id = "neighbor_block_" + std::to_string(objects.size());
        shape_msgs::msg::SolidPrimitive box;
        box.type = box.BOX;
        box.dimensions = {kBlockSize + 2 * kBlockMargin, kBlockSize + 2 * kBlockMargin, kBlockSize + 2 * kBlockMargin};
        geometry_msgs::msg::Pose pose;
        pose.position = block.position;
        pose.orientation.w = 1.0;
        object.primitives.push_back(box);
        object.primitive_poses.push_back(pose);
        object.operation = object.ADD;
        objects.push_back(object);
      }
    }

    std::vector<std::string> ids;
    for (const auto& object : objects) {
      ids.push_back(object.id);
    }
    if (!objects.empty() && !planning_scene_interface_.applyCollisionObjects(objects)) {
      RCLCPP_WARN(get_logger(), "Could not add the neighboring blocks to the planning scene");
    }
    return ids;
  }

  void removeNeighborBlocks(const std::vector<std::string>& ids)
  {
    std::vector<moveit_msgs::msg::CollisionObject> objects;
    for (const auto& id : ids) {
      moveit_msgs::msg::CollisionObject object;
      object.header.frame_id = "base_link";
      object.id = id;
      object.operation = object.REMOVE;
      objects.push_back(object);
    }
    if (!objects.empty()) {
      planning_scene_interface_.applyCollisionObjects(objects);
    }
  }

  // MTC's Cartesian goals also constrain orientation, which this 4-DOF arm can only
  // partly choose, so solve position-only IK (position_only_ik in kinematics.yaml) and
  // plan to the resulting joint values. Position alone leaves the wrist free, and IK can
  // then tilt the gripper up over a bin, so hold the wrist straight (the grasp and release
  // heights are tuned for that). The position is in base_link, which coincides with the
  // model frame.
  std::optional<std::map<std::string, double>> solvePositionIK(double x, double y, double z)
  {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(x, y, z);

    moveit::core::RobotState state(arm_move_group_->getRobotModel());
    state.setToDefaultValues();
    const auto* arm_group = state.getJointModelGroup("arm");
    // How far each joint may end up from its default (0) position
    std::vector<double> max_offsets;
    for (const auto& joint : arm_group->getActiveJointModelNames()) {
      max_offsets.push_back(joint == "wrist_joint" ? kWristTolerance : M_PI);
    }
    if (!state.setFromIK(arm_group, pose, "gripper_tcp", max_offsets, 1.0)) {
      RCLCPP_ERROR(get_logger(), "No IK solution for position (%.3f, %.3f, %.3f)", x, y, z);
      return std::nullopt;
    }

    std::map<std::string, double> joints;
    for (const auto& joint : arm_group->getActiveJointModelNames()) {
      joints[joint] = state.getVariablePosition(joint);
    }
    return joints;
  }

  // IK for a position plus a gripper tilt. joint_2, joint_3 and wrist_joint turn about
  // parallel axes, so the tilt is their sum: 4 equations for 4 joints, solved with damped
  // Newton steps from the elbow-up default pose.
  std::optional<std::map<std::string, double>> solveTiltedIK(double x, double y, double z, double tilt)
  {
    moveit::core::RobotState state(arm_move_group_->getRobotModel());
    state.setToDefaultValues();
    state.setVariablePosition("joint_1", std::atan2(-x, y));  // the arm points along +Y at 0
    const auto* arm_group = state.getJointModelGroup("arm");
    const auto* tcp = state.getLinkModel("gripper_tcp");

    for (int i = 0; i < 200; ++i) {
      state.update();
      Eigen::Vector4d error;
      error.head<3>() = Eigen::Vector3d(x, y, z) - state.getGlobalLinkTransform(tcp).translation();
      error[3] = tilt - (state.getVariablePosition("joint_2") + state.getVariablePosition("joint_3") +
                         state.getVariablePosition("wrist_joint"));
      if (error.norm() < 1e-4) {
        if (!state.satisfiesBounds(arm_group)) {
          return std::nullopt;
        }
        std::map<std::string, double> joints;
        for (const auto& joint : arm_group->getActiveJointModelNames()) {
          joints[joint] = state.getVariablePosition(joint);
        }
        return joints;
      }

      Eigen::MatrixXd jacobian;
      if (!state.getJacobian(arm_group, tcp, Eigen::Vector3d::Zero(), jacobian)) {
        return std::nullopt;
      }
      Eigen::Matrix4d a;
      a.topRows<3>() = jacobian.topRows<3>();
      a.row(3) << 0.0, 1.0, 1.0, 1.0;
      const Eigen::Matrix4d damped = a * a.transpose() + 1e-4 * Eigen::Matrix4d::Identity();
      Eigen::Vector4d step = a.transpose() * damped.ldlt().solve(error);
      if (step.norm() > 0.3) {
        step *= 0.3 / step.norm();
      }

      Eigen::VectorXd positions;
      state.copyJointGroupPositions(arm_group, positions);
      state.setJointGroupPositions(arm_group, Eigen::VectorXd(positions + step));
    }
    return std::nullopt;
  }

  // Adds the full pick-and-place sequence to the task. The pick itself has alternatives:
  // straight wrist first, then (if allowed) increasing tilts; MTC uses the first one that
  // plans without collisions and writes its name to chosen_pick.
  // Returns false if a target is unreachable.
  bool buildPickAndPlace(mtc::Task& task, double x, double y, double z, const std::vector<double>& drop_pose,
                         bool allow_tilt, std::string& chosen_pick)
  {
    const auto above_bin_joints = solvePositionIK(drop_pose[0], drop_pose[1], drop_pose[2] + kAboveBinHeight);
    const auto release_joints = solvePositionIK(drop_pose[0], drop_pose[1], drop_pose[2] + kReleaseHeight);
    const auto straight_approach = solvePositionIK(x, y, z + kApproachHeight);
    const auto raised_joints = solvePositionIK(x, y, z + kRaiseHeight);
    if (!above_bin_joints || !release_joints || !straight_approach || !raised_joints) {
      return false;
    }

    if (!pipeline_planner_) {
      pipeline_planner_ = std::make_shared<mtc::solvers::PipelinePlanner>(shared_from_this());
    }
    auto joint_interpolation = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    auto cartesian_path = std::make_shared<mtc::solvers::CartesianPath>();
    // With a straight wrist the gripper tilts as the arm moves vertically, so allow any
    // rotation (> pi rad); the default 0.01 rad limit makes descend and lift fail.
    moveit::core::CartesianPrecision precision;
    precision.rotational = 3.2;
    cartesian_path->setPrecision(precision);

    for (const mtc::solvers::PlannerInterfacePtr& solver :
         {mtc::solvers::PlannerInterfacePtr(joint_interpolation), mtc::solvers::PlannerInterfacePtr(cartesian_path),
          mtc::solvers::PlannerInterfacePtr(pipeline_planner_)}) {
      solver->setMaxVelocityScalingFactor(kVelocityScale);
      solver->setMaxAccelerationScalingFactor(kAccelerationScale);
    }

    const std::map<std::string, double> gripper_open = {{"joint_4", -0.2}, {"joint_5", 0.2}};
    const std::map<std::string, double> gripper_closed = {{"joint_4", -0.102}, {"joint_5", 0.102}};

    auto move_to = [](const std::string& name, const mtc::solvers::PlannerInterfacePtr& solver,
                      const std::string& group, const auto& goal) {
      auto stage = std::make_unique<mtc::stages::MoveTo>(name, solver);
      stage->setGroup(group);
      stage->setGoal(goal);
      return stage;
    };
    auto move_vertically = [&](const std::string& name, double distance) {
      geometry_msgs::msg::Vector3Stamped direction;
      direction.header.frame_id = "base_link";
      direction.vector.z = distance;
      auto stage = std::make_unique<mtc::stages::MoveRelative>(name, cartesian_path);
      stage->setGroup("arm");
      stage->setIKFrame("gripper_tcp");
      stage->setDirection(direction);
      return stage;
    };

    auto picks = std::make_unique<mtc::Fallbacks>("pick");
    auto add_pick = [&](std::unique_ptr<mtc::SerialContainer> pick) {
      pick->addSolutionCallback([&chosen_pick, name = pick->name()](const mtc::SolutionBase& solution) {
        if (!solution.isFailure()) {
          chosen_pick = name;
        }
      });
      picks->add(std::move(pick));
    };

    auto straight = std::make_unique<mtc::SerialContainer>("straight wrist");
    straight->add(move_to("approach", pipeline_planner_, "arm", *straight_approach));
    straight->add(move_vertically("descend", kGraspHeight - kApproachHeight));
    straight->add(move_to("close gripper", joint_interpolation, "gripper", gripper_closed));
    straight->add(move_vertically("lift", kRaiseHeight - kGraspHeight));
    add_pick(std::move(straight));

    // With a straight wrist the gripper already points down a little; only steeper tilts help
    const auto straight_grasp = solvePositionIK(x, y, z + kGraspHeight);
    const double straight_tilt =
        straight_grasp ? straight_grasp->at("joint_2") + straight_grasp->at("joint_3") + straight_grasp->at("wrist_joint")
                       : 0.0;
    for (const double degrees : kTilts) {
      const double tilt = degrees * M_PI / 180.0;
      if (!allow_tilt || tilt >= straight_tilt) {
        continue;
      }
      const auto approach = solveTiltedIK(x, y, z + kApproachHeight, tilt);
      const auto grasp = solveTiltedIK(x, y, z + kGraspHeight, tilt);
      if (!approach || !grasp) {
        continue;
      }
      // Interpolating the joints keeps the tilt constant between two poses that share it,
      // and stays within about 12 mm of a straight vertical line over the descend distance
      auto tilted =
          std::make_unique<mtc::SerialContainer>("tilted " + std::to_string(static_cast<int>(-degrees)) + " degrees");
      tilted->add(move_to("approach", pipeline_planner_, "arm", *approach));
      tilted->add(move_to("descend", joint_interpolation, "arm", *grasp));
      tilted->add(move_to("close gripper", joint_interpolation, "gripper", gripper_closed));
      tilted->add(move_to("lift", joint_interpolation, "arm", *approach));
      tilted->add(move_to("raise and straighten", joint_interpolation, "arm", *raised_joints));
      add_pick(std::move(tilted));
    }

    task.add(std::make_unique<mtc::stages::CurrentState>("current state"));
    task.add(move_to("open gripper", joint_interpolation, "gripper", gripper_open));
    task.add(std::move(picks));
    task.add(move_to("move above bin", pipeline_planner_, "arm", *above_bin_joints));
    task.add(move_to("lower to release", pipeline_planner_, "arm", *release_joints));
    task.add(move_to("release block", joint_interpolation, "gripper", gripper_open));
    // Wait above the bin: at home the arm would hide part of the table from the camera
    task.add(move_to("rise above bin", pipeline_planner_, "arm", *above_bin_joints));
    return true;
  }

  // Waits for an answer from move_group, but gives up if move_group is gone. Calls
  // while_waiting about 20 times a second.
  template <typename Future>
  bool waitForMoveGroup(const Future& future, const std::function<void()>& while_waiting = [] {})
  {
    while (future.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready) {
      if (!rclcpp::ok() || !execute_client_->action_server_is_ready()) {
        return false;
      }
      while_waiting();
    }
    return true;
  }

  // Same request as mtc::Task::execute(), which would wait forever if move_group crashed
  bool executeSolution(mtc::Task& task, const std::function<bool()>& is_canceling)
  {
    ExecuteTaskSolution::Goal goal;
    task.solutions().front()->toMsg(goal.solution, &task.introspection());

    const auto goal_future = execute_client_->async_send_goal(goal);
    if (!waitForMoveGroup(goal_future)) {
      RCLCPP_ERROR(get_logger(), "MoveIt stopped responding, restart the launch");
      return false;
    }
    const auto execution = goal_future.get();
    if (!execution) {
      RCLCPP_ERROR(get_logger(), "MoveIt rejected the pick and place");
      return false;
    }
    const auto result_future = execute_client_->async_get_result(execution);
    // Stopping only the current move is not enough: the next one could still start
    bool cancel_sent = false;
    const auto forward_cancel = [&] {
      if (is_canceling() && !cancel_sent) {
        execute_client_->async_cancel_goal(execution);
        cancel_sent = true;
      }
    };
    if (!waitForMoveGroup(result_future, forward_cancel)) {
      RCLCPP_ERROR(get_logger(), "MoveIt stopped during the pick and place, restart the launch");
      return false;
    }
    const auto error_code = result_future.get().result->error_code.val;
    if (error_code != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "Pick and place execution failed (MoveIt error code %d)", error_code);
      return false;
    }
    return true;
  }

  void executeDynamicPick(const std::shared_ptr<rclcpp_action::ServerGoalHandle<arduinobot_msgs::action::ArduinobotTask>> goal_handle)
  {
    const auto& target_x = goal_handle->get_goal()->target_x;
    const auto& target_y = goal_handle->get_goal()->target_y;
    const auto& target_z = goal_handle->get_goal()->target_z;
    const auto& target_color = goal_handle->get_goal()->target_color;

    geometry_msgs::msg::Pose current_pose = arm_move_group_->getCurrentPose().pose;

    size_t nearest_index = 0;
    double nearest_distance = std::numeric_limits<double>::max();

    for (size_t i = 0; i < target_x.size(); ++i)
    {
      double dx = target_x[i] - current_pose.position.x;
      double dy = target_y[i] - current_pose.position.y;
      double dz = target_z[i] - current_pose.position.z;
      double distance = std::sqrt(dx * dx + dy * dy + dz * dz);

      if (distance < nearest_distance)
      {
        nearest_distance = distance;
        nearest_index = i;
      }
    }

    double x = target_x[nearest_index];
    double y = target_y[nearest_index];
    double z = target_z[nearest_index];

    auto result = std::make_shared<arduinobot_msgs::action::ArduinobotTask::Result>();
    result->success = false;

    auto drop_pose_it = drop_zone_poses_.find(target_color[nearest_index]);
    if (drop_pose_it == drop_zone_poses_.end()) {
      RCLCPP_ERROR(get_logger(), "Unknown drop zone color: %s", target_color[nearest_index].c_str());
      goal_handle->abort(result);
      return;
    }

    if (!execute_client_->wait_for_action_server(std::chrono::seconds(2))) {
      RCLCPP_ERROR(get_logger(), "MoveIt isn't running, can't pick");
      goal_handle->abort(result);
      return;
    }

    // The whole sequence is planned before anything moves
    auto plan_pick = [&](bool allow_tilt, std::string& chosen_pick) -> std::unique_ptr<mtc::Task> {
      auto task = std::make_unique<mtc::Task>();
      task->stages()->setName("pick and place");
      task->setRobotModel(arm_move_group_->getRobotModel());
      try {
        if (buildPickAndPlace(*task, x, y, z, drop_pose_it->second, allow_tilt, chosen_pick) && task->plan(1)) {
          return task;
        }
      } catch (const mtc::InitStageException& e) {
        RCLCPP_ERROR_STREAM(get_logger(), "Pick and place setup failed: " << e);
      }
      return nullptr;
    };

    // Plan around the other blocks; they are only needed in the scene while planning
    std::string chosen_pick;
    const auto neighbors = addNeighborBlocks(x, y);
    // IK and OMPL are partly random, so a failed attempt does not mean there is no way
    std::unique_ptr<mtc::Task> task;
    for (int attempt = 0; !task && attempt < kPlanAttempts; ++attempt) {
      task = plan_pick(true, chosen_pick);
    }
    removeNeighborBlocks(neighbors);
    if (!task && !neighbors.empty()) {
      RCLCPP_WARN(get_logger(), "No clear way to the %s block, picking it anyway: it may touch other blocks",
                  target_color[nearest_index].c_str());
      task = plan_pick(false, chosen_pick);
    }
    if (!task) {
      RCLCPP_ERROR(get_logger(), "Failed to plan pick and place for the %s block at (%.3f, %.3f, %.3f)",
                   target_color[nearest_index].c_str(), x, y, z);
      goal_handle->abort(result);
      return;
    }
    RCLCPP_INFO(get_logger(), "Picking the %s block with: %s (%zu other blocks seen)",
                target_color[nearest_index].c_str(), chosen_pick.c_str(), neighbors.size());

    if (goal_handle->is_canceling()) {
      goal_handle->canceled(result);
      return;
    }

    setCarriedColor(target_color[nearest_index]);
    const bool executed = executeSolution(*task, [&] { return goal_handle->is_canceling(); });
    forgetBlock(x, y);
    setCarriedColor("");
    if (!executed) {
      if (goal_handle->is_canceling()) {
        goal_handle->canceled(result);
      } else {
        goal_handle->abort(result);
      }
      return;
    }

    result->success = true;
    goal_handle->succeed(result);
  }

  void execute(const std::shared_ptr<rclcpp_action::ServerGoalHandle<arduinobot_msgs::action::ArduinobotTask>> goal_handle)
  {
    RCLCPP_INFO(get_logger(), "Executing goal");
    if(!arm_move_group_){
        arm_move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), "arm");
    }
    if(!gripper_move_group_){
        gripper_move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), "gripper");
    }
    if (goal_handle->get_goal()->task_number == 3) {
        executeDynamicPick(goal_handle);
        last_pick_end_ = std::chrono::steady_clock::now();
        --running_picks_;
        return;
    }

    auto result = std::make_shared<arduinobot_msgs::action::ArduinobotTask::Result>();

    if(goal_handle->get_goal()->task_number == 0){
        arm_joint_goal_= {0.0, 0.0, 0.0, 0.0};
        gripper_joint_goal_= {-0.7, 0.7};
    }else if (goal_handle->get_goal()->task_number == 1){
        arm_joint_goal_ = {-1.14, -0.6, -0.07, 0.0};
        gripper_joint_goal_ = {0.0, 0.0};
    } else if(goal_handle->get_goal()->task_number == 2){
        arm_joint_goal_ = {-1.57, -0.0, -0.9, 0.0};
        gripper_joint_goal_ = {0.0, 0.0};
    } else {
        RCLCPP_ERROR(get_logger(), "Invalide Task Number");
        return;
    }

    arm_move_group_->setStartState(*arm_move_group_->getCurrentState());
    gripper_move_group_->setStartState(*gripper_move_group_->getCurrentState());

    bool arm_within_bounds = arm_move_group_->setJointValueTarget(arm_joint_goal_);
    bool gripper_within_bounds = gripper_move_group_->setJointValueTarget(gripper_joint_goal_);
    
    if(!arm_within_bounds && !gripper_within_bounds){
        RCLCPP_ERROR(get_logger(), "Target position out of boundaries");
        return;
    }

    moveit::planning_interface::MoveGroupInterface::Plan arm_plan, gripper_plan;
    bool arm_plan_sucess = (arm_move_group_->plan(arm_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    bool gripper_plan_sucess = (gripper_move_group_->plan(gripper_plan) == moveit::core::MoveItErrorCode::SUCCESS);

    if(arm_plan_sucess && gripper_plan_sucess){
        arm_move_group_->move();
        gripper_move_group_->move();
    } else {
        RCLCPP_ERROR(get_logger(),"One or more planner failed");
        return;
    }

    result->success = true;
    goal_handle->succeed(result);

  }
};
}  // namespace arduinobot_remote

RCLCPP_COMPONENTS_REGISTER_NODE(arduinobot_remote::TaskServer)