#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include "voxpick_msgs/action/voxpick_task.hpp"
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit/robot_state/cartesian_interpolator.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers/joint_interpolation.h>
#include <moveit/task_constructor/solvers/multi_planner.h>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/task_constructor/stages/current_state.h>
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
#include <utility>
#include <set>
#include <sstream>
#include <string>
#include <vector>


using namespace std::placeholders;

namespace mtc = moveit::task_constructor;

namespace voxpick_remote
{
// After a failed plan MTC can hand on an empty path, and MoveTo crashes reading its last point
class SafePipelinePlanner : public mtc::solvers::PipelinePlanner
{
public:
  using mtc::solvers::PipelinePlanner::PipelinePlanner;
  using mtc::solvers::PipelinePlanner::plan;

  Result plan(const planning_scene::PlanningSceneConstPtr& from,
              const planning_scene::PlanningSceneConstPtr& to,
              const moveit::core::JointModelGroup* group, double timeout,
              robot_trajectory::RobotTrajectoryPtr& path,
              const moveit_msgs::msg::Constraints& path_constraints) override
  {
    const auto result = mtc::solvers::PipelinePlanner::plan(from, to, group, timeout, path, path_constraints);
    if (path && path->empty()) {
      path.reset();
    }
    return result;
  }
};

// Pick-and-place speed, as a fraction of the limits in joint_limits.yaml
constexpr double kVelocityScale = 0.15;
constexpr double kAccelerationScale = 0.3;

// The fingers close to 0.02 rad when nothing is between them; the thinnest product (6 cm)
// stops them at 0.088
constexpr double kFingersClosed = 0.02;
constexpr double kFingersHolding = 0.035;
const std::map<std::string, double> kGripperOpen = {{"joint_4", -0.2}, {"joint_5", 0.2}};
// Let go this close (m) to the middle of a bin, it still lands inside
constexpr double kInsideBin = 0.17;
// After a missed pick, turn this far (rad) aside so the camera can see the block
constexpr double kStepAside = 0.5;

// How far (rad) the wrist may bend from straight in the solved IK targets
constexpr double kWristTolerance = 0.02;

// Gripper tilts to try when a neighboring block is in the way of a straight wrist
// (degrees, negative = down), in order
constexpr double kTilts[] = {-20.0, -30.0, -40.0, -50.0};

// Picking from above, with the gripper pointing straight down: gripper_tcp heights above
// the top of the product (it grasps below the top)...
constexpr double kAboveApproachHeights[] = {0.13, 0.10};  // the lower one for far products
constexpr double kAboveGraspHeight = -0.045;
constexpr double kFingertipClearance = 0.011;  // ...but with the fingertips this far above the table
// The tips of the open fingers, seen from gripper_tcp: along the closing direction, along the
// fingers, and on both sides of the fingers
constexpr double kTipSpread = 0.15;
constexpr double kTipLength = 0.094;
constexpr double kTipSides[] = {-0.092, -0.002};
constexpr double kHalfProduct = 0.05;  // about where the tips end up when closed on a product
constexpr double kMinGrip = 0.02;      // both tips must reach this far below the product's top
// The arm turns towards the product this far above the table, clear of everything on it
constexpr double kAboveTurnHeight = 0.38;
// Products too far away for that are picked with the gripper leaning outward, in steps of
// this many degrees, and only as far as needed
constexpr int kLeanStep = 5;
constexpr int kMaxLean = 45;

constexpr int kPlanAttempts = 3;

// Neighboring blocks, as seen by the camera
constexpr double kBlockSize = 0.10;      // width; the camera measures the height
constexpr double kBlockMargin = 0.01;    // added on every side, covers camera error
constexpr double kBrushMargin = -0.01;   // with allow_contact, the gripper may brush the sides
// Block centers are at least one block size apart, so closer detections are the same block
constexpr double kSameBlockRadius = 0.08;
// The camera misplaces a block by up to 5 cm while the arm covers part of it, so only
// trust a position that stays put for about a second (the camera runs at 10 Hz)
constexpr double kSteadyRadius = 0.01;  // also for the height
constexpr int kSteadySightings = 10;
// The arm often hides part of the table from the camera, so remember blocks for a while
constexpr auto kDetectionTimeout = std::chrono::seconds(60);

// gripper_tcp heights above the top of the block
constexpr double kApproachHeight = 0.25;
constexpr double kGraspHeight = 0.04;
// ...but at least this far above the table, or the fingers touch it (blocks under 10 cm)
constexpr double kMinGraspAboveTable = 0.14;
// gripper_tcp height in base_link when crossing the table with a block
constexpr double kRaisedZ = 1.25;
constexpr double kTableFront = 0.4;     // both tables begin behind this y
constexpr double kLowerRaisedZ = 1.15;  // for blocks too far away to raise that high
// With allow_contact, still plan around blocks that stick out this far above the target,
// because the gripper would come down on them
constexpr double kTallerNeighbor = 0.03;
// gripper_tcp heights relative to the drop zone position
constexpr double kAboveBinHeight = 0.72;
constexpr double kReleaseHeight = 0.32;
// Blocks are dropped in turn at four spots this far from the middle of the bin, or the pile
// gets so high that blocks roll out
constexpr double kDropOffset = 0.09;

class TaskServer : public rclcpp::Node
{
public:
  explicit TaskServer(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
    : Node("task_server", options)
  {
    RCLCPP_INFO(get_logger(), "Starting the Server");
    action_server_ = rclcpp_action::create_server<voxpick_msgs::action::VoxpickTask>(
        this, "task_server", std::bind(&TaskServer::goalCallback, this, _1, _2),
        std::bind(&TaskServer::cancelCallback, this, _1),
        std::bind(&TaskServer::acceptedCallback, this, _1));

    execute_client_ = rclcpp_action::create_client<ExecuteTaskSolution>(this, "execute_task_solution");

    pick_from_above_ = this->declare_parameter<bool>("pick_from_above", false);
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
    table_top_ = table_pose_values[2] + table_size[2] / 2;

    table_object.primitives.push_back(table_primitive);
    table_object.primitive_poses.push_back(table_pose);
    table_object.operation = table_object.ADD;

    planning_scene_interface_.applyCollisionObject(table_object);

// What the camera can find on this table, and the box that each of them goes in
    const auto drop_zone_colors =
        this->declare_parameter<std::vector<std::string>>("objects", {"red", "blue", "green", "yellow"});

    this->declare_parameter<std::vector<double>>("drop_zone_size", {0.5, 0.5, 0.2});

    auto drop_zone_size = this->get_parameter("drop_zone_size").as_double_array();

    for (const auto& color : drop_zone_colors)
    {
      detection_subs_.push_back(create_subscription<geometry_msgs::msg::PoseStamped>(
          "/detected_objects/" + color, 10,
          [this, color](const geometry_msgs::msg::PoseStamped& msg) { rememberBlock(color, msg.pose.position); }));

      auto drop_zone_pose_values = this->declare_parameter<std::vector<double>>(color + "_drop_zone_pose");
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
  rclcpp_action::Server<voxpick_msgs::action::VoxpickTask>::SharedPtr action_server_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> arm_move_group_, gripper_move_group_;
  moveit::planning_interface::PlanningSceneInterface planning_scene_interface_;
  std::map<std::string, std::vector<double>> drop_zone_poses_;
  double table_top_;
  bool pick_from_above_;
  std::map<std::vector<double>, int> dropped_;  // blocks put in each bin so far, by its position

  // Wrist angles that closed on nothing at the block picked last
  struct LastMiss
  {
    double x = 0.0, y = 0.0;
    std::set<std::string> picks;
  };
  LastMiss last_miss_;
  std::shared_ptr<SafePipelinePlanner> pipeline_planner_;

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
  std::vector<rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr> detection_subs_;
  std::mutex moving_mutex_;
  std::mutex seen_blocks_mutex_;
  std::vector<SeenBlock> seen_blocks_;
  std::string carried_color_;  // color being picked right now, empty when idle
  std::atomic<int> running_picks_{ 0 };
  std::atomic<bool> stop_requested_{ false };
  std::atomic<std::chrono::steady_clock::time_point> last_pick_end_{ std::chrono::steady_clock::time_point{} };

  // Also true for a second after a pick, so nothing slips in between the picks of a sort
  bool pickingNow() const
  {
    return running_picks_ > 0 || (last_pick_end_.load() != std::chrono::steady_clock::time_point{} &&
                                  std::chrono::steady_clock::now() - last_pick_end_.load() < std::chrono::seconds(1));
  }

  rclcpp_action::GoalResponse goalCallback(
      const rclcpp_action::GoalUUID& uuid,
      std::shared_ptr<const voxpick_msgs::action::VoxpickTask::Goal> goal)
  {
    RCLCPP_INFO(get_logger(), "Received goal request with task_number %d", goal->task_number);
    (void)uuid;
    // A fixed pose would take the arm away in the middle of the pick
    if (goal->task_number < 3 && pickingNow()) {
      RCLCPP_WARN(get_logger(), "Busy picking, ignoring task_number %d", goal->task_number);
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse cancelCallback(
      const std::shared_ptr<rclcpp_action::ServerGoalHandle<voxpick_msgs::action::VoxpickTask>> goal_handle)
  {
    RCLCPP_INFO(get_logger(), "Received request to cancel goal");
    stop_requested_ = goal_handle->get_goal()->task_number >= 3;
    if(arm_move_group_){
        arm_move_group_->stop();
    }
    if(gripper_move_group_){
        gripper_move_group_->stop();
    }
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void acceptedCallback(
      const std::shared_ptr<rclcpp_action::ServerGoalHandle<voxpick_msgs::action::VoxpickTask>> goal_handle)
  {
    if (goal_handle->get_goal()->task_number >= 3) {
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
      if (horizontalDistance(block.candidate, position.x, position.y) < kSteadyRadius &&
          std::abs(block.candidate.z - position.z) < kSteadyRadius) {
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
  std::vector<std::string> addNeighborBlocks(double target_x, double target_y, double min_top, double margin)
  {
    // After a stop the gripper can be right at a block. Leave that one out, or the arm starts
    // in collision and nothing can be planned.
    const Eigen::Vector3d gripper =
        arm_move_group_->getCurrentState()->getGlobalLinkTransform("gripper_tcp").translation();
    const auto is_at_gripper = [&gripper](const geometry_msgs::msg::Point& block) {
      return horizontalDistance(block, gripper.x(), gripper.y()) < kSameBlockRadius &&
             gripper.z() < block.z + kApproachHeight / 2;
    };

    std::vector<moveit_msgs::msg::CollisionObject> objects;
    {
      const auto now = std::chrono::steady_clock::now();
      std::lock_guard<std::mutex> lock(seen_blocks_mutex_);
      seen_blocks_.erase(std::remove_if(seen_blocks_.begin(), seen_blocks_.end(),
                                        [now](const SeenBlock& b) { return now - b.time > kDetectionTimeout; }),
                         seen_blocks_.end());
      for (const auto& block : seen_blocks_) {
        if (!block.confirmed || block.position.z < min_top || is_at_gripper(block.position) ||
            horizontalDistance(block.position, target_x, target_y) < kSameBlockRadius) {
          continue;
        }
        moveit_msgs::msg::CollisionObject object;
        object.header.frame_id = "base_link";
        object.id = "neighbor_block_" + std::to_string(objects.size());
        shape_msgs::msg::SolidPrimitive box;
        box.type = box.BOX;
        // From the table to the measured top, so tall blocks and whole stacks are covered
        const double height = std::max(block.position.z + margin - table_top_, kBlockMargin);
        box.dimensions = {kBlockSize + 2 * margin, kBlockSize + 2 * margin, height};
        geometry_msgs::msg::Pose pose;
        pose.position = block.position;
        pose.position.z = table_top_ + height / 2;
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

  // MTC's Cartesian goals also constrain orientation, which this 5-DOF arm can only
  // partly choose, so solve position-only IK (position_only_ik in kinematics.yaml) and
  // plan to the resulting joint values. Position alone leaves the wrist free, and IK can
  // then tilt the gripper up over a bin, so hold the wrist straight (the grasp and release
  // heights are tuned for that). The position is in base_link, which coincides with the
  // model frame.
  // With near, only accepts a solution close to those joints, for a short move between the two.
  std::optional<std::map<std::string, double>> solvePositionIK(
      double x, double y, double z, const std::map<std::string, double>& near = {})
  {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(x, y, z);

    moveit::core::RobotState state(arm_move_group_->getRobotModel());
    state.setToDefaultValues();
    const auto* arm_group = state.getJointModelGroup("arm");
    state.setVariablePositions(near);
    // How far each joint may end up from where it starts here
    std::vector<double> max_offsets;
    for (const auto& joint : arm_group->getActiveJointModelNames()) {
      const bool holds_still = joint == "wrist_joint" || joint == "gripper_roll_joint";
      max_offsets.push_back(holds_still ? kWristTolerance : near.empty() ? M_PI : 1.0);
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
  // Newton steps from the elbow-up default pose. gripper_roll_joint turns the gripper about
  // gripper_tcp, so it stays at 0 here.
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
      Eigen::Matrix<double, 4, 5> a;
      a.topRows<3>() = jacobian.topRows<3>();
      a.row(3) << 0.0, 1.0, 1.0, 1.0, 0.0;
      const Eigen::Matrix4d damped = a * a.transpose() + 1e-4 * Eigen::Matrix4d::Identity();
      Eigen::Matrix<double, 5, 1> step = a.transpose() * damped.ldlt().solve(error);
      if (step.norm() > 0.3) {
        step *= 0.3 / step.norm();
      }

      Eigen::VectorXd positions;
      state.copyJointGroupPositions(arm_group, positions);
      state.setJointGroupPositions(arm_group, Eigen::VectorXd(positions + step));
    }
    return std::nullopt;
  }

  // The poses for a pick from above. The arm first goes to ready, turns to turned, and only
  // then moves over the product, so it can't push the product or its neighbors on the way.
  struct PickFromAbove
  {
    std::string name;
    std::map<std::string, double> ready, turned, approach, grasp;
  };

  // The gripper points straight down if it can, and otherwise leans outward as little as
  // possible. Also returns the next lean, in case the first one has no clear way.
  std::vector<PickFromAbove> solvePicksFromAbove(double x, double y, double z, std::optional<double> close_along)
  {
    std::vector<PickFromAbove> picks;
    for (int lean = 0; lean <= kMaxLean && picks.size() < 2; lean += kLeanStep) {
      auto pick = solvePickFromAbove(x, y, z, close_along, lean * M_PI / 180.0);
      if (!pick) {
        continue;
      }
      pick->name = lean == 0 ? "from above" : "leaning " + std::to_string(lean) + " degrees";
      picks.push_back(*pick);
      if (lean == 0) {
        break;
      }
    }
    if (picks.empty()) {
      RCLCPP_ERROR(get_logger(), "Can't reach (%.2f, %.2f, %.2f) from above", x, y, z);
    }
    return picks;
  }

  // With close_along (an angle about z, rad), the gripper turns so its fingers close that way.
  std::optional<PickFromAbove> solvePickFromAbove(double x, double y, double z, std::optional<double> close_along,
                                                  double lean)
  {
    const double tilt = -M_PI / 2 + lean;
    auto grasp = solveTiltedIK(x, y, z, tilt);
    if (!grasp) {
      return std::nullopt;
    }
    moveit::core::RobotState state(arm_move_group_->getRobotModel());
    state.setToDefaultValues();
    state.setVariablePositions(*grasp);
    // Its x axis is where the fingers close, and its y axis where they point
    Eigen::Matrix3d gripper = state.getGlobalLinkTransform("gripper_tcp").rotation();
    double roll = 0.0;
    if (close_along) {
      // Turning about the y axis, get as close to the wanted direction as possible. Half a
      // turn makes no difference, so stay within the joint's limits (-60 to 120 degrees).
      const Eigen::Vector3d wanted(std::cos(*close_along), std::sin(*close_along), 0.0);
      const double middle = M_PI / 6;
      const double angle = std::atan2(-gripper.col(2).dot(wanted), gripper.col(0).dot(wanted));
      roll = middle + std::remainder(angle - middle, M_PI);
      gripper = gripper * Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitY());
    }

    // When the gripper leans, one finger can hang lower than the other
    double lowest_tip = 0.0;
    for (const double side : kTipSides) {
      const double height = kTipLength * gripper(2, 1) + side * gripper(2, 2);
      lowest_tip = std::min(lowest_tip, height - kTipSpread * std::abs(gripper(2, 0)));
    }
    const double grasp_z = std::max(z + kAboveGraspHeight, table_top_ + kFingertipClearance - lowest_tip);
    if (lean > 0.0 &&
        grasp_z + kTipLength * gripper(2, 1) + kHalfProduct * std::abs(gripper(2, 0)) > z - kMinGrip) {
      return std::nullopt;
    }
    const Eigen::Vector3d grasp_point(x, y, grasp_z);
    grasp = solveTiltedIK(x, y, grasp_z, tilt);
    if (!grasp) {
      return std::nullopt;
    }

    // Come in the way the fingers point, so they pass on both sides of the product
    std::optional<std::map<std::string, double>> approach;
    for (const double height : kAboveApproachHeights) {
      if (!approach) {
        const Eigen::Vector3d point = grasp_point - gripper.col(1) * (z + height - grasp_point.z());
        approach = solveTiltedIK(point.x(), point.y(), point.z(), tilt);
      }
    }
    if (!approach) {
      return std::nullopt;
    }
    // Higher up the arm reaches less far, so it may have to turn closer to the robot
    for (double reach = 1.0; reach > 0.5; reach -= 0.04) {
      const auto turned = solveTiltedIK(x * reach, y * reach, table_top_ + kAboveTurnHeight, tilt);
      if (turned) {
        auto ready = *turned;
        ready["joint_1"] = arm_move_group_->getCurrentState()->getVariablePosition("joint_1");
        PickFromAbove pick{"", ready, *turned, *approach, *grasp};
        for (auto* joints : {&pick.ready, &pick.turned, &pick.approach, &pick.grasp}) {
          (*joints)["gripper_roll_joint"] = roll;
        }
        return pick;
      }
    }
    return std::nullopt;
  }

  // Adds the full pick-and-place sequence to the task; x, y, z is the middle of the block's
  // top face. The pick itself has alternatives:
  // from above if pick_from_above is set, otherwise straight wrist first, then
  // increasing tilts; MTC uses the first one that
  // plans without collisions and writes its name to chosen_pick.
  // Returns false if a target is unreachable.
  bool buildPickAndPlace(mtc::Task& task, double x, double y, double z, std::optional<double> close_along,
                         const std::vector<double>& drop_pose,
                         std::string& chosen_pick)
  {
    const auto above_bin_joints = solvePositionIK(drop_pose[0], drop_pose[1], drop_pose[2] + kAboveBinHeight);
    const auto release_joints = solvePositionIK(drop_pose[0], drop_pose[1], drop_pose[2] + kReleaseHeight);
    const auto from_above =
        pick_from_above_ ? solvePicksFromAbove(x, y, z, close_along) : std::vector<PickFromAbove>{};
    const auto straight_approach =
        pick_from_above_ ? std::nullopt : solvePositionIK(x, y, z + kApproachHeight);
    const double grasp_z = std::max(z + kGraspHeight, table_top_ + kMinGraspAboveTable);
    auto raised_joints = solvePositionIK(x, y, kRaisedZ);
    if (!raised_joints) {
      raised_joints = solvePositionIK(x, y, kLowerRaisedZ);
    }
    if (!raised_joints && !from_above.empty()) {
      raised_joints = from_above.front().turned;
    }
    if (!above_bin_joints || !release_joints || !raised_joints || (!straight_approach && from_above.empty())) {
      return false;
    }

    const auto pipeline_planner = pipelinePlanner();
    auto joint_interpolation = std::make_shared<mtc::solvers::JointInterpolationPlanner>();

    for (const mtc::solvers::PlannerInterfacePtr& solver :
         {mtc::solvers::PlannerInterfacePtr(joint_interpolation),
          mtc::solvers::PlannerInterfacePtr(pipeline_planner)}) {
      solver->setMaxVelocityScalingFactor(kVelocityScale);
      solver->setMaxAccelerationScalingFactor(kAccelerationScale);
    }

    if (std::hypot(last_miss_.x - x, last_miss_.y - y) > kSameBlockRadius) {
      last_miss_ = {x, y, {}};
    }
    // The planner's paths can wander, so use the direct one if nothing is in the way
    auto free_motion = std::make_shared<mtc::solvers::MultiPlanner>();
    free_motion->push_back(joint_interpolation);
    free_motion->push_back(pipeline_planner);
    const std::map<std::string, double> gripper_closed = {{"joint_4", -kFingersClosed}, {"joint_5", kFingersClosed}};

    auto move_to = [](const std::string& name, const mtc::solvers::PlannerInterfacePtr& solver,
                      const std::string& group, const auto& goal) {
      auto stage = std::make_unique<mtc::stages::MoveTo>(name, solver);
      stage->setGroup(group);
      stage->setGoal(goal);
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

    // Interpolating the joints between two poses with the same wrist angle holds that angle
    // on the way. A Cartesian path would control only the position here, and the wrist could
    // swing by 90 degrees.
    auto add_pick_at = [&](const std::string& name, const std::map<std::string, double>& approach,
                           const std::map<std::string, double>& grasp, const PickFromAbove* above = nullptr) {
      if (!above && last_miss_.picks.count(name) > 0) {
        return;  // it just missed this block, so try another wrist angle
      }
      auto pick = std::make_unique<mtc::SerialContainer>(name);
      if (above) {
        pick->add(move_to("get ready", free_motion, "arm", above->ready));
        pick->add(move_to("turn", free_motion, "arm", above->turned));
      }
      pick->add(move_to("approach", free_motion, "arm", approach));
      pick->add(move_to("descend", joint_interpolation, "arm", grasp));
      pick->add(move_to("close gripper", joint_interpolation, "gripper", gripper_closed));
      pick->add(move_to("lift", joint_interpolation, "arm", approach));
      pick->add(move_to("raise", joint_interpolation, "arm", *raised_joints));
      add_pick(std::move(pick));
    };

    for (const auto& pick : from_above) {
      add_pick_at(pick.name, pick.approach, pick.grasp, &pick);
    }
    const auto straight_grasp =
        straight_approach ? solvePositionIK(x, y, grasp_z, *straight_approach) : std::nullopt;
    if (straight_grasp) {
      add_pick_at("straight wrist", *straight_approach, *straight_grasp);
    }
    // With a straight wrist the gripper already points down a little; only steeper tilts help
    const double straight_tilt =
        straight_grasp ? straight_grasp->at("joint_2") + straight_grasp->at("joint_3") + straight_grasp->at("wrist_joint")
                       : 0.0;
    for (const double degrees : kTilts) {
      if (pick_from_above_) {
        break;
      }
      const double tilt = degrees * M_PI / 180.0;
      if (tilt >= straight_tilt) {
        continue;
      }
      const auto approach = solveTiltedIK(x, y, z + kApproachHeight, tilt);
      const auto grasp = solveTiltedIK(x, y, grasp_z, tilt);
      if (approach && grasp) {
        add_pick_at("tilted " + std::to_string(static_cast<int>(-degrees)) + " degrees", *approach, *grasp);
      }
    }

    task.add(std::make_unique<mtc::stages::CurrentState>("current state"));
    task.add(move_to("open gripper", joint_interpolation, "gripper", kGripperOpen));
    task.add(std::move(picks));
    task.add(move_to("move above bin", free_motion, "arm", *above_bin_joints));
    task.add(move_to("lower to release", free_motion, "arm", *release_joints));
    task.add(move_to("release block", joint_interpolation, "gripper", kGripperOpen));
    // Wait above the bin: at home the arm would hide part of the table from the camera
    task.add(move_to("rise above bin", free_motion, "arm", *above_bin_joints));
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

  // Splits a planned task in two, so the gripper can be checked before going to the bin
  using Solution = moveit_task_constructor_msgs::msg::Solution;
  std::pair<Solution, Solution> splitBeforeBin(mtc::Task& task)
  {
    Solution all;
    task.solutions().front()->toMsg(all, &task.introspection());

    // The gripper moves three times: open, close, release. The two arm moves before the
    // release go to the bin.
    std::vector<size_t> gripper_moves, arm_moves;
    for (size_t i = 0; i < all.sub_trajectory.size(); ++i) {
      const auto& joints = all.sub_trajectory[i].trajectory.joint_trajectory.joint_names;
      if (std::find(joints.begin(), joints.end(), "joint_4") != joints.end()) {
        gripper_moves.push_back(i);
      } else if (!joints.empty() && gripper_moves.size() == 2) {
        arm_moves.push_back(i);
      }
    }
    Solution pick = all, place = all;
    const size_t split = arm_moves.at(arm_moves.size() - 2);
    pick.sub_trajectory.resize(split);
    place.sub_trajectory.erase(place.sub_trajectory.begin(), place.sub_trajectory.begin() + split);
    return {pick, place};
  }

  // MoveIt refuses a plan if the arm is more than 0.01 rad from where it starts, and the arm
  // needs a moment to settle after the previous move
  void waitForStart(const Solution& solution)
  {
    std::map<std::string, double> start;
    for (const auto& part : solution.sub_trajectory) {
      const auto& trajectory = part.trajectory.joint_trajectory;
      if (trajectory.points.empty()) {
        continue;
      }
      for (size_t i = 0; i < trajectory.joint_names.size(); ++i) {
        if (trajectory.joint_names[i] != "joint_4" && trajectory.joint_names[i] != "joint_5") {
          start.emplace(trajectory.joint_names[i], trajectory.points.front().positions[i]);
        }
      }
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      const auto state = arm_move_group_->getCurrentState();
      if (state && std::all_of(start.begin(), start.end(), [&](const auto& joint) {
            return std::abs(state->getVariablePosition(joint.first) - joint.second) < 0.005;
          })) {
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    RCLCPP_WARN(get_logger(), "The arm did not settle at the start of the next move");
  }

  bool isHoldingBlock()
  {
    const auto state = gripper_move_group_->getCurrentState();
    // Without a reading there is no reason to call it empty
    return !state || std::abs(state->getVariablePosition("joint_4")) > kFingersHolding;
  }

  bool isAboveBin(const std::vector<double>& bin)
  {
    const auto state = arm_move_group_->getCurrentState();
    if (!state) {
      return false;
    }
    const Eigen::Vector3d gripper = state->getGlobalLinkTransform("gripper_tcp").translation();
    return std::hypot(gripper.x() - bin[0], gripper.y() - bin[1]) < kInsideBin;
  }

  // Carries the block to the bin and lets go. Sets dropped if it slipped out before the bin:
  // the fingers then close, while a normal release only opens them further.
  bool place(const Solution& solution, const std::vector<double>& bin, const std::function<bool()>& is_canceling,
             bool& dropped)
  {
    bool empty = false;
    return executeSolution(solution, [&] {
      if (!empty && !isHoldingBlock()) {
        empty = true;
        dropped = !isAboveBin(bin);
        RCLCPP_WARN(get_logger(), "Lost the block %s", dropped ? "on the way to the bin" : "above the bin");
      }
      return is_canceling();
    });
  }

  // Turns the raised arm away from the block it just missed
  void stepAside(const std::function<bool()>& is_canceling)
  {
    const double angle = arm_move_group_->getCurrentState()->getVariablePosition("joint_1");
    auto solver = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    solver->setMaxVelocityScalingFactor(kVelocityScale);
    solver->setMaxAccelerationScalingFactor(kAccelerationScale);
    auto turn = std::make_unique<mtc::stages::MoveTo>("step aside", solver);
    turn->setGroup("arm");
    turn->setGoal(std::map<std::string, double>{{"joint_1", angle + (angle > 0 ? -kStepAside : kStepAside)}});

    mtc::Task task;
    task.stages()->setName("step aside");
    task.setRobotModel(arm_move_group_->getRobotModel());
    task.add(std::make_unique<mtc::stages::CurrentState>("current state"));
    task.add(std::move(turn));
    if (!task.plan(1)) {
      RCLCPP_WARN(get_logger(), "Could not turn aside, the arm may hide the block from the camera");
      return;
    }
    Solution solution;
    task.solutions().front()->toMsg(solution, &task.introspection());
    executeSolution(solution, is_canceling);
  }

  // Only ever one: deleting a second one takes OMPL's log output with it, and the next plan
  // crashes
  std::shared_ptr<SafePipelinePlanner> pipelinePlanner()
  {
    if (!pipeline_planner_) {
      pipeline_planner_ = std::make_shared<SafePipelinePlanner>(shared_from_this());
    }
    return pipeline_planner_;
  }

  using TaskGoalHandle = rclcpp_action::ServerGoalHandle<voxpick_msgs::action::VoxpickTask>;
  struct Step
  {
    std::string name, group;
    std::map<std::string, double> joints;
  };

  // Plans all steps before the first one starts, and answers the goal
  void moveThrough(const std::string& name, const std::vector<Step>& steps,
                   const std::shared_ptr<TaskGoalHandle> goal_handle)
  {
    auto direct = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    const auto planner = pipelinePlanner();
    for (const mtc::solvers::PlannerInterfacePtr& solver :
         {mtc::solvers::PlannerInterfacePtr(direct), mtc::solvers::PlannerInterfacePtr(planner)}) {
      solver->setMaxVelocityScalingFactor(kVelocityScale);
      solver->setMaxAccelerationScalingFactor(kAccelerationScale);
    }
    auto either = std::make_shared<mtc::solvers::MultiPlanner>();
    either->push_back(direct);
    either->push_back(planner);

    mtc::Task task;
    task.stages()->setName(name);
    task.setRobotModel(arm_move_group_->getRobotModel());
    task.add(std::make_unique<mtc::stages::CurrentState>("current state"));
    for (const auto& step : steps) {
      auto stage = std::make_unique<mtc::stages::MoveTo>(step.name, either);
      stage->setGroup(step.group);
      stage->setGoal(step.joints);
      task.add(std::move(stage));
    }

    auto result = std::make_shared<voxpick_msgs::action::VoxpickTask::Result>();
    try {
      if (!steps.empty() && execute_client_->wait_for_action_server(std::chrono::seconds(2)) && task.plan(1)) {
        Solution solution;
        task.solutions().front()->toMsg(solution, &task.introspection());
        result->success = executeSolution(solution, [&] { return goal_handle->is_canceling(); });
      }
    } catch (const mtc::InitStageException& e) {
      RCLCPP_ERROR_STREAM(get_logger(), name << " failed: " << e);
    }
    if (result->success) {
      goal_handle->succeed(result);
    } else if (goal_handle->is_canceling()) {
      goal_handle->canceled(result);
    } else {
      RCLCPP_WARN(get_logger(), "Could not finish the move: %s", name.c_str());
      goal_handle->abort(result);
    }
  }

  // Right after a stop the arm still swings a little, and a plan from there would be refused
  void waitUntilStill()
  {
    const auto joints = [&] {
      std::vector<double> positions;
      if (const auto state = arm_move_group_->getCurrentState()) {
        state->copyJointGroupPositions("arm", positions);
      }
      return positions;
    };
    auto before = joints();
    for (int still = 0, i = 0; still < 3 && i < 40; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      const auto now = joints();
      const bool same = now.size() == before.size() &&
                        std::equal(now.begin(), now.end(), before.begin(),
                                   [](double a, double b) { return std::abs(a - b) < 0.001; });
      still = same ? still + 1 : 0;
      before = now;
    }
  }

  // After a stop the gripper can be down between the products
  void addRaise(std::vector<Step>& steps)
  {
    const auto now = arm_move_group_->getCurrentState();
    const Eigen::Vector3d gripper = now->getGlobalLinkTransform("gripper_tcp").translation();
    if (gripper.z() < kLowerRaisedZ && gripper.y() > kTableFront) {
      if (const auto raised = solvePositionIK(gripper.x(), gripper.y(), kLowerRaisedZ)) {
        steps.push_back({"raise", "arm", *raised});
      }
    }
  }

  // Raises the arm and waits above a bin, so the camera sees the whole table
  void clearView(const std::shared_ptr<TaskGoalHandle> goal_handle)
  {
    waitUntilStill();
    // After a stop it can still hold something, which must not end up in the box uncounted.
    // Closed fingers also rest on their limit: the swing can push them past it, and no plan
    // can start from there.
    std::vector<Step> steps = {{"open gripper", "gripper", kGripperOpen}};
    addRaise(steps);
    const auto& bin = drop_zone_poses_.begin()->second;
    if (const auto above_bin = solvePositionIK(bin[0], bin[1], bin[2] + kAboveBinHeight)) {
      steps.push_back({"move above bin", "arm", *above_bin});
    } else {
      steps.clear();
    }
    moveThrough("clear the view", steps, goal_handle);
  }

  // Alexa's wake (0) and sleep (2)
  void moveToFixedPose(const std::shared_ptr<TaskGoalHandle> goal_handle)
  {
    const auto arm = [](double joint_1, double joint_2, double joint_3) {
      return std::map<std::string, double>{{"joint_1", joint_1}, {"joint_2", joint_2}, {"joint_3", joint_3},
                                           {"wrist_joint", 0.0}, {"gripper_roll_joint", 0.0}};
    };
    waitUntilStill();
    std::vector<Step> steps;
    // Let go of anything held, and move closed fingers off their limit. After sleep they are
    // a little open already, and there the table is too close to open them further.
    const double finger = std::abs(gripper_move_group_->getCurrentState()->getVariablePosition("joint_4"));
    if (finger > kFingersHolding || finger < kFingersClosed / 2) {
      steps.push_back({"open gripper", "gripper", kGripperOpen});
    }
    addRaise(steps);
    switch (goal_handle->get_goal()->task_number) {
      case 0:
        steps.push_back({"home", "arm", arm(0.0, 0.0, 0.0)});
        steps.push_back({"open wide", "gripper", {{"joint_4", -0.7}, {"joint_5", 0.7}}});
        moveThrough("wake", steps, goal_handle);
        return;
      case 2:
        steps.push_back({"close gripper", "gripper", {{"joint_4", -kFingersClosed}, {"joint_5", kFingersClosed}}});
        steps.push_back({"turn aside", "arm", arm(-1.57, 0.0, 0.0)});  // clear of the table first
        steps.push_back({"lie down", "arm", arm(-1.57, 0.0, -0.9)});
        moveThrough("sleep", steps, goal_handle);
        return;
      default:
        moveThrough("unknown task number", {}, goal_handle);
    }
  }

  // Same request as mtc::Task::execute(), which would wait forever if move_group crashed
  bool executeSolution(const moveit_task_constructor_msgs::msg::Solution& solution,
                       const std::function<bool()>& is_canceling)
  {
    waitForStart(solution);
    ExecuteTaskSolution::Goal goal;
    goal.solution = solution;
    // Leave out the steps without a movement: move_group can crash when the first step ends
    // before it has finished setting up (none of the steps here change the planning scene)
    auto& steps = goal.solution.sub_trajectory;
    steps.erase(std::remove_if(steps.begin(), steps.end(),
                               [](const auto& step) {
                                 return step.trajectory.joint_trajectory.points.empty();
                               }),
                steps.end());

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
        cancel_sent = true;
        try {
          execute_client_->async_cancel_goal(execution);
        } catch (const rclcpp_action::exceptions::UnknownGoalHandleError&) {
          // It ended just now: cancelCallback has already stopped the arm
        }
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

  void executeDynamicPick(const std::shared_ptr<rclcpp_action::ServerGoalHandle<voxpick_msgs::action::VoxpickTask>> goal_handle)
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
    const auto& target_angle = goal_handle->get_goal()->target_angle;
    const auto close_along = nearest_index < target_angle.size()
                                 ? std::optional<double>(target_angle[nearest_index])
                                 : std::nullopt;

    auto result = std::make_shared<voxpick_msgs::action::VoxpickTask::Result>();
    result->success = false;

    const auto drop_pose_it = drop_zone_poses_.find(target_color[nearest_index]);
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

    std::vector<double> drop_pose = drop_pose_it->second;
    const int spot = dropped_[drop_pose_it->second] % 4;
    drop_pose[0] += spot % 2 == 0 ? kDropOffset : -kDropOffset;
    drop_pose[1] += spot < 2 ? kDropOffset : -kDropOffset;

    // The whole sequence is planned before anything moves
    bool reachable = false;
    std::string failure;  // the step that could not be planned
    auto plan_pick = [&](std::string& chosen_pick) -> std::unique_ptr<mtc::Task> {
      auto task = std::make_unique<mtc::Task>();
      task->stages()->setName("pick and place");
      task->setRobotModel(arm_move_group_->getRobotModel());
      try {
        if (buildPickAndPlace(*task, x, y, z, close_along, drop_pose, chosen_pick)) {
          reachable = true;
          if (task->plan(1)) {
            return task;
          }
          std::ostringstream reason;
          task->explainFailure(reason);
          failure = reason.str();
        }
      } catch (const mtc::InitStageException& e) {
        RCLCPP_ERROR_STREAM(get_logger(), "Pick and place setup failed: " << e);
      }
      return nullptr;
    };

    // Plan around the other blocks; they are only needed in the scene while planning
    std::string chosen_pick;
    std::vector<std::string> neighbors;
    std::unique_ptr<mtc::Task> task;
    const auto plan_around = [&](double min_top, double margin) {
      neighbors = addNeighborBlocks(x, y, min_top, margin);
      // OMPL is partly random, so a failed attempt does not mean there is no way
      for (int attempt = 0; !task && attempt < kPlanAttempts; ++attempt) {
        task = plan_pick(chosen_pick);
      }
      removeNeighborBlocks(neighbors);
    };
    if (!goal_handle->get_goal()->allow_contact) {
      plan_around(0.0, kBlockMargin);
    } else {
      plan_around(0.0, kBrushMargin);
      if (!task) {
        plan_around(z + kTallerNeighbor, kBlockMargin);
      }
    }
    if (!task && !failure.empty()) {
      RCLCPP_INFO(get_logger(), "No plan: %s", failure.c_str());
    }
    if (!task && reachable && !neighbors.empty()) {
      RCLCPP_WARN(get_logger(), "No clear way to the %s block at (%.2f, %.2f)", target_color[nearest_index].c_str(), x,
                  y);
      result->blocked = true;
      goal_handle->abort(result);
      return;
    }
    if (!task) {
      RCLCPP_ERROR(get_logger(), "Failed to plan pick and place for the %s block at (%.3f, %.3f, %.3f)",
                   target_color[nearest_index].c_str(), x, y, z);
      goal_handle->abort(result);
      return;
    }
    RCLCPP_INFO(get_logger(), "Picking the %s block with: %s (planned around %zu blocks)",
                target_color[nearest_index].c_str(), chosen_pick.c_str(), neighbors.size());

    if (goal_handle->is_canceling()) {
      goal_handle->canceled(result);
      return;
    }

    setCarriedColor(target_color[nearest_index]);
    const auto is_canceling = [&] { return goal_handle->is_canceling(); };
    const auto [to_block, to_bin] = splitBeforeBin(*task);
    bool executed = executeSolution(to_block, is_canceling);
    if (executed && !isHoldingBlock()) {
      RCLCPP_WARN(get_logger(), "The gripper is empty, not going to the bin");
      result->empty_gripper = true;
      last_miss_.picks.insert(chosen_pick);
      executed = false;
      stepAside(is_canceling);
    }
    // After a drop the arm still goes on to the bin, where it doesn't hide the table
    const bool carried = executed;
    bool dropped = false;
    executed = executed && place(to_bin, drop_pose_it->second, is_canceling, dropped) && !dropped;
    result->dropped = dropped;
    // Stopped above the bin: it falls in there at the next move, if it hasn't already
    if (!executed && carried && !dropped && isAboveBin(drop_pose_it->second)) {
      RCLCPP_INFO(get_logger(), "Stopped above the bin, so the block counts");
      executed = true;
    }
    if (executed) {
      last_miss_ = LastMiss{};
      ++dropped_[drop_pose_it->second];
    }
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
    if (goal_handle->is_canceling()) {
      goal_handle->canceled(result);
    } else {
      goal_handle->succeed(result);
    }
  }

  void execute(const std::shared_ptr<rclcpp_action::ServerGoalHandle<voxpick_msgs::action::VoxpickTask>> goal_handle)
  {
    // One move at a time: a pick can arrive while the arm is still on its way to a fixed pose
    std::lock_guard<std::mutex> lock(moving_mutex_);
    RCLCPP_INFO(get_logger(), "Executing goal");
    if(!arm_move_group_){
        arm_move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), "arm");
    }
    if(!gripper_move_group_){
        gripper_move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), "gripper");
    }
    if (!arm_move_group_->getCurrentState()) {
      RCLCPP_ERROR(get_logger(), "The joints don't report where they are, is the robot fully started?");
      if (goal_handle->get_goal()->task_number >= 3) {
        --running_picks_;
      }
      goal_handle->abort(std::make_shared<voxpick_msgs::action::VoxpickTask::Result>());
      return;
    }
    if (goal_handle->get_goal()->task_number >= 3) {
        if (goal_handle->get_goal()->task_number == 3) {
          executeDynamicPick(goal_handle);
        } else {
          clearView(goal_handle);
        }
        const bool stopped = stop_requested_.exchange(false);
        // After a stop no other pick follows, so there is nothing to protect
        last_pick_end_ = stopped ? std::chrono::steady_clock::time_point{} : std::chrono::steady_clock::now();
        --running_picks_;
        return;
    }

    moveToFixedPose(goal_handle);
  }
};
}  // namespace voxpick_remote

RCLCPP_COMPONENTS_REGISTER_NODE(voxpick_remote::TaskServer)