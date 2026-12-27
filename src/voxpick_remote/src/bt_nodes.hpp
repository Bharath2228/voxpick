// Behavior Tree pieces shared by bt_pick_demo and sort_server
#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/point.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "voxpick_msgs/action/voxpick_task.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <thread>

template <typename T>
T requireInput(const BT::TreeNode& tree_node, const std::string& port)
{
  const auto value = tree_node.getInput<T>(port);
  if (!value) {
    throw BT::RuntimeError(tree_node.name(), ": ", value.error());
  }
  return *value;
}

// Sends the pick to task_server and stays RUNNING until the result arrives. Also SUCCESS,
// with empty = true, if the arm made the pick but the gripper held nothing, and with
// dropped = true if it lost the block on the way to the bin. If other blocks
// are in the way it fails with blocked = true, and fails at once while blocked stays true.
class PickAndPlace : public BT::StatefulActionNode
{
public:
  using Task = voxpick_msgs::action::VoxpickTask;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Task>;

  PickAndPlace(const std::string& name, const BT::NodeConfig& config, rclcpp::Node::SharedPtr node,
               rclcpp_action::Client<Task>::SharedPtr client)
    : StatefulActionNode(name, config), node_(node), client_(client)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("color"), BT::InputPort<geometry_msgs::msg::Point>("position"),
            BT::InputPort<double>("angle", "see target_angle in VoxpickTask"),
            BT::InputPort<bool>("allow_contact", false, "see VoxpickTask"), BT::BidirectionalPort<bool>("blocked"),
            BT::OutputPort<bool>("empty"), BT::OutputPort<bool>("dropped"),
            BT::OutputPort<bool>("placed", "after a halt: the block ends up in the bin anyway")};
  }

  BT::NodeStatus onStart() override
  {
    if (getInput<bool>("blocked").value_or(false)) {
      return BT::NodeStatus::FAILURE;
    }
    send(makeGoal());
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if (outcome_ == BT::NodeStatus::RUNNING) {
      if (!client_->action_server_is_ready()) {
        RCLCPP_ERROR(node_->get_logger(), "%s: task_server is gone -> FAILURE", name().c_str());
        return BT::NodeStatus::FAILURE;
      }
      RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "%s: still RUNNING", name().c_str());
      return BT::NodeStatus::RUNNING;
    }
    RCLCPP_INFO(node_->get_logger(), "%s: finished -> %s%s", name().c_str(), BT::toStr(outcome_).c_str(),
                blocked_ ? " (blocked)" : empty_ ? " (gripper empty)" : dropped_ ? " (dropped)" : "");
    // Trees that don't use these ports leave them unconnected
    (void)setOutput("blocked", blocked_);
    (void)setOutput("empty", empty_);
    (void)setOutput("dropped", dropped_);
    return outcome_;
  }

  void onHalted() override
  {
    if (goal_handle_ && outcome_ == BT::NodeStatus::RUNNING) {
      RCLCPP_WARN(node_->get_logger(), "%s: halted, canceling the pick", name().c_str());
      auto cancel = client_->async_cancel_goal(goal_handle_);
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
      rclcpp::spin_until_future_complete(node_, cancel, std::chrono::seconds(3));
      // The result tells if the block still ends up in the bin
      while (outcome_ == BT::NodeStatus::RUNNING && std::chrono::steady_clock::now() < deadline) {
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    }
    (void)setOutput("placed", placed_);
  }

protected:
  virtual Task::Goal makeGoal()
  {
    const auto position = requireInput<geometry_msgs::msg::Point>(*this, "position");

    Task::Goal goal;
    goal.task_number = 3;  // dynamic pick and place
    goal.target_x = {position.x};
    goal.target_y = {position.y};
    goal.target_z = {position.z};
    goal.target_color = {requireInput<std::string>(*this, "color")};
    if (const auto angle = getInput<double>("angle")) {
      goal.target_angle = {*angle};
    }
    goal.allow_contact = getInput<bool>("allow_contact").value_or(false);
    return goal;
  }

private:
  void send(const Task::Goal& goal)
  {
    blocked_ = false;
    empty_ = false;
    dropped_ = false;
    placed_ = false;
    goal_handle_.reset();
    outcome_ = BT::NodeStatus::RUNNING;

    rclcpp_action::Client<Task>::SendGoalOptions options;
    options.goal_response_callback = [this](const GoalHandle::SharedPtr& handle) {
      goal_handle_ = handle;
      if (!handle) {
        RCLCPP_ERROR(node_->get_logger(), "%s: goal rejected", name().c_str());
        outcome_ = BT::NodeStatus::FAILURE;
      }
    };
    options.result_callback = [this](const GoalHandle::WrappedResult& result) {
      const bool ok = result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result->success;
      blocked_ = result.result->blocked;
      empty_ = result.result->empty_gripper;
      dropped_ = result.result->dropped;
      placed_ = result.result->success;
      outcome_ = ok || empty_ || dropped_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    };
    client_->async_send_goal(goal, options);
    RCLCPP_INFO(node_->get_logger(), "%s: goal sent -> RUNNING", name().c_str());
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<Task>::SharedPtr client_;
  GoalHandle::SharedPtr goal_handle_;
  BT::NodeStatus outcome_ = BT::NodeStatus::IDLE;
  bool blocked_ = false, empty_ = false, dropped_ = false, placed_ = false;
};

// Moves the arm out of the overhead camera's view
class ClearView : public PickAndPlace
{
public:
  using PickAndPlace::PickAndPlace;

  static BT::PortsList providedPorts() { return {}; }

protected:
  Task::Goal makeGoal() override
  {
    Task::Goal goal;
    goal.task_number = 4;
    return goal;
  }
};
