// Behavior Tree pieces shared by bt_pick_demo and bt_sort_demo
#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/point.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "arduinobot_msgs/action/arduinobot_task.hpp"

#include <chrono>
#include <memory>
#include <string>

template <typename T>
T requireInput(const BT::TreeNode& tree_node, const std::string& port)
{
  const auto value = tree_node.getInput<T>(port);
  if (!value) {
    throw BT::RuntimeError(tree_node.name(), ": ", value.error());
  }
  return *value;
}

// Sends the pick to task_server and stays RUNNING until the result arrives
class PickAndPlace : public BT::StatefulActionNode
{
public:
  using Task = arduinobot_msgs::action::ArduinobotTask;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Task>;

  PickAndPlace(const std::string& name, const BT::NodeConfig& config, rclcpp::Node::SharedPtr node,
               rclcpp_action::Client<Task>::SharedPtr client)
    : StatefulActionNode(name, config), node_(node), client_(client)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("color"), BT::InputPort<geometry_msgs::msg::Point>("position")};
  }

  BT::NodeStatus onStart() override
  {
    const auto position = requireInput<geometry_msgs::msg::Point>(*this, "position");

    Task::Goal goal;
    goal.task_number = 3;  // dynamic pick and place
    goal.target_x = {position.x};
    goal.target_y = {position.y};
    goal.target_z = {position.z};
    goal.target_color = {requireInput<std::string>(*this, "color")};

    goal_handle_.reset();
    outcome_ = BT::NodeStatus::RUNNING;

    rclcpp_action::Client<Task>::SendGoalOptions options;
    options.goal_response_callback = [this](const GoalHandle::SharedPtr& handle) {
      goal_handle_ = handle;
      if (!handle) {
        RCLCPP_ERROR(node_->get_logger(), "PickAndPlace: goal rejected");
        outcome_ = BT::NodeStatus::FAILURE;
      }
    };
    options.result_callback = [this](const GoalHandle::WrappedResult& result) {
      const bool ok = result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result->success;
      outcome_ = ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    };
    client_->async_send_goal(goal, options);
    RCLCPP_INFO(node_->get_logger(), "PickAndPlace: goal sent -> RUNNING");
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if (outcome_ == BT::NodeStatus::RUNNING) {
      if (!client_->action_server_is_ready()) {
        RCLCPP_ERROR(node_->get_logger(), "PickAndPlace: task_server is gone -> FAILURE");
        return BT::NodeStatus::FAILURE;
      }
      RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "PickAndPlace: still RUNNING");
      return BT::NodeStatus::RUNNING;
    }
    RCLCPP_INFO(node_->get_logger(), "PickAndPlace: finished -> %s", BT::toStr(outcome_).c_str());
    return outcome_;
  }

  void onHalted() override
  {
    if (goal_handle_ && outcome_ == BT::NodeStatus::RUNNING) {
      RCLCPP_WARN(node_->get_logger(), "PickAndPlace: halted, canceling the pick");
      auto cancel = client_->async_cancel_goal(goal_handle_);
      rclcpp::spin_until_future_complete(node_, cancel, std::chrono::seconds(3));
    }
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<Task>::SharedPtr client_;
  GoalHandle::SharedPtr goal_handle_;
  BT::NodeStatus outcome_ = BT::NodeStatus::IDLE;
};
