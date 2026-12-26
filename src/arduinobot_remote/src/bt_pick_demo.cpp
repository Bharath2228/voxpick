// A small Behavior Tree that sends one real pick to task_server.
//
// Usage (with the full stack running): ros2 run arduinobot_remote bt_pick_demo [color]
//   color: red, blue, green or yellow (default red)
// Ctrl+C halts the tree, which cancels the pick and stops the arm.

#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "arduinobot_msgs/action/arduinobot_task.hpp"

#include <chrono>
#include <csignal>
#include <memory>
#include <optional>
#include <string>

using namespace std::chrono_literals;
using Point = geometry_msgs::msg::Point;

static const char* kTreeXml = R"(
<root BTCPP_format="4">
  <BehaviorTree ID="PickOne">
    <Sequence>
      <FindBlock color="{color}" position="{target}"/>
      <PickAndPlace color="{color}" position="{target}"/>
    </Sequence>
  </BehaviorTree>
</root>
)";

template <typename T>
T requireInput(const BT::TreeNode& tree_node, const std::string& port)
{
  const auto value = tree_node.getInput<T>(port);
  if (!value) {
    throw BT::RuntimeError(tree_node.name(), ": ", value.error());
  }
  return *value;
}

// Waits for a fresh camera detection of the given color and writes its position
class FindBlock : public BT::StatefulActionNode
{
public:
  FindBlock(const std::string& name, const BT::NodeConfig& config, rclcpp::Node::SharedPtr node)
    : StatefulActionNode(name, config), node_(node)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("color"), BT::OutputPort<Point>("position")};
  }

  BT::NodeStatus onStart() override
  {
    color_ = requireInput<std::string>(*this, "color");
    detection_.reset();
    deadline_ = std::chrono::steady_clock::now() + 5s;
    subscription_ = node_->create_subscription<geometry_msgs::msg::PointStamped>(
        "/detected_objects/" + color_, 10,
        [this](const geometry_msgs::msg::PointStamped& msg) { detection_ = msg.point; });
    RCLCPP_INFO(node_->get_logger(), "FindBlock: looking for a %s block", color_.c_str());
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if (detection_) {
      subscription_.reset();
      setOutput("position", *detection_);
      RCLCPP_INFO(node_->get_logger(), "FindBlock: found one at (%.3f, %.3f, %.3f) -> SUCCESS",
                  detection_->x, detection_->y, detection_->z);
      return BT::NodeStatus::SUCCESS;
    }
    if (std::chrono::steady_clock::now() > deadline_) {
      subscription_.reset();
      RCLCPP_ERROR(node_->get_logger(), "FindBlock: no %s block seen in 5 s -> FAILURE", color_.c_str());
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override { subscription_.reset(); }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr subscription_;
  std::optional<Point> detection_;
  std::string color_;
  std::chrono::steady_clock::time_point deadline_;
};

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
    return {BT::InputPort<std::string>("color"), BT::InputPort<Point>("position")};
  }

  BT::NodeStatus onStart() override
  {
    const auto position = requireInput<Point>(*this, "position");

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
      rclcpp::spin_until_future_complete(node_, cancel, 3s);
    }
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<Task>::SharedPtr client_;
  GoalHandle::SharedPtr goal_handle_;
  BT::NodeStatus outcome_ = BT::NodeStatus::IDLE;
};

static volatile std::sig_atomic_t stop_requested = 0;

int main(int argc, char** argv)
{
  // Handle Ctrl+C here, so ROS is still running when the tree cancels the pick
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, [](int) { stop_requested = 1; });
  std::signal(SIGTERM, [](int) { stop_requested = 1; });

  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  const std::string color = args.size() > 1 ? args[1] : "red";

  auto node = std::make_shared<rclcpp::Node>("bt_pick_demo");
  if (color != "red" && color != "blue" && color != "green" && color != "yellow") {
    RCLCPP_ERROR(node->get_logger(), "Unknown color '%s': use red, blue, green or yellow", color.c_str());
    rclcpp::shutdown();
    return 1;
  }

  auto client = rclcpp_action::create_client<PickAndPlace::Task>(node, "task_server");
  if (!client->wait_for_action_server(5s)) {
    RCLCPP_ERROR(node->get_logger(), "task_server isn't running; launch the full stack first");
    rclcpp::shutdown();
    return 1;
  }

  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  {
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<FindBlock>("FindBlock", node);
    factory.registerNodeType<PickAndPlace>("PickAndPlace", node, client);

    auto blackboard = BT::Blackboard::create();
    blackboard->set("color", color);
    auto tree = factory.createTreeFromText(kTreeXml, blackboard);

    // Tick the tree 10 times a second; spin_some lets ROS messages arrive in between
    while (status == BT::NodeStatus::RUNNING && !stop_requested) {
      status = tree.tickOnce();
      rclcpp::spin_some(node);
      tree.sleep(100ms);
    }
    if (status == BT::NodeStatus::RUNNING) {
      tree.haltTree();
      RCLCPP_WARN(node->get_logger(), "Tree halted");
    } else {
      RCLCPP_INFO(node->get_logger(), "Tree result: %s", BT::toStr(status).c_str());
    }
  }

  rclcpp::shutdown();
  return status == BT::NodeStatus::SUCCESS ? 0 : 1;
}
