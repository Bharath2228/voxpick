// A small Behavior Tree that sends one real pick to task_server.
//
// Usage (with the full stack running): ros2 run arduinobot_remote bt_pick_demo [color]
//   color: red, blue, green or yellow (default red)
// Ctrl+C halts the tree, which cancels the pick and stops the arm.

#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "bt_nodes.hpp"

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
    subscription_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/detected_objects/" + color_, 10,
        [this](const geometry_msgs::msg::PoseStamped& msg) { detection_ = msg.pose.position; });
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
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscription_;
  std::optional<Point> detection_;
  std::string color_;
  std::chrono::steady_clock::time_point deadline_;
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
