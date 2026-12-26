// A Behavior Tree that sorts the table and checks every pick with the camera.
//
// Usage (with the full stack running): ros2 run arduinobot_remote bt_sort_demo [color]
//   color: red, blue, green or yellow (default: all of them)
// Ctrl+C halts the tree, which cancels the current pick and stops the arm.

#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "bt_nodes.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <deque>
#include <memory>
#include <string>
#include <vector>

using namespace std::chrono_literals;
using Point = geometry_msgs::msg::Point;

// The loop ends when FindNextBlock fails, meaning there is nothing left to pick
static const char* kTreeXml = R"(
<root BTCPP_format="4">
  <BehaviorTree ID="SortTable">
    <Inverter>
      <KeepRunningUntilFailure>
        <Sequence>
          <FindNextBlock skipped="{skipped}" color="{color}" position="{target}" others="{others}"/>
          <Fallback>
            <RetryUntilSuccessful num_attempts="3">
              <Sequence>
                <PickAndPlace color="{color}" position="{target}"/>
                <CheckBlockGone color="{color}" others="{others}" position="{target}"/>
              </Sequence>
            </RetryUntilSuccessful>
            <SkipBlock color="{color}" position="{target}" skipped="{skipped}"/>
          </Fallback>
        </Sequence>
      </KeepRunningUntilFailure>
    </Inverter>
  </BehaviorTree>
</root>
)";

struct Block
{
  std::string color;
  Point position;
};
using Blocks = std::vector<Block>;

// Block centers are at least 0.10 m apart, so anything closer is the same block
constexpr double kSameBlockRadius = 0.08;
// The table is judged by the last half second of camera pictures (about 5). A finished pick
// ends with the arm rising above the bin, clear of the table, so there is no need to stop
// and look.
constexpr auto kRecent = 500ms;
constexpr int kMinSightings = 2;     // fewer than this is noise
constexpr auto kEmptyCheck = 1000ms;  // keep looking this long before calling the table empty

double distance(const Point& a, const Point& b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

bool isSame(const Block& a, const Block& b)
{
  return a.color == b.color && distance(a.position, b.position) < kSameBlockRadius;
}

bool contains(const Blocks& blocks, const Block& block)
{
  return std::any_of(blocks.begin(), blocks.end(), [&](const Block& b) { return isSame(b, block); });
}

// Holds what the camera has seen on the table very recently
class Camera
{
public:
  Camera(rclcpp::Node::SharedPtr node, const std::vector<std::string>& colors)
  {
    for (const auto& color : colors) {
      subscriptions_.push_back(node->create_subscription<geometry_msgs::msg::PointStamped>(
          "/detected_objects/" + color, 50,
          [this, color](const geometry_msgs::msg::PointStamped& msg) { add({color, msg.point}); }));
    }
  }

  // An empty table and a stopped detector both publish nothing, so tell them apart
  bool isConnected() const
  {
    return std::all_of(subscriptions_.begin(), subscriptions_.end(),
                       [](const auto& subscription) { return subscription->get_publisher_count() > 0; });
  }

  Blocks blocks() const
  {
    const auto oldest = std::chrono::steady_clock::now() - kRecent;
    Blocks blocks;
    std::vector<int> counts;
    for (const auto& sighting : sightings_) {
      if (sighting.time < oldest) {
        continue;
      }
      size_t i = 0;
      while (i < blocks.size() && !isSame(blocks[i], sighting.block)) {
        ++i;
      }
      if (i == blocks.size()) {
        blocks.push_back(sighting.block);
        counts.push_back(1);
      } else {
        blocks[i] = sighting.block;
        ++counts[i];
      }
    }

    Blocks reliable;
    for (size_t i = 0; i < blocks.size(); ++i) {
      if (counts[i] >= kMinSightings) {
        reliable.push_back(blocks[i]);
      }
    }
    return reliable;
  }

private:
  struct Sighting
  {
    Block block;
    std::chrono::steady_clock::time_point time;
  };

  void add(const Block& block)
  {
    const auto now = std::chrono::steady_clock::now();
    while (!sightings_.empty() && now - sightings_.front().time > kRecent) {
      sightings_.pop_front();
    }
    sightings_.push_back({block, now});
  }

  std::vector<rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr> subscriptions_;
  std::deque<Sighting> sightings_;
};

// Chooses the block nearest to the gripper, so the arm makes the shortest swing. FAILURE
// means only skipped blocks, or none, are left.
class FindNextBlock : public BT::StatefulActionNode
{
public:
  FindNextBlock(const std::string& name, const BT::NodeConfig& config, rclcpp::Node::SharedPtr node,
                std::shared_ptr<Camera> camera, std::shared_ptr<tf2_ros::Buffer> tf)
    : StatefulActionNode(name, config), node_(node), camera_(camera), tf_(tf)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<Blocks>("skipped"), BT::OutputPort<std::string>("color"),
            BT::OutputPort<Point>("position"),
            BT::OutputPort<Blocks>("others", "blocks that should still be there after the pick")};
  }

  BT::NodeStatus onStart() override
  {
    deadline_ = std::chrono::steady_clock::now() + kEmptyCheck;
    return onRunning();
  }

  BT::NodeStatus onRunning() override
  {
    const auto skipped = requireInput<Blocks>(*this, "skipped");
    // Detections are in base_link too; main() has checked that this transform exists
    const auto transform = tf_->lookupTransform("base_link", "gripper_tcp", tf2::TimePointZero);
    Point gripper;
    gripper.x = transform.transform.translation.x;
    gripper.y = transform.transform.translation.y;

    Blocks others = camera_->blocks();
    auto next = others.end();
    for (auto it = others.begin(); it != others.end(); ++it) {
      if (!contains(skipped, *it) &&
          (next == others.end() || distance(it->position, gripper) < distance(next->position, gripper))) {
        next = it;
      }
    }
    if (next == others.end() && std::chrono::steady_clock::now() < deadline_) {
      return BT::NodeStatus::RUNNING;
    }
    if (next == others.end()) {
      RCLCPP_INFO(node_->get_logger(), "FindNextBlock: nothing left to pick");
      return BT::NodeStatus::FAILURE;
    }

    const Block target = *next;
    RCLCPP_INFO(node_->get_logger(), "FindNextBlock: %zu blocks seen, next is %s at (%.2f, %.2f)", others.size(),
                target.color.c_str(), target.position.x, target.position.y);
    others.erase(next);
    setOutput("color", target.color);
    setOutput("position", target.position);
    setOutput("others", others);
    return BT::NodeStatus::SUCCESS;
  }

  void onHalted() override {}

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<Camera> camera_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::chrono::steady_clock::time_point deadline_;
};

// Checks the table after a pick. A block of the target's color that is not one of the others
// must be the target: the pick missed, so update its position for the next attempt.
class CheckBlockGone : public BT::SyncActionNode
{
public:
  CheckBlockGone(const std::string& name, const BT::NodeConfig& config, rclcpp::Node::SharedPtr node,
                 std::shared_ptr<Camera> camera, std::shared_ptr<int> sorted, std::shared_ptr<int> missed)
    : SyncActionNode(name, config), node_(node), camera_(camera), sorted_(sorted), missed_(missed)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("color"), BT::InputPort<Blocks>("others"),
            BT::BidirectionalPort<Point>("position")};
  }

  BT::NodeStatus tick() override
  {
    const auto color = requireInput<std::string>(*this, "color");
    const auto others = requireInput<Blocks>(*this, "others");
    const auto target = requireInput<Point>(*this, "position");

    const Block* found = nullptr;
    const Blocks seen = camera_->blocks();
    for (const auto& block : seen) {
      if (block.color == color && !contains(others, block) &&
          (!found || distance(block.position, target) < distance(found->position, target))) {
        found = &block;
      }
    }
    if (found) {
      ++*missed_;
      RCLCPP_WARN(node_->get_logger(), "CheckBlockGone: missed, the %s block is still at (%.2f, %.2f)", color.c_str(),
                  found->position.x, found->position.y);
      setOutput("position", found->position);
      return BT::NodeStatus::FAILURE;
    }
    ++*sorted_;
    RCLCPP_INFO(node_->get_logger(), "CheckBlockGone: the %s block has left the table", color.c_str());
    return BT::NodeStatus::SUCCESS;
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<Camera> camera_;
  std::shared_ptr<int> sorted_, missed_;
};

// Gives up on a block, so the sort can carry on with the others
class SkipBlock : public BT::SyncActionNode
{
public:
  SkipBlock(const std::string& name, const BT::NodeConfig& config, rclcpp::Node::SharedPtr node)
    : SyncActionNode(name, config), node_(node)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("color"), BT::InputPort<Point>("position"),
            BT::BidirectionalPort<Blocks>("skipped")};
  }

  BT::NodeStatus tick() override
  {
    auto skipped = requireInput<Blocks>(*this, "skipped");
    const Block block{requireInput<std::string>(*this, "color"), requireInput<Point>(*this, "position")};
    skipped.push_back(block);
    setOutput("skipped", skipped);
    RCLCPP_WARN(node_->get_logger(), "SkipBlock: giving up on the %s block at (%.2f, %.2f)", block.color.c_str(),
                block.position.x, block.position.y);
    return BT::NodeStatus::SUCCESS;
  }

private:
  rclcpp::Node::SharedPtr node_;
};

static volatile std::sig_atomic_t stop_requested = 0;

int main(int argc, char** argv)
{
  // Handle Ctrl+C here, so ROS is still running when the tree cancels the pick
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, [](int) { stop_requested = 1; });
  std::signal(SIGTERM, [](int) { stop_requested = 1; });

  auto node = std::make_shared<rclcpp::Node>("bt_sort_demo");
  std::vector<std::string> colors = {"red", "blue", "green", "yellow"};
  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  if (args.size() > 1) {
    if (std::find(colors.begin(), colors.end(), args[1]) == colors.end()) {
      RCLCPP_ERROR(node->get_logger(), "Unknown color '%s': use red, blue, green or yellow", args[1].c_str());
      rclcpp::shutdown();
      return 1;
    }
    colors = {args[1]};
  }

  auto client = rclcpp_action::create_client<PickAndPlace::Task>(node, "task_server");
  auto camera = std::make_shared<Camera>(node, colors);
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf2_ros::TransformListener tf_listener(*tf, node, false);  // the main loop spins the node
  if (!client->wait_for_action_server(5s)) {
    RCLCPP_ERROR(node->get_logger(), "task_server isn't running; launch the full stack first");
    rclcpp::shutdown();
    return 1;
  }
  // Connecting to the camera and tf topics takes a moment too
  const auto gripper_known = [&] { return tf->canTransform("base_link", "gripper_tcp", tf2::TimePointZero); };
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (!(camera->isConnected() && gripper_known()) && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_all(node, 50ms);
    rclcpp::sleep_for(100ms);
  }
  if (!gripper_known()) {
    RCLCPP_ERROR(node->get_logger(), "No gripper position on tf; launch the full stack first");
    rclcpp::shutdown();
    return 1;
  }
  if (!camera->isConnected()) {
    RCLCPP_ERROR(node->get_logger(), "color_detector isn't running; launch the full stack first");
    rclcpp::shutdown();
    return 1;
  }

  auto sorted = std::make_shared<int>(0);
  auto missed = std::make_shared<int>(0);
  bool finished = false;
  size_t skipped = 0;
  {
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<FindNextBlock>("FindNextBlock", node, camera, tf);
    factory.registerNodeType<PickAndPlace>("PickAndPlace", node, client);
    factory.registerNodeType<CheckBlockGone>("CheckBlockGone", node, camera, sorted, missed);
    factory.registerNodeType<SkipBlock>("SkipBlock", node);

    auto blackboard = BT::Blackboard::create();
    blackboard->set("skipped", Blocks{});
    auto tree = factory.createTreeFromText(kTreeXml, blackboard);

    // Tick the tree 10 times a second. spin_all handles every waiting message; spin_some
    // takes one per topic, which falls behind the camera and shows the table as it was.
    BT::NodeStatus status = BT::NodeStatus::RUNNING;
    while (status == BT::NodeStatus::RUNNING && !stop_requested) {
      // Without these, every remaining block would look unpickable or already gone
      if (!client->action_server_is_ready() || !camera->isConnected()) {
        RCLCPP_ERROR(node->get_logger(), "Lost task_server or color_detector, stopping");
        break;
      }
      status = tree.tickOnce();
      rclcpp::spin_all(node, 50ms);
      tree.sleep(100ms);
    }
    finished = status != BT::NodeStatus::RUNNING;
    if (!finished) {
      tree.haltTree();
    }
    skipped = blackboard->get<Blocks>("skipped").size();
  }

  RCLCPP_INFO(node->get_logger(), "Sort %s: %d sorted, %d missed picks, %zu skipped",
              finished ? "finished" : "stopped", *sorted, *missed, skipped);
  rclcpp::shutdown();
  return finished && skipped == 0 ? 0 : 1;
}
