// Sorts the table with a Behavior Tree and checks every pick with the camera.
//
// Offers the action "sort_table" (voxpick_msgs/action/SortTable). command_interpreter
// calls it for "sort" and "pick up the red one" (one block of one color). Canceling it halts
// the tree, which cancels the current pick and stops the arm.

#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "voxpick_msgs/action/sort_table.hpp"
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

// The loop ends when enough blocks were handled, or when FindNextBlock finds none
static const char* kTreeXml = R"(
<root BTCPP_format="4" main_tree_to_execute="SortTable">
  <BehaviorTree ID="SortTable">
    <Inverter>
      <KeepRunningUntilFailure>
        <Sequence>
          <BelowLimit/>
          <Fallback>
            <SubTree ID="Find" _autoremap="true"/>
            <Sequence>
              <ArmHidesTable/>
              <ClearView/>
              <SubTree ID="Find" _autoremap="true"/>
            </Sequence>
          </Fallback>
          <Fallback>
            <RetryUntilSuccessful num_attempts="3">
              <Sequence>
                <PickAndPlace color="{color}" position="{target}" angle="{angle}" allow_contact="{allow_contact}"
                              blocked="{blocked}" empty="{empty}" dropped="{dropped}" placed="{placed}"/>
                <CheckBlockGone color="{color}" others="{others}" position="{target}" angle="{angle}" empty="{empty}"
                                dropped="{dropped}"/>
              </Sequence>
            </RetryUntilSuccessful>
            <LeaveForLater color="{color}" position="{target}" allow_contact="{allow_contact}" blocked="{blocked}"/>
            <SkipBlock color="{color}" position="{target}" skipped="{skipped}"/>
          </Fallback>
        </Sequence>
      </KeepRunningUntilFailure>
    </Inverter>
  </BehaviorTree>
  <BehaviorTree ID="Find">
    <FindNextBlock only_color="{only_color}" skipped="{skipped}" color="{color}" position="{target}" angle="{angle}" others="{others}"
                   allow_contact="{allow_contact}" blocked="{blocked}"/>
  </BehaviorTree>
</root>
)";

struct Block
{
  std::string color;  // or the name of a product
  Point position;     // middle of its top face
  double angle = 0.0;  // which way to close the fingers; only used when picking from above
};
using Blocks = std::vector<Block>;

// Block centers are at least 0.10 m apart, so anything closer is the same block
constexpr double kSameBlockRadius = 0.08;
// Tops further apart than this belong to different blocks of a stack
constexpr double kSameTopHeight = 0.03;
// A missed block can be nudged, but not further than this
constexpr double kMissRadius = 0.25;
// Taking a block away can clear the way to blocks this close to it
constexpr double kNeighborRadius = 0.35;
// The table is judged by the last half second of camera pictures (about 5). A finished pick
// ends with the arm rising above the bin, clear of the table, so there is no need to stop
// and look.
constexpr auto kRecent = 500ms;
constexpr int kMinSightings = 2;     // fewer than this is noise
constexpr int kMaxDrops = 3;          // this many in a row: something is wrong, so stop
constexpr double kClearOfTable = 0.9;  // both tables end 0.75 m to the side
constexpr auto kEmptyCheck = 1000ms;  // keep looking this long before calling the table empty

double distance(const Point& a, const Point& b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

bool isSame(const Block& a, const Block& b)
{
  return a.color == b.color && distance(a.position, b.position) < kSameBlockRadius &&
         std::abs(a.position.z - b.position.z) < kSameTopHeight;
}

// The camera sees only the top block of a stack, so picking it reveals the one below
bool wasBelow(const Point& block, const Point& picked)
{
  return distance(block, picked) < kSameBlockRadius && picked.z - block.z >= kSameTopHeight;
}

bool contains(const Blocks& blocks, const Block& block)
{
  return std::any_of(blocks.begin(), blocks.end(), [&](const Block& b) { return isSame(b, block); });
}

// Blocks that other blocks were in the way of
struct Waiting
{
  Blocks blocked;
  Blocks hopeless;  // blocked even when touching blocks of the same height is allowed

  void clearNear(const Point& picked)
  {
    for (Blocks* blocks : {&blocked, &hopeless}) {
      blocks->erase(std::remove_if(blocks->begin(), blocks->end(),
                                   [&](const Block& b) { return distance(b.position, picked) < kNeighborRadius; }),
                    blocks->end());
    }
  }
};

// Blocks that slipped out of the gripper on the way to a bin
struct Drops
{
  struct Drop
  {
    std::string color;
    Blocks others;  // what else was on the table
  };
  std::vector<Drop> missing;
  int in_a_row = 0;

  // A block that was not there before the drop is the dropped one
  void found(const Block& block)
  {
    const auto drop = std::find_if(missing.begin(), missing.end(), [&](const Drop& d) {
      return d.color == block.color && !contains(d.others, block);
    });
    if (drop != missing.end()) {
      missing.erase(drop);
    }
  }
};

// Holds what the camera has seen on the table very recently
class Camera
{
public:
  Camera(rclcpp::Node::SharedPtr node, const std::vector<std::string>& names)
  {
    for (const auto& color : names) {
      subscriptions_.push_back(node->create_subscription<geometry_msgs::msg::PoseStamped>(
          "/detected_objects/" + color, 50,
          [this, color](const geometry_msgs::msg::PoseStamped& msg) {
            const auto& turn = msg.pose.orientation;  // about z only
            add({color, msg.pose.position, 2 * std::atan2(turn.z, turn.w)});
          }));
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

  std::vector<rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr> subscriptions_;
  std::deque<Sighting> sightings_;
};

// Chooses the block nearest to the gripper, so the arm makes the shortest swing. Blocks that
// were blocked come last, and may then be touched. FAILURE means there is nothing left that
// can be picked.
class FindNextBlock : public BT::StatefulActionNode
{
public:
  FindNextBlock(const std::string& name, const BT::NodeConfig& config, rclcpp::Node::SharedPtr node,
                std::shared_ptr<Camera> camera, std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<Drops> drops,
                std::shared_ptr<Waiting> waiting)
    : StatefulActionNode(name, config), node_(node), camera_(camera), tf_(tf), drops_(drops), waiting_(waiting)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("only_color", "empty for all colors"), BT::InputPort<Blocks>("skipped"),
            BT::OutputPort<std::string>("color"),
            BT::OutputPort<Point>("position"), BT::OutputPort<double>("angle"),
            BT::OutputPort<Blocks>("others", "blocks that should still be there after the pick"),
            BT::OutputPort<bool>("allow_contact"), BT::OutputPort<bool>("blocked")};
  }

  BT::NodeStatus onStart() override
  {
    deadline_ = std::chrono::steady_clock::now() + kEmptyCheck;
    return onRunning();
  }

  BT::NodeStatus onRunning() override
  {
    const auto only_color = requireInput<std::string>(*this, "only_color");
    const auto skipped = requireInput<Blocks>(*this, "skipped");
    // Detections are in base_link too; main() has checked that this transform exists
    const auto transform = tf_->lookupTransform("base_link", "gripper_tcp", tf2::TimePointZero);
    Point gripper;
    gripper.x = transform.transform.translation.x;
    gripper.y = transform.transform.translation.y;

    Blocks others = camera_->blocks();
    const auto nearest = [&](const auto& usable) {
      auto best = others.end();
      for (auto it = others.begin(); it != others.end(); ++it) {
        if ((only_color.empty() || it->color == only_color) && !contains(skipped, *it) && usable(*it) &&
            (best == others.end() || distance(it->position, gripper) < distance(best->position, gripper))) {
          best = it;
        }
      }
      return best;
    };
    auto next = nearest([&](const Block& b) { return !contains(waiting_->blocked, b); });
    const bool allow_contact = next == others.end();
    if (allow_contact) {
      next = nearest([&](const Block& b) { return !contains(waiting_->hopeless, b); });
    }
    if (next == others.end() && std::chrono::steady_clock::now() < deadline_) {
      return BT::NodeStatus::RUNNING;
    }
    if (next == others.end()) {
      RCLCPP_INFO(node_->get_logger(), "FindNextBlock: nothing left to pick");
      return BT::NodeStatus::FAILURE;
    }

    const Block target = *next;
    drops_->found(target);
    RCLCPP_INFO(node_->get_logger(), "FindNextBlock: %zu blocks seen, next is %s at (%.2f, %.2f), top at %.2f",
                others.size(), target.color.c_str(), target.position.x, target.position.y, target.position.z);
    if (allow_contact) {
      RCLCPP_WARN(node_->get_logger(), "FindNextBlock: only blocked ones are left, so it may touch its neighbors");
    }
    setOutput("allow_contact", allow_contact);
    setOutput("blocked", false);
    others.erase(next);
    setOutput("color", target.color);
    setOutput("position", target.position);
    setOutput("angle", target.angle);
    setOutput("others", others);
    return BT::NodeStatus::SUCCESS;
  }

  void onHalted() override {}

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<Camera> camera_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<Drops> drops_;
  std::shared_ptr<Waiting> waiting_;
  std::chrono::steady_clock::time_point deadline_;
};

// Checks the table after a pick. A block of the target's color that is not one of the others
// must be the target: the pick missed, so update its position for the next attempt. After a
// drop there is nothing to retry here: SUCCESS, uncounted, and the sort picks the next one.
class CheckBlockGone : public BT::SyncActionNode
{
public:
  CheckBlockGone(const std::string& name, const BT::NodeConfig& config, rclcpp::Node::SharedPtr node,
                 std::shared_ptr<Camera> camera, std::shared_ptr<int> sorted, std::shared_ptr<int> missed,
                 std::shared_ptr<Drops> drops, std::shared_ptr<Waiting> waiting)
    : SyncActionNode(name, config), node_(node), camera_(camera), sorted_(sorted), missed_(missed), drops_(drops),
      waiting_(waiting)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("color"), BT::InputPort<Blocks>("others"),
            BT::BidirectionalPort<Point>("position"), BT::OutputPort<double>("angle"),
            BT::InputPort<bool>("empty", "the gripper held nothing"),
            BT::InputPort<bool>("dropped", "it slipped out on the way to the bin")};
  }

  BT::NodeStatus tick() override
  {
    const auto color = requireInput<std::string>(*this, "color");
    const auto others = requireInput<Blocks>(*this, "others");
    const auto target = requireInput<Point>(*this, "position");

    if (requireInput<bool>(*this, "dropped")) {
      ++*missed_;
      ++drops_->in_a_row;
      drops_->missing.push_back({color, others});
      waiting_->clearNear(target);
      RCLCPP_WARN(node_->get_logger(), "CheckBlockGone: the %s block was dropped, so it doesn't count", color.c_str());
      return BT::NodeStatus::SUCCESS;
    }

    // Before the first pick the arm can hide blocks near the target. If the gripper held the
    // target, a block that shows up beside its spot is one of those.
    const bool empty = requireInput<bool>(*this, "empty");
    const double radius = *sorted_ == 0 && !empty ? kSameBlockRadius : kMissRadius;

    const Block* found = nullptr;
    const Blocks seen = camera_->blocks();
    for (const auto& block : seen) {
      if (block.color == color && !contains(others, block) && !wasBelow(block.position, target) &&
          distance(block.position, target) < radius &&
          (!found || distance(block.position, target) < distance(found->position, target))) {
        found = &block;
      }
    }
    if (found) {
      ++*missed_;
      RCLCPP_WARN(node_->get_logger(), "CheckBlockGone: missed, the %s block is still at (%.2f, %.2f)", color.c_str(),
                  found->position.x, found->position.y);
      setOutput("position", found->position);
      setOutput("angle", found->angle);
      return BT::NodeStatus::FAILURE;
    }
    if (empty) {
      ++*missed_;
      RCLCPP_WARN(node_->get_logger(), "CheckBlockGone: missed, and the camera doesn't see the %s block now",
                  color.c_str());
      return BT::NodeStatus::FAILURE;
    }
    ++*sorted_;
    drops_->in_a_row = 0;
    waiting_->clearNear(target);
    RCLCPP_INFO(node_->get_logger(), "CheckBlockGone: the %s block has left the table", color.c_str());
    return BT::NodeStatus::SUCCESS;
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<Camera> camera_;
  std::shared_ptr<int> sorted_, missed_;
  std::shared_ptr<Drops> drops_;
  std::shared_ptr<Waiting> waiting_;
};

// Sets a blocked block aside until one of its neighbors is gone. FAILURE if the block was
// not blocked.
class LeaveForLater : public BT::SyncActionNode
{
public:
  LeaveForLater(const std::string& name, const BT::NodeConfig& config, rclcpp::Node::SharedPtr node,
                std::shared_ptr<Waiting> waiting)
    : SyncActionNode(name, config), node_(node), waiting_(waiting)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("color"), BT::InputPort<Point>("position"),
            BT::InputPort<bool>("allow_contact"), BT::InputPort<bool>("blocked")};
  }

  BT::NodeStatus tick() override
  {
    if (!requireInput<bool>(*this, "blocked")) {
      return BT::NodeStatus::FAILURE;
    }
    const Block block{requireInput<std::string>(*this, "color"), requireInput<Point>(*this, "position")};
    (requireInput<bool>(*this, "allow_contact") ? waiting_->hopeless : waiting_->blocked).push_back(block);
    RCLCPP_INFO(node_->get_logger(), "LeaveForLater: other blocks are in the way of the %s block at (%.2f, %.2f)",
                block.color.c_str(), block.position.x, block.position.y);
    return BT::NodeStatus::SUCCESS;
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<Waiting> waiting_;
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

// Runs one sort at a time. Call step() 10 times a second.
class SortServer
{
public:
  explicit SortServer(rclcpp::Node::SharedPtr node)
    : node_(node),
      names_(node->declare_parameter<std::vector<std::string>>("objects", {"red", "blue", "green", "yellow"})),
      camera_(std::make_shared<Camera>(node, names_)),
      tf_(std::make_shared<tf2_ros::Buffer>(node->get_clock())),
      tf_listener_(*tf_, node, false),  // the main loop spins the node
      pick_client_(rclcpp_action::create_client<PickAndPlace::Task>(node, "task_server"))
  {
    factory_.registerSimpleCondition("BelowLimit", [this](BT::TreeNode&) {
      if (drops_->in_a_row >= kMaxDrops) {
        RCLCPP_ERROR(node_->get_logger(), "Dropped %d in a row, stopping", kMaxDrops);
        return BT::NodeStatus::FAILURE;
      }
      const int limit = goal_handle_->get_goal()->limit;
      return limit <= 0 || *sorted_ < limit ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    });
    // Above a bin the arm is out of the camera's view
    factory_.registerSimpleCondition("ArmHidesTable", [this](BT::TreeNode&) {
      const auto gripper = tf_->lookupTransform("base_link", "gripper_tcp", tf2::TimePointZero);
      return std::abs(gripper.transform.translation.x) < kClearOfTable ? BT::NodeStatus::SUCCESS
                                                                       : BT::NodeStatus::FAILURE;
    });
    factory_.registerNodeType<ClearView>("ClearView", node_, pick_client_);
    factory_.registerNodeType<FindNextBlock>("FindNextBlock", node_, camera_, tf_, drops_, waiting_);
    factory_.registerNodeType<PickAndPlace>("PickAndPlace", node_, pick_client_);
    factory_.registerNodeType<CheckBlockGone>("CheckBlockGone", node_, camera_, sorted_, missed_, drops_, waiting_);
    factory_.registerNodeType<LeaveForLater>("LeaveForLater", node_, waiting_);
    factory_.registerNodeType<SkipBlock>("SkipBlock", node_);

    server_ = rclcpp_action::create_server<SortTable>(
        node_, "sort_table",
        [this](const rclcpp_action::GoalUUID&, SortTable::Goal::ConstSharedPtr goal) { return onGoal(goal->color); },
        [](const std::shared_ptr<GoalHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this](const std::shared_ptr<GoalHandle> goal_handle) { start(goal_handle); });
  }

  void step()
  {
    if (!goal_handle_) {
      return;
    }
    if (goal_handle_->is_canceling()) {
      blackboard_->set("placed", false);
      tree_.haltTree();
      if (blackboard_->get<bool>("placed")) {
        ++*sorted_;
      }
      finish("canceled", [this](auto result) { goal_handle_->canceled(result); });
      return;
    }
    // Without these, every remaining block would look unpickable or already gone
    const std::string missing = missingPart();
    if (!missing.empty()) {
      RCLCPP_ERROR(node_->get_logger(), "Lost %s, stopping the sort", missing.c_str());
      tree_.haltTree();
      finish("stopped", [this](auto result) { goal_handle_->abort(result); });
      return;
    }
    if (tree_.tickOnce() != BT::NodeStatus::RUNNING) {
      if (drops_->in_a_row >= kMaxDrops) {
        finish("stopped", [this](auto result) { goal_handle_->abort(result); });
        return;
      }
      finish("finished", [this](auto result) { goal_handle_->succeed(result); });
    }
  }

  // Stops the arm if the node is shut down in the middle of a sort
  void shutdown()
  {
    if (goal_handle_) {
      tree_.haltTree();
      finish("stopped", [this](auto result) { goal_handle_->abort(result); });
    }
  }

private:
  using SortTable = voxpick_msgs::action::SortTable;
  using GoalHandle = rclcpp_action::ServerGoalHandle<SortTable>;

  std::string missingPart() const
  {
    if (!pick_client_->action_server_is_ready()) {
      return "task_server";
    }
    if (node_->count_publishers("/execute_task_solution/_action/status") == 0) {
      return "MoveIt";
    }
    if (!camera_->isConnected()) {
      return "the camera detector";
    }
    if (!tf_->canTransform("base_link", "gripper_tcp", tf2::TimePointZero)) {
      return "the gripper position on tf";
    }
    return "";
  }

  rclcpp_action::GoalResponse onGoal(const std::string& color)
  {
    const std::string missing = missingPart();
    if (goal_handle_) {
      RCLCPP_WARN(node_->get_logger(), "Already sorting");
    } else if (!color.empty() && std::find(names_.begin(), names_.end(), color) == names_.end()) {
      RCLCPP_ERROR(node_->get_logger(), "Unknown color or product '%s'", color.c_str());
    } else if (!missing.empty()) {
      RCLCPP_ERROR(node_->get_logger(), "Can't sort without %s; launch the full stack first", missing.c_str());
    } else {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }
    return rclcpp_action::GoalResponse::REJECT;
  }

  void start(const std::shared_ptr<GoalHandle> goal_handle)
  {
    *sorted_ = 0;
    *missed_ = 0;
    *drops_ = Drops{};
    *waiting_ = Waiting{};
    blackboard_ = BT::Blackboard::create();
    blackboard_->set("only_color", goal_handle->get_goal()->color);
    blackboard_->set("skipped", Blocks{});
    tree_ = factory_.createTreeFromText(kTreeXml, blackboard_);
    goal_handle_ = goal_handle;
  }

  template <typename Report>
  void finish(const char* how, const Report& report)
  {
    auto result = std::make_shared<SortTable::Result>();
    result->sorted = *sorted_;
    result->missed = *missed_;
    result->skipped = blackboard_->get<Blocks>("skipped").size() + waiting_->hopeless.size();
    result->lost = drops_->missing.size();
    RCLCPP_INFO(node_->get_logger(), "Sort %s: %d sorted, %d missed picks, %d skipped, %d lost", how, result->sorted,
                result->missed, result->skipped, result->lost);
    report(result);
    goal_handle_.reset();
  }

  rclcpp::Node::SharedPtr node_;
  std::vector<std::string> names_;  // what can be asked for
  std::shared_ptr<Camera> camera_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp_action::Client<PickAndPlace::Task>::SharedPtr pick_client_;
  rclcpp_action::Server<SortTable>::SharedPtr server_;
  std::shared_ptr<int> sorted_ = std::make_shared<int>(0);
  std::shared_ptr<int> missed_ = std::make_shared<int>(0);
  std::shared_ptr<Drops> drops_ = std::make_shared<Drops>();
  std::shared_ptr<Waiting> waiting_ = std::make_shared<Waiting>();
  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr blackboard_;
  BT::Tree tree_;
  std::shared_ptr<GoalHandle> goal_handle_;  // empty when idle
};

static volatile std::sig_atomic_t stop_requested = 0;

int main(int argc, char** argv)
{
  // Handle Ctrl+C here, so ROS is still running when the tree cancels the pick
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, [](int) { stop_requested = 1; });
  std::signal(SIGTERM, [](int) { stop_requested = 1; });

  auto node = std::make_shared<rclcpp::Node>("sort_server");
  {
    SortServer server(node);
    while (!stop_requested) {
      server.step();
      // Handle every waiting message; spin_some takes one per topic, which falls behind
      // the camera and shows the table as it was
      rclcpp::spin_all(node, 50ms);
      rclcpp::sleep_for(100ms);
    }
    server.shutdown();
  }
  rclcpp::shutdown();
  return 0;
}
