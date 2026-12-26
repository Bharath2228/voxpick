// A tiny Behavior Tree with fake steps: it only prints, and never touches the robot.
//
// Usage: ros2 run arduinobot_remote bt_demo [failed_grasps]
//   failed_grasps: how many picks fail before one works (default 1)

#include <behaviortree_cpp/bt_factory.h>

#include <cstdlib>
#include <iostream>
#include <string>

// {target} is a blackboard entry: FindBlock writes it, the later steps read it
static const char* kTreeXml = R"(
<root BTCPP_format="4">
  <BehaviorTree ID="PickAndPlace">
    <Sequence>
      <FindBlock block="{target}"/>
      <RetryUntilSuccessful num_attempts="3">
        <Sequence>
          <PickBlock block="{target}"/>
          <CheckGrasp/>
        </Sequence>
      </RetryUntilSuccessful>
      <PlaceBlock block="{target}"/>
    </Sequence>
  </BehaviorTree>
</root>
)";

// Action with an output port: writes the block it found to the blackboard
class FindBlock : public BT::SyncActionNode
{
public:
  using BT::SyncActionNode::SyncActionNode;

  static BT::PortsList providedPorts() { return {BT::OutputPort<std::string>("block")}; }

  BT::NodeStatus tick() override
  {
    const std::string block = "red_block_1";
    setOutput("block", block);
    std::cout << "FindBlock:  found " << block << std::endl;
    return BT::NodeStatus::SUCCESS;
  }
};

// Action with an input port: reads the block from the blackboard
class PickBlock : public BT::SyncActionNode
{
public:
  using BT::SyncActionNode::SyncActionNode;

  static BT::PortsList providedPorts() { return {BT::InputPort<std::string>("block")}; }

  BT::NodeStatus tick() override
  {
    const auto block = getInput<std::string>("block");
    if (!block) {
      throw BT::RuntimeError("PickBlock: ", block.error());
    }
    std::cout << "PickBlock:  picking " << *block << " (attempt " << ++attempt_ << ")" << std::endl;
    return BT::NodeStatus::SUCCESS;
  }

private:
  int attempt_ = 0;
};

class PlaceBlock : public BT::SyncActionNode
{
public:
  using BT::SyncActionNode::SyncActionNode;

  static BT::PortsList providedPorts() { return {BT::InputPort<std::string>("block")}; }

  BT::NodeStatus tick() override
  {
    const auto block = getInput<std::string>("block");
    if (!block) {
      throw BT::RuntimeError("PlaceBlock: ", block.error());
    }
    std::cout << "PlaceBlock: placing " << *block << " in the bin" << std::endl;
    return BT::NodeStatus::SUCCESS;
  }
};

int main(int argc, char** argv)
{
  int failed_grasps = argc > 1 ? std::atoi(argv[1]) : 1;

  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<FindBlock>("FindBlock");
  factory.registerNodeType<PickBlock>("PickBlock");
  factory.registerNodeType<PlaceBlock>("PlaceBlock");

  // Small checks don't need a class: this one fails until failed_grasps runs out
  factory.registerSimpleCondition("CheckGrasp", [&failed_grasps](BT::TreeNode&) {
    if (failed_grasps > 0) {
      --failed_grasps;
      std::cout << "CheckGrasp: gripper is empty -> FAILURE" << std::endl;
      return BT::NodeStatus::FAILURE;
    }
    std::cout << "CheckGrasp: holding the block -> SUCCESS" << std::endl;
    return BT::NodeStatus::SUCCESS;
  });

  auto tree = factory.createTreeFromText(kTreeXml);
  const BT::NodeStatus status = tree.tickWhileRunning();
  std::cout << "Tree result: " << BT::toStr(status) << std::endl;

  return status == BT::NodeStatus::SUCCESS ? 0 : 1;
}
