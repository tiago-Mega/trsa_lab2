#include <behaviortree_cpp/action_node.h>

#include <rclcpp_action/rclcpp_action.hpp>

#include <nav2_msgs/action/navigate_to_pose.hpp>

#include "trsa_lab3/utils.hpp"
#include "trsa_lab3/mission_context.hpp"

namespace trsa_lab3 {
using Nav = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<Nav>;

class NavigateToPose : public BT::StatefulActionNode {
public:
  NavigateToPose(const std::string & name, const BT::NodeConfig & cfg,
                 std::shared_ptr<MissionContext> ctx)
  : BT::StatefulActionNode(name, cfg), ctx_(ctx)
  {
    client_ = rclcpp_action::create_client<Nav>(ctx_->node, "navigate_to_pose");
  }

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<double>("timeout_s", 120.0, "Max time for this journey"),
      BT::InputPort<std::string>("behavior_tree", "", "Optional Nav2 nav-only BT XML"),
      BT::OutputPort<std::string>("failure_reason")
    };
  }

  BT::NodeStatus onStart() override {
    auto goal = getInput<geometry_msgs::msg::PoseStamped>("goal");
    if (!goal) { set_failure(*this,"missing goal"); return BT::NodeStatus::FAILURE; }
    if (!client_->wait_for_action_server(std::chrono::seconds(2))) {
      set_failure(*this,"navigate_to_pose server unavailable");
      return BT::NodeStatus::FAILURE;
    }
    Nav::Goal g; g.pose = goal.value();
    g.pose.header.stamp = ctx_->node->now();
    getInput("behavior_tree", g.behavior_tree);

    done_ = false; result_code_ = rclcpp_action::ResultCode::UNKNOWN; handle_.reset();
    auto opts = rclcpp_action::Client<Nav>::SendGoalOptions();
    opts.goal_response_callback = [this](GoalHandle::SharedPtr h) { handle_ = h; if (!h) done_ = true; };
    opts.result_callback = [this](const GoalHandle::WrappedResult & r) {
      result_code_ = r.code; done_ = true; };
    client_->async_send_goal(g, opts);
    t0_ = ctx_->node->now();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override {
    double timeout = getInput<double>("timeout_s").value_or(120.0);
    if (done_) {
      if (result_code_ == rclcpp_action::ResultCode::SUCCEEDED) return BT::NodeStatus::SUCCESS;
      set_failure(*this,"nav result code " + std::to_string(static_cast<int>(result_code_)));
      return BT::NodeStatus::FAILURE;
    }
    if ((ctx_->node->now() - t0_).seconds() > timeout) {
      cancel();
      set_failure(*this,"navigation timeout");
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override { cancel(); }

private:
  void cancel() { if (handle_ && !done_) client_->async_cancel_goal(handle_); }
  std::shared_ptr<MissionContext> ctx_;
  rclcpp_action::Client<Nav>::SharedPtr client_;
  GoalHandle::SharedPtr handle_;
  bool done_{false};
  rclcpp_action::ResultCode result_code_{rclcpp_action::ResultCode::UNKNOWN};
  rclcpp::Time t0_;
};

void register_navigate_to_pose(BT::BehaviorTreeFactory & f, std::shared_ptr<MissionContext> ctx)
{
  f.registerNodeType<NavigateToPose>("NavigateToPose", ctx);
}

}  // namespace trsa_lab3