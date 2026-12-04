#include <cmath>
#include <behaviortree_cpp/action_node.h>

#include "trsa_lab3/utils.hpp"
#include "trsa_lab3/mission_context.hpp"

namespace trsa_lab3 {
  namespace {
    class SetLift : public BT::StatefulActionNode {
      public:
        SetLift(const std::string & n, const BT::NodeConfig & c, std::shared_ptr<MissionContext> ctx)
        : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)) {}

        static BT::PortsList providedPorts()
        {
          return {BT::InputPort<double>("target_m", "0.01 .. 0.13"),
            BT::InputPort<double>("tolerance_m", 0.003, ""),
            BT::InputPort<double>("settle_s", 0.5, "time inside tolerance"),
            BT::InputPort<double>("timeout_s", 10.0, "")};
        }

        BT::NodeStatus onStart() override
        {
          auto t = getInput<double>("target_m");
          if (!t || t.value() < 0.01 || t.value() > 0.13) {
            set_failure(*this, "lift target missing or outside 0.01..0.13 m");
            return BT::NodeStatus::FAILURE;
          }
          target_ = t.value();
          std_msgs::msg::Float64 m;
          m.data = target_;
          ctx_->lift_pub->publish(m);
          t0_ = ctx_->node->now();
          in_tol_ = false;
          ctx_->log_event("lift_command", "target=" + std::to_string(target_));
          return BT::NodeStatus::RUNNING;
        }

        BT::NodeStatus onRunning() override
        {
          double pos = 0, age = 1e9;
          ctx_->lift_position(pos, age);
          const auto now = ctx_->node->now();
          if (age < 0.5 && std::fabs(pos - target_) < getInput<double>("tolerance_m").value()) {
            if (!in_tol_) {in_tol_ = true; since_ = now;}
            if ((now - since_).seconds() >= getInput<double>("settle_s").value()) {
              ctx_->log_event("lift_reached",
                "target=" + std::to_string(target_) + " pos=" + std::to_string(pos));
              return BT::NodeStatus::SUCCESS;
            }
          } else {
            in_tol_ = false;
          }
          if ((now - t0_).seconds() > getInput<double>("timeout_s").value()) {
            set_failure(*this, "lift timeout (no fresh joint_states at target)");
            return BT::NodeStatus::FAILURE;
          }
          return BT::NodeStatus::RUNNING;
        }

        void onHalted() override {}

      private:
        std::shared_ptr<MissionContext> ctx_;
        double target_{0};
        bool in_tol_{false};
        rclcpp::Time t0_, since_;
    };
  }  // namespace

  void register_set_lift(BT::BehaviorTreeFactory & f, std::shared_ptr<MissionContext> ctx)
  {
    f.registerNodeType<SetLift>("SetLift", ctx);
  }
}  // namespace trsa_lab3