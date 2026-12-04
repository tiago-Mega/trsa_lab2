#include <behaviortree_cpp/action_node.h>

#include "trsa_lab3/utils.hpp"
#include "trsa_lab3/mission_context.hpp"

namespace trsa_lab3 {
  namespace {
    class VerifyStopped : public BT::StatefulActionNode {
      public:
        VerifyStopped(const std::string & n, const BT::NodeConfig & c, std::shared_ptr<MissionContext> ctx)
        : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)) {}

        static BT::PortsList providedPorts()
        {
          return {BT::InputPort<double>("lin_tol", 0.02, "m/s"),
            BT::InputPort<double>("ang_tol", 0.03, "rad/s"),
            BT::InputPort<double>("settle_s", 1.0, "time below tolerance"),
            BT::InputPort<double>("max_age_s", 0.5, "max odom age"),
            BT::InputPort<double>("timeout_s", 10.0, "")};
        }

        BT::NodeStatus onStart() override
        {
          t0_ = ctx_->node->now();
          stable_ = false;
          return check();
        }
        BT::NodeStatus onRunning() override {return check();}
        void onHalted() override {stable_ = false;}

      private:
        BT::NodeStatus check()
        {
          double lin = 0, ang = 0, age = 1e9;
          ctx_->base_speed(lin, ang, age);
          const double lt = getInput<double>("lin_tol").value();
          const double at = getInput<double>("ang_tol").value();
          const double settle = getInput<double>("settle_s").value();
          const double max_age = getInput<double>("max_age_s").value();
          const double timeout = getInput<double>("timeout_s").value();
          const auto now = ctx_->node->now();

          if (age <= max_age && lin <= lt && ang <= at) {
            if (!stable_) {stable_ = true; since_ = now;}
            if ((now - since_).seconds() >= settle) {
              ctx_->log_event("stopped_verified",
                "lin=" + std::to_string(lin) + " ang=" + std::to_string(ang));
              return BT::NodeStatus::SUCCESS;
            }
          } else {
            stable_ = false;
          }
          if ((now - t0_).seconds() > timeout) {
            set_failure(*this, "robot did not stop (fresh /odom below tolerance)");
            return BT::NodeStatus::FAILURE;
          }
          return BT::NodeStatus::RUNNING;
        }

        std::shared_ptr<MissionContext> ctx_;
        rclcpp::Time t0_, since_;
        bool stable_{false};
    };
  }  // namespace

  void register_verify_stopped(BT::BehaviorTreeFactory & f, std::shared_ptr<MissionContext> ctx)
  {
    f.registerNodeType<VerifyStopped>("VerifyStopped", ctx);
  }
}  // namespace trsa_lab3