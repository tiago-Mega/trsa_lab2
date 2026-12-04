#include <cmath>

#include <behaviortree_cpp/action_node.h>

#include "trsa_lab3/utils.hpp"
#include "trsa_lab3/mission_context.hpp"

namespace trsa_lab3 {
  namespace {
    class SetFootprint : public BT::StatefulActionNode {
      public:
        SetFootprint(const std::string & n, const BT::NodeConfig & c, std::shared_ptr<MissionContext> ctx)
        : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)) {}

        static BT::PortsList providedPorts()
        {
          return {BT::InputPort<std::string>("mode", "empty | loaded"),
            BT::InputPort<double>("tol_m", 0.05, "bbox match tolerance (padding)"),
            BT::InputPort<double>("timeout_s", 5.0, "")};
        }

        BT::NodeStatus onStart() override
        {
          auto mode = getInput<std::string>("mode");
          if (!mode) {return fail("SetFootprint: missing mode");}
          mode_ = mode.value();
          target_ = parse_footprint(mode_ == "loaded" ? ctx_->footprint_loaded : ctx_->footprint_empty);
          if (target_.points.size() < 3) {return fail("footprint_" + mode_ + " missing or invalid");}
          t0_ = ctx_->node->now();
          last_pub_ = t0_;
          publish();
          return BT::NodeStatus::RUNNING;
        }

        BT::NodeStatus onRunning() override
        {
          const auto now = ctx_->node->now();
          const double elapsed = (now - t0_).seconds();
          if ((now - last_pub_).seconds() > 0.3) {publish(); last_pub_ = now;}
          const double tol = getInput<double>("tol_m").value();
          if (confirmed(true, elapsed, tol) && confirmed(false, elapsed, tol)) {
            ctx_->log_event("footprint_confirmed", "mode=" + mode_ + " (local+global)");
            return BT::NodeStatus::SUCCESS;
          }
          if (elapsed > getInput<double>("timeout_s").value()) {
            return fail("footprint '" + mode_ + "' not confirmed on both costmaps");
          }
          return BT::NodeStatus::RUNNING;
        }

        void onHalted() override {}

      private:
        void publish()
        {
          ctx_->local_fp_pub->publish(target_);
          ctx_->global_fp_pub->publish(target_);
        }

        bool confirmed(bool local, double elapsed, double tol)
        {
          geometry_msgs::msg::Polygon p;
          double age = 1e9;
          if (!ctx_->published_footprint(local, p, age) || age > elapsed) {return false;}
          double a0, a1, b0, b1, c0, c1, d0, d1;
          if (!bbox(p, a0, a1, b0, b1) || !bbox(target_, c0, c1, d0, d1)) {return false;}
          return std::fabs(a0 - c0) < tol && std::fabs(a1 - c1) < tol &&
                std::fabs(b0 - d0) < tol && std::fabs(b1 - d1) < tol;
        }

        BT::NodeStatus fail(const std::string & msg)
        {
          set_failure(*this, msg);
          ctx_->log_event("footprint_failed", msg);
          return BT::NodeStatus::FAILURE;
        }

        std::shared_ptr<MissionContext> ctx_;
        geometry_msgs::msg::Polygon target_;
        std::string mode_;
        rclcpp::Time t0_, last_pub_;
    };
  }  // namespace

  void register_set_footprint(BT::BehaviorTreeFactory & f, std::shared_ptr<MissionContext> ctx)
  {
    f.registerNodeType<SetFootprint>("SetFootprint", ctx);
  }
}  // namespace trsa_lab3