#include <cmath>
#include <sstream>

#include <behaviortree_cpp/action_node.h>

#include "trsa_lab3/utils.hpp"
#include "trsa_lab3/mission_context.hpp"

namespace trsa_lab3 {
  namespace {
    class VerifyAcquisition : public BT::SyncActionNode {
      public:
        VerifyAcquisition(const std::string & n, const BT::NodeConfig & c,
          std::shared_ptr<MissionContext> ctx)
        : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}

        static BT::PortsList providedPorts()
        {
          return {BT::InputPort<std::string>("table_id"),
            BT::InputPort<std::string>("mode", "snapshot | lifted | released"),
            BT::InputPort<double>("min_rise_m", 0.04, "table z rise to count as lifted"),
            BT::InputPort<double>("max_residual_m", 0.03, "table z error to count as released"),
            BT::InputPort<bool>("require_pose", false, "fail if no Gazebo table pose is available")};
        }

        BT::NodeStatus tick() override
        {
          auto table = getInput<std::string>("table_id");
          auto mode = getInput<std::string>("mode");
          if (!table || !mode) {return fail("VerifyAcquisition: missing table_id or mode");}
          const std::string m = mode.value();
          const bool require = getInput<bool>("require_pose").value_or(false);

          const Job * job = ctx_->find_job(table.value());
          TablePose tp;
          double age = 1e9;
          bool have = false;
          if (job && !job->gz_model.empty()) {
            have = ctx_->table_pose(job->gz_model, tp, age) && age < 2.0;
          }

          if (!have) {
            if (require) {return fail("no fresh Gazebo pose for table " + table.value());}
            ctx_->log_event("table_pose_unavailable", "mode=" + m + " (lift feedback only)");
            set_payload(m == "lifted" ? "uncertain" : "empty");
            return BT::NodeStatus::SUCCESS;
          }

          if (m == "snapshot") {
            ctx_->table_ref[table.value()] = tp;
            ctx_->log_event("table_snapshot", fmt(tp.x, tp.y, tp.z));
            return BT::NodeStatus::SUCCESS;
          }

          auto ref = ctx_->table_ref.find(table.value());
          if (ref == ctx_->table_ref.end()) {return fail("no snapshot taken for " + table.value());}
          const double dz = tp.z - ref->second.z;
          const double dxy = std::hypot(tp.x - ref->second.x, tp.y - ref->second.y);
          std::ostringstream d;
          d << "dz=" << dz << " dxy=" << dxy << " pose=" << fmt(tp.x, tp.y, tp.z);

          if (m == "lifted") {
            if (dz >= getInput<double>("min_rise_m").value()) {
              set_payload("loaded");
              ctx_->log_event("table_lifted", d.str());
              return BT::NodeStatus::SUCCESS;
            }
            set_payload("uncertain");
            return fail("table did not rise: " + d.str());
          }
          if (m == "released") {
            if (std::fabs(dz) <= getInput<double>("max_residual_m").value()) {
              set_payload("empty");
              ctx_->log_event("table_released", d.str());
              return BT::NodeStatus::SUCCESS;
            }
            return fail("table still elevated after release: " + d.str());
          }
          return fail("unknown mode " + m);
        }

      private:
        static std::string fmt(double x, double y, double z)
        {
          std::ostringstream s;
          s << "(" << x << "," << y << "," << z << ")";
          return s.str();
        }
        void set_payload(const std::string & p)
        {
          ctx_->payload = p;
          config().blackboard->set<std::string>("payload_state", p);
        }
        BT::NodeStatus fail(const std::string & msg)
        {
          set_failure(*this, msg);
          ctx_->log_event("verify_failed", msg);
          return BT::NodeStatus::FAILURE;
        }
        std::shared_ptr<MissionContext> ctx_;
    };
  }  // namespace

  void register_verify_acquisition(BT::BehaviorTreeFactory & f, std::shared_ptr<MissionContext> ctx)
  {
    f.registerNodeType<VerifyAcquisition>("VerifyAcquisition", ctx);
  }
}  // namespace trsa_lab3