#include <fstream>
#include <iomanip>

#include <behaviortree_cpp/action_node.h>

#include "trsa_lab3/utils.hpp"
#include "trsa_lab3/mission_context.hpp"

namespace trsa_lab3 {
  namespace {
    class RecordCompletion : public BT::SyncActionNode {
      public:
        RecordCompletion(const std::string & n, const BT::NodeConfig & c,
          std::shared_ptr<MissionContext> ctx)
        : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}

        static BT::PortsList providedPorts()
        {
          return {BT::InputPort<std::string>("table_id"), BT::InputPort<std::string>("slot_id"),
            BT::InputPort<std::string>("status", "completed", "completed | failed")};
        }

        BT::NodeStatus tick() override
        {
          const std::string table = getInput<std::string>("table_id").value_or("?");
          const std::string slot = getInput<std::string>("slot_id").value_or("?");
          const std::string status = getInput<std::string>("status").value_or("completed");
          std::string reason;
          if (!config().blackboard->get("failure_reason", reason)) {reason.clear();}

          size_t done = 0;
          {
            std::lock_guard<std::mutex> l(ctx_->mtx);
            if (status == "completed") {ctx_->completed_ids.insert(table);}
            done = ctx_->completed_ids.size();
          }

          std::string pose = "unavailable";
          if (const Job * j = ctx_->find_job(table)) {
            TablePose tp;
            double age = 0;
            if (!j->gz_model.empty() && ctx_->table_pose(j->gz_model, tp, age)) {
              pose = "(" + std::to_string(tp.x) + "," + std::to_string(tp.y) + "," +
                std::to_string(tp.z) + ")";
            }
          }

          if (!ctx_->run_dir.empty()) {
            std::ofstream f(ctx_->run_dir + "/jobs_log.jsonl", std::ios::app);
            f << "{\"t\":" << std::fixed << std::setprecision(3) << ctx_->node->now().seconds()
              << ",\"table\":\"" << table << "\",\"slot\":\"" << slot
              << "\",\"status\":\"" << status << "\",\"failure_reason\":\"" << json_escape(reason)
              << "\",\"payload\":\"" << ctx_->payload << "\",\"final_table_pose\":\""
              << pose << "\",\"completed_count\":" << done << "}\n";
          }
          ctx_->log_event(status == "completed" ? "job_completed" : "job_failed", reason);
          config().blackboard->set<std::string>("job_status", status);
          return BT::NodeStatus::SUCCESS;
        }

      private:
        std::shared_ptr<MissionContext> ctx_;
    };
  }  // namespace

  void register_record_completion(BT::BehaviorTreeFactory & f, std::shared_ptr<MissionContext> ctx)
  {
    f.registerNodeType<RecordCompletion>("RecordCompletion", ctx);
  }
}  // namespace trsa_lab3