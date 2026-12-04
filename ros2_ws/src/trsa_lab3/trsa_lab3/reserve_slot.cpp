#include <behaviortree_cpp/action_node.h>

#include "trsa_lab3/utils.hpp"
#include "trsa_lab3/mission_context.hpp"

namespace trsa_lab3 {
  namespace {
    class ReserveSlot : public BT::SyncActionNode {
      public:
        ReserveSlot(const std::string & n, const BT::NodeConfig & c, std::shared_ptr<MissionContext> ctx)
        : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}

        static BT::PortsList providedPorts()
        {
          return {BT::InputPort<std::string>("table_id"), BT::InputPort<std::string>("slot_id"),
            BT::InputPort<std::string>("action", "reserve", "reserve | release")};
        }

        BT::NodeStatus tick() override
        {
          auto table = getInput<std::string>("table_id");
          auto slot = getInput<std::string>("slot_id");
          const std::string action = getInput<std::string>("action").value_or("reserve");
          if (!table || !slot) {
            set_failure(*this, "ReserveSlot: missing table_id or slot_id");
            return BT::NodeStatus::FAILURE;
          }
          std::lock_guard<std::mutex> l(ctx_->mtx);
          auto it = ctx_->slot_states.find(slot.value());
          if (it == ctx_->slot_states.end()) {
            set_failure(*this, "unknown slot " + slot.value());
            return BT::NodeStatus::FAILURE;
          }
          ctx_->current_table = table.value();
          ctx_->current_slot = slot.value();

          if (action == "release") {
            if (it->second == SlotState::Reserved) {it->second = SlotState::Free;}
            ctx_->log_event("slot_released");
            return BT::NodeStatus::SUCCESS;
          }
          if (ctx_->completed_ids.count(table.value())) {
            set_failure(*this, "table already delivered");
            return BT::NodeStatus::FAILURE;
          }
          if (it->second != SlotState::Free) {
            set_failure(*this, "slot " + slot.value() + " not free");
            return BT::NodeStatus::FAILURE;
          }
          it->second = SlotState::Reserved;
          ctx_->payload = "empty";
          ctx_->log_event("job_start", "slot reserved");
          return BT::NodeStatus::SUCCESS;
        }

      private:
        std::shared_ptr<MissionContext> ctx_;
    };
  }  // namespace

  void register_reserve_slot(BT::BehaviorTreeFactory & f, std::shared_ptr<MissionContext> ctx)
  {
    f.registerNodeType<ReserveSlot>("ReserveSlot", ctx);
  }
}  // namespace trsa_lab3