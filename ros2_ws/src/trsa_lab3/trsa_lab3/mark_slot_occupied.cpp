#include <behaviortree_cpp/action_node.h>

#include "trsa_lab3/utils.hpp"
#include "trsa_lab3/mission_context.hpp"

namespace trsa_lab3 {
  namespace {
    class MarkSlotOccupied : public BT::SyncActionNode {
      public:
        MarkSlotOccupied(const std::string & n, const BT::NodeConfig & c,
          std::shared_ptr<MissionContext> ctx)
        : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}

        static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("slot_id")};}

        BT::NodeStatus tick() override
        {
          auto slot = getInput<std::string>("slot_id");
          if (!slot) {
            set_failure(*this, "MarkSlotOccupied: missing slot_id");
            return BT::NodeStatus::FAILURE;
          }
          std::lock_guard<std::mutex> l(ctx_->mtx);
          auto it = ctx_->slot_states.find(slot.value());
          if (it == ctx_->slot_states.end() || it->second != SlotState::Reserved) {
            set_failure(*this, "slot " + slot.value() + " was not reserved");
            return BT::NodeStatus::FAILURE;
          }
          it->second = SlotState::Occupied;
          ctx_->log_event("slot_occupied");
          return BT::NodeStatus::SUCCESS;
        }

      private:
        std::shared_ptr<MissionContext> ctx_;
    };
  }  // namespace

  void register_mark_slot_occupied(BT::BehaviorTreeFactory & f, std::shared_ptr<MissionContext> ctx)
  {
    f.registerNodeType<MarkSlotOccupied>("MarkSlotOccupied", ctx);
  }
}  // namespace trsa_lab3