#include "trsa_lab3/register_nodes.hpp"

namespace trsa_lab3 {
  void register_load_jobs(BT::BehaviorTreeFactory &, std::shared_ptr<MissionContext>);
  void register_reserve_slot(BT::BehaviorTreeFactory &, std::shared_ptr<MissionContext>);
  void register_navigate_to_pose(BT::BehaviorTreeFactory &, std::shared_ptr<MissionContext>);
  void register_verify_stopped(BT::BehaviorTreeFactory &, std::shared_ptr<MissionContext>);
  void register_set_lift(BT::BehaviorTreeFactory &, std::shared_ptr<MissionContext>);
  void register_verify_acquisition(BT::BehaviorTreeFactory &, std::shared_ptr<MissionContext>);
  void register_set_footprint(BT::BehaviorTreeFactory &, std::shared_ptr<MissionContext>);
  void register_mark_slot_occupied(BT::BehaviorTreeFactory &, std::shared_ptr<MissionContext>);
  void register_record_completion(BT::BehaviorTreeFactory &, std::shared_ptr<MissionContext>);

  void register_all(BT::BehaviorTreeFactory & f, std::shared_ptr<MissionContext> ctx)
  {
    register_load_jobs(f, ctx);
    register_reserve_slot(f, ctx);
    register_navigate_to_pose(f, ctx);
    register_verify_stopped(f, ctx);
    register_set_lift(f, ctx);
    register_verify_acquisition(f, ctx);
    register_set_footprint(f, ctx);
    register_mark_slot_occupied(f, ctx);
    register_record_completion(f, ctx);
  }
}  // namespace trsa_lab3