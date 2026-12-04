#pragma once

#include <memory>
#include <behaviortree_cpp/bt_factory.h>

#include "trsa_lab3/mission_context.hpp"

namespace trsa_lab3 {
    void register_all(BT::BehaviorTreeFactory & f, std::shared_ptr<MissionContext> ctx);
}