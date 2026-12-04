#include <set>
#include <cmath>
#include <algorithm>
#include <yaml-cpp/yaml.h>
#include <behaviortree_cpp/action_node.h>

#include "trsa_lab3/utils.hpp"
#include "trsa_lab3/mission_context.hpp"

namespace trsa_lab3 {
  namespace {
    struct Rect {double x0, x1, y0, y1;};

    Rect rotated_aabb(double cx, double cy, double yaw, double sx, double sy)
    {
      const double hx = 0.5 * (std::fabs(sx * std::cos(yaw)) + std::fabs(sy * std::sin(yaw)));
      const double hy = 0.5 * (std::fabs(sx * std::sin(yaw)) + std::fabs(sy * std::cos(yaw)));
      return {cx - hx, cx + hx, cy - hy, cy + hy};
    }

    std::string key_of(std::string s)
    {
      s.erase(std::remove(s.begin(), s.end(), '_'), s.end());
      std::transform(s.begin(), s.end(), s.begin(), ::tolower);
      return s;
    }

    class LoadJobs : public BT::SyncActionNode {
      public:
        LoadJobs(const std::string & n, const BT::NodeConfig & c, std::shared_ptr<MissionContext> ctx)
        : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}

        static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("jobs_file")};}

        BT::NodeStatus tick() override
        {
          std::string path;
          if (!getInput("jobs_file", path)) {return fail("jobs_file port missing");}
          try {
            return load(path);
          } catch (const std::exception & e) {
            return fail(std::string("jobs.yaml error: ") + e.what());
          }
        }

      private:
        BT::NodeStatus fail(const std::string & msg)
        {
          set_failure(*this, msg);
          ctx_->log_event("load_jobs_failed", msg);
          return BT::NodeStatus::FAILURE;
        }

        BT::NodeStatus load(const std::string & path)
        {
          const YAML::Node y = YAML::LoadFile(path);
          const std::string frame = y["frame_id"].as<std::string>("map");
          auto pose_of = [&](const YAML::Node & n) {
              return make_pose(n["x"].as<double>(), n["y"].as<double>(), n["yaw"].as<double>(0.0), frame);
            };

          const double tsx = y["table_size"]["x"].as<double>();
          const double tsy = y["table_size"]["y"].as<double>();
          const double clearance = y["slot_clearance_m"].as<double>(0.10);
          const size_t min_tables = y["min_tables"].as<size_t>(4);
          double ox = 0.0, oy = 0.0;
          if (y["table_offset"]) {
            ox = y["table_offset"]["x"].as<double>(0.0);
            oy = y["table_offset"]["y"].as<double>(0.0);
          }

          std::map<std::string, Rect> zones;
          for (const auto & it : y["zones"]) {
            const auto & z = it.second;
            zones[it.first.as<std::string>()] = {z["x_min"].as<double>(), z["x_max"].as<double>(),
              z["y_min"].as<double>(), z["y_max"].as<double>()};
          }

          std::vector<Job> jobs;
          std::set<std::string> tids, sids, used_zones;
          std::map<std::string, Rect> outlines;

          for (const auto & j : y["jobs"]) {
            Job job;
            job.table_id = j["table_id"].as<std::string>();
            job.slot_id = j["slot_id"].as<std::string>();
            job.zone = j["zone"].as<std::string>();
            job.gz_model = j["gz_model"].as<std::string>("");
            job.pickup = pose_of(j["pickup"]);
            job.dropoff = pose_of(j["dropoff"]);
            job.exit = pose_of(j["exit"]);

            if (!tids.insert(job.table_id).second) {return fail("duplicate table_id " + job.table_id);}
            if (!sids.insert(job.slot_id).second) {return fail("duplicate slot_id " + job.slot_id);}
            if (!zones.count(job.zone)) {return fail("unknown zone " + job.zone);}

            const double yaw = j["dropoff"]["yaw"].as<double>(0.0);
            const double cx = job.dropoff.pose.position.x + ox * std::cos(yaw) - oy * std::sin(yaw);
            const double cy = job.dropoff.pose.position.y + ox * std::sin(yaw) + oy * std::cos(yaw);
            const Rect r = rotated_aabb(cx, cy, yaw, tsx, tsy);
            const Rect & z = zones[job.zone];
            if (r.x0 < z.x0 || r.x1 > z.x1 || r.y0 < z.y0 || r.y1 > z.y1) {
              return fail("table outline of " + job.table_id + " is outside zone " + job.zone);
            }
            outlines[job.slot_id] = r;
            used_zones.insert(job.zone);
            jobs.push_back(job);
          }

          if (jobs.size() < min_tables) {return fail("fewer jobs than min_tables");}
          if (!used_zones.count("Z1") || !used_zones.count("Z2")) {
            return fail("both Z1 and Z2 must receive at least one table");
          }
          for (auto a = outlines.begin(); a != outlines.end(); ++a) {
            for (auto b = std::next(a); b != outlines.end(); ++b) {
              const double gx = std::max(a->second.x0 - b->second.x1, b->second.x0 - a->second.x1);
              const double gy = std::max(a->second.y0 - b->second.y1, b->second.y0 - a->second.y1);
              if (gx < clearance && gy < clearance) {
                return fail("slots " + a->first + " and " + b->first + " violate clearance");
              }
            }
          }

          auto bb = config().blackboard;
          bb->set("home_pose", pose_of(y["home"]));
          {
            std::lock_guard<std::mutex> l(ctx_->mtx);
            ctx_->jobs = jobs;
            ctx_->slot_states.clear();
            ctx_->completed_ids.clear();
            for (const auto & job : jobs) {
              ctx_->slot_states[job.slot_id] = SlotState::Free;
              bb->set(key_of(job.table_id) + "_pickup", job.pickup);
              bb->set(key_of(job.slot_id) + "_drop", job.dropoff);
              bb->set(key_of(job.slot_id) + "_exit", job.exit);
            }
          }
          ctx_->log_event("jobs_loaded", std::to_string(jobs.size()) + " jobs validated");
          return BT::NodeStatus::SUCCESS;
        }

        std::shared_ptr<MissionContext> ctx_;
    };
  }  // namespace

  void register_load_jobs(BT::BehaviorTreeFactory & f, std::shared_ptr<MissionContext> ctx)
  {
    f.registerNodeType<LoadJobs>("LoadJobs", ctx);
  }
  
}  // namespace trsa_lab3