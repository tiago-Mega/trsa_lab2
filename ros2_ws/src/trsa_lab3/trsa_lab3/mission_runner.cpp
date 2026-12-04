#include <chrono>
#include <memory>
#include <string>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <csignal>
#include <filesystem>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/twist.hpp>

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/groot2_publisher.h>
#include <behaviortree_cpp/loggers/bt_file_logger_v2.h>

#include "trsa_lab3/utils.hpp"
#include "trsa_lab3/register_nodes.hpp"
#include "trsa_lab3/mission_context.hpp"

namespace fs = std::filesystem;
using namespace std::chrono_literals;

namespace
{

std::string timestamp_string()
{
  const auto t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm tm{};
  localtime_r(&t, &tm);
  std::ostringstream ss;
  ss << std::put_time(&tm, "%Y%m%d_%H%M%S");
  return ss.str();
}

void copy_if_exists(const fs::path & src, const fs::path & dst_dir)
{
  std::error_code ec;
  if (!src.empty() && fs::exists(src, ec)) {
    fs::copy_file(src, dst_dir / src.filename(), fs::copy_options::overwrite_existing, ec);
  }
}

const char * status_name(BT::NodeStatus s)
{
  switch (s) {
    case BT::NodeStatus::SUCCESS: return "SUCCESS";
    case BT::NodeStatus::FAILURE: return "FAILURE";
    case BT::NodeStatus::RUNNING: return "RUNNING";
    case BT::NodeStatus::IDLE: return "IDLE";
    default: return "UNKNOWN";
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions opts;
  opts.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("mission_runner", opts);

  auto param = [&](const std::string & name, auto def) {
    using T = decltype(def);
    if (!node->has_parameter(name)) {
      node->declare_parameter<T>(name, def);
    }
    return node->get_parameter(name).get_value<T>();
  };

  const std::string tree_file    = param("tree_file", std::string(""));
  const std::string jobs_file    = param("jobs_file", std::string(""));
  const std::string main_tree    = param("main_tree", std::string("TransportFourTables"));
  const std::string results_root = param("results_root", std::string("results"));
  const std::string run_name     = param("run_name", std::string(""));
  const double tick_rate_hz      = param("tick_rate_hz", 20.0);
  const double max_runtime_s     = param("max_runtime_s", 1800.0);
  const bool enable_groot        = param("enable_groot", true);
  const int groot_port           = param("groot_port", 1667);
  const double lift_up_m         = param("lift_up_m", 0.12);
  const double lift_down_m       = param("lift_down_m", 0.02);
  const std::string fp_empty     = param("footprint_empty", std::string(""));
  const std::string fp_loaded    = param("footprint_loaded", std::string(""));
  const double nav_timeout_s     = param("nav_timeout_s", 120.0);

  if (tree_file.empty() || !fs::exists(tree_file)) {
    RCLCPP_FATAL(node->get_logger(), "tree_file missing or not found: '%s'", tree_file.c_str());
    rclcpp::shutdown();
    return 2;
  }

  // Unique run directory per experiment
  const std::string run_id = run_name.empty() ? timestamp_string() : run_name + "_" + timestamp_string();
  const fs::path run_dir = fs::absolute(fs::path(results_root) / run_id);
  std::error_code ec;
  fs::create_directories(run_dir, ec);
  if (ec) {
    RCLCPP_FATAL(node->get_logger(), "cannot create run dir %s: %s",
      run_dir.c_str(), ec.message().c_str());
    rclcpp::shutdown();
    return 2;
  }
  copy_if_exists(tree_file, run_dir);
  copy_if_exists(jobs_file, run_dir);
  RCLCPP_INFO(node->get_logger(), "Run directory: %s", run_dir.c_str());

  // Wait for simulation time before using node->now()
  if (node->get_parameter_or("use_sim_time", false)) {
    RCLCPP_INFO(node->get_logger(), "Waiting for /clock ...");
    const auto wait_start = std::chrono::steady_clock::now();
    while (rclcpp::ok() && node->now().nanoseconds() == 0) {
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(50ms);
      if (std::chrono::steady_clock::now() - wait_start > 60s) {
        RCLCPP_FATAL(node->get_logger(), "No /clock received; is the simulator running?");
        rclcpp::shutdown();
        return 3;
      }
    }
  }

  auto ctx = std::make_shared<trsa_lab3::MissionContext>(node);
  ctx->run_dir = run_dir.string();
  auto cmd_vel_pub = node->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

  BT::BehaviorTreeFactory factory;
  trsa_lab3::register_all(factory, ctx);
  factory.registerBehaviorTreeFromFile(tree_file);

  // Root blackboard: configuration shared by every transfer
  auto bb = BT::Blackboard::create();
  bb->set("jobs_file", jobs_file);
  bb->set("run_dir", run_dir.string());
  bb->set("lift_up_m", lift_up_m);
  bb->set("lift_down_m", lift_down_m);
  bb->set("footprint_empty", fp_empty);
  bb->set("footprint_loaded", fp_loaded);
  bb->set("nav_timeout_s", nav_timeout_s);
  bb->set("failure_reason", std::string());
  bb->set("payload_state", std::string("empty"));
  // t1_pickup, z1a_drop, home_pose ... are written by the LoadJobs leaf

  BT::Tree tree;
  try {
    tree = factory.createTree(main_tree, bb);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "Failed to build tree '%s': %s", main_tree.c_str(), e.what());
    rclcpp::shutdown();
    return 4;
  }

  BT::FileLogger2 file_logger(tree, (run_dir / "bt_trace.btlog").string());
  std::unique_ptr<BT::Groot2Publisher> groot;
  if (enable_groot) {
    try {
      groot = std::make_unique<BT::Groot2Publisher>(tree, static_cast<unsigned>(groot_port));
    } catch (const std::exception & e) {
      RCLCPP_WARN(node->get_logger(), "Groot2 publisher disabled: %s", e.what());
    }
  }

  const auto t_start = node->now();
  const auto wall_start = std::chrono::steady_clock::now();
  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  std::string end_reason = "completed";

  RCLCPP_INFO(node->get_logger(), "Mission start (tree '%s')", main_tree.c_str());

  const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, tick_rate_hz));
  auto next_tick = std::chrono::steady_clock::now();

  while (rclcpp::ok() && status == BT::NodeStatus::RUNNING) {
    rclcpp::spin_some(node);
    status = tree.tickOnce();

    const double wall_elapsed =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count();
    if (status == BT::NodeStatus::RUNNING && wall_elapsed > max_runtime_s) {
      RCLCPP_ERROR(node->get_logger(), "Mission exceeded max_runtime_s=%.0f, aborting", max_runtime_s);
      end_reason = "max_runtime_exceeded";
      break;
    }
    next_tick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
    std::this_thread::sleep_until(next_tick);
  }

  if (!rclcpp::ok()) {
    end_reason = "interrupted";
  }

  // Halt so StatefulActionNodes cancel their Nav2 goals, then let the cancel go out
  if (status == BT::NodeStatus::RUNNING) {
    tree.haltTree();
    status = BT::NodeStatus::FAILURE;
    if (rclcpp::ok()) {
      const auto t0 = std::chrono::steady_clock::now();
      while (rclcpp::ok() && std::chrono::steady_clock::now() - t0 < 1s) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(20ms);
      }
    }
  }

  // Explicit zero command after any abort (Nav2 may still be streaming otherwise)
  if (status != BT::NodeStatus::SUCCESS && rclcpp::ok()) {
    cmd_vel_pub->publish(geometry_msgs::msg::Twist());
  }

  std::string failure_reason;
  if (!bb->get("failure_reason", failure_reason)) {
    failure_reason = "unknown";
  }
  const double sim_elapsed = (node->now() - t_start).seconds();

  {
    std::ofstream out(run_dir / "result.json");
    out << "{\n"
        << "  \"run_id\": \"" << run_id << "\",\n"
        << "  \"tree\": \"" << main_tree << "\",\n"
        << "  \"status\": \"" << status_name(status) << "\",\n"
        << "  \"end_reason\": \"" << end_reason << "\",\n"
        << "  \"failure_reason\": \"" << failure_reason << "\",\n"
        << "  \"sim_elapsed_s\": " << sim_elapsed << ",\n"
        << "  \"completed_ids\": [";
    {
      std::lock_guard<std::mutex> l(ctx->mtx);
      bool first = true;
      for (const auto & id : ctx->completed_ids) {
        out << (first ? "" : ", ") << "\"" << id << "\"";
        first = false;
      }
    }
    out << "]\n}\n";
  }

  RCLCPP_INFO(node->get_logger(), "Mission finished: %s (%s), %.1f s sim time",
    status_name(status), end_reason.c_str(), sim_elapsed);

  groot.reset();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return status == BT::NodeStatus::SUCCESS ? 0 : 1;
}