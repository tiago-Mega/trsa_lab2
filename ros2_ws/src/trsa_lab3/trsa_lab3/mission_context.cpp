#include <cmath>
#include <fstream>
#include <iomanip>
#include <algorithm>

#include "trsa_lab3/utils.hpp"
#include "trsa_lab3/mission_context.hpp"

namespace trsa_lab3 {
  namespace {
    template<class T>
    T param(const rclcpp::Node::SharedPtr & n, const std::string & k, const T & d)
    {
      if (!n->has_parameter(k)) {n->declare_parameter<T>(k, d);}
      return n->get_parameter(k).get_value<T>();
    }
  }  // namespace

  MissionContext::MissionContext(rclcpp::Node::SharedPtr n)
  : node(n), lift_stamp_(n->now()), odom_stamp_(n->now()),
    lfp_stamp_(n->now()), gfp_stamp_(n->now())
  {
    footprint_empty = param<std::string>(node, "footprint_empty", "");
    footprint_loaded = param<std::string>(node, "footprint_loaded", "");
    const auto table_topic = param<std::string>(
      node, "table_pose_topic", "/world/amazon_warehouse/pose/info");

    lift_pub = node->create_publisher<std_msgs::msg::Float64>("/lift/command", 10);
    local_fp_pub = node->create_publisher<geometry_msgs::msg::Polygon>("/local_costmap/footprint", 10);
    global_fp_pub = node->create_publisher<geometry_msgs::msg::Polygon>("/global_costmap/footprint", 10);

    js_sub_ = node->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::SharedPtr m) {
        auto it = std::find(m->name.begin(), m->name.end(), "lift_joint");
        if (it == m->name.end()) {return;}
        const size_t i = std::distance(m->name.begin(), it);
        if (i >= m->position.size()) {return;}
        std::lock_guard<std::mutex> l(fb_mtx_);
        lift_pos_ = m->position[i]; lift_stamp_ = node->now(); have_lift_ = true;
      });

    odom_sub_ = node->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::SharedPtr m) {
        std::lock_guard<std::mutex> l(fb_mtx_);
        lin_ = std::hypot(m->twist.twist.linear.x, m->twist.twist.linear.y);
        ang_ = std::fabs(m->twist.twist.angular.z);
        odom_stamp_ = node->now(); have_odom_ = true;
      });

    lfp_sub_ = node->create_subscription<geometry_msgs::msg::PolygonStamped>(
      "/local_costmap/published_footprint", 10,
      [this](geometry_msgs::msg::PolygonStamped::SharedPtr m) {
        std::lock_guard<std::mutex> l(fb_mtx_);
        lfp_ = m->polygon; lfp_stamp_ = node->now(); have_lfp_ = true;
      });
    gfp_sub_ = node->create_subscription<geometry_msgs::msg::PolygonStamped>(
      "/global_costmap/published_footprint", 10,
      [this](geometry_msgs::msg::PolygonStamped::SharedPtr m) {
        std::lock_guard<std::mutex> l(fb_mtx_);
        gfp_ = m->polygon; gfp_stamp_ = node->now(); have_gfp_ = true;
      });

    if (!table_topic.empty()) {
      tf_sub_ = node->create_subscription<tf2_msgs::msg::TFMessage>(
        table_topic, rclcpp::SensorDataQoS(),
        [this](tf2_msgs::msg::TFMessage::SharedPtr m) {
          std::lock_guard<std::mutex> l(fb_mtx_);
          const auto now = node->now();
          for (const auto & t : m->transforms) {
            TablePose tp;
            tp.x = t.transform.translation.x;
            tp.y = t.transform.translation.y;
            tp.z = t.transform.translation.z;
            tp.stamp = now;
            poses_[t.child_frame_id] = tp;
          }
        });
    }
  }

  const Job * MissionContext::find_job(const std::string & id) const
  {
    for (const auto & j : jobs) {if (j.table_id == id) {return &j;}}
    return nullptr;
  }

  bool MissionContext::lift_position(double & pos, double & age)
  {
    std::lock_guard<std::mutex> l(fb_mtx_);
    pos = lift_pos_; age = (node->now() - lift_stamp_).seconds();
    return have_lift_;
  }

  bool MissionContext::base_speed(double & lin, double & ang, double & age)
  {
    std::lock_guard<std::mutex> l(fb_mtx_);
    lin = lin_; ang = ang_; age = (node->now() - odom_stamp_).seconds();
    return have_odom_;
  }

  bool MissionContext::published_footprint( bool local, geometry_msgs::msg::Polygon & p, double & age)
  {
    std::lock_guard<std::mutex> l(fb_mtx_);
    p = local ? lfp_ : gfp_;
    age = (node->now() - (local ? lfp_stamp_ : gfp_stamp_)).seconds();
    return local ? have_lfp_ : have_gfp_;
  }

  bool MissionContext::table_pose(const std::string & model, TablePose & out, double & age)
  {
    std::lock_guard<std::mutex> l(fb_mtx_);
    for (const auto & kv : poses_) {
      const std::string & k = kv.first;
      const bool exact = (k == model);
      const bool suffix = k.size() > model.size() &&
        k.compare(k.size() - model.size(), model.size(), model) == 0 &&
        k[k.size() - model.size() - 1] == '/';
      if (exact || suffix) {
        out = kv.second; age = (node->now() - out.stamp).seconds();
        return true;
      }
    }
    return false;
  }

  void MissionContext::log_event(const std::string & type, const std::string & detail)
  {
    RCLCPP_INFO(node->get_logger(), "[%s/%s] %s %s", current_table.c_str(),
      current_slot.c_str(), type.c_str(), detail.c_str());
    if (run_dir.empty()) {return;}
    std::ofstream f(run_dir + "/events.jsonl", std::ios::app);
    f << "{\"t\":" << std::fixed << std::setprecision(3) << node->now().seconds()
      << ",\"table\":\"" << current_table << "\",\"slot\":\"" << current_slot
      << "\",\"event\":\"" << json_escape(type) << "\",\"detail\":\""
      << json_escape(detail) << "\"}\n";
  }

}  // namespace trsa_lab3