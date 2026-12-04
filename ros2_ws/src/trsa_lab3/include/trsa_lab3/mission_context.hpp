#pragma once

#include <map>
#include <set>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/float64.hpp>

#include <nav_msgs/msg/odometry.hpp>

#include <tf2_msgs/msg/tf_message.hpp>

#include <sensor_msgs/msg/joint_state.hpp>

#include <geometry_msgs/msg/polygon.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>

namespace trsa_lab3 {

enum class SlotState { Free, Reserved, Occupied };

struct Job {
  std::string table_id, slot_id, zone, gz_model;
  geometry_msgs::msg::PoseStamped pickup, dropoff, exit;
};

struct TablePose {
  double x{0}, y{0}, z{0};
  rclcpp::Time stamp;
};

class MissionContext {
  public:
    explicit MissionContext(rclcpp::Node::SharedPtr n);

    rclcpp::Node::SharedPtr node;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr lift_pub;
    rclcpp::Publisher<geometry_msgs::msg::Polygon>::SharedPtr local_fp_pub, global_fp_pub;

    std::string run_dir;
    std::string footprint_empty, footprint_loaded;

    std::mutex mtx;  // guards the mission state below
    std::vector<Job> jobs;
    std::map<std::string, SlotState> slot_states;
    std::set<std::string> completed_ids;
    std::map<std::string, TablePose> table_ref;  // pose snapshots before pickup
    std::string payload{"empty"};
    std::string current_table, current_slot;

    const Job * find_job(const std::string & table_id) const;

    bool lift_position(double & pos, double & age_s);
    bool base_speed(double & lin, double & ang, double & age_s);
    bool published_footprint(bool local, geometry_msgs::msg::Polygon & p, double & age_s);
    bool table_pose(const std::string & model, TablePose & out, double & age_s);

    void log_event(const std::string & type, const std::string & detail = "");

  private:
    std::mutex fb_mtx_;  // guards feedback below
    bool have_lift_{false}, have_odom_{false}, have_lfp_{false}, have_gfp_{false};
    double lift_pos_{0}, lin_{0}, ang_{0};
    rclcpp::Time lift_stamp_, odom_stamp_, lfp_stamp_, gfp_stamp_;
    geometry_msgs::msg::Polygon lfp_, gfp_;
    std::map<std::string, TablePose> poses_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr lfp_sub_, gfp_sub_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  };

}  // namespace trsa_lab3