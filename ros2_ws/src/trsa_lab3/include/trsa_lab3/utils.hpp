#pragma once

#include <cmath>
#include <string>
#include <sstream>
#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/point32.hpp>
#include <geometry_msgs/msg/polygon.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

namespace trsa_lab3 {

inline geometry_msgs::msg::PoseStamped make_pose(
  double x, double y, double yaw, const std::string & frame)
{
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = frame;
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.z = std::sin(yaw / 2.0);
  p.pose.orientation.w = std::cos(yaw / 2.0);
  return p;
}

// "[[x,y],[x,y],...]" -> Polygon
inline geometry_msgs::msg::Polygon parse_footprint(const std::string & s)
{
  geometry_msgs::msg::Polygon poly;
  std::string t;
  for (char c : s) {t += (c == '[' || c == ']' || c == ',') ? ' ' : c;}
  std::istringstream is(t);
  double x, y;
  while (is >> x >> y) {
    geometry_msgs::msg::Point32 p;
    p.x = x; p.y = y;
    poly.points.push_back(p);
  }
  return poly;
}

inline bool bbox(const geometry_msgs::msg::Polygon & p,
  double & x0, double & x1, double & y0, double & y1)
{
  if (p.points.empty()) {return false;}
  x0 = x1 = p.points[0].x;
  y0 = y1 = p.points[0].y;
  for (const auto & q : p.points) {
    x0 = std::min<double>(x0, q.x); x1 = std::max<double>(x1, q.x);
    y0 = std::min<double>(y0, q.y); y1 = std::max<double>(y1, q.y);
  }
  return true;
}

inline std::string json_escape(const std::string & s)
{
  std::string o;
  for (char c : s) {
    if (c == '"' || c == '\\') {o += '\\';}
    o += (c == '\n') ? ' ' : c;
  }
  return o;
}

// Writes the reason to the node's blackboard (no output port needed in the XML)
inline void set_failure(const BT::Blackboard::Ptr & bb, const std::string & msg)
{
  if (bb) {bb->set<std::string>("failure_reason", msg);}
}


inline void set_failure(const BT::TreeNode & node, const std::string & msg)
{
  set_failure(node.config().blackboard, msg);
}

}  // namespace trsa_lab3