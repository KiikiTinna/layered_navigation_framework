/* right_side_layer.cpp
 * --------------------------------------------------------
 * Biases passing to the right side by painting a narrow halo of cost around
 * selected obstacle cells inside a fixed polygon ("fence"), relative to the
 * start->goal direction.
 *
 * Important design choice:
 * - The fence is static (does not move).
 * - Near the detected person (within person_exclusion_radius), this layer backs
 *   off (does not paint), so proximity/approach layers dominate close-range behavior.
 */

#include "right_side_layer/right_side_layer.h"

#include <pluginlib/class_list_macros.h>
#include <ros/console.h>

#include <algorithm>
#include <cmath>

PLUGINLIB_EXPORT_CLASS(right_side_layer::RightSideLayer, costmap_2d::Layer)

namespace right_side_layer
{

RightSideLayer::RightSideLayer() = default;

/* ------------------------------------------------ initialise ---------- */
void RightSideLayer::onInitialize()
{
  ros::NodeHandle nh("~/" + name_);
  current_ = enabled_ = true;

  // topics/frames
  nh.param<std::string>("pose_topic",   pose_topic_,   std::string("/amcl_pose"));
  nh.param<std::string>("goal_topic",   goal_topic_,   std::string("/goal_for_layers"));
  nh.param<std::string>("cancel_topic", cancel_topic_, std::string("/move_base/cancel"));
  nh.param<std::string>("result_topic", result_topic_, std::string("/move_base/result"));

  nh.param<std::string>("person_topic", person_topic_, std::string("/person_pose"));
  nh.param("person_exclusion_radius", person_exclusion_radius_, 1.5);

  nh.param<std::string>("fence_frame", fence_frame_, std::string("map"));

  // bias params
  nh.param("halo_cost",     halo_cost_,     60);
  nh.param("halo_radius",   halo_radius_,   0.70);
  nh.param("arc_half_deg",  arc_half_deg_,  12.0);
  nh.param("arc_step_m",    arc_step_m_,    0.05);
  nh.param("brush_d",       brush_d_,       0.30);
  nh.param("stripe_step",   stripe_step_,   0.05);

  // fence vertices (static)
  fence_.clear();
  geometry_msgs::Point p;

  double v1_x=0.0,v1_y=0.0,v2_x=0.0,v2_y=0.0,v3_x=0.0,v3_y=0.0,v4_x=0.0,v4_y=0.0;
  nh.param("v1_x", v1_x, 0.0); nh.param("v1_y", v1_y, 0.0);
  nh.param("v2_x", v2_x, 0.0); nh.param("v2_y", v2_y, 0.0);
  nh.param("v3_x", v3_x, 0.0); nh.param("v3_y", v3_y, 0.0);
  nh.param("v4_x", v4_x, 0.0); nh.param("v4_y", v4_y, 0.0);

  p.x=v1_x; p.y=v1_y; fence_.push_back(p);
  p.x=v2_x; p.y=v2_y; fence_.push_back(p);
  p.x=v3_x; p.y=v3_y; fence_.push_back(p);
  p.x=v4_x; p.y=v4_y; fence_.push_back(p);

  recomputeFenceMinMax();

  marker_pub_ = nh.advertise<visualization_msgs::Marker>("fence", 1, true);
  publishFenceMarker();

  // subs
  pose_sub_   = nh.subscribe(pose_topic_,   1, &RightSideLayer::poseCB,   this);
  goal_sub_   = nh.subscribe(goal_topic_,   1, &RightSideLayer::goalCB,   this);
  cancel_sub_ = nh.subscribe(cancel_topic_, 1, &RightSideLayer::cancelCB, this);
  result_sub_ = nh.subscribe(result_topic_, 1, &RightSideLayer::resultCB, this);

  person_sub_ = nh.subscribe(person_topic_, 1, &RightSideLayer::personCB, this);

  matchSize();

  ROS_INFO_STREAM("RightSideLayer: fence_frame=" << fence_frame_
                  << ", person_topic=" << person_topic_
                  << ", exclusion_radius=" << person_exclusion_radius_
                  << ", halo_cost=" << halo_cost_
                  << ", halo_radius=" << halo_radius_);
}

/* ------------------------------------------------ helpers ------------- */
void RightSideLayer::recomputeFenceMinMax()
{
  if (fence_.empty()) {
    fence_min_x_ = fence_max_x_ = 0.0;
    fence_min_y_ = fence_max_y_ = 0.0;
    return;
  }

  fence_min_x_ = fence_max_x_ = fence_[0].x;
  fence_min_y_ = fence_max_y_ = fence_[0].y;
  for (const auto& q : fence_) {
    fence_min_x_ = std::min(fence_min_x_, q.x);
    fence_max_x_ = std::max(fence_max_x_, q.x);
    fence_min_y_ = std::min(fence_min_y_, q.y);
    fence_max_y_ = std::max(fence_max_y_, q.y);
  }
}

void RightSideLayer::publishFenceMarker()
{
  if (fence_.size() < 3) return;

  visualization_msgs::Marker m;
  m.header.frame_id = fence_frame_;
  m.header.stamp = ros::Time::now();
  m.ns = "right_side_fence";
  m.id = 0;
  m.type = visualization_msgs::Marker::LINE_STRIP;
  m.action = visualization_msgs::Marker::ADD;

  m.scale.x = 0.05;
  m.color.r = 1.0;
  m.color.a = 1.0;

  for (const auto& q : fence_) m.points.push_back(q);
  m.points.push_back(fence_.front());

  marker_pub_.publish(m);
}

bool RightSideLayer::pointInside(double x, double y) const
{
  if (fence_.size() < 3) return false;

  bool c = false;
  for (size_t i=0, j=fence_.size()-1; i<fence_.size(); j=i++)
  {
    const auto& A = fence_[i];
    const auto& B = fence_[j];

    const bool inter = ((A.y > y) != (B.y > y)) &&
      (x < (B.x - A.x) * (y - A.y) / (B.y - A.y + 1e-9) + A.x);

    if (inter) c = !c;
  }
  return c;
}

/* ------------------------------------------------ bounds -------------- */
void RightSideLayer::updateBounds(double, double, double,
                                  double* min_x, double* min_y,
                                  double* max_x, double* max_y)
{
  if (!start_received_ || !goal_received_) return;
  if (fence_.size() < 3) return;

  const double pad = halo_radius_ + brush_d_;

  const auto& s = start_pose_.pose.pose.position;
  const auto& g = goal_pose_.pose.position;

  *min_x = std::min(*min_x, std::min(s.x, g.x) - pad);
  *min_y = std::min(*min_y, std::min(s.y, g.y) - pad);
  *max_x = std::max(*max_x, std::max(s.x, g.x) + pad);
  *max_y = std::max(*max_y, std::max(s.y, g.y) + pad);
}

/* ------------------------------------------------ updateCosts --------- */
void RightSideLayer::updateCosts(costmap_2d::Costmap2D& master,
                                 int min_i, int min_j, int max_i, int max_j)
{
  if (!start_received_ || !goal_received_) return;
  if (fence_.size() < 3) return;

  const auto& s = start_pose_.pose.pose.position;
  const auto& g = goal_pose_.pose.position;

  const double seg_len = std::hypot(g.x - s.x, g.y - s.y);
  if (seg_len < 1e-3) return;

  // tangent and left normal
  const double tx = (g.x - s.x) / seg_len;
  const double ty = (g.y - s.y) / seg_len;
  const double nx = -ty;
  const double ny = tx;

  const double arc_half_rad = arc_half_deg_ * M_PI / 180.0;
  const int brush = std::max(1, int(std::ceil(brush_d_ / master.getResolution())));

  for (int j = min_j; j <= max_j; ++j)
  {
    for (int i = min_i; i <= max_i; ++i)
    {
      if (master.getCost(i, j) != costmap_2d::LETHAL_OBSTACLE) continue;

      double ox, oy;
      master.mapToWorld(i, j, ox, oy);

      if (!pointInside(ox, oy)) continue;

      // (ox,oy) must be on LEFT side of start->goal line to bias passing on the right
      if ((ox - s.x) * ny - (oy - s.y) * nx < 0.0) continue;

      // Back off near person (person_ is in costmap global frame)
      if (person_ok_) {
        const double dxp = ox - person_.pose.position.x;
        const double dyp = oy - person_.pose.position.y;
        const double dp  = std::sqrt(dxp*dxp + dyp*dyp);
        if (dp < person_exclusion_radius_) continue;
      }

      const double dir = std::atan2(ny, nx);

      for (double a = dir - arc_half_rad; a <= dir + arc_half_rad;
           a += arc_step_m_ / std::max(1e-6, halo_radius_))
      {
        const double hx = ox + halo_radius_ * std::cos(a);
        const double hy = oy + halo_radius_ * std::sin(a);

        unsigned int mx, my;
        if (!master.worldToMap(hx, hy, mx, my)) continue;

        for (int dj = -brush; dj <= brush; ++dj)
        {
          for (int di = -brush; di <= brush; ++di)
          {
            if (di*di + dj*dj > brush*brush) continue;

            const int ci = int(mx) + di;
            const int cj = int(my) + dj;

            if (ci < 0 || cj < 0 ||
                ci >= int(master.getSizeInCellsX()) ||
                cj >= int(master.getSizeInCellsY())) {
              continue;
            }

            unsigned char& cell =
              master.getCharMap()[cj * master.getSizeInCellsX() + ci];

            if (cell < costmap_2d::LETHAL_OBSTACLE &&
                cell < static_cast<unsigned char>(halo_cost_)) {
              cell = static_cast<unsigned char>(std::min(253, halo_cost_));
            }
          }
        }
      }
    }
  }
}

/* ------------------------------------------------ ROS callbacks ------- */
void RightSideLayer::poseCB(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& m)
{
  if (!start_received_) {
    start_pose_ = *m;
    start_received_ = true;
  }
}

void RightSideLayer::goalCB(const geometry_msgs::PoseStamped::ConstPtr& m)
{
  goal_pose_ = *m;
  goal_received_ = true;
}

void RightSideLayer::cancelCB(const actionlib_msgs::GoalIDConstPtr&)
{
  goal_received_ = false;
}

void RightSideLayer::resultCB(const move_base_msgs::MoveBaseActionResult::ConstPtr& msg)
{
  if (msg->status.status == actionlib_msgs::GoalStatus::SUCCEEDED) {
    goal_received_ = false;
  }
}

/* person pose (transform into global costmap frame like in ApproachRingLayer) */
void RightSideLayer::personCB(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
  geometry_msgs::PoseStamped tf_pose;
  try
  {
    tf_buffer_.transform(*msg, tf_pose,
                         layered_costmap_->getGlobalFrameID(),
                         ros::Duration(0.0));
  }
  catch (tf2::TransformException& ex)
  {
    ROS_WARN_THROTTLE(1.0, "RightSideLayer TF: %s", ex.what());
    return;
  }

  person_ = tf_pose;
  person_ok_ = true;
}

}  // namespace right_side_layer

