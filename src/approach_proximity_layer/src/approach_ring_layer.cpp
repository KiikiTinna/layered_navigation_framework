#include "approach_proximity_layer/approach_ring_layer.h"

#include <pluginlib/class_list_macros.h>

#include <algorithm>
#include <cmath>

PLUGINLIB_EXPORT_CLASS(approach_proximity_layer::ApproachRingLayer,
                       costmap_2d::Layer)

namespace approach_proximity_layer
{

ApproachRingLayer::ApproachRingLayer() = default;

/* ── init ─────────────────────────────────────────────────────────────── */
void ApproachRingLayer::onInitialize()
{
  ros::NodeHandle nh("~/" + name_);
  current_ = enabled_ = true;

  nh.param("amplitude_inner",  amp_in_,  200.0);
  nh.param("sigma_inner",      sigma_in_, 0.40);
  nh.param("cutoff",           cutoff_,  3.0);
  nh.param("ring_width",       ring_w_,  0.75);
  nh.param("amplitude_outer",  amp_out_, 253.0);
  nh.param("cone_deg",         cone_deg_, 90.0);

  // topic as parameter (not hardcoded)
  nh.param<std::string>("person_topic", person_topic_, std::string("/person_pose"));

  cone_half_rad_ = (cone_deg_ * M_PI / 180.0) / 2.0;

  sub_ = nh.subscribe(person_topic_, 1,
                      &ApproachRingLayer::personCB, this);

  ROS_INFO_STREAM("ApproachRingLayer subscribing to " << person_topic_);
}

/* ── callback ─────────────────────────────────────────────────────────── */
void ApproachRingLayer::personCB(const geometry_msgs::PoseStamped::ConstPtr& msg)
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
    ROS_WARN_THROTTLE(1.0, "ApproachRingLayer TF: %s", ex.what());
    return;
  }

  person_ = tf_pose;
  person_ok_ = true;
  current_ = false;
}

/* ── bounds ───────────────────────────────────────────────────────────── */
void ApproachRingLayer::updateBounds(double, double, double,
                                     double* min_x, double* min_y,
                                     double* max_x, double* max_y)
{
  if (!enabled_ || !person_ok_) return;

  const double R2 = cutoff_ * sigma_in_ + ring_w_;

  *min_x = std::min(*min_x, person_.pose.position.x - R2);
  *min_y = std::min(*min_y, person_.pose.position.y - R2);
  *max_x = std::max(*max_x, person_.pose.position.x + R2);
  *max_y = std::max(*max_y, person_.pose.position.y + R2);
}

/* ── costs ────────────────────────────────────────────────────────────── */
void ApproachRingLayer::updateCosts(costmap_2d::Costmap2D& master,
                                    int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_ || !person_ok_) return;

  const double px = person_.pose.position.x;
  const double py = person_.pose.position.y;
  const double yaw = tf2::getYaw(person_.pose.orientation);

  const double R1 = cutoff_ * sigma_in_;
  const double R2 = R1 + ring_w_;
  const double R1sq = R1 * R1;
  const double R2sq = R2 * R2;
  const double two_sig_sq = 2.0 * sigma_in_ * sigma_in_;

  for (int j = min_j; j < max_j; ++j)
  {
    for (int i = min_i; i < max_i; ++i)
    {
      double wx, wy;
      master.mapToWorld(i, j, wx, wy);

      const double dx = wx - px;
      const double dy = wy - py;
      const double d2 = dx * dx + dy * dy;

      /* inner Gaussian --------------------------------------------------- */
      if (d2 <= R1sq)
      {
        const double add = amp_in_ * std::exp(-d2 / two_sig_sq);
        if (add < 1.0) continue;

        const unsigned char old = master.getCost(i, j);
        master.setCost(i, j,
          std::min<unsigned char>(254, old + static_cast<int>(add)));
        continue;
      }

      /* outer ring ------------------------------------------------------- */
      if (d2 <= R2sq)
      {
        double ang = std::atan2(dy, dx) - yaw;
        ang = std::atan2(std::sin(ang), std::cos(ang));

        // front cone stays free (allows frontal approach)
        if (std::abs(ang) <= cone_half_rad_) continue;

        const unsigned char old = master.getCost(i, j);
        master.setCost(i, j,
          std::min<unsigned char>(254, old + static_cast<int>(amp_out_)));
      }
    }
  }

  current_ = true;
}

}  // namespace approach_proximity_layer



