#pragma once

#include <ros/ros.h>
#include <costmap_2d/layer.h>
#include <costmap_2d/costmap2d.h>

#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Point.h>

#include <actionlib_msgs/GoalID.h>
#include <move_base_msgs/MoveBaseActionResult.h>
#include <visualization_msgs/Marker.h>

#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <string>
#include <vector>

namespace right_side_layer
{

class RightSideLayer : public costmap_2d::Layer
{
public:
  RightSideLayer();

  void onInitialize() override;
  void updateBounds(double robot_x, double robot_y, double robot_yaw,
                    double* min_x, double* min_y,
                    double* max_x, double* max_y) override;
  void updateCosts(costmap_2d::Costmap2D& master,
                   int min_i, int min_j, int max_i, int max_j) override;

private:
  /* callbacks ----------------------------------------------------------- */
  void poseCB(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg);
  void goalCB(const geometry_msgs::PoseStamped::ConstPtr& msg);
  void cancelCB(const actionlib_msgs::GoalIDConstPtr& msg);
  void resultCB(const move_base_msgs::MoveBaseActionResult::ConstPtr& msg);
  void personCB(const geometry_msgs::PoseStamped::ConstPtr& msg);

  /* helpers ------------------------------------------------------------- */
  bool pointInside(double x, double y) const;
  void recomputeFenceMinMax();
  void publishFenceMarker();

  /* parameters ---------------------------------------------------------- */
  std::string fence_frame_{"map"};

  std::string pose_topic_{"/amcl_pose"};
  std::string goal_topic_{"/goal_for_layers"};
  std::string cancel_topic_{"/move_base/cancel"};
  std::string result_topic_{"/move_base/result"};

  std::string person_topic_{"/person_pose"};
  double person_exclusion_radius_{1.5};

  // Bias shape/strength (YAML-configurable)
  int halo_cost_{60};
  double halo_radius_{0.70};
  double arc_half_deg_{12.0};
  double arc_step_m_{0.05};
  double brush_d_{0.30};

  // legacy param kept if you want it, but not required
  double stripe_step_{0.05};

  /* fence polygon (static) --------------------------------------------- */
  std::vector<geometry_msgs::Point> fence_;
  double fence_min_x_{0.0}, fence_max_x_{0.0};
  double fence_min_y_{0.0}, fence_max_y_{0.0};

  /* state --------------------------------------------------------------- */
  geometry_msgs::PoseWithCovarianceStamped start_pose_;
  geometry_msgs::PoseStamped goal_pose_;
  bool start_received_{false};
  bool goal_received_{false};

  // Person pose transformed into costmap global frame
  geometry_msgs::PoseStamped person_;
  bool person_ok_{false};

  // TF for transforming person pose
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_{tf_buffer_};

  /* ROS I/O ------------------------------------------------------------- */
  ros::Subscriber pose_sub_, goal_sub_, cancel_sub_, result_sub_, person_sub_;
  ros::Publisher marker_pub_;
};

}  // namespace right_side_layer

