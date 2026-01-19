#pragma once

#include <ros/ros.h>
#include <costmap_2d/costmap_layer.h>
#include <geometry_msgs/PoseStamped.h>

#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/utils.h>

#include <cmath>
#include <string>

namespace approach_proximity_layer
{

/**
 * @brief Costmap layer that shapes approach behavior around a detected person.
 *
 * Behavior:
 *  - Inner region: symmetric Gaussian cost around the person (proximity penalty).
 *  - Outer region: constant-cost ring, except for a front-facing cone kept free
 *    (to allow the robot to approach from the front / within the person's FOV).
 *
 * Input:
 *  - Subscribes to a person pose topic (geometry_msgs/PoseStamped), which is
 *    transformed into the global costmap frame via tf2.
 */
class ApproachRingLayer : public costmap_2d::CostmapLayer
{
public:
  ApproachRingLayer();

  void onInitialize() override;

  void updateBounds(double robot_x, double robot_y, double robot_yaw,
                    double* min_x, double* min_y,
                    double* max_x, double* max_y) override;

  void updateCosts(costmap_2d::Costmap2D& master,
                   int min_i, int min_j, int max_i, int max_j) override;

private:
  void personCB(const geometry_msgs::PoseStamped::ConstPtr& msg);

  /* TF ------------------------------------------------------------------ */
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_{tf_buffer_};

  /* Parameters (ROS ~/<layer_name>/...) ---------------------------------
   *
   * person_topic (string):
   *   Topic providing the detected person pose as geometry_msgs/PoseStamped.
   *   The pose will be transformed to the layered costmap's global frame.
   *
   * amplitude_inner (double):
   *   Peak cost added at the person position for the inner Gaussian.
   *   Larger values make the robot keep more distance.
   *
   * sigma_inner (double) [meters]:
   *   Standard deviation of the inner Gaussian (spread/steepness).
   *   Larger values create a wider, smoother proximity field.
   *
   * cutoff (double):
   *   Defines the effective Gaussian radius as R1 = cutoff * sigma_inner.
   *   Outside R1, the Gaussian is not applied.
   *
   * ring_width (double) [meters]:
   *   Width of the outer ring region beyond the Gaussian radius.
   *   The ring spans from R1 to R2 = R1 + ring_width.
   *
   * amplitude_outer (double):
   *   Constant cost added within the outer ring (except in the front cone).
   *   This encourages approaching only through the front cone opening.
   *
   * cone_deg (double) [degrees]:
   *   Full angular width of the front-facing cone that is kept free of the
   *   outer ring cost. Example: 90 deg means +/-45 deg around the person's yaw.
   */
   
  std::string person_topic_{"/person_pose"};

  double amp_in_{200.0};        ///< amplitude_inner
  double sigma_in_{0.40};       ///< sigma_inner (m)
  double cutoff_{3.0};          ///< cutoff multiplier (R1 = cutoff*sigma)
  double ring_w_{0.75};         ///< ring_width (m)
  double amp_out_{253.0};       ///< amplitude_outer
  double cone_deg_{90.0};       ///< cone_deg (full cone width)

  double cone_half_rad_{M_PI/4}; ///< cached half cone angle (radians)

  /* State --------------------------------------------------------------- */
  geometry_msgs::PoseStamped person_;
  bool person_ok_{false};

  ros::Subscriber sub_;
};

}  // namespace approach_proximity_layer

