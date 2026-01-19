#!/usr/bin/env python3
"""
Multi-Path Global Planner Tester for Social Navigation
Tests multiple start/goal positions without moving the robot
Provides visualization in RViz
"""

import rospy
import csv
import json
import argparse
from datetime import datetime
from nav_msgs.srv import GetPlan, GetPlanRequest
from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
import math
import os


class GlobalPlannerTester:
    def __init__(self):
        rospy.init_node('global_planner_tester', anonymous=True)
        
        # Wait for the planning service
        rospy.loginfo("Waiting for /move_base/make_plan service...")
        rospy.wait_for_service('/move_base/make_plan', timeout=30.0)
        self.make_plan_service = rospy.ServiceProxy('/move_base/make_plan', GetPlan)
        rospy.loginfo("Planning service is ready!")
        
        # Publishers for visualization
        self.path_pub = rospy.Publisher('/test_paths', Path, queue_size=10, latch=True)
        self.marker_pub = rospy.Publisher('/visualized_markers', MarkerArray, queue_size=10, latch=True)
        
        # Publisher for custom RightSideLayer
        self.goal_for_layers_pub = rospy.Publisher('/goal_for_layers', PoseStamped, queue_size=10)
        
        # Storage for results
        self.test_results = []
        
        # Results directory
        self.results_dir = rospy.get_param('~results_dir', 
            os.path.join(os.path.expanduser('~'), 'planner_test_results'))
        os.makedirs(self.results_dir, exist_ok=True)
        rospy.loginfo(f"Results will be saved to: {self.results_dir}")
    
    def create_pose_stamped(self, x, y, theta=0.0):
        """Create a PoseStamped message"""
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = rospy.Time.now()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        
        # Convert theta to quaternion
        pose.pose.orientation.z = math.sin(theta / 2.0)
        pose.pose.orientation.w = math.cos(theta / 2.0)
        
        return pose
    
    def calculate_path_length(self, path):
        """Calculate total path length in meters"""
        if not path.poses or len(path.poses) < 2:
            return 0.0
        
        length = 0.0
        for i in range(len(path.poses) - 1):
            p1 = path.poses[i].pose.position
            p2 = path.poses[i + 1].pose.position
            dx = p2.x - p1.x
            dy = p2.y - p1.y
            length += math.sqrt(dx*dx + dy*dy)
        
        return length
    
    def test_single_path(self, test_id, start_x, start_y, goal_x, goal_y, 
                         start_theta=0.0, goal_theta=0.0):
        """Test a single path from start to goal"""
        rospy.loginfo(f"\n{'='*60}")
        rospy.loginfo(f"Test #{test_id}: ({start_x:.2f}, {start_y:.2f}) -> ({goal_x:.2f}, {goal_y:.2f})")
        rospy.loginfo(f"{'='*60}")
        
        # Create start and goal poses
        start_pose = self.create_pose_stamped(start_x, start_y, start_theta)
        goal_pose = self.create_pose_stamped(goal_x, goal_y, goal_theta)
        
        # Publish goal to custom layer (RightSideLayer needs this)
        self.goal_for_layers_pub.publish(goal_pose)
        rospy.sleep(0.1)  # Give layer time to receive the goal
        
        # Create service request
        req = GetPlanRequest()
        req.start = start_pose
        req.goal = goal_pose
        req.tolerance = 0.0
        
        try:
            # Call the planning service
            start_time = rospy.Time.now()
            resp = self.make_plan_service(req)
            planning_time = (rospy.Time.now() - start_time).to_sec()
            
            if resp.plan and len(resp.plan.poses) > 0:
                # Success - calculate metrics
                path_length = self.calculate_path_length(resp.plan)
                num_waypoints = len(resp.plan.poses)
                
                result = {
                    'test_id': test_id,
                    'start_x': start_x,
                    'start_y': start_y,
                    'goal_x': goal_x,
                    'goal_y': goal_y,
                    'success': True,
                    'num_waypoints': num_waypoints,
                    'path_length_m': round(path_length, 3),
                    'planning_time_s': round(planning_time, 4),
                    'avg_waypoint_dist': round(path_length / max(num_waypoints - 1, 1), 3)
                }
                
                rospy.loginfo(f"✓ SUCCESS!")
                rospy.loginfo(f"  - Waypoints: {num_waypoints}")
                rospy.loginfo(f"  - Path Length: {path_length:.3f} m")
                rospy.loginfo(f"  - Planning Time: {planning_time:.4f} s")
                
                # Visualize this path
                self.visualize_path(test_id, start_pose, goal_pose, resp.plan)
                
            else:
                # Failed to find path
                result = {
                    'test_id': test_id,
                    'start_x': start_x,
                    'start_y': start_y,
                    'goal_x': goal_x,
                    'goal_y': goal_y,
                    'success': False,
                    'num_waypoints': 0,
                    'path_length_m': 0,
                    'planning_time_s': round(planning_time, 4),
                    'avg_waypoint_dist': 0
                }
                
                rospy.logwarn(f"✗ FAILED - No path found")
                
        except rospy.ServiceException as e:
            rospy.logerr(f"✗ FAILED - Service call failed: {e}")
            result = {
                'test_id': test_id,
                'start_x': start_x,
                'start_y': start_y,
                'goal_x': goal_x,
                'goal_y': goal_y,
                'success': False,
                'num_waypoints': 0,
                'path_length_m': 0,
                'planning_time_s': 0,
                'avg_waypoint_dist': 0
            }
        
        self.test_results.append(result)
        return result
    
    def visualize_path(self, test_id, start_pose, goal_pose, path):
        """Create visualization markers for start, goal, and path"""
        markers = MarkerArray()
        
        # Publish the path
        self.path_pub.publish(path)
        
        # Start marker (green sphere)
        start_marker = Marker()
        start_marker.header = start_pose.header
        start_marker.ns = "start_goals"
        start_marker.id = test_id * 10
        start_marker.type = Marker.SPHERE
        start_marker.action = Marker.ADD
        start_marker.pose = start_pose.pose
        start_marker.scale.x = start_marker.scale.y = start_marker.scale.z = 0.3
        start_marker.color = ColorRGBA(0.0, 1.0, 0.0, 0.8)  # Green
        start_marker.lifetime = rospy.Duration(0)  # Forever
        markers.markers.append(start_marker)
        
        # Goal marker (red sphere)
        goal_marker = Marker()
        goal_marker.header = goal_pose.header
        goal_marker.ns = "start_goals"
        goal_marker.id = test_id * 10 + 1
        goal_marker.type = Marker.SPHERE
        goal_marker.action = Marker.ADD
        goal_marker.pose = goal_pose.pose
        goal_marker.scale.x = goal_marker.scale.y = goal_marker.scale.z = 0.3
        goal_marker.color = ColorRGBA(1.0, 0.0, 0.0, 0.8)  # Red
        goal_marker.lifetime = rospy.Duration(0)
        markers.markers.append(goal_marker)
        
        # Path as line strip (blue)
        path_marker = Marker()
        path_marker.header = path.header
        path_marker.ns = "paths"
        path_marker.id = test_id * 10 + 2
        path_marker.type = Marker.LINE_STRIP
        path_marker.action = Marker.ADD
        path_marker.scale.x = 0.05  # Line width
        path_marker.color = ColorRGBA(0.0, 0.5, 1.0, 0.8)  # Blue
        path_marker.lifetime = rospy.Duration(0)
        
        for pose in path.poses:
            path_marker.points.append(pose.pose.position)
        
        markers.markers.append(path_marker)
        
        # Label with test ID
        label_marker = Marker()
        label_marker.header = start_pose.header
        label_marker.ns = "labels"
        label_marker.id = test_id * 10 + 3
        label_marker.type = Marker.TEXT_VIEW_FACING
        label_marker.action = Marker.ADD
        label_marker.pose.position.x = start_pose.pose.position.x
        label_marker.pose.position.y = start_pose.pose.position.y
        label_marker.pose.position.z = 0.5
        label_marker.scale.z = 0.3  # Text height
        label_marker.color = ColorRGBA(1.0, 1.0, 1.0, 1.0)  # White
        label_marker.text = f"Test {test_id}"
        label_marker.lifetime = rospy.Duration(0)
        markers.markers.append(label_marker)
        
        # Publish all markers
        self.marker_pub.publish(markers)
    
    def run_test_suite(self, test_cases):
        """Run a series of path tests"""
        rospy.loginfo(f"\n{'#'*60}")
        rospy.loginfo(f"Starting Test Suite with {len(test_cases)} test cases")
        rospy.loginfo(f"{'#'*60}\n")
        
        for i, test_case in enumerate(test_cases, start=1):
            if len(test_case) == 4:
                # (start_x, start_y, goal_x, goal_y)
                self.test_single_path(i, *test_case)
            elif len(test_case) == 6:
                # (start_x, start_y, goal_x, goal_y, start_theta, goal_theta)
                self.test_single_path(i, *test_case)
            
            rospy.sleep(0.5)  # Small delay between tests
        
        # Print summary
        self.print_summary()
        
        return self.test_results
    
    def print_summary(self):
        """Print summary of all tests"""
        successful = sum(1 for r in self.test_results if r['success'])
        total = len(self.test_results)
        
        rospy.loginfo(f"\n{'='*60}")
        rospy.loginfo(f"TEST SUITE SUMMARY")
        rospy.loginfo(f"{'='*60}")
        rospy.loginfo(f"Total Tests: {total}")
        rospy.loginfo(f"Successful: {successful} ({100*successful/total:.1f}%)")
        rospy.loginfo(f"Failed: {total - successful}")
        
        if successful > 0:
            avg_length = sum(r['path_length_m'] for r in self.test_results if r['success']) / successful
            avg_time = sum(r['planning_time_s'] for r in self.test_results if r['success']) / successful
            avg_waypoints = sum(r['num_waypoints'] for r in self.test_results if r['success']) / successful
            
            rospy.loginfo(f"\nAverage Metrics (successful paths):")
            rospy.loginfo(f"  - Path Length: {avg_length:.3f} m")
            rospy.loginfo(f"  - Planning Time: {avg_time:.4f} s")
            rospy.loginfo(f"  - Waypoints: {avg_waypoints:.1f}")
        rospy.loginfo(f"{'='*60}\n")
    
    def save_results_csv(self, filename=None):
        """Save results to CSV file"""
        if filename is None:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = os.path.join(self.results_dir, f"planner_test_results_{timestamp}.csv")
        
        if not self.test_results:
            rospy.logwarn("No results to save!")
            return
        
        with open(filename, 'w', newline='') as f:
            fieldnames = self.test_results[0].keys()
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(self.test_results)
        
        rospy.loginfo(f"Results saved to: {filename}")
        return filename
    
    def save_results_json(self, filename=None):
        """Save results to JSON file"""
        if filename is None:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = os.path.join(self.results_dir, f"planner_test_results_{timestamp}.json")
        
        if not self.test_results:
            rospy.logwarn("No results to save!")
            return
        
        with open(filename, 'w') as f:
            json.dump({
                'timestamp': datetime.now().isoformat(),
                'total_tests': len(self.test_results),
                'successful_tests': sum(1 for r in self.test_results if r['success']),
                'results': self.test_results
            }, f, indent=2)
        
        rospy.loginfo(f"Results saved to: {filename}")
        return filename


def main():
    # Parse command-line arguments
    parser = argparse.ArgumentParser(description='Test social navigation path planner')
    parser.add_argument('--person-x', type=float, default=-5.0,
                        help='Person X position (default: -5.0)')
    parser.add_argument('--person-y', type=float, default=3.3,
                        help='Person Y position (default: 3.3)')
    parser.add_argument('--person-yaw', type=float, default=0.0,
                        help='Person orientation in radians (default: 0.0)')
    parser.add_argument('--experiment-name', type=str, default='',
                        help='Name for this experiment (used in filenames)')
    
    # Parse args (but don't let argparse see ROS args)
    import sys
    args, unknown = parser.parse_known_args()
    
    try:
        tester = GlobalPlannerTester()
        
        # Update results directory with experiment name if provided
        if args.experiment_name:
            tester.results_dir = os.path.join(tester.results_dir, args.experiment_name)
            os.makedirs(tester.results_dir, exist_ok=True)
            rospy.loginfo(f"Experiment name: {args.experiment_name}")
        
        rospy.loginfo(f"Testing with person at ({args.person_x:.2f}, {args.person_y:.2f}), yaw={args.person_yaw:.2f} rad")
        
        # Wait a moment for person pose to be published
        rospy.sleep(1.0)
        
        # Verify person pose
        try:
            person_msg = rospy.wait_for_message('/person_pose', PoseStamped, timeout=3.0)
            rospy.loginfo(f"Person pose received: ({person_msg.pose.position.x:.2f}, {person_msg.pose.position.y:.2f})")
        except rospy.ROSException:
            rospy.logwarn("Could not verify person pose!")
        
        # ================================================================
        # DEFINE YOUR TEST CASES HERE
        # Format: (start_x, start_y, goal_x, goal_y)
        # OR: (start_x, start_y, goal_x, goal_y, start_theta, goal_theta)
        # ================================================================
        
        test_cases = [
            # TESTS NEAR PERSON
            (0.0,   1.04,  -4.80,   1.40),              
            (0.03,  5.04,  -4.80,  1.40), 
            (0.03,  -4.04,  -4.80,  1.40), 
            (-4.80,   1.40,   -3.9, 5.34),
            (-3.9, 5.34,   -2.7, 4.9),
            (-2.7, 4.9,   -0.1, 2.93),
            (0.0,  1.750,   -5.4, 5.5),
            (-3.9, 5.34,   -0.79, 0.9),
            (-5.0, 1.5,   -4.79, 5.1),
            (-5.4, 1.5,   -4.79, 5.1),
            (-6.0, 1.2,   -4.79, 5.1),
            (0.50,  4.20,   -6.0, 1.2),   
            (0.40,  2.80,   -5.4, 5.5), 
            (-5.4, 5.5,   0.0,   -1.04),  
            (0.20,  0.50,   -5.4, 5.5),  
        ]
        
        # Run the test suite
        results = tester.run_test_suite(test_cases)
        
        # Save results
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        prefix = f"{args.experiment_name}_" if args.experiment_name else ""
        
        csv_file = tester.save_results_csv(
            os.path.join(tester.results_dir, f"{prefix}social_test_{timestamp}.csv")
        )
        json_file = tester.save_results_json(
            os.path.join(tester.results_dir, f"{prefix}social_test_{timestamp}.json")
        )
        
        rospy.loginfo(f"\n{'='*60}")
        rospy.loginfo(f"All tests complete!")
        rospy.loginfo(f"{'='*60}")
        rospy.loginfo(f"Person position: ({args.person_x:.2f}, {args.person_y:.2f}), yaw={args.person_yaw:.2f}")
        rospy.loginfo(f"CSV results: {csv_file}")
        rospy.loginfo(f"JSON results: {json_file}")
        rospy.loginfo(f"\nVisualization is available in RViz")
        rospy.loginfo(f"Add these topics to view:")
        rospy.loginfo(f"  - /test_paths (nav_msgs/Path)")
        rospy.loginfo(f"  - /visualized_markers (visualization_msgs/MarkerArray)")
        rospy.loginfo(f"{'='*60}\n")
        
        # Keep node alive for visualization
        rospy.spin()
        
    except rospy.ROSInterruptException:
        rospy.loginfo("Test interrupted by user")
    except Exception as e:
        rospy.logerr(f"Error during testing: {e}")
        import traceback
        traceback.print_exc()


if __name__ == '__main__':
    main()
