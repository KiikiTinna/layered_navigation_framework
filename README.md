# Layered Social Navigation for Mobile Robots (ROS 1)

This repository provides a **reference implementation of a layered social navigation framework** for mobile robots using ROS 1. The framework composes multiple human-aware behaviors at the costmap level, enabling robots to navigate in shared spaces while respecting interpersonal distance, approach direction preferences, and socially consistent passing behavior.

The **core contribution** of this repository is a set of **modular costmap layers** that encode distinct social navigation principles. These layers can be enabled, tuned, and combined independently and are **robot-agnostic**, making them reusable across different ROS-based mobile platforms.

In addition to the costmap layers, the repository includes optional behavioral nodes (e.g., speed adaptation and head orientation) and launch files that reproduce the experimental setup used in our evaluations.

---

## Repository Structure

```
layered_navigation_framework/
└── src/
    ├── approach_proximity_layer/
    ├── right_side_layer/
    └── layered_navigation_bringup/
```

### Packages

- **`approach_proximity_layer`**  
  Costmap plugin encoding interpersonal distance and approach-direction constraints around a detected person.

- **`right_side_layer`**  
  Costmap plugin biasing path planning toward socially consistent right-side passing, while backing off near a person.

- **`layered_navigation_bringup`**  
  Integration and bringup package containing launch files, configuration presets, test scripts, and optional behavioral nodes.

---

## Key Features

### Costmap-Level Social Behaviors
- **Approach & Proximity Modeling**  
  Gaussian-based proximity costs combined with a directional front-approach cone.
- **Right-Side Passing Bias**  
  Gentle cost bias encouraging socially consistent passing behavior, restricted to configurable regions and suppressed near people.

### Optional Behavioral Nodes
- **Stop and Slow Zone Node**  
  Dynamically modulates robot speed based on proximity to a detected person.
- **Head Orientation Nodes (Pepper-specific)**  
  Provide visible acknowledgment of nearby users through head motion.

### Reproducible Evaluation Tools
- Planner-only test launches for baseline vs. social navigation
- Automated multi-path testing scripts
- RViz configurations for visualization

---

## Requirements

- ROS 1 (catkin workspace)
- Navigation stack (`move_base`, `costmap_2d`)
- TF2 (`tf2`, `tf2_ros`, `tf2_geometry_msgs`)
- `twist_mux` (for velocity multiplexing)
- For Pepper head behavior: NAOqi bridge (optional, Pepper-specific)

---

## Installation

### Clone the Repository

```bash
cd ~/catkin_ws/src
git clone <your-repo-url> layered_navigation_framework
```

### For Pepper Robot Users

If using with Pepper, clone these dependencies into the **same `src` directory**:

```bash
cd ~/catkin_ws/src
git clone https://github.com/ros-naoqi/naoqi_driver.git
git clone https://github.com/ros-naoqi/naoqi_bridge.git
git clone https://github.com/ros-naoqi/pepper_robot.git
```

**Required packages:**
- `naoqi_driver` — NAOqi interface for ROS
- `naoqi_bridge` — ROS bridge for NAOqi devices
- `pepper_robot` — Pepper robot description and configuration

**Note:** The head tracking nodes specifically require the NAOqi bridge to control Pepper's head motors.

### Build

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

---

## Required Topics

Your system must provide:

- `/person_pose` (geometry_msgs/PoseStamped) — Person position and orientation

---

## Configuration Files

Located in `layered_navigation_bringup/config/`.

### Baseline vs. Social
- `global_planner_baseline.yaml` — Standard navigation without social layers
- `local_planner_baseline.yaml` — Baseline local planner configuration
- `global_planner_social.yaml` — Social navigation with custom layers
- `local_planner_social.yaml` — Social local planner configuration

### Velocity Management
- `twist_mux_speed_limit.yaml` — Priority-based velocity command multiplexing

---

## Key Parameters (Social Configuration)

### Approach Proximity Layer

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `person_topic` | string | "/person_pose" | Person pose topic |
| `amplitude_inner` | double | 150.0 | Peak cost at person position |
| `sigma_inner` | double | 0.25 m | Inner Gaussian spread |
| `cutoff` | double | 3.0 | Gaussian cutoff multiplier |
| `amplitude_outer` | double | 200.0 | Outer ring cost |
| `ring_width` | double | 0.8 m | Outer ring thickness |
| `cone_deg` | double | 85.0° | Front approach cone width |

### Right-Side Passing Layer

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `person_topic` | string | "/person_pose" | Person pose topic |
| `person_exclusion_radius` | double | 1.5 m | Suppress bias near person |
| `fence_frame` | string | "map" | Frame for fence polygon |
| `v1_x ... v4_y` | double | — | Fence vertices (4 points) |
| `halo_cost` | int | 60 | Cost added to left-side obstacles |
| `halo_radius` | double | 0.70 m | Distance of halo from obstacle |
| `arc_half_deg` | double | 12.0° | Half-angle of arc |
| `arc_step_m` | double | 0.05 m | Spacing along arc |
| `brush_d` | double | 0.30 m | Halo thickness |

---

## Scripts

Located in `layered_navigation_bringup/scripts/`.

### Utility Scripts
- `publish_person_pose.py` — Mock person pose publisher for testing
- `publish_person_baseline.py` — Publishes person as obstacle + pose

### Behavioral Nodes
- `stop_and_slow_zone_node.py` — Speed modulation around people
- `head_person_tracking_node.py` — Pepper head tracking (requires NAOqi)
- `keep_head_position_node.py` — Fixed head orientation (requires NAOqi)

### Testing Scripts
- `test_multiple_paths_baseline.py` — Automated baseline navigation tests
- `test_multiple_paths_social.py` — Automated social navigation tests

---

## Example Workflow

### 1. Test Social Navigation

```bash
# Terminal 1: Launch social navigation test environment
roslaunch layered_navigation_bringup test_global_planner_social.launch \
  person_x:=-2.0 person_y:=4.4 person_yaw:=-1.3

# Terminal 2: Run automated tests
rosrun layered_navigation_bringup test_multiple_paths_social.py \
  --person-x -2.0 --person-y 4.4 --person-yaw -1.3 \
  --experiment-name "social_exp1"

# Results saved to: ~/planner_test_results/social_exp1/
```

### 2. Test Baseline Navigation

```bash
# Terminal 1: Launch baseline test environment
roslaunch layered_navigation_bringup test_global_planner_baseline.launch \
  person_x:=-2.0 person_y:=4.4

# Terminal 2: Run baseline tests
rosrun layered_navigation_bringup test_multiple_paths_baseline.py \
  --person-x -2.0 --person-y 4.4 \
  --experiment-name "baseline_exp1"

# Results saved to: ~/planner_test_results/baseline_exp1/
```

### 3. Deploy on Real Robot (Pepper Example)

```bash
# Launch social navigation with actual robot
roslaunch layered_navigation_bringup social_navigation_pepper.launch

# Ensure your person detection system publishes to /person_pose
# Send navigation goals via RViz "2D Nav Goal" or command line
```

---

## Visualization

### RViz Configuration

Use the provided RViz config for visualization:

```bash
rviz -d layered_navigation_bringup/rviz/planner_test.rviz
```

**Recommended displays:**
- Map (`/map`)
- Global Costmap (`/move_base/global_costmap/costmap`)
- Person Pose (`/person_pose`)
- Zone Markers (`/zone_markers`)
- Test Paths (`/test_paths`)
- Test Markers (`/visualized_markers`)

---

## Reproducibility and Adaptation

This repository is provided as a **research artifact**. To adapt it to a different robot or environment, users may need to adjust:

- **TF frames** — `map`, `odom`, `base_link` / `base_footprint`
- **Person detection source** — `/person_pose` topic provider
- **Robot footprint and velocity limits** — Match your robot's specifications
- **Controller interfaces** — `cmd_vel` topics and twist multiplexing
- **Fence polygon** — For right-side layer, define region based on your environment

The provided map and fence configurations are **examples** and do not encode any real-world location.

---

## Troubleshooting

### Person pose not detected
- Check topic: `rostopic echo /person_pose`
- Verify `frame_id` matches your map frame
- Ensure person detection system is running

### Layers not affecting costmap
- Verify plugins are loaded in config files
- Check RViz global costmap visualization
- Ensure `/person_pose` is being published

### Pepper head not moving
- Verify NAOqi bridge is running: `rosnode list | grep naoqi`
- Check action server: `rostopic list | grep joint_angles_action`
- Test manually: `rostopic pub /pepper_robot/pose/joint_angles_action ...`

### Speed not modulating near person
- Verify `twist_mux` is running: `rosnode list | grep twist_mux`
- Check topic remapping in launch files
- Ensure `stop_and_slow_zone_node` is publishing to correct topics

---

## Citation

If you use this work in your research, please cite:

```bibtex
@inproceedings{Nikolovska2026social,
  title={Layered Social Navigation for Mobile Robots},
  author={Your Name and Co-authors},
  booktitle={Conference/Journal Name},
  year={2026}
}
```

---

## License

Released under the BSD license. See the `LICENSE` file for details.

---

## Contact

For questions or issues:
- Open an issue on GitHub
- Contact: [kiki.robots@gmail.com]

---

## Acknowledgments

This work was developed for research in human-robot interaction and social navigation. 
