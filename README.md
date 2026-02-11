# Vision-Based Pick and Place — ROS 2 TAMP Pipeline

A complete **Task and Motion Planning (TAMP)** pipeline for a simulated **xArm7** robot performing vision-based pick-and-place using ROS 2 Humble, Gazebo, MoveIt 2, and OpenCV.

---

## System Architecture

```
┌─────────────────────────────────────────────────────────────────────┐
│                        SIMULATION LAYER                            │
│  Gazebo World: table + red cube + xArm7 + eye-in-hand RGB camera   │
└──────────────────┬──────────────────────────────────────────────────┘
                   │ /camera/image_raw
                   ▼
┌──────────────────────────────┐
│      PERCEPTION LAYER        │
│  camera_node                 │  → Publishes RGB images
│  perception_node             │  → Detects red cube via OpenCV
│  tf_broadcaster              │  → Publishes object pose to TF tree
└──────────────┬───────────────┘
               │ /object_pose  (geometry_msgs/PoseStamped)
               ▼
┌──────────────────────────────┐
│      PLANNING LAYER          │
│  task_planner_node           │  → Generates symbolic plan:
│                              │    move → pick → move → place
│  motion_planner_node         │  → MoveIt 2 + OMPL (RRTConnect)
│  gripper_controller_node     │  → Controls parallel gripper
└──────────────────────────────┘
```

### TF Tree

```
world → base_link → link1 → ... → link7 → end_effector → camera_link
```

---

## Workspace Structure

```
robotic engeneering/
├── README.md
├── setup_workspace.sh
└── src/
    ├── xarm7_description/        # Robot URDF + camera mount
    ├── pick_place_gazebo/        # Gazebo world, models, sim launch
    ├── pick_place_perception/    # Camera, perception, TF nodes
    ├── pick_place_planning/      # Task planner, MoveIt interface, gripper
    └── pick_place_bringup/       # Full system launch + config
```

---

## Packages

| Package                   | Purpose                                            |
| ------------------------- | -------------------------------------------------- |
| `xarm7_description`       | URDF/Xacro for xArm7 with camera mount             |
| `pick_place_gazebo`       | Gazebo world with table, cube, and robot            |
| `pick_place_perception`   | OpenCV-based object detection and TF broadcasting   |
| `pick_place_planning`     | Task planning + MoveIt 2 motion planning + gripper  |
| `pick_place_bringup`      | System-level launch files and parameters            |

---

## Prerequisites

- **ROS 2 Humble** (Ubuntu 22.04)
- **Gazebo Classic 11** or **Ignition Fortress**
- **MoveIt 2** (`ros-humble-moveit`)
- **xArm ROS 2** packages
- **Python 3.10+**
- **OpenCV** (`pip install opencv-python`)

```bash
# Install ROS 2 dependencies
sudo apt install -y \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-moveit \
  ros-humble-moveit-planners-ompl \
  ros-humble-controller-manager \
  ros-humble-joint-trajectory-controller \
  ros-humble-joint-state-broadcaster \
  ros-humble-robot-state-publisher \
  ros-humble-tf2-ros \
  ros-humble-tf2-geometry-msgs \
  ros-humble-cv-bridge \
  ros-humble-image-transport \
  python3-opencv
```

---

## Build & Run

```bash
# 1. Source ROS 2
source /opt/ros/humble/setup.bash

# 2. Build workspace
cd "robotic engeneering"
colcon build --symlink-install

# 3. Source workspace
source install/setup.bash

# 4. Launch full system
ros2 launch pick_place_bringup full_system.launch.py

# Or launch individual layers:
ros2 launch pick_place_gazebo simulation.launch.py
ros2 launch pick_place_perception perception.launch.py
ros2 launch pick_place_planning planning.launch.py
```

---

## Node Details

### Perception Nodes

| Node               | Subscriptions              | Publications           | Purpose                          |
| ------------------- | -------------------------- | ---------------------- | -------------------------------- |
| `camera_node`       | (Gazebo plugin)            | `/camera/image_raw`    | Image acquisition from sim       |
| `perception_node`   | `/camera/image_raw`        | `/object_pose`         | Red cube detection via HSV mask  |
| `tf_broadcaster`    | `/object_pose`             | TF: `object_frame`     | Broadcasts object pose to TF     |

### Planning Nodes

| Node                     | Subscriptions       | Actions/Services         | Purpose                         |
| ------------------------- | ------------------- | ------------------------ | ------------------------------- |
| `task_planner_node`       | `/object_pose`      | Orchestrates pipeline    | Symbolic task plan generation   |
| `motion_planner_node`     | (action client)     | MoveIt 2 `MoveGroup`    | Collision-free trajectory plan  |
| `gripper_controller_node` | (service server)    | Gripper open/close       | Parallel gripper control        |

---

## Pick and Place Pipeline

### Pick Sequence
1. Move to **pre-grasp** pose (above object)
2. **Open** gripper
3. **Approach** — descend to grasp height
4. **Close** gripper
5. **Lift** — raise with object

### Place Sequence
1. Move to **pre-place** pose (above target)
2. **Lower** to place height
3. **Open** gripper
4. **Retreat** — raise arm clear

---

## Configuration

All parameters are configurable via YAML files in each package's `config/` directory.
See `pick_place_bringup/config/system_params.yaml` for the master configuration.

---

## License

This project is provided for educational and assessment purposes.
