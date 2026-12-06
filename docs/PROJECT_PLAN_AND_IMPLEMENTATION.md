# Vision-Language-Based Intelligent Navigation of Mobile Robots in Dynamic Indoor Environments Using ROS 2

**Author:** Geesala Ramya  
**Workspace:** `/home/ramya-ub/vln_ws`  
**Target Stack:** Ubuntu 24.04 LTS | ROS 2 Jazzy Jalisco | Gazebo Harmonic (`gz-sim` 8.x) | Nav2 | SLAM Toolbox | YOLOv8 + CLIP + Local LLM (RTX 3050 6 GB)

---

## 1. Plan of the Work (6-Phase Roadmap)

### Phase 1: Environment, Robot & Simulation World Setup
- **Goal:** Differential-drive robot with 2D LiDAR + RGB-D camera spawning cleanly in Gazebo Harmonic with `ros_gz_bridge` publishing `/scan`, `/odom`, `/cmd_vel`, `/camera/image_raw`, `/camera/depth/image_raw`, `/camera/camera_info`, and `/tf`.
- **Deliverables:**
  - Verified URDF/Xacro + Gazebo Harmonic sensor plugins (`robot_description`, `vln_bringup`).
  - Open-source indoor worlds adapted for Gazebo Harmonic with **multiple similar objects** (e.g., 2+ tables, 3+ chairs, boxes, windows) and **dynamic actors/obstacles**.

### Phase 2: Classical Navigation Base (SLAM, AMCL, Nav2)
- **Goal:** Autonomous mapping, localization, and obstacle-avoiding navigation.
- **Deliverables:**
  - 2D occupancy grid map saved via `slam_toolbox` (`tb3_map.yaml` / `tb3_map.pgm`).
  - Localization via `nav2_amcl` (`map -> odom -> base_link`).
  - Tuned Nav2 stack (`DWB` or `MPPI` controller + `NavFn`/`SmacPlanner2D` + dynamic obstacle inflation in local costmap).

### Phase 3: Visual Perception & 3D Object Localization (`vln_perception`)
- **Goal:** Real-time object detection, visual-language matching, and 3D world-frame localization.
- **Pipeline:**
  1. **YOLOv8 (`ultralytics`)**: Detects object bounding boxes and classes (`chair`, `table`, `box`, `potted plant`, `bottle`, etc.) on `/camera/image_raw`.
  2. **CLIP (`open_clip` / `ViT-B-32`)**: Computes visual embeddings for each cropped bounding box and matches against text attributes (e.g., `"wooden table"`, `"red chair"`, `"window"`).
  3. **Depth-to-3D Projection**: Uses aligned depth image (`/camera/depth/image_raw`) + `CameraInfo` intrinsics $(f_x, f_y, c_x, c_y)$ to compute $(X_c, Y_c, Z_c)$ in camera frame, then transforms via `tf2_ros` to `map` frame $(X_m, Y_m, Z_m)$.
  4. **Dynamic Semantic Object Registry**: Maintains a live list of detected objects in `map` frame with timestamps, confidence, CLIP embedding, and observation status (updated continuously as the robot moves).

### Phase 4: Language Understanding, Spatial Reasoning & Goal Verification (`vln_planner`)
- **Goal:** Bridge natural-language commands to verified Nav2 goals.
- **Pipeline:**
  1. **LLM Instruction Parser** (e.g., `qwen2.5:3b` via Ollama, structured JSON output): Extracts `{target_object, attributes, spatial_relation, anchor_object}` (e.g., `"go to the table near the window"` -> `target: "table"`, `relation: "near"`, `anchor: "window"`).
  2. **Spatial Relationship Reasoning**: Evaluates Euclidean distance and directional predicates (`near`, `beside`, `in front of`, `between`) between candidate target objects and anchor objects in the Semantic Object Registry.
  3. **Ambiguity-Aware Goal Selection**:
     - Computes a composite score (CLIP similarity + spatial relation score) for every candidate.
     - If top-2 candidates have close scores (e.g., $\Delta \text{score} < \tau$) or no anchor disambiguates them, triggers an **Ambiguity Clarification Request** to the user (or logs ambiguity) instead of blindly guessing.
  4. **Goal Verification (Pre-Navigation & Continuous In-Flight)**:
     - **Pre-nav check:** Confirms target is recently observed or visible/expected before sending `NavigateToPose` to Nav2.
     - **During-execution check:** As the robot approaches within camera range (e.g., $< 3.0\text{ m}$), re-runs YOLO+CLIP verification on the target region. If the object was **moved or removed**, cancels/aborts the Nav2 goal, updates the semantic map, and either re-plans to the new location or reports target missing.

### Phase 5: Dynamic Scenarios & Benchmarking
- **4 Evaluation Scenarios in Gazebo:**
  1. **Similar Objects:** Multiple tables/chairs/boxes; instruction specifies one via attributes or spatial relation.
  2. **Ambiguous Instructions:** Underspecified command (e.g., `"go to the chair"` when 3 chairs exist) -> tests ambiguity detection/resolution.
  3. **Moved or Removed Objects:** Object is relocated or deleted via Gazebo service (`/world/<world>/set_pose` or `/remove`) mid-navigation -> tests goal verification & recovery.
  4. **Moving Obstacles:** Walking Gazebo `Actor` or moving box crosses the robot's path -> tests Nav2 local costmap + dynamic replanning.
- **Metrics Logged:**
  - Goal Identification Accuracy (%)
  - Navigation Success Rate (%)
  - Incorrect Goal Rate (%)
  - Response Delay (LLM + Perception latency in seconds)
  - Path Quality (Actual Path Length / Optimal Path Length, SPL)
  - Collision Rate (%)

### Phase 6: Documentation, Ablation & Thesis Writing
- Compare **Baseline (Direct LLM/CLIP -> Nav2 without spatial reasoning or verification)** vs. **Proposed Framework (Full Pipeline)** across all 4 scenarios.

---

## 2. Open-Source Robots & Worlds (GitHub & ROS 2 Jazzy)

> **Important Compatibility Note:** Your system runs **ROS 2 Jazzy + Gazebo Harmonic (`gz-sim`)**. Many older GitHub repos were written for **Gazebo Classic (Gazebo 11)** and ROS 2 Humble/Foxy. Always use `jazzy` branches or Harmonic-compatible SDF worlds.

### A. Recommended Open-Source Robots

| Robot | Repo / Package | Sensors Included | Best Use Case |
| :--- | :--- | :--- | :--- |
| **TurtleBot3 Waffle** *(Recommended Start)* | `ros-jazzy-turtlebot3-gazebo` / [ROBOTIS-GIT/turtlebot3_simulations](https://github.com/ROBOTIS-GIT/turtlebot3_simulations) (`jazzy` branch) | 360° 2D LiDAR + RGB-D camera (or add depth sensor in SDF) | Fast, lightweight, already installed in your workspace. |
| **TurtleBot4** *(Best Out-of-the-Box RGB-D)* | [turtlebot/turtlebot4_simulator](https://github.com/turtlebot/turtlebot4_simulator) (`jazzy` branch) | RPLIDAR + OAK-D Pro RGB-D camera + IMU | Native Gazebo Harmonic + Nav2 support; closest to modern research papers (e.g., Ref [28]). |
| **Custom Differential-Drive Robot** | Already in `vln_ws/src/robot_description` | Custom LiDAR + RGB-D camera URDF/Xacro | Full control over camera height, FOV, and footprint for your thesis. |
| **Husarion ROSbot XL** | [husarion/rosbot_xl_ros](https://github.com/husarion/rosbot_xl_ros) | Slamtec LiDAR + Orbbec Astra / RealSense D435 | Great if you want a 4-wheel differential/skid-steer platform with real hardware parity. |

### B. Recommended Open-Source Indoor Worlds

1. **TurtleBot3 House (`turtlebot3_house`)**
   - Included in `turtlebot3_simulations` (`jazzy` branch). Multi-room indoor apartment with tables, chairs, sofas, bookshelves.
2. **AWS RoboMaker Small House / Bookstore / Hospital Worlds**
   - GitHub: [aws-robotics/aws-robomaker-small-house-world](https://github.com/aws-robotics/aws-robomaker-small-house-world) (`ros2` branch) and [aws-robotics/aws-robomaker-bookstore-world](https://github.com/aws-robotics/aws-robomaker-bookstore-world).
   - *Note:* Built for Gazebo Classic; convert `.world` to Gazebo Harmonic `.sdf` or copy the `models/` meshes into your `vln_bringup/worlds/` SDF file.
3. **Gazebo Fuel Indoor Models & Worlds**
   - Browse [app.gazebosim.org/fuel](https://app.gazebosim.org/fuel) for Harmonic-native indoor furniture (`Table`, `Chair`, `Office Chair`, `Wooden Box`, `Window`, `Sofa`) and `Actor` (walking human) models.
4. **Custom Dynamic VLN World (`vln_indoor_dynamic.sdf`)**
   - Best for reproducible thesis evaluation: build one clean indoor room/apartment SDF in `vln_bringup/worlds/` containing:
     - 2–3 similar tables (one near a window, one near a wall/door)
     - 3–4 chairs of different colors/positions
     - Movable boxes
     - 1–2 Gazebo `<actor>` walking pedestrians for Scenario 4.

---

## 3. Step-by-Step Implementation & Terminal Guide

### Terminal Layout Overview
You will typically run **5–6 terminals** (or use `tmux` / VS Code split terminals). Always source ROS 2 and your workspace in every new terminal:
```bash
source /opt/ros/jazzy/setup.bash
source /home/ramya-ub/vln_ws/install/setup.bash
```

---

### Step 0: Install Python AI Dependencies (One-Time Setup)
Open **Terminal 1**:
```bash
# 1. Create a virtual environment or use pip with --break-system-packages if needed on Ubuntu 24.04
python3 -m venv ~/vln_venv --system-site-packages
source ~/vln_venv/bin/activate

# 2. Install PyTorch (CUDA), YOLOv8, OpenCLIP, and Ollama Python client
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu124
pip install ultralytics open_clip_torch pillow scipy requests

# 3. Install Ollama for local LLM inference (runs cleanly in ~2.5 GB VRAM on RTX 3050)
curl -fsSL https://ollama.com/install.sh | sh
ollama pull qwen2.5:3b
```

---

### Step 1: Build the Workspace
Open **Terminal 1**:
```bash
cd /home/ramya-ub/vln_ws
colcon build --symlink-install
source install/setup.bash
```

---

### Step 2: Launch Gazebo Simulation + Robot + ROS-Gazebo Bridge
Open **Terminal 1** (Simulation):
```bash
source /opt/ros/jazzy/setup.bash
source /home/ramya-ub/vln_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle

# Launch your world + robot + ros_gz_bridge
ros2 launch vln_bringup sim_world.launch.py
# (Or while testing with your current package:)
# ros2 launch robot_description house_sim.launch.py
```
Verify topics in another terminal:
```bash
ros2 topic list
# Expect: /scan, /odom, /cmd_vel, /camera/image_raw, /camera/depth/image_raw, /camera/camera_info, /tf
```

---

### Step 3: Mapping (Only Needed Once per Static World)
Open **Terminal 2** (SLAM Toolbox):
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```
Open **Terminal 3** (Teleop to drive around and build the map):
```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Once the map looks complete in RViz2, save it:
```bash
ros2 run nav2_map_server map_saver_cli -f /home/ramya-ub/vln_ws/config/vln_map
```
*(Close Terminal 2 & 3 after saving the map.)*

---

### Step 4: Launch Nav2 + AMCL Localization + RViz2
Open **Terminal 2** (Nav2):
```bash
source /opt/ros/jazzy/setup.bash
source /home/ramya-ub/vln_ws/install/setup.bash
ros2 launch nav2_bringup bringup_launch.py \
  use_sim_time:=true \
  map:=/home/ramya-ub/vln_ws/config/vln_map.yaml
```
Open **Terminal 3** (RViz2):
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch nav2_bringup rviz_launch.py
```
> **In RViz2:** Click **2D Pose Estimate** once to initialize AMCL on the map, and verify **Nav2 Goal** works before running VLN nodes.

---

### Step 5: Launch Visual Perception & 3D Localization (`vln_perception`)
Open **Terminal 4** (Perception):
```bash
source /opt/ros/jazzy/setup.bash
source /home/ramya-ub/vln_ws/install/setup.bash
source ~/vln_venv/bin/activate
ros2 run vln_perception perception_node --ros-args -p use_sim_time:=true
```
**What this node should do:**
- Subscribe to `/camera/image_raw`, `/camera/depth/image_raw`, `/camera/camera_info` (using `message_filters.ApproximateTimeSynchronizer`).
- Run YOLOv8n (`yolov8n.pt`) -> get 2D bounding boxes.
- Crop each box -> extract CLIP embedding (`ViT-B-32`).
- Take median depth in the central 30% of the bounding box -> deproject to 3D `(X, Y, Z)` in `camera_optical_frame`.
- Transform to `map` frame using `tf2_ros.Buffer` -> publish `/vln/detected_objects` (custom JSON/msg array) and `/vln/semantic_markers` (`visualization_msgs/MarkerArray` for RViz2).

---

### Step 6: Launch VLN Planner, Spatial Reasoner & Goal Verifier (`vln_planner`)
Open **Terminal 5** (VLN Planner):
```bash
source /opt/ros/jazzy/setup.bash
source /home/ramya-ub/vln_ws/install/setup.bash
source ~/vln_venv/bin/activate
ros2 run vln_planner vln_planner_node --ros-args -p use_sim_time:=true
```
Open **Terminal 6** (Send Natural-Language Commands & Trigger Dynamic Events):
```bash
source /opt/ros/jazzy/setup.bash
# Send a natural-language instruction
ros2 topic pub --once /vln/instruction std_msgs/msg/String "{data: 'Go to the table near the window'}"

# Example: Move or remove an object in Gazebo Harmonic for Scenario 3 testing
gz service -s /world/vln_world/set_pose \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
  --timeout 1000 --req 'name: "table_1", position: {x: 4.5, y: -2.0, z: 0.0}'
```

---

## 4. Recommended Code Structure Inside `vln_ws/src`

- **`vln_perception/vln_perception/`**
  - `yolo_clip_detector.py` — YOLOv8 + OpenCLIP wrapper.
  - `depth_localizer.py` — Camera intrinsics + median depth + `tf2` transform to `map`.
  - `semantic_map_node.py` — Maintains persistent/decaying object list + publishes RViz markers.
- **`vln_planner/vln_planner/`**
  - `llm_parser.py` — Calls Ollama (`qwen2.5:3b`) with strict JSON schema for `{target, attributes, relation, anchor}`.
  - `spatial_reasoner.py` — Scores candidate objects using spatial relations (`near`, `beside`, `far`) + CLIP similarity.
  - `ambiguity_checker.py` — Checks score margin between top candidates; prompts user if ambiguous.
  - `goal_verifier.py` — Pre-navigation check + continuous in-flight re-verification timer while Nav2 is active.
  - `nav2_client.py` — `NavigateToPose` action client with cancel/replan support.
- **`vln_bringup/`**
  - `launch/vln_sim.launch.py` — Launches Gazebo + bridge + robot state publisher.
  - `launch/vln_full.launch.py` — Launches Nav2 + perception + planner together.
  - `worlds/` — Custom dynamic indoor `.sdf` world(s).
