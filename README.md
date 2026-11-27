# gesture_arm_ws

ROS 2 Gazebo and Nav2 autonomous warehouse pick-and-place simulation featuring a mobile delivery vehicle (`delivery_car`) and robotic arms (`gesture_arm`) with gesture teleoperation and automated mission execution.

## Package Structure

`src/gesture_arm_sim/` includes:
- **Launch files (`launch/`):** `warehouse_sim.launch.py`, `warehouse_nav2.launch.py`, `arm_sim.launch.py`
- **Scripts (`scripts/`):** `warehouse_mission.py`, `arm_pick_place_server.py`, `nav_to_arm.py`, `gesture_teleop.py`, `teleop_loading_arm.py`, `teleop_unloading_arm.py`
- **Models & URDF (`urdf/`, `models/`):** `delivery_car.urdf.xacro`, `gesture_arm.urdf.xacro`
- **Worlds & Maps (`worlds/`, `maps/`):** `warehouse_world.sdf`, `pick_place_world.sdf`, `warehouse_map.yaml`
- **Config & RViz (`config/`, `rviz/`):** `controllers.yaml`, `nav2_params.yaml`, `warehouse_nav2.rviz`

## Build

```bash
cd ~/gesture_arm_ws
colcon build
source install/setup.bash
```

## Run It Now

**Terminal 1 — Simulation (Gazebo + Arms + Auto Pick-Place Server):**
```bash
cd ~/gesture_arm_ws && source install/setup.bash
ros2 launch gesture_arm_sim warehouse_sim.launch.py
```
*Wait ~12 seconds for Gazebo, controllers, and the arm server to fully initialize.*

**Terminal 2 — Nav2 Stack:**
```bash
cd ~/gesture_arm_ws && source install/setup.bash
ros2 launch gesture_arm_sim warehouse_nav2.launch.py
```
*Wait for `Activated` messages in the log.*

**Terminal 3 — Full Automated Mission:**
```bash
cd ~/gesture_arm_ws && source install/setup.bash
python3 src/gesture_arm_sim/scripts/warehouse_mission.py
```
