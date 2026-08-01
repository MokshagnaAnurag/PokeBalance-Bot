# Poké-Balance: Standalone Self-Balancing Robot ROS 2 & Webots Simulator

An interactive, gamified simulation environment featuring a standalone two-wheeled self-balancing robot. Powered by **ROS 2 Humble** and **Webots**, it features a Pokémon-themed telemetry dashboard (WebSockets/Flask-SocketIO) for real-time PID tuning, live diagnostics monitoring, and teleoperation control.

---

## 🚀 Key Features

*   **Custom URDF & Physical Modeling:** Dynamic 3D model containing a customized camera, 360-degree LiDAR, IMU sensors, and dual continuous hinge-joint wheel motors.
*   **Aesthetic Theme Integration:** Pokémon-colored wheel assemblies (🔴 Pokeball Red Left Wheel, 🟡 Pikachu Yellow Right Wheel) and a responsive Poké-Balance Dashboard UI.
*   **Live Parameter Tuning:** Dynamically tune Proportional (`Kp`), Integral (`Ki`), and Derivative (`Kd`) parameters via parameter services (`ros2 param set`) or via live sliders on the webpage.
*   **⚔️ Pokémon Battle Arena (Interactive Game Mode):**
    *   **Health System:** Pikachu starts at 100 HP. HP drains if the robot tilts too far or falls flat. Keeping it perfectly balanced slowly regenerates health.
    *   **Wild Attacks:** The system generates random impact force impulses simulating wild Pokémon attacks trying to knock the robot over.
    *   **Battle Moves:**
        *   ⚡ **SWIFT:** Multiplies motor velocity outputs to provide a speed boost.
        *   🛡️ **IRON DEFENSE:** Stiffens the PID gains dynamically (`Kp * 1.8`, `Kd * 1.5`) for 5 seconds to resist impacts.
        *   🍒 **ORAN BERRY:** Instantly recovers 30 HP.

---

## 📁 Repository Structure

```text
balancing_bot_ws/
└── src/
    └── balancing_bot/
        ├── balancing_bot/
        │   ├── __init__.py
        │   ├── controller.py      # Main Webots Extern Robot controller
        │   └── web_bridge.py      # Flask/SocketIO telemetry & move dispatcher
        ├── launch/
        │   └── robot.launch.py    # Launches Webots & Robot State Publisher
        ├── resource/
        │   ├── robot_assets/
        │   │   └── meshes/        # CAD mesh definitions
        │   ├── balancer.rviz      # Custom pre-configured RViz layout
        │   └── balancer.urdf      # Robot visual/collision XML definition
        ├── worlds/
        │   └── balance_world.wbt  # Webots environment template layout
        ├── package.xml
        └── setup.py
```

---

## 🛠️ Installation & Setup

### Prerequisites
Ensure your host machine or VM has **ROS 2 Humble** and **Webots (R2023b)** installed.

Install the web server dependencies:
```bash
pip install flask flask-socketio eventlet
```

### Build the Package
Wipe old cache directories and run a clean compilation:
```bash
cd ~/balancing_bot_ws
rm -rf build/ install/ log/

colcon build --symlink-install
source install/setup.bash
```

---

## 🕹️ Running the Simulation

### 1. Launch the Simulation
Open a terminal and start the Webots simulator:
```bash
ros2 launch balancing_bot robot.launch.py
```

### 2. Start the Poké-Balance Web Dashboard
Open a second terminal window, source the workspace, and launch the Web Bridge node:
```bash
source ~/balancing_bot_ws/install/setup.bash
ros2 run balancing_bot web_bridge
```
*The dashboard will automatically launch in your default web browser at `http://localhost:5000`.*

---

## 🎮 How to Control

### Web Page Teleoperation
Click and hold down the **D-Pad Directional buttons** on the dashboard to drive. Click **🛑 STOP** to halt.

### Keyboard Teleoperation
Click inside the Webots simulation window to focus it. Use your keyboard arrow keys:
*   **`Arrow UP`** (▲): Move Forward
*   **`Arrow DOWN`** (▼): Move Backward
*   **`Arrow LEFT`** (◀): Spin Left
*   **`Arrow RIGHT`** (▶): Spin Right
