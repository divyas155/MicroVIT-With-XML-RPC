# MicroVIT - Autonomous Multi-Robot System

## Overview

MicroVIT is a production-ready, multi-device robotics system featuring:
- **Robot1**: Jetson Nano (ROS1 master) + Jetson Orin (ROS2 compute) with MicroViT vision processing
- **Controller**: Raspberry Pi for message analysis and command routing
- **Helper Robot**: Task execution robot

Each component runs independent local AI using Ollama with lightweight models.

## Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                    MQTT BROKER (Central)                    │
└─────────────────────────────────────────────────────────────┘
         ▲                    ▲                    ▲
         │                    │                    │
    ┌────┴────┐          ┌────┴────┐          ┌────┴────┐
    │ ROBOT1  │          │CONTROLLER│         │ HELPER │
    │         │          │         │         │  ROBOT  │
    │ Nano    │◄──XML-RPC──►│  (RPi)  │         │         │
    │ (ROS1)  │          │         │         │         │
    │         │          │         │         │         │
    │ Orin    │          │         │         │         │
    │ (ROS2)  │          │         │         │         │
    └─────────┘          └─────────┘         └─────────┘
```

## Quick Start

### Prerequisites

- **Nano**: Jetson Nano with ROS Melodic, USB camera, LiDAR (optional)
- **Orin**: Jetson Orin with ROS Humble, Ollama installed
- **Controller**: Raspberry Pi with Ollama and MQTT broker
- **Helper Robot**: Jetson Orin (or similar) with Ollama

### Network Setup

Default IPs (update in config files):
- Nano: `10.131.114.184`
- Orin: `10.131.114.159`
- Controller: `10.131.114.48`
- Helper Robot: `10.131.114.23`

### Installation Steps

#### 1. Nano (ROS1 Master)

```bash
# SSH to Nano
ssh jetbot@10.131.114.184

# Copy MicroVIT folder to Nano
scp -r MicroVIT/robot1/nano_ros1_master jetbot@10.131.114.184:~/MicroVIT/robot1/

# Build ROS workspace
cd ~/MicroVIT/robot1/nano_ros1_master
source /opt/ros/melodic/setup.bash
catkin_make
source devel/setup.bash

# Configure camera device (if different from /dev/video0)
# Edit: config/device_config.yaml

# Run in development mode
./scripts/run_dev.sh
```

#### 2. Orin (ROS2 Compute)

```bash
# SSH to Orin
ssh jetbot@10.131.114.159

# Copy MicroVIT folder to Orin
scp -r MicroVIT/robot1/orin_ros2_compute jetbot@10.131.114.159:~/MicroVIT/robot1/
scp -r MicroVIT/common jetbot@10.131.114.159:~/MicroVIT/

# Setup Python environment
cd ~/MicroVIT/robot1/orin_ros2_compute
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt

# Configure environment
cp config/.env.template config/.env
# Edit config/.env with your settings

# Install Ollama model
OLLAMA_NO_GPU=1 ollama pull qwen2.5:0.5b

# Run in development mode
./scripts/run_dev.sh
```

#### 3. Controller (Raspberry Pi)

```bash
# SSH to Controller
ssh pi@<controller_ip>

# Copy MicroVIT folder
scp -r MicroVIT/controller_rpi pi@<controller_ip>:~/MicroVIT/
scp -r MicroVIT/common pi@<controller_ip>:~/MicroVIT/

# Setup Python environment
cd ~/MicroVIT/controller_rpi
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt

# Configure environment
cp config/.env.template config/.env
# Edit config/.env

# Install MQTT broker (if not installed)
sudo apt-get install mosquitto mosquitto-clients

# Install Ollama model
OLLAMA_NO_GPU=1 ollama pull qwen2.5:0.5b

# Run in development mode
./scripts/run_dev.sh
```

#### 4. Helper Robot

```bash
# SSH to Helper Robot
ssh jetbot@<helper_ip>

# Copy MicroVIT folder
scp -r MicroVIT/helper_robot jetbot@<helper_ip>:~/MicroVIT/
scp -r MicroVIT/common jetbot@<helper_ip>:~/MicroVIT/

# Setup Python environment
cd ~/MicroVIT/helper_robot
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt

# Configure environment
cp config/.env.template config/.env
# Edit config/.env

# Install Ollama model
OLLAMA_NO_GPU=1 ollama pull qwen2.5:0.5b

# Run in development mode
./scripts/run_dev.sh
```

## Step-by-Step Commands (File Transfer & System Start)

Also available as standalone doc: [docs/STEP_BY_STEP_COMMANDS.md](docs/STEP_BY_STEP_COMMANDS.md)

Run each step in order from project root. **IPs:** Controller `10.131.114.48`, Nano `10.131.114.184`, Orin `10.131.114.159`, Helper `10.131.114.23`. User `pi` on Controller, `jetbot` on others.

---

### PART A: WITHOUT SLAM (Full AI Mode)

#### A1. File Transfer (from Mac)

```bash
./setup_ssh_keys.sh
scp -r controller_rpi common pi@10.131.114.48:~/MicroVIT/
scp -r robot1/nano_ros1_master jetbot@10.131.114.184:~/MicroVIT/robot1/
./COPY_TO_ORIN.sh
./COPY_TO_HELPER.sh
```

#### A2. One-Time Setup on Devices (if first time)

**On Nano:**
```bash
ssh jetbot@10.131.114.184
cd ~/MicroVIT/robot1/nano_ros1_master
source /opt/ros/melodic/setup.bash
catkin_make
source devel/setup.bash
```

**On Orin:**
```bash
ssh jetbot@10.131.114.159
cd ~/MicroVIT/robot1/orin_ros2_compute
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
ollama pull qwen2.5:0.5b
```

**On Controller:**
```bash
ssh pi@10.131.114.48
cd ~/MicroVIT/controller_rpi
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
```

**On Helper:**
```bash
ssh jetbot@10.131.114.23
cd ~/MicroVIT/helper_robot
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
nano ~/MicroVIT/helper_robot/config/.env   # Set MQTT_BROKER_HOST=10.131.114.48, ROBOT_ID=jetson2
```

#### A3. Start System (Without SLAM, no extra launch args)

Run these exactly in order.

**Terminal 0 — Mac (copy latest files first):**
```bash
cd "/Users/divya/.cursor/worktrees/MicroVIT_model_change/omi"
bash COPY_TO_CONTROLLER.sh
bash COPY_TO_NANO_AND_RESTART.sh
bash COPY_TO_ORIN.sh
bash COPY_TO_HELPER.sh
```

**Terminal 1 — Controller:**
```bash
ssh pi@10.131.114.48
cd ~/MicroVIT/controller_rpi
[ -d venv ] && source venv/bin/activate || true
sudo systemctl restart mosquitto
pkill -f controller_ai_service.py 2>/dev/null || true
python3 src/controller_ai_service.py
```
Leave running.

**Terminal 2 — Nano:**
```bash
ssh jetbot@10.131.114.184
cd ~/MicroVIT/robot1/nano_ros1_master
source /opt/ros/melodic/setup.bash
source devel/setup.bash
pkill -f roslaunch 2>/dev/null || true
roslaunch jetbot_nano_bringup nano_bringup_full.launch
```
Leave running.

**Terminal 3 — Orin:**
```bash
ssh jetbot@10.131.114.159
cd ~/MicroVIT/robot1/orin_ros2_compute
[ -d venv ] && source venv/bin/activate || true
set -a; [ -f config/.env ] && . config/.env; set +a
pkill -f "ollama serve" 2>/dev/null || true
OLLAMA_HOST=0.0.0.0:11434 OLLAMA_NO_GPU=1 nohup ollama serve >/tmp/ollama_orin.log 2>&1 &
sleep 3
pkill -f robot1_ai_service_realtime.py 2>/dev/null || true
python3 src/robot1_ai_service_realtime.py
```
Leave running.

**Terminal 4 — Helper:**
```bash
ssh jetbot@10.131.114.23
cd ~/MicroVIT/helper_robot
[ -f config/.env ] || cp config/.env.template config/.env
[ -d venv ] && source venv/bin/activate || true
pkill -f helper_robot_ai_service.py 2>/dev/null || true
bash scripts/start_helper_full.sh
```
Leave running.

**Terminal 5 — Mac (overall natural-language monitor):**
```bash
cd "/Users/divya/.cursor/worktrees/MicroVIT_model_change/omi" && \
mosquitto_sub -h 10.131.114.48 -v \
  -t "robots/jetson1/obstacle" \
  -t "robots/jetson2/command" \
  -t "robots/jetson2/status" | \
python3 -u tools/monitor_natural_language.py
```

---

### PART B: WITH SLAM

Choose one: **B1** (static map), **B2** (LIVE SLAM), or **B3** (SLAM+AI).

#### B. File Transfer (from Mac)

```bash
./setup_ssh_keys.sh
scp -r controller_rpi common pi@10.131.114.48:~/MicroVIT/
scp -r helper_obstacle_relay pi@10.131.114.48:~/MicroVIT/
scp -r robot1/nano_ros1_master jetbot@10.131.114.184:~/MicroVIT/robot1/
scp -r helper_obstacle_relay jetbot@10.131.114.184:~/MicroVIT/
./COPY_SLAM_TO_NANO.sh
./COPY_TO_HELPER.sh
./COPY_SLAM_TO_HELPER.sh
scp -r helper_obstacle_relay jetbot@10.131.114.23:~/MicroVIT/
./COPY_TO_ORIN.sh   # for SLAM+AI only
```

**On Nano and Helper — install SLAM packages:**
```bash
ssh jetbot@10.131.114.184
sudo apt install -y ros-melodic-gmapping ros-melodic-map-server ros-melodic-amcl ros-melodic-tf2-geometry-msgs
exit
ssh jetbot@10.131.114.23
sudo apt install -y ros-melodic-gmapping ros-melodic-map-server ros-melodic-amcl ros-melodic-tf2-geometry-msgs
exit
```

---

#### B1. SLAM with Static Map (Relay Mode)

**Build map (one-time, on Nano):**

Terminal 1 — Nano bringup:
```bash
ssh jetbot@10.131.114.184
cd ~/MicroVIT/robot1/nano_ros1_master
source devel/setup.bash
roslaunch jetbot_nano_bringup nano_bringup_full.launch use_lidar:=true
```
Leave running.

Terminal 2 — GMapping:
```bash
ssh jetbot@10.131.114.184
source /opt/ros/melodic/setup.bash
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:~/MicroVIT/slam_support
roslaunch slam_support robot1_slam_build.launch
```
Leave running. Drive Robot1 around to build map.

When done, save map:
```bash
ssh jetbot@10.131.114.184
source /opt/ros/melodic/setup.bash
rosrun map_server map_saver -f ~/MicroVIT/slam_support/maps/shared_map
```

Copy map to Helper (from Mac):
```bash
./COPY_SLAM_TO_HELPER.sh
```

**Start system (SLAM static map):**

Terminal 1 — Controller:
```bash
ssh pi@10.131.114.48
sudo systemctl start mosquitto
cd ~/MicroVIT/helper_obstacle_relay
python2 scripts/controller_receiver_relay_node.py
```
Leave running.

Terminal 2 — Nano bringup:
```bash
ssh jetbot@10.131.114.184
cd ~/MicroVIT/robot1/nano_ros1_master
source devel/setup.bash
roslaunch jetbot_nano_bringup nano_bringup_full.launch use_lidar:=true
```
Leave running.

Terminal 3 — Nano SLAM:
```bash
ssh jetbot@10.131.114.184
source /opt/ros/melodic/setup.bash
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:~/MicroVIT/slam_support
roslaunch slam_support robot1_slam.launch
```
Leave running.

Terminal 4 — Nano relay:
```bash
ssh jetbot@10.131.114.184
cd ~/MicroVIT/slam_support
./scripts/run_nano_relay_slam.sh
```
Leave running.

Terminal 5 — Helper motor:
```bash
ssh jetbot@10.131.114.23
cd ~/MicroVIT/helper_obstacle_relay
./helper_motor_driver/run_helper_motor.sh
```
Leave running.

Terminal 6 — Helper SLAM:
```bash
ssh jetbot@10.131.114.23
export ROS_MASTER_URI=http://10.131.114.184:11311
export ROS_IP=$(hostname -I | awk '{print $1}')
source /opt/ros/melodic/setup.bash
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:~/MicroVIT/slam_support
roslaunch slam_support helper_slam.launch
```
Leave running.

Terminal 7 — Helper MQTT + goal receiver:
```bash
ssh jetbot@10.131.114.23
export ROS_MASTER_URI=http://10.131.114.184:11311
export ROS_IP=$(hostname -I | awk '{print $1}')
cd ~/MicroVIT/slam_support
./scripts/run_helper_slam.sh
```
Leave running.

---

#### B2. LIVE SLAM (Relay Mode, No Pre-Built Map)

Skip map building. Use same start steps as B1, but in Terminal 3 use:
```bash
roslaunch slam_support robot1_slam_live.launch
```
And in Terminal 6 use:
```bash
roslaunch slam_support helper_slam_live.launch
```

---

#### B3. SLAM+AI (Full AI with Live Map)

Terminal 1 — Controller (AI, not relay):
```bash
ssh pi@10.131.114.48
sudo systemctl start mosquitto
sudo systemctl start controller-ai.service
```

Terminal 2 — Nano bringup:
```bash
ssh jetbot@10.131.114.184
cd ~/MicroVIT/robot1/nano_ros1_master
source devel/setup.bash
roslaunch jetbot_nano_bringup nano_bringup_full.launch use_lidar:=true
```
Leave running.

Terminal 3 — Nano LIVE SLAM:
```bash
ssh jetbot@10.131.114.184
source /opt/ros/melodic/setup.bash
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:~/MicroVIT/slam_support
roslaunch slam_support robot1_slam_live.launch
```
Leave running.

Terminal 4 — Nano relay (SLAM+AI):
```bash
ssh jetbot@10.131.114.184
cd ~/MicroVIT/slam_support
./scripts/run_nano_relay_slam_ai.sh
```
Leave running.

Terminal 5 — Orin Ollama:
```bash
ssh jetbot@10.131.114.159
OLLAMA_NO_GPU=1 ollama serve
```
Leave running.

Terminal 6 — Orin SLAM+AI bridge (XML-RPC to Nano; no ROS on Orin):
```bash
ssh jetbot@10.131.114.159
export NANO_IP=10.131.114.184
export NANO_PORT=8000
export MQTT_BROKER_HOST=10.131.114.48
cd ~/MicroVIT/robot1/orin_ros2_compute
python3 src/robot1_slam_ai_bridge.py
```
Leave running.

Terminal 7 — Helper motor:
```bash
ssh jetbot@10.131.114.23
cd ~/MicroVIT/helper_obstacle_relay
./helper_motor_driver/run_helper_motor.sh
```
Leave running.

Terminal 8 — Helper LIVE SLAM:
```bash
ssh jetbot@10.131.114.23
export ROS_MASTER_URI=http://10.131.114.184:11311
export ROS_IP=$(hostname -I | awk '{print $1}')
source /opt/ros/melodic/setup.bash
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:~/MicroVIT/slam_support
roslaunch slam_support helper_slam_live.launch
```
Leave running.

Terminal 9 — Helper AI service:
```bash
ssh jetbot@10.131.114.23
export ROS_MASTER_URI=http://10.131.114.184:11311
export ROS_IP=$(hostname -I | awk '{print $1}')
export MQTT_BROKER_HOST=10.131.114.48
export HELPER_CONFIG=config/device_config_slam_ai.yaml
cd ~/MicroVIT/helper_robot
python3 src/helper_robot_ai_service.py
```
Leave running.

---

#### Monitor (Mac)

```bash
# Without SLAM / SLAM+AI
python3 tools/monitor_controller_messages.py --broker 10.131.114.48

# SLAM relay modes
mosquitto_sub -h 10.131.114.48 -t "helper_obstacle_relay/#" -t "robots/#" -t "controller/#" -v
```

---

## Production Deployment

### Systemd Services

Copy systemd service files and enable:

**Nano:**
```bash
sudo cp MicroVIT/robot1/nano_ros1_master/systemd/*.service /etc/systemd/system/
sudo systemctl enable robot1-nano.service
sudo systemctl enable robot1-nano-bringup.service
sudo systemctl start robot1-nano.service
sudo systemctl start robot1-nano-bringup.service
```

**Orin:**
```bash
sudo cp MicroVIT/robot1/orin_ros2_compute/systemd/*.service /etc/systemd/system/
sudo systemctl enable robot1-orin-ai.service
sudo systemctl start robot1-orin-ai.service
```

**Controller:**
```bash
sudo cp MicroVIT/controller_rpi/systemd/*.service /etc/systemd/system/
sudo systemctl enable controller-ai.service
sudo systemctl start controller-ai.service
```

**Helper Robot:**
```bash
sudo cp MicroVIT/helper_robot/systemd/*.service /etc/systemd/system/
sudo systemctl enable helper-robot-ai.service
sudo systemctl start helper-robot-ai.service
```

## Configuration

All configuration files are in YAML format under each component's `config/` directory:

- `common/config/mqtt_config.yaml` - MQTT broker and topic configuration
- `common/config/ros_config.yaml` - ROS topic and parameter configuration
- `robot1/nano_ros1_master/config/device_config.yaml` - Nano hardware configuration
- `robot1/orin_ros2_compute/config/device_config.yaml` - Orin AI configuration
- `controller_rpi/config/device_config.yaml` - Controller configuration
- `helper_robot/config/device_config.yaml` - Helper robot configuration

Environment variables (`.env` files) are used for sensitive settings like passwords and API keys.

## Message Flow

1. **Robot1 (Nano)** captures camera image and LiDAR data
2. **Robot1 (Nano)** publishes sensor data via XML-RPC to **Robot1 (Orin)**
3. **Robot1 (Orin)** processes image with MicroViT and generates AI message
4. **Robot1 (Orin)** publishes alert/telemetry to MQTT broker
5. **Controller** receives alert, analyzes, and publishes command
6. **Helper Robot** receives command and executes task

## Debugging

### Check Network Connectivity
```bash
cd MicroVIT/tools/diagnostics
./ping_all.sh
```

### Check ROS Topics
```bash
# ROS1 (Nano)
./check_topics.sh ros1

# ROS2 (Orin)
./check_topics.sh ros2
```

### Check MQTT
```bash
cd MicroVIT/tools/networking
python3 check_mqtt.py <broker_ip> <port>
```

### Test LiDAR
```bash
cd MicroVIT/tools/lidar
python3 uart_read_test.py /dev/ttyUSB0 115200
```

## Expected Topics

### ROS1 (Nano)
- `/cmd_vel` - Velocity commands
- `/scan` - LiDAR scan data
- `/odom` - Odometry data

### ROS2 (Orin)
- `/cmd_vel` - Velocity commands (bridged from ROS1)
- `/scan` - LiDAR scan data (bridged from ROS1)
- `/odom` - Odometry data (bridged from ROS1)

### MQTT Topics
- `robots/{robot_id}/telemetry` - Robot telemetry
- `robots/{robot_id}/alerts` - Obstacle/alert messages
- `robots/{robot_id}/status` - Robot status updates
- `robots/{robot_id}/commands` - Commands from controller
- `controller/analysis` - Controller analysis results
- `helper/tasks` - Tasks for helper robot
- `helper/status` - Helper robot status

## Troubleshooting

See `docs/troubleshooting.md` for detailed troubleshooting guides including:
- **LiDAR connection issues (80008000 / RESULT_OPERATION_TIMEOUT)** - See `docs/LIDAR_RESOLVE.md`; run `tools/lidar/detailed_lidar_checkup.sh` on the Nano.
- Camera initialization problems
- ROS topic connectivity
- MQTT broker connection
- Ollama GPU memory issues

### Quick LiDAR Fix

If `/scan` topic is not publishing:
1. Run detailed checkup on Nano: `scp tools/lidar/detailed_lidar_checkup.sh jetbot@<nano-ip>:~/` then `bash ~/detailed_lidar_checkup.sh` (see `docs/LIDAR_RESOLVE.md`).
2. Enable real LiDAR: `./tools/lidar/enable_real_lidar.sh enable 256000` (or `115200` if checkup shows that).
3. See `docs/LIDAR_RESOLVE.md` for power/baud steps.

## Project Structure

```
MicroVIT/
├── README.md                    # This file
├── docs/                        # Documentation
│   ├── STEP_BY_STEP_COMMANDS.md # File transfer & startup (With/Without SLAM)
│   ├── architecture.md          # Detailed architecture
│   ├── sequence_diagrams.md     # Message flow diagrams
│   └── troubleshooting.md       # Troubleshooting guides
├── common/                      # Shared code and configs
│   ├── config/                 # Common configuration files
│   ├── utils/                  # Shared utilities (MicroViT, etc.)
│   └── message_schema/         # Message schema definitions
├── robot1/                      # Robot1 components
│   ├── nano_ros1_master/       # Nano ROS1 master
│   ├── orin_ros2_compute/      # Orin ROS2 compute
│   └── bridge_ros1_ros2/       # ROS1-ROS2 bridge (XML-RPC)
├── controller_rpi/             # Controller (Raspberry Pi)
├── helper_robot/                # Helper Robot
├── tools/                       # Diagnostic and utility tools
│   ├── diagnostics/            # System diagnostics
│   ├── lidar/                  # LiDAR testing tools
│   └── networking/             # Network testing tools
└── logs/                        # Runtime logs (gitignored)
```

## License

[Add your license here]

## Support

For issues and questions, see `docs/troubleshooting.md` or check the logs in `logs/` directory.
