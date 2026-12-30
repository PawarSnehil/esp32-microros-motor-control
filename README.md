# ESP32 motor control with micro-ROS

What happens when velocity commands stop arriving? I built a C++ test to follow a 60 RPM step through a simulated encoder, a command dropout and a 32-bit clock wrap.

![A simulated motor follows a 60 RPM step until the watchdog clears the target at 2.79 seconds](bench/response.svg)

The watchdog clears the command after one second without an update. The simulated shaft takes longer to slow down. Between 1.1 and 1.8 seconds the mean signed error was 0.03 RPM, while the mean absolute error was 0.38 RPM. The difference matters because positive and negative errors cancel.

## Run the simulation

```sh
cd bench
g++ -std=c++17 -Wall -Wextra step.cpp -o step
./step
python3 plot.py
```

The test needs no serial connection. [Test assumptions](bench/README.md) · [Sampled telemetry](bench/telemetry.csv) · [Watchdog logic](bench/drive.hpp)

## Hardware setup

The instructions below describe the original hardware project. The simulated results above give no measurement of physical motor accuracy.

This project enables control of DC motors using ESP32 microcontroller with micro-ROS over USB serial connection. The system integrates with ROS 2 for robot visualization and teleoperation.

---

## Prerequisites

Before running the system, ensure you have:
- ESP32 board connected via USB
- ROS 2 installed (Humble/Foxy)
- micro-ROS agent installed
- DC motors properly wired to ESP32

---

## System Architecture

The system consists of three main components:
1. **Micro-ROS Agent** - Establishes communication bridge between ESP32 and ROS 2
2. **Robot Description & Visualization** - Displays robot model and state
3. **Teleoperation Node** - Allows keyboard control of the robot

---

## Running the System

The system requires **three terminals** running simultaneously:

### Terminal 1: Launch Micro-ROS Agent (ESP32 Connection)

First, establish the connection with your ESP32 board:

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0
```

**What this does:**
- Connects to ESP32 via USB serial port (`/dev/ttyUSB0`)
- Establishes micro-ROS communication bridge
- Enables ROS 2 topics on the ESP32 microcontroller

> **Note:** If `/dev/ttyUSB0` doesn't work, check your device with `ls /dev/ttyUSB*` or `ls /dev/ttyACM*`

**Expected Output:**
```
[micro_ros_agent]: Successfully connected to ESP32
[micro_ros_agent]: Serial port opened: /dev/ttyUSB0
```

---

### Terminal 2: Launch Robot Visualization

Open a second terminal and navigate to your workspace:

```bash
cd micro-ros_motors_dc
source install/setup.bash
ros2 launch my_bot_description display.launch.py
```

**What this does:**
- Launches RViz for robot visualization
- Loads the robot URDF/model description
- Displays robot joints and links
- Shows real-time robot state updates

---

### Terminal 3: Control the Robot

#### Step 1: Verify ROS 2 Topics

Before controlling, verify that topics are available:

```bash
ros2 topic list
```

**Expected topics:**
```
/cmd_vel
/joint_states
/robot_description
/tf
/tf_static
```

#### Step 2: Launch Keyboard Teleoperation

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

**What this does:**
- Enables keyboard control of the robot
- Publishes velocity commands to `/cmd_vel` topic
- ESP32 receives commands and controls DC motors accordingly

---

## Keyboard Controls

Once teleoperation is running, use these keys:

```
Moving around:
   u    i    o
   j    k    l
   m    ,    .

u/o : Forward + Turn Left/Right
i   : Forward
j/l : Turn Left/Right
k   : Stop
m/. : Backward + Turn Left/Right
,   : Backward

q/z : Increase/Decrease max speeds by 10%
w/x : Increase/Decrease only linear speed by 10%
e/c : Increase/Decrease only angular speed by 10%

CTRL+C to quit
```

---

## Launch Sequence

**Important:** Follow this order:

1. ✅ **First** - Connect ESP32 (Terminal 1)
   ```bash
   ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0
   ```
   
2. ⏳ Wait for "Successfully connected" message

3. ✅ **Second** - Launch Robot Visualization (Terminal 2)
   ```bash
   cd micro-ros_motors_dc
   source install/setup.bash
   ros2 launch my_bot_description display.launch.py
   ```

4. ⏳ Wait for RViz to fully load

5. ✅ **Third** - Check Topics & Launch Teleop (Terminal 3)
   ```bash
   ros2 topic list
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   ```

---

## Troubleshooting

### Issue: "Permission denied" on `/dev/ttyUSB0`
**Solution:** Add your user to the dialout group
```bash
sudo usermod -aG dialout $USER
# Logout and login again
```

Or use sudo temporarily:
```bash
sudo ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0
```

### Issue: "Device not found" or wrong port
**Solution:** Find the correct USB port
```bash
ls /dev/ttyUSB*
ls /dev/ttyACM*
```
Use the port that appears (e.g., `/dev/ttyUSB1` or `/dev/ttyACM0`)

### Issue: ESP32 not responding or no topics visible
**Solution:** 
1. Check `ros2 topic list` - if `/cmd_vel` is missing, restart the micro-ROS agent
2. Verify ESP32 has micro-ROS firmware flashed correctly
3. Check USB cable and connections
4. Press the RESET button on ESP32

### Issue: "Package not found" error
**Solution:** Make sure you've sourced the workspace
```bash
cd micro-ros_motors_dc
source install/setup.bash
```

### Issue: Robot not moving with keyboard commands
**Solution:** 
1. Verify topic is publishing:
   ```bash
   ros2 topic echo /cmd_vel
   ```
2. Check ESP32 serial monitor for incoming messages
3. Ensure DC motors are properly wired and powered

---

## Verify Communication

To check if everything is working:

```bash
# Check active topics
ros2 topic list

# Monitor velocity commands
ros2 topic echo /cmd_vel

# Check node connections
ros2 node list

# View topic info
ros2 topic info /cmd_vel
```

---

## Project Structure

```
micro-ros_motors_dc/
├── src/
│   └── my_bot_description/
│       ├── launch/
│       │   └── display.launch.py
│       ├── urdf/
│       │   └── robot.urdf
│       ├── meshes/
│       └── config/
├── install/
│   └── setup.bash
└── README.md
```

---


## Notes

- All three terminals must remain open during operation
- Always connect ESP32 (Terminal 1) before launching other nodes
- Press `Ctrl+C` in each terminal to stop the respective components
- Make sure ESP32 has the correct micro-ROS firmware flashed
