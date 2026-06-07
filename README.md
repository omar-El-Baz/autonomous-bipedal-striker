# 🤖 Autonomous Football-Kicking Bipedal Robot

![System Architecture](docs/The_Python_Brain.png) A real-time, vision-guided bipedal striker engineered to synchronize high-level OpenCV target tracking with low-level ESP32 kinematics execution. 

## 🎯 Engineering Objectives & Overview
Designing a functional bipedal striker requires maintaining dynamic stability during high-torque, ballistic movements. This project moves away from hardcoded blind animations and open-loop trajectories, implementing a dynamic **"Sense-Think-Act"** pipeline to achieve precise vision-kinematics synchronization.

**Key Performance Metrics:**
* **System Latency:** 85ms (End-to-End from frame acquisition to servo actuation)
* **Angular Accuracy:** 1.2° Mean Error (Target vs. Achieved physical joint angles)
* **Hardware:** ESP32, PCA9685, MG995 Servos, USB Webcam

---

## 🧠 System Architecture

The project is divided into three distinct operational layers:

### 1. The Optical Nerve & Brain (Python / OpenCV)
* **Vision Processing:** Captures real-time frames, applying HSV masking and contour detection to isolate the ball.
* **Targeting Logic:** Translates 2D pixel coordinates (X, Y) into a localized spatial depth map (X, Z).
* **State Machine:** Governs transitions between `SEARCHING`, `BLIND_APPROACH`, and `KICKING` states based on cooldowns and visual thresholds.

### 2. The Spinal Cord (MQTT Cloud Communication)
* **Telemetry:** 10Hz data stream publishing X/Z coordinates and system states to a HiveMQ cloud broker.
* **Dashboard:** A custom web-based UI (`index.html`) for real-time monitoring and manual Inverse Kinematics (IK) overrides.

### 3. The Muscle (C++ / ESP32 Firmware)
* **IK Solver:** Utilizes the Law of Cosines to dynamically calculate exact hip, knee, and ankle angles based on the target spatial coordinates.
* **FK Runtime Validation:** Performs a pre-actuation "sanity check" by calculating predicted foot coordinates. If the Euclidean error distance exceeds 0.5 cm, the command is safely discarded.
* **Parabolic Gait Trajectory:** Executes a smooth "lift and reach" motion, adjusting ankle tilt relative to the hip angle to maintain foot-to-floor parallelism and dynamic stability.

---

## ⚙️ Repository Structure

```text
├── src/
│   ├── vision_brain/       # OpenCV Python scripts (brain.py)
│   ├── firmware/           # ESP32 C++ code (muscle_control.ino)
│   └── dashboard/          # MQTT Web UI (index.html)
├── hardware/               # Schematics and STL files (if applicable)
├── docs/                   # System diagrams and performance charts
└── README.md

## 🚀 Installation & Setup

### Software Requirements

- Python 3.x
- OpenCV (`cv2`), `paho-mqtt`, `pyserial`
- Arduino IDE (with ESP32 board manager and `Adafruit_PWMServoDriver` library)

### Execution Steps

1. **Flash the ESP32:** Upload `src/firmware/muscle_control.ino` to the ESP32. Ensure the port mapping matches your hardware configuration.
2. **Launch Dashboard:** Open `src/dashboard/index.html` in a web browser to establish the MQTT connection.
3. **Run Vision System:** Connect your webcam and execute the Python brain:

```bash
python src/vision_brain/brain.py
```

---

## 🔮 Future Development

- **Active Balancing:** Integration of a 6-axis IMU for real-time orientation feedback and dynamic stability correction.
- **Spatial Awareness:** Implementation of low-power LIDAR for autonomous obstacle avoidance.

---

## 👥 The Team

- Omar El-Sayed
- Malak Gehad
- Moataz Ahmed

Developed as a Final Project for the **Embedded Systems** course at **Alexandria National University**.