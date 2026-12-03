# Autonomous Drone Navigation & Vision-Guided Precision Landing

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange)
![Python](https://img.shields.io/badge/Python-3.x-blue)
![YOLO](https://img.shields.io/badge/YOLO-YOLO11n-purple)
![ONNX](https://img.shields.io/badge/ONNX-Runtime-green)
![Status](https://img.shields.io/badge/Project-Simulation-success)

A ROS 2-based autonomous drone simulation combining **A\* path planning, LiDAR-based obstacle detection, dynamic replanning, and YOLO11n-powered vision-guided precision landing** in Gazebo.

The system integrates autonomous navigation and computer vision into a unified mission pipeline, enabling a simulated quadcopter to navigate complex environments, respond to unexpected obstacles, detect a landing pad, and perform a controlled descent.

---

## Key Features

- **Autonomous Navigation:** A* path planning with waypoint-based navigation.
- **Dynamic Replanning:** LiDAR-based obstacle detection, recovery, and route regeneration.
- **Computer Vision:** Real-time landing-pad detection using a pretrained YOLO11n ONNX model.
- **Precision Landing:** Camera-guided alignment and controlled descent.
- **Mission Orchestration:** Automatic control handover between navigation and landing controllers.
- **Sensor Integration:** LiDAR, camera, odometry, and contact feedback.
- **Safety Mechanisms:** Obstacle recovery, safety pauses, and sensor monitoring.
- **Observability:** Live camera visualization, position monitoring, and mission logs.
- **Modular Architecture:** Independent ROS 2 components for planning, navigation, perception, and landing.

---

## System Architecture

```mermaid
flowchart TD
    A[Mission Initialization] --> B[A* Path Planner]
    M[Environment Map] --> B
    B --> C[Waypoint Navigation]
    L[LiDAR Sensor] --> D{Obstacle Detected?}
    C --> D
    D -->|Yes| E[Safety Pause and Recovery]
    E --> F[Dynamic Replanning]
    F --> B
    D -->|No| G{Goal Reached?}
    G -->|No| C
    G -->|Yes| H[Mission Handover]

    H --> I[Precision Landing Controller]
    J[Camera Feed] --> K[YOLO11n ONNX Inference]
    K --> P[Landing Pad Detection]
    P --> I
    O[Odometry] --> I
    Q[Contact Feedback] --> I

    I --> R[Landing Pad Alignment]
    R --> S[Controlled Descent]
    S --> T[Landing]
```

The diagram represents the conceptual mission workflow. The system separates path planning, navigation, perception, mission coordination, and landing into independent components.

For detailed implementation information, refer to [System Architecture](docs/ARCHITECTURE.md).

---

## Mission Workflow

### Phase 1 — Autonomous Navigation

- Generate a path using the A* search algorithm.
- Navigate through planned waypoints.
- Monitor drone position using odometry.
- Continuously process LiDAR sensor data.

### Phase 2 — Obstacle Detection and Recovery

When an unexpected obstacle is detected:

1. Pause or stop navigation.
2. Execute obstacle recovery logic.
3. Generate an updated path.
4. Resume waypoint navigation.

The number of waypoints may change following dynamic replanning.

### Phase 3 — Vision-Guided Precision Landing

After reaching the navigation goal:

1. Transfer control to the landing controller.
2. Process camera images using YOLO11n.
3. Detect the landing pad.
4. Align the drone with the detected pad center.
5. Gradually reduce altitude.
6. Use odometry and contact feedback during landing.

---

## Simulation Environment

| Parameter | Configuration |
|---|---|
| Simulator | Gazebo Harmonic |
| Robotics Framework | ROS 2 Jazzy |
| Navigation Goal | (5, 5) m |
| Landing Pad Position | (6, 6) m |
| Flight Altitude | 2 m |
| Path Planning | A* Search |
| Obstacle Detection | LiDAR |
| Object Detection | YOLO11n |
| Inference Engine | ONNX Runtime |

---

## Technology Stack

| Component | Technology |
|---|---|
| Programming Language | Python |
| Robotics Middleware | ROS 2 Jazzy |
| Physics Simulation | Gazebo Harmonic |
| Path Planning | A* Search Algorithm |
| Computer Vision | OpenCV, YOLO11n |
| Model Inference | ONNX Runtime |
| Sensor Processing | LiDAR, Camera, Odometry |
| Numerical Computing | NumPy |
| ROS–Gazebo Integration | ROS GZ Bridge |
| Automation | Bash |
| Version Control | Git, GitHub |

---

## Getting Started

### Prerequisites

Ensure the following dependencies are installed:

- Ubuntu
- ROS 2 Jazzy
- Gazebo Harmonic
- Python 3
- Git

Required ROS–Gazebo packages:

```text
ros_gz_bridge
ros_gz_image
ros_gz_interfaces
```

Required Python packages:

```text
rclpy
numpy
opencv-python
onnxruntime
```

Additional vision dependencies are listed in:

```text
requirements-vision.txt
```

The launch scripts support a project-local `.venv` or an existing compatible `~/drone_landing_venv`.

The scripts do not modify your existing ROS workspace.

### 1. Obtain the Repository

Clone this repository using its GitHub clone URL or download and extract the ZIP archive.

Navigate to the project directory:

```bash
cd ros2-autonomous-drone
```

### 2. Launch the Autonomous Mission

```bash
bash launch_mission.sh
```

Wait until the following message appears:

```text
Mission processes launched
```

Then click **Play** in Gazebo.

> Opening the Gazebo world independently does not initialize the autonomous drone controllers.

### 3. Visualize Landing-Pad Detection

Open a new terminal inside the project directory:

```bash
bash view_landing_camera.sh
```

The camera viewer displays the live camera feed and landing-pad detection.

Press `q` to close the viewer.

### 4. Monitor Drone Position

Open another terminal:

```bash
bash position.sh
```

This displays the current drone position.

### 5. Stop the Mission

Press `Ctrl+C` in the mission terminal.

Mission logs are available in:

```text
mission_logs/
```

These logs can help diagnose startup errors, sensor failures, safety pauses, and landing issues.

For detailed setup and troubleshooting instructions, see [Run and Verify](docs/RUN_AND_VERIFY.md).

---

## Repository Structure

```text
ros2-autonomous-drone/
│
├── src/
│   ├── drone_controller/
│   │   └── drone_controller/
│   │       ├── dynamic_navigation.py
│   │       ├── navigation_handoff.py
│   │       ├── mission_router.py
│   │       └── mission_landing.py
│   │
│   └── drone_description/
│       └── worlds/
│           └── autonomous_drone_mission.sdf
│
├── vision_landing_assets/
│   ├── live_landing_detector.py
│   ├── landing_camera_viewer.py
│   └── yolo11n_landing_model.onnx
│
├── maps/
├── tests/
├── report_screenshots/
│
├── docs/
│   ├── ARCHITECTURE.md
│   ├── RUN_AND_VERIFY.md
│   ├── PROJECT_VERIFICATION.md
│   ├── WEIGHTS_SHA256.txt
│   └── SUBMISSION_GUIDE.md
│
├── launch_mission.sh
├── view_landing_camera.sh
├── position.sh
├── requirements-vision.txt
├── LICENSE
└── README.md
```

---

## Core Implementation

| Module | Responsibility |
|---|---|
| `dynamic_navigation.py` | A* path planning and route generation |
| `navigation_handoff.py` | Waypoint navigation, obstacle recovery, and replanning |
| `mission_router.py` | Mission coordination and controller handover |
| `mission_landing.py` | Vision-guided alignment and landing control |
| `live_landing_detector.py` | YOLO11n-based landing-pad detection |
| `landing_camera_viewer.py` | Live camera and detection visualization |
| `yolo11n_landing_model.onnx` | Pretrained object detection model |
| `autonomous_drone_mission.sdf` | Gazebo simulation environment |
| `launch_mission.sh` | Mission startup and process orchestration |

---

## Computer Vision Pipeline

The precision landing system uses a pretrained YOLO11n model exported to ONNX.

```mermaid
flowchart LR
    A[Camera Feed] --> B[Image Processing]
    B --> C[YOLO11n Inference]
    C --> D[Landing Pad Detection]
    D --> E[Pad Center Estimation]
    E --> F[Landing Controller]
    F --> G[Alignment and Descent]
```

The detected landing-pad location provides visual feedback to the landing controller, which is designed to align the drone and perform a controlled descent.

**Model information:**

- Architecture: YOLO11n
- Model format: ONNX
- Inference engine: ONNX Runtime
- Application: Landing-pad detection
- Model training: Pretrained model used as provided

No additional model training was performed, and no new detection accuracy is claimed.

The model checksum is available in [WEIGHTS_SHA256.txt](docs/WEIGHTS_SHA256.txt).

---

## Engineering Challenges Addressed

### Autonomous Path Planning

Generating navigable paths using A* search while accounting for known environmental obstacles.

### Dynamic Obstacle Handling

Responding to unexpected obstacles through LiDAR-based detection, recovery, and route replanning.

### Multi-Sensor Integration

Combining LiDAR, camera images, odometry, and contact information within a ROS 2-based architecture.

### Controller Coordination

Managing the transition from autonomous navigation to vision-guided landing through dedicated mission orchestration.

### Vision-Based Control

Using neural-network inference to detect a landing target and provide feedback for drone alignment and descent.

---

## Screenshots and Demonstration

Simulation and experimental screenshots are available in the [report_screenshots](report_screenshots/) directory.

The repository includes the Gazebo environment, navigation algorithms, vision model, landing controller, and launch scripts required to reproduce the simulation.

---

## Testing and Verification

The repository includes verification checks covering:

- Source code validity.
- Required file availability.
- Internal file references.
- Project configuration consistency.

Verification results and known limitations are documented in [PROJECT_VERIFICATION.md](docs/PROJECT_VERIFICATION.md).

Static verification does not guarantee successful end-to-end autonomous flight. The complete mission should be validated in a compatible ROS 2 and Gazebo environment.

---

## Technical Documentation

| Document | Description |
|---|---|
| [Architecture](docs/ARCHITECTURE.md) | System architecture, ROS 2 nodes, navigation, and landing |
| [Run and Verify](docs/RUN_AND_VERIFY.md) | Installation, execution, and troubleshooting |
| [Project Verification](docs/PROJECT_VERIFICATION.md) | Verification results and known limitations |
| [Model Checksum](docs/WEIGHTS_SHA256.txt) | SHA-256 checksum of the ONNX model |
| [Submission Guide](docs/SUBMISSION_GUIDE.md) | Demonstration instructions and important files |

---

## Future Improvements

- SLAM-based environment mapping.
- Advanced trajectory planning and smoothing.
- Improved obstacle avoidance in dynamic environments.
- Multi-drone mission coordination.
- Automated simulation benchmarking.
- Landing accuracy and mission completion evaluation.
- Hardware-in-the-loop testing.

---

## Project Scope and Limitations

This project is developed for simulation, research, and educational purposes.

- The YOLO11n model is pretrained and used without additional training.
- No new model accuracy or real-world flight performance is claimed.
- Simulation performance may depend on hardware and environment configuration.
- Successful static verification does not guarantee successful autonomous flight or landing.

This system is not designed or certified for real-world drone operation.

---

## License

This project follows the license specified in the [LICENSE](LICENSE) file and the individual license files within its packages.

Third-party components and pretrained models remain subject to their respective license terms.

---

## Author

**Awnish Kumar**

B.Tech — Computer Science and Engineering  
Indian Institute of Information Technology Vadodara

[GitHub](https://github.com/awnishkr)