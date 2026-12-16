# Quectel Pi M2 Space Exploration Robot

[English](README.md) | [简体中文](README_zh.md)

[![QuectelPi](https://img.shields.io/badge/Platform-Quectel%20Pi-blue)](https://github.com/Quectel-Pi/)

This demo is built on the Quectel Pi M2 development board with a Slamtec RPLIDAR C1, an MPU6050 IMU, a USB camera and a Hiwonder mecanum-wheel chassis. Without wheel encoders, it estimates motion through RF2O laser odometry fused with IMU data by an EKF, and provides indoor 2D mapping, autonomous localization/navigation and Frontier exploration. Users can view the map and robot status, drive manually, save/load maps, send navigation goals and start exploration from a phone or PC browser.

![Web operator UI with live SLAM](assets/demo-ros2-slam-robot.jpg)

**Demo video:**

https://github.com/user-attachments/assets/da30dcda-ff72-406a-8190-1728cfaab3e5

---

## Features

- **Omnidirectional mecanum drive**: forward, backward, lateral and in-place rotation through four DC motors on the Hiwonder expansion board.
- **Encoder-free odometry**: RF2O laser odometry + MPU6050 angular rate + robot_localization EKF.
- **2D LiDAR mapping**: SLAM Toolbox live mapping, map saving, saved-map navigation and resume mapping.
- **Autonomous navigation**: Nav2 goal navigation with DWA local planning; a forward stop guard handles obstacle hold, clear-and-resume and a 30 s detour window.
- **Frontier exploration**: automatically selects unknown-area boundaries and dispatches Nav2 goals.
- **Phone/PC web UI**: map, camera, tasks and system pages with ZH/EN switching, E-stop, battery voltage and idle session exit.
- **Out-of-the-box deployment**: prebuilt ARM64 Docker image plus a minimal runtime package with deploy, verify and rollback scripts, and an AI deployment skill.
- **3D-printed mounts**: STL models for the camera bracket and the RPLIDAR C1 bracket.

---

## Hardware

| No. | Part | Qty | Specification |
| --- | --- | --- | --- |
| 1 | Quectel Pi M2 board | 1 | 4 GB RAM, 6 TOPS |
| 2 | Hiwonder mecanum car kit | 1 | Four-wheel mecanum chassis, four DC motors and expansion board |
| 3 | Slamtec C1 LiDAR | 1 | RPLIDAR C1 with USB adapter |
| 4 | MPU6050 IMU | 1 | 6-axis IMU, I2C address 0x68 |
| 5 | USB camera | 1 | UVC, driver-free |
| 6 | Mounts | 1 set | Camera bracket and LiDAR bracket; STL files under `hardware/brackets/` |
| 7 | Fasteners | 1 set | M3×8 screws ×6 (brackets), M2.5×8+6 brass standoffs ×4 (LiDAR) |

**Wiring**

- The M2 is plugged directly into the Hiwonder expansion board through the 40-pin header; UART and I2C go through this header (`/dev/ttyS1`, `/dev/i2c-3`).
- The four DC motors connect to the expansion board motor channels M1–M4.
- The MPU6050 connects to the expansion board IIC port with jumper wires (`/dev/i2c-3`, address 0x68).
- The RPLIDAR C1 connects to the M2 USB port through its USB adapter (`/dev/ttyUSB0`).
- The USB camera connects to the M2 USB port (`/dev/video0`).
- Connect Ethernet for deployment and log collection; unplug it before any driving session.

**Assembly**

Follow the chassis, motor, mecanum wheel and battery box steps in the [Smart Vision Car assembly guide](https://www.quectel.com.cn/quectel-pi-demo/%e6%99%ba%e8%83%bd%e8%a7%86%e8%a7%89%e5%b0%8f%e8%bd%a6).

- This demo does not install the ultrasonic sensor, servo gimbal or four-channel line-tracking sensor.
- Fix the camera bracket and the LiDAR bracket to the chassis with M3×8 screws (6 total); use the M2.5×8+6 brass standoffs to mount the RPLIDAR C1 on its bracket.
- Point the camera lens forward; mount the RPLIDAR C1 on its bracket with the scan plane horizontal.
- The bracket and cables must not block the 360° scan, and the camera view must not be blocked by the LiDAR or cables.
- Disconnect the battery before assembly and make sure no screw touches a motor, wheel or battery.

---

## Quick Start

Requirements:

- Quectel Pi M2 with Debian 13 ARM64 and Docker installed;
- Python 3 with `python3-venv`, curl, tar, user-level systemd and SSH;
- `eth0` for wired networking, `/dev/video0` for the camera, at least 3 GB free on the root partition;
- A phone or PC that can join the robot Wi-Fi hotspot (default `192.168.4.1`).

The release consists of four files: the ARM64 image, its checksum, the minimal runtime package and its checksum.

### Option 1: Download directly on the M2 (recommended, no dev machine)

```bash
mkdir -p ~/projects/dist && cd ~/projects/dist
base=<download-url>
for f in demo-ros2-slam-robot-humble-arm64.tar \
         demo-ros2-slam-robot-humble-arm64.tar.sha256 \
         demo-ros2-slam-robot-m2-runtime.tar.gz \
         demo-ros2-slam-robot-m2-runtime.tar.gz.sha256; do
  curl -fLO "$base/$f"
done
sha256sum -c demo-ros2-slam-robot-humble-arm64.tar.sha256 \
            demo-ros2-slam-robot-m2-runtime.tar.gz.sha256
tar -xzf demo-ros2-slam-robot-m2-runtime.tar.gz
```

If the board has no internet access, download the files on a PC and copy them to `~/projects/dist/` via SCP or a USB drive, keeping the four files and the `m2-runtime/` directory layout.

### Option 2: Push from a development machine

```bash
board='user@host'
sha256sum -c demo-ros2-slam-robot-m2-runtime.tar.gz.sha256 &&
  tar -xzf demo-ros2-slam-robot-m2-runtime.tar.gz &&
  bash m2-runtime/scripts/push.sh \
    --image-tar demo-ros2-slam-robot-humble-arm64.tar --board "$board"
```

`push.sh` only copies the release files over SCP, verifies them under `~/projects/dist/` on the M2 and extracts the runtime package.

### First-time installation

Make sure there is no previous service, project source tree or calibrated motor configuration. Run `loginctl enable-linger "$USER"` on the M2 if Linger is disabled, and keep Ethernet connected.

```bash
# Run on the M2 (with Option 2, prefix with: ssh "$board" '...')
bash ~/projects/dist/m2-runtime/scripts/deploy.sh --initial
```

The script runs a preflight check, loads the image, creates `.venv`, installs pyserial offline, prepares runtime directories and enables the resident service. The default configuration keeps `hardware_enabled=false`, so the page and perception chain can be verified but the wheels will not move; enable the motors after on-site calibration and a safety check.

### Update, verify and roll back

Run these commands on the M2; from a development machine, wrap them with `ssh "$board" '...'`.

```bash
bash ~/projects/dist/m2-runtime/scripts/deploy.sh           # update an existing service
bash ~/projects/dist/m2-runtime/scripts/verify.sh --wait 30 # verify standby and image consistency
bash ~/projects/dist/m2-runtime/scripts/rollback.sh         # roll back to the previous release
```

Updates preserve `.venv`, maps, run records and the motor configuration; a failed update automatically restores the previous release.

### Run

The resident service starts automatically on boot. Join the robot hotspot and open:

```text
http://192.168.4.1:8767/
```

1. Park the robot, clear the area and keep the power switch within reach.
2. Unplug Ethernet, tap **Start session** and choose live mapping or a saved map.
3. Drive manually, run autonomous exploration or select a navigation goal.
4. Stop the task, confirm the robot is stationary, save the map, end the session and reconnect Ethernet.

**Expected result**: the standby page shows the latest saved map preview and live battery voltage; an active session shows the SLAM map, robot pose, laser points, navigation path and camera stream.

### Build from source (developers)

Docker Buildx, ARM64 build support, Python 3 with pip and network access are required.

```bash
bash skills/rover-slam-deploy/scripts/fetch.sh --build
```

The build uses field image `24cfe56acd65` as the dependency baseline. Keep [docker/locks/](docker/locks/) and [package-lock.json](frontend/package-lock.json) with the source. The [Dockerfile](Dockerfile) pins base image digests and the lidar driver and RF2O commits. The locks cover ARM64 system packages, build-stage overrides, Python wheels and frontend dependencies. The build stops if a required artifact is unavailable or fails verification. Matching versions do not guarantee identical image archive hashes.

The build writes the image, the minimal runtime package and their checksums to `dist/`.

### AI-assisted deployment

Hand the `skills/rover-slam-deploy/` directory to a Skill-capable AI assistant and provide the board SSH address, an image download URL or a local image archive (optionally the source repository). The assistant follows `SKILL.md` to fetch the release, push it, run preflight, install or update, verify and roll back.

The AI only deploys and verifies; it must not start sessions, drive, navigate or explore on behalf of on-site operators.

**Developer documents**

- Deployment and operations: `skills/rover-slam-deploy/SKILL.md`
- Configuration reference: [assets/CONFIGURATION.md](assets/CONFIGURATION.md)
- Design, operation and test documents: see the Feishu demo document (link to be added)

---

## Project layout

```text
demo-ros2-slam-robot/
├── src/rover_control/        # chassis, IMU, stop guard, corridor gate
├── src/rover_web/            # FastAPI, WebSocket, sessions, maps, navigation
├── src/frontier_exploration/ # frontier selection and exploration session
├── frontend/                 # Vue 3 + TypeScript operator UI
├── launch/                   # sensor, mapping, navigation and camera launch files
├── config/                   # Nav2, SLAM, EKF, AMCL and camera parameters
├── docker/                   # board launcher and systemd user unit
├── skills/rover-slam-deploy/ # deploy, verify, rollback and AI skill
├── hardware/brackets/        # camera and LiDAR bracket STL files
├── web/                      # read-only preview and test pages
├── assets/                   # README images and configuration reference
├── dist/                     # local release artifacts (not committed)
├── README.md                 # English
└── README_zh.md              # Chinese
```

---

## Reporting issues

If you run into problems, please post on the [Quectel official forum](https://forumschinese.quectel.com/c/quectel-pi/58) for technical support.

**Repository:** https://github.com/weltonjiang/demo-ros2-slam-robot

Issues and pull requests are welcome in the [GitHub Issues](https://github.com/weltonjiang/demo-ros2-slam-robot/issues).
