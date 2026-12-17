# Autonomous Drone — ROS 2 Humble Stack

Multi-arch (`amd64` / `arm64`) **ROS 2 Humble** Docker setup for GPS-denied indoor flight (stable hover and 4 m autonomous translation) running on a **Raspberry Pi 5** paired with a **Pixhawk 6C** (ArduCopter 4.7.2).

Everything lives in Docker so teammates can develop on WSL2/Linux and deploy to the Pi with the exact same environment (OpenCV, Eigen, `pymavlink`).

---

## Hardware & Wiring

* **Companion computer:** Raspberry Pi 5 (Ubuntu Server 24.04 `arm64`)
* **Flight controller:** Pixhawk 6C, ArduCopter 4.7.2 (white arrow facing forward)
* **Radio:** FrSky Taranis X9 Lite (ACCESS, SBUS receiver)
* **Sensors:** MTF-02P optical flow / rangefinder, ICM-42688-P SPI IMU, IMX296 global shutter camera(s) *(in integration)*

### Pixhawk 6C Port Map

| Pixhawk Port | ArduPilot Serial | Connected Device | Key Parameters |
| :--- | :--- | :--- | :--- |
| `TELEM1` | `SERIAL1` | MTF-02P (optical flow + rangefinder) | `SERIAL1_BAUD = 115` (115200) |
| `TELEM2` | `SERIAL2` | Raspberry Pi 5 (MAVLink) | `SERIAL2_PROTOCOL = 2`, `SERIAL2_BAUD = 115`, `BRD_SER2_RTSCTS = 0` |
| `TELEM3` | `SERIAL5` | 433 MHz telemetry radio (Mission Planner) | `SERIAL5_BAUD = 57` (57600) |

### UART Wiring (`TELEM2` ↔ Raspberry Pi 5)

| Pixhawk 6C (`TELEM2`) | Signal | Raspberry Pi 5 Header | Linux Device |
| :--- | :--- | :--- | :--- |
| Pin 2 (`TX`) | TX → RX | Physical Pin 10 (`GPIO 15` / `RXD0`) | `/dev/ttyAMA0` |
| Pin 3 (`RX`) | RX ← TX | Physical Pin 8 (`GPIO 14` / `TXD0`) | `/dev/ttyAMA0` |
| Pin 6 (`GND`) | Ground | Physical Pin 6 (`GND`) | Common ground |

---

## Radio Setup (Taranis X9 Lite + Mission Planner)

Before testing switches, make sure `CH5`, `CH6`, and `CH7` are actually bound inside the radio's **`MIXES`** menu (100% weight). Otherwise they stay stuck at `-100.0`.

| Channel | Switch | Mission Planner Setup | Behavior |
| :--- | :--- | :--- | :--- |
| `CH5` | `SA` | Flight Mode 1 = `Stabilize`, Mode 6 = `Guided` *(click `Save Modes`)* | Up (~982 µs): manual `Stabilize` · Down (~2012 µs): autonomous `Guided` |
| `CH6` | `SB` | `RC6_OPTION = 153` (Arm/Disarm) | Up: disarmed · Down: armed *(avoid the middle position)* |
| `CH7` | `SC` | `RC7_OPTION = 31` (Motor Emergency Stop) | Up: normal · Down: instant motor cut |

> Arming in `Stabilize` spins motors at idle and gives instant manual recovery. In `Loiter` or `Guided`, ArduCopter keeps motors stopped at zero throttle while landed—that's expected.

---

## 1. One-Time Setup

### Host Prerequisites (Fresh Pi or WSL2)
```bash
sudo apt update
sudo apt install -y git docker.io docker-compose-v2
sudo usermod -aG docker $USER
newgrp docker
```

### Enable `/dev/ttyAMA0` on the Raspberry Pi 5

1. **Connect over SSH:**
   ```bash
   ssh drone@ubuntu.local
   ```

2. **Turn on `uart0` and check the device exists** (reboot with `sudo reboot` if added):
   ```bash
   ls -l /dev/ttyAMA0
   grep -n "uart0" /boot/firmware/config.txt || echo "dtparam=uart0=on" | sudo tee -a /boot/firmware/config.txt
   ```

3. **Free `/dev/ttyAMA0` from the Linux login console:**
   ```bash
   sudo cp /boot/firmware/cmdline.txt /boot/firmware/cmdline.txt.bak
   sudo systemctl disable --now serial-getty@ttyAMA0.service
   sudo sed -i 's/console=serial0,[0-9]\+ //g; s/console=ttyAMA0,[0-9]\+ //g' /boot/firmware/cmdline.txt
   ```
   <details>
   <summary>Restore default serial console</summary>

   ```bash
   sudo cp /boot/firmware/cmdline.txt.bak /boot/firmware/cmdline.txt
   sudo systemctl enable --now serial-getty@ttyAMA0.service
   ```
   </details>

4. **Smoke-test raw MAVLink traffic at 115200 baud:**
   ```bash
   sudo stty -F /dev/ttyAMA0 115200 raw -echo
   sudo head -c 64 /dev/ttyAMA0 | xxd
   ```
   *You should see MAVLink v2 frames starting with `fd`.*

---

## 2. Build & Run

1. **Clone the repo and start the container:**
   ```bash
   git clone [https://github.com/H13-cmd/drone_autonome.git](https://github.com/H13-cmd/drone_autonome.git)
   cd ~/drone_autonome
   docker compose up -d
   ```
   *(Add `--build` whenever `Dockerfile` changes.)*

2. **Enter the container and build the workspace:**
   ```bash
   docker compose exec drone bash
   source /opt/ros/humble/setup.bash
   cd /ros2_ws
   colcon build --symlink-install
   source /ros2_ws/install/setup.bash
   ```
   *(Tip: pass `--cmake-force-configure` after adding new C++ headers, e.g., inside `imu_driver`.)*

3. **Launch the stack (two terminals on the Pi, propellers OFF for bench tests):**

   **Terminal 1 — URDF + MAVLink bridge:**
   ```bash
   docker compose exec drone bash
   source /ros2_ws/install/setup.bash
   ros2 launch drone_bringup banc.launch.py port:=/dev/ttyAMA0 baudrate:=115200 auto_level_cal:=false
   ```

   **Terminal 2 — Guidance state machine (10 Hz, bench mode):**
   ```bash
   docker compose exec drone bash
   source /ros2_ws/install/setup.bash
   ros2 run mission_guidance guidance_node --ros-args -p auto_takeoff:=false
   ```

4. **Quick sanity check (optional third terminal):**
   ```bash
   docker compose exec drone bash
   source /ros2_ws/install/setup.bash
   ros2 node list
   ros2 topic list
   ros2 topic echo /imu/data_raw
   ```
   *(Run the SPI IMU driver standalone anytime with `ros2 run imu_driver imu_node`.)*

---

## Repository Structure & Scaling Conventions

```text
drone_autonome/
├── Dockerfile                  # Multi-arch ROS 2 Humble image (OpenCV, Eigen, pymavlink)
├── docker-compose.yml          # Service `drone` (`drone_dev`), host net, ./src mount, /dev/ttyAMA0
└── src/
    ├── drone_description/      # URDF & TF frames (base_link, imu_link, mtf02p_link, camera_*)
    ├── drone_bringup/          # Launch entrypoints (`banc.launch.py`: port, baudrate, auto_level_cal)
    ├── mavlink_bridge/         # Python bridge (`mavlink_node.py`): telemetry + optional auto-level
    ├── mission_guidance/       # 10 Hz state machine (`guidance_node.py`): WAIT_READY → HOVER → MOVE_4M
    └── imu_driver/             # C++ high-rate SPI IMU driver (ICM-42688-P)
```

To keep the repo easy to scale as we add cameras, vision/VIO, and new sensors:
* **One subsystem, one package.** Drop new drivers (e.g., camera nodes) into their own package under `src/` with a dedicated launch file before wiring them into `drone_bringup`.
* **Branch per feature or teammate.** Keep `main` bench-verified; develop on `dev/<name>` or `feat/<topic>`, rebase often (`git fetch origin && git pull --rebase origin main`), and rebuild before opening a merge.
* **Keep `auto_level_cal:=false` by default.** Calibrate accel, level, and compass in Mission Planner after any mechanical rebuild so software restarts never overwrite good sensor offsets.

---

## Pre-Flight Sanity Checklist

- [ ] **Props off** for all calibration, motor direction, and ROS 2 bench checks.
- [ ] **Level / accel / compass** calibrated with the LiPo strapped in its flight position.
- [ ] **Quad X motor order & spin direction** verified in Mission Planner *Motor Test*.
- [ ] **Failsafes enabled** (radio loss → Land; 4S LiPo: `BATT_LOW_VOLT = 14.2`, `BATT_CRT_VOLT = 13.6` → Land).
- [ ] **Rangefinder > 0.5 m** and `guidance_node` cleanly aborts back to `WAIT_READY` when flipping `SA` to `Stabilize`.

---

## Troubleshooting

* **`Permission denied (publickey)` on `git push`:** Switch the remote to HTTPS and sign in with GitHub CLI:
  ```bash
  git remote set-url origin [https://github.com/H13-cmd/drone_autonome.git](https://github.com/H13-cmd/drone_autonome.git)
  gh auth login && gh auth setup-git
  git push
  ```
* **No MAVLink traffic or garbled bytes on `/dev/ttyAMA0`:** Confirm `serial-getty@ttyAMA0.service` is disabled, `BRD_SER2_RTSCTS = 0`, and both Pixhawk (`SERIAL2_BAUD = 115`) and ROS 2 use `115200`.
* **Switches do nothing in Mission Planner:** Check the `MIXES` menu on the Taranis—`CH5 → SA`, `CH6 → SB`, `CH7 → SC`.
* **C++ build fails after pulling a new `.hpp`:** Re-run `colcon build --symlink-install --cmake-force-configure`.
* **New package not found:** Make sure you sourced `/ros2_ws/install/setup.bash` in that terminal.
