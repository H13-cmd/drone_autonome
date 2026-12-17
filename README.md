# Autonomous Drone

A ROS 2 Humble stack running inside Docker on a **Raspberry Pi 5**, paired with a **Pixhawk 6C** (ArduCopter 4.7.2), for GPS-denied indoor flight: hover and fly 4 meters forward on its own.

Everything runs in a multi-arch (`amd64` / `arm64`) container with OpenCV, Eigen, and `pymavlink`, so developing on a laptop (WSL2/Linux) and deploying to the Pi stays identical.

---

## How It Works (Bench vs. Autonomous Flight)

* **Today (bench & first flight tests):** we run **two commands** — `banc.launch.py` brings up the URDF and MAVLink bridge, and `guidance_node` runs in a second terminal so we can restart mission logic without dropping telemetry.
* **Autonomous flight target:** a single launch file (e.g. `flight.launch.py` in `drone_bringup`, *planned*) starts everything together — `robot_state_publisher`, `mavlink_node`, `guidance_node`, and later `imu_driver` and camera nodes. Once field-tested, that launch command can start straight from SSH (or automatically on boot via Docker/systemd).

**On the field, the flight loop looks like this:**
1. Start the ROS 2 stack on the Pi and monitor telemetry in Mission Planner over the 433 MHz link.
2. Arm in `Stabilize` (`SB` down), take off manually to ~0.6–0.8 m over a textured floor (`auto_takeoff:=false`), and hover steady.
3. Flip `SA` down to `Guided` — `guidance_node` takes over (`WAIT_READY` → `STABILIZE_HOVER` → `MOVE_FORWARD_4M`).
4. Flip `SA` back up to `Stabilize` anytime to take control back immediately (or hit `SC` for emergency motor cut).

*(When `auto_takeoff:=true` is validated later, takeoff in `Guided` can be automated as well.)*

---

## Quick Start (Day-to-Day)

Assuming Docker and the Pi UART are already set up (see [First-Time Setup](#first-time-setup) below):

```bash
cd ~/drone_autonome
docker compose up -d
```

Build inside the container whenever code changes:

```bash
docker compose exec drone bash
source /opt/ros/humble/setup.bash
cd /ros2_ws
colcon build --symlink-install
source /ros2_ws/install/setup.bash
```

*(Pass `--cmake-force-configure` after adding or moving C++ headers, e.g. in `imu_driver`.)*

Run the current stack across two SSH terminals (**props OFF** on the bench):

**Terminal 1 — URDF + MAVLink bridge:**
```bash
docker compose exec drone bash
source /ros2_ws/install/setup.bash
ros2 launch drone_bringup banc.launch.py port:=/dev/ttyAMA0 baudrate:=115200 auto_level_cal:=false
```

**Terminal 2 — Guidance state machine (10 Hz):**
```bash
docker compose exec drone bash
source /ros2_ws/install/setup.bash
ros2 run mission_guidance guidance_node --ros-args -p auto_takeoff:=false
```

**Quick check (optional third terminal):**
```bash
docker compose exec drone bash
source /ros2_ws/install/setup.bash
ros2 node list
ros2 topic list
```
*(Run the SPI IMU driver standalone anytime with `ros2 run imu_driver imu_node`.)*

---

## Hardware & Wiring

* **Companion computer:** Raspberry Pi 5 (Ubuntu Server 24.04 `arm64`)
* **Flight controller:** Pixhawk 6C, ArduCopter 4.7.2 (white arrow forward)
* **Radio:** FrSky Taranis X9 Lite (ACCESS, SBUS receiver)
* **Sensors:** MTF-02P optical flow / rangefinder, ICM-42688-P SPI IMU, IMX296 global shutter camera(s) *(in progress)*

### Pixhawk 6C Ports

| Port | ArduPilot Serial | Connected To | Key Parameters |
| :--- | :--- | :--- | :--- |
| `TELEM1` | `SERIAL1` | MTF-02P (flow + rangefinder) | `SERIAL1_BAUD = 115` (115200) |
| `TELEM2` | `SERIAL2` | Raspberry Pi 5 (MAVLink) | `SERIAL2_PROTOCOL = 2`, `SERIAL2_BAUD = 115`, `BRD_SER2_RTSCTS = 0` |
| `TELEM3` | `SERIAL5` | 433 MHz telemetry radio | `SERIAL5_BAUD = 57` (57600) |

### UART Wiring (`TELEM2` ↔ Raspberry Pi 5)

| Pixhawk 6C (`TELEM2`) | Direction | Raspberry Pi 5 Header | Linux Device |
| :--- | :--- | :--- | :--- |
| Pin 2 (`TX`) | TX → RX | Physical Pin 10 (`GPIO 15` / `RXD0`) | `/dev/ttyAMA0` |
| Pin 3 (`RX`) | RX ← TX | Physical Pin 8 (`GPIO 14` / `TXD0`) | `/dev/ttyAMA0` |
| Pin 6 (`GND`) | Ground | Physical Pin 6 (`GND`) | Common ground |

---

## Radio Setup (Taranis X9 Lite + Mission Planner)

Double-check that `CH5`, `CH6`, and `CH7` are bound to `SA`, `SB`, and `SC` inside the radio's **`MIXES`** menu (100% weight). If they aren't mapped there, they stay stuck at `-100.0`.

| Channel | Switch | Mission Planner Config | What It Does |
| :--- | :--- | :--- | :--- |
| `CH5` | `SA` | Mode 1 = `Stabilize`, Mode 6 = `Guided` *(Save Modes)* | Up (~982 µs): manual `Stabilize` · Down (~2012 µs): `Guided` |
| `CH6` | `SB` | `RC6_OPTION = 153` (Arm/Disarm) | Up: disarmed · Down: armed *(skip the middle position)* |
| `CH7` | `SC` | `RC7_OPTION = 31` (Motor Emergency Stop) | Up: normal · Down: instant motor cut |

> Good to know: motors spin at idle when armed in `Stabilize`. In `Loiter` or `Guided`, ArduCopter keeps them stopped at zero throttle while landed — that's normal.

---

## First-Time Setup

<details>
<summary><b>1. Install Docker & Git (fresh Pi or WSL2)</b></summary>

```bash
sudo apt update
sudo apt install -y git docker.io docker-compose-v2
sudo usermod -aG docker $USER
newgrp docker
git clone [https://github.com/H13-cmd/drone_autonome.git](https://github.com/H13-cmd/drone_autonome.git)
cd ~/drone_autonome
```
</details>

<details>
<summary><b>2. Enable <code>/dev/ttyAMA0</code> on the Raspberry Pi 5</b></summary>

Connect over SSH (`ssh drone@ubuntu.local`), then enable `uart0`:
```bash
ls -l /dev/ttyAMA0
grep -n "uart0" /boot/firmware/config.txt || echo "dtparam=uart0=on" | sudo tee -a /boot/firmware/config.txt
```
*(Reboot with `sudo reboot` if `dtparam=uart0=on` was just added.)*

Free the serial port from Linux's login prompt:
```bash
sudo cp /boot/firmware/cmdline.txt /boot/firmware/cmdline.txt.bak
sudo systemctl disable --now serial-getty@ttyAMA0.service
sudo sed -i 's/console=serial0,[0-9]\+ //g; s/console=ttyAMA0,[0-9]\+ //g' /boot/firmware/cmdline.txt
```
*(To restore it later: restore `cmdline.txt.bak` and run `sudo systemctl enable --now serial-getty@ttyAMA0.service`.)*

Verify MAVLink v2 traffic at 115200 baud (look for `fd` frame headers):
```bash
sudo stty -F /dev/ttyAMA0 115200 raw -echo
sudo head -c 64 /dev/ttyAMA0 | xxd
```
</details>

*(Rebuild the Docker image with `docker compose up -d --build` whenever `Dockerfile` changes.)*

---

## Project Layout & Team Workflow

```text
drone_autonome/
├── Dockerfile                # Multi-arch ROS 2 Humble image (OpenCV, Eigen, pymavlink)
├── docker-compose.yml        # `drone` service (`drone_dev`), host net, ./src mount, /dev/ttyAMA0
└── src/
    ├── drone_description/    # URDF & TF frames (base_link, imu_link, mtf02p_link, camera_*)
    ├── drone_bringup/        # Launch files (today: `banc.launch.py`; planned: `flight.launch.py`)
    ├── mavlink_bridge/       # Python MAVLink bridge (`mavlink_node.py`)
    ├── mission_guidance/     # 10 Hz state machine (`guidance_node.py`)
    └── imu_driver/           # C++ SPI IMU driver (ICM-42688-P)
```

A few simple habits to keep this clean as we add cameras and vision:
* **One subsystem, one package.** Put new drivers (like cameras) in their own package under `src/` with their own launch file before plugging them into `drone_bringup`.
* **Work on branches.** Keep `main` bench-tested. Use `dev/<name>` or `feat/<topic>`, rebase often (`git fetch origin && git pull --rebase origin main`), and run `colcon build` before merging.
* **Keep `auto_level_cal:=false` by default.** Calibrate accel, level, and compass in Mission Planner after any frame rebuild so a node restart never overwrites good offsets.

---

## Pre-Flight Checklist

- [ ] **Props off** for calibration, motor direction checks, and ROS 2 bench tests.
- [ ] **Accel, level, and compass** calibrated with the LiPo strapped in its flight spot.
- [ ] **Quad X motor order & spin direction** confirmed in Mission Planner *Motor Test*.
- [ ] **Failsafes on** (RC loss → Land; 4S LiPo: `BATT_LOW_VOLT = 14.2`, `BATT_CRT_VOLT = 13.6` → Land).
- [ ] **Textured floor & clear path (> 5 m)** ahead, rangefinder reading `> 0.5 m`.
- [ ] **Abort works** — flipping `SA` back to `Stabilize` drops `guidance_node` straight to `WAIT_READY`.

---

## Troubleshooting

* **Garbled bytes or no heartbeat on `/dev/ttyAMA0`:** make sure `serial-getty@ttyAMA0.service` is disabled, `BRD_SER2_RTSCTS = 0`, and both `SERIAL2_BAUD = 115` and ROS 2 use `115200`.
* **Switches do nothing in Mission Planner:** check `MIXES` on the Taranis (`CH5 → SA`, `CH6 → SB`, `CH7 → SC`).
* **C++ build fails after pulling a new `.hpp`:** run `colcon build --symlink-install --cmake-force-configure`.
* **Package not found in ROS 2:** run `source /ros2_ws/install/setup.bash` in that terminal.
* **`Permission denied (publickey)` on `git push`:** switch to HTTPS and authenticate with GitHub CLI:
  ```bash
  git remote set-url origin [https://github.com/H13-cmd/drone_autonome.git](https://github.com/H13-cmd/drone_autonome.git)
  gh auth login && gh auth setup-git
  git push
  ```
