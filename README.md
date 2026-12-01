# Autonomous Drone — ROS 2 Humble Docker Setup

Multi-architecture (`amd64` / `arm64`) **ROS 2 Humble** Docker environment built with OpenCV, Eigen, and `pymavlink` for GPS-denied autonomous drone navigation using ArduPilot, Pixhawk 6C, and a Raspberry Pi 5.

## Hardware & Target Environment
* **Companion Computer:** Raspberry Pi 5 (Ubuntu Server 24.04 `arm64`)
* **Flight Controller:** Pixhawk 6C running ArduPilot Copter (`SERIAL2_PROTOCOL = 2`, `SERIAL2_BAUD = 57`)
* **Sensors:** IMX296 Global Shutter Camera, ICM-42688-P SPI IMU, MTF-02P Optical Flow / Rangefinder

### UART Wiring (`Pixhawk 6C TELEM2` ↔ `Raspberry Pi 5 GPIO`)
| Pixhawk 6C (`TELEM2`) | Signal | Raspberry Pi 5 Header | Function |
| :--- | :--- | :--- | :--- |
| Pin 2 (`TX`) | UART TX → RX | Physical Pin 10 (`GPIO 15`) | `RXD0` (`/dev/ttyAMA0`) |
| Pin 3 (`RX`) | UART RX ← TX | Physical Pin 8 (`GPIO 14`) | `TXD0` (`/dev/ttyAMA0`) |
| Pin 6 (`GND`) | Ground | Physical Pin 6 (`GND`) | Common Ground |

---

## 1. Host Prerequisites (Fresh Install)
On a fresh Raspberry Pi 5 (Ubuntu 24.04) or WSL2 Ubuntu workstation, install Git and Docker:
```bash
sudo apt update
sudo apt install -y git docker.io docker-compose-v2
sudo usermod -aG docker $USER
newgrp docker
```

---

## 2. Raspberry Pi 5 Serial Port Setup (`/dev/ttyAMA0`)

1. **Connect to the Raspberry Pi 5 over SSH** (direct Ethernet cable or same Wi-Fi network):
   ```bash
   ssh drone@ubuntu.local
   ```

2. **Enable hardware `uart0` and verify `/dev/ttyAMA0` exists:**
   ```bash
   ls -l /dev/ttyAMA0
   grep -n "uart0" /boot/firmware/config.txt || echo "dtparam=uart0=on" | sudo tee -a /boot/firmware/config.txt
   ```
   *(Reboot with `sudo reboot` if `dtparam=uart0=on` was just added).*

3. **Release `/dev/ttyAMA0` from the Linux serial console (`agetty`):**
   Back up `/boot/firmware/cmdline.txt` first, then disable `serial-getty` so MAVLink frames are not intercepted by the OS login prompt:
   ```bash
   sudo cp /boot/firmware/cmdline.txt /boot/firmware/cmdline.txt.bak
   sudo systemctl disable --now serial-getty@ttyAMA0.service
   sudo sed -i 's/console=serial0,[0-9]\+ //g; s/console=ttyAMA0,[0-9]\+ //g' /boot/firmware/cmdline.txt
   ```
   <details>
   <summary>Restore default Linux serial console on <code>/dev/ttyAMA0</code></summary>

   ```bash
   sudo cp /boot/firmware/cmdline.txt.bak /boot/firmware/cmdline.txt
   sudo systemctl enable --now serial-getty@ttyAMA0.service
   ```
   </details>

4. **Verify raw MAVLink traffic from `TELEM2` at 57,600 baud:**
   ```bash
   sudo stty -F /dev/ttyAMA0 57600 raw -echo
   sudo head -c 64 /dev/ttyAMA0 | xxd
   ```
   *Expected:* Hex output containing MAVLink v2 header bytes (`fd`).

---

## 3. Build & Run the ROS 2 Stack

1. **Clone the repository (first time) and enter the workspace:**
   ```bash
   git clone [https://github.com/H13-cmd/drone_autonome.git](https://github.com/H13-cmd/drone_autonome.git)
   cd ~/drone_autonome
   ```

2. **Start the Docker container (`drone` service / `drone_dev`):**
   ```bash
   docker compose ps
   docker compose up -d
   ```
   *(Use `docker compose up -d --build` after modifying the `Dockerfile`).*

3. **Attach to the running container and verify UART passthrough:**
   ```bash
   docker compose exec drone bash
   source /opt/ros/humble/setup.bash
   ls -l /dev/ttyAMA0 /dev/ttyS* 2>/dev/null
   ```

4. **Build and source the ROS 2 packages:**
   ```bash
   colcon build --packages-select mavlink_bridge --symlink-install
   source /ros2_ws/install/setup.bash
   ```
   *(To build the entire workspace including `imu_driver`, run `colcon build --symlink-install`).*

5. **Launch the MAVLink bridge node:**
   ```bash
   ros2 run mavlink_bridge mavlink_node --ros-args -p port:=/dev/ttyAMA0 -p baudrate:=57600
   ```
   *(Or run the IMU driver with `ros2 run imu_driver imu_node`).*

---

## 4. Inspecting Nodes & Topics (Second Terminal)
Open a second SSH session on the Raspberry Pi 5 and attach to the running container:
```bash
cd ~/drone_autonome
docker compose exec drone bash
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash
ros2 node list
ros2 topic list
ros2 topic echo /imu/data_raw
```

---

## Repository Structure
* `Dockerfile` — Multi-arch ROS 2 Humble image with OpenCV, Eigen, and `pymavlink`.
* `docker-compose.yml` — Container definition (`drone_dev`), `host` networking, `./src` mount, and `/dev/ttyAMA0` device passthrough (`dialout` group).
* `src/mavlink_bridge/` — Python ROS 2 package bridging Pixhawk 6C `TELEM2` telemetry (`ATTITUDE`, `DISTANCE_SENSOR`, `OPTICAL_FLOW_RAD`).
* `src/imu_driver/` — C++ ROS 2 package for high-rate SPI IMU acquisition.

---

## Troubleshooting

### Git Push Authentication (`Permission denied (publickey)`)
Switch the remote to HTTPS and authenticate via GitHub CLI:
```bash
git remote set-url origin [https://github.com/H13-cmd/drone_autonome.git](https://github.com/H13-cmd/drone_autonome.git)
gh auth login
gh auth setup-git
git push
```
*(Follow the device code prompt at `https://github.com/login/device` in a browser).*
