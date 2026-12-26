# Raspberry Pi 5 setup for NEPTUNE (checklist - NOT yet tested on a real Pi)

1. **Install** Raspberry Pi OS (64-bit) with Raspberry Pi Imager; in the imager's settings set a
   hostname (e.g. `neptune`), your user, and enable SSH.
2. **Fixed address for the tether** (laptop 192.168.10.1, Pi 192.168.10.2, netmask 255.255.255.0).
   On the Pi (NetworkManager): `nmcli con show` to find the wired connection name, then
   `sudo nmcli con mod "<name>" ipv4.method manual ipv4.addresses 192.168.10.2/24` and
   `sudo nmcli con up "<name>"`. On the Windows laptop: Settings > Network > Ethernet >
   IP assignment: manual, 192.168.10.1, subnet 255.255.255.0 (no gateway).
   Test: `ping 192.168.10.2`.
3. **Packages:** `sudo apt update && sudo apt install -y python3-venv git`, then
   `git clone https://github.com/HARIKRISHNAN-M1547/NEPTUNE.git && cd NEPTUNE`,
   `python3 -m venv .venv && source .venv/bin/activate && pip install pyserial`.
4. **Serial permission:** `sudo usermod -aG dialout $USER`, then log out and in. The ESP32-S3 is
   usually `/dev/ttyACM0`, the CP2102 IMU adapter `/dev/ttyUSB0`. Numbers can change when you
   re-plug: use the stable names in `/dev/serial/by-id/` (`ls -l /dev/serial/by-id/`).
5. **First run, no thrusters moving** (propellers removed):
   `python pi/rov_bridge.py --esp32-port /dev/ttyACM0 --max-output 30`
   then on the laptop: `python topside\main.py --host 192.168.10.2 --no-video`.
6. **Zero the depth reading** when the vehicle is in air at the surface: add `--zero-depth-at-start`.
7. **Start the bridge at boot** (after the bench tests pass): create `/etc/systemd/system/neptune-bridge.service`
   ```
   [Unit]
   Description=NEPTUNE bridge
   After=network.target

   [Service]
   User=<your user>
   WorkingDirectory=/home/<your user>/NEPTUNE
   ExecStart=/home/<your user>/NEPTUNE/.venv/bin/python pi/rov_bridge.py --esp32-port /dev/serial/by-id/<esp32 id> --max-output 30
   Restart=always
   RestartSec=2

   [Install]
   WantedBy=multi-user.target
   ```
   then `sudo systemctl enable --now neptune-bridge` and `journalctl -u neptune-bridge -f` to read its log.
8. Power: the Pi 5 wants 5 V / 5 A. Check that the vehicle's 5 V converter can really give that and
   watch for "under-voltage" messages (`vcgencmd get_throttled` should print `throttled=0x0`).
