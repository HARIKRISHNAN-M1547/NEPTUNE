# NEPTUNE - Dam Inspection ROV

Software for **NEPTUNE**, an underwater ROV (remotely operated vehicle) designed to
inspect concrete dams: find cracks with a camera and AI, measure the water, and log
everything. B.Tech ECE main project, Sree Narayana Guru College of Engineering and
Technology, Payyanur.

> **Status: work in progress.** The operator application (GUI), the network link and a
> fake ROV for testing are built and tested. The onboard programs (Raspberry Pi, ESP32)
> and the hardware are still to come - see the [roadmap](#roadmap).

<!-- After adding a screenshot to docs/, remove the comment markers around the next line to show it:
![NEPTUNE GUI](docs/screenshot.png)
-->

## What it does

- **Live operator screen** (PyQt6): video panel with a HUD, depth / heading / battery /
  safety status, thruster controls, water-quality readings, attitude dial and compass.
- **Keyboard control**: arrows to drive and turn, W/S up and down, Q/E pitch,
  Space to stop. The ROV only moves while a key is held.
- **Safety**: heartbeat and link monitoring, a failsafe that stops the thrusters if
  commands stop arriving, and alarms for depth, battery, lost SLAM tracking and
  silent sensors.
- **Validation**: every message from the ROV is checked; bad or impossible values
  are dropped, so a faulty packet cannot crash the GUI.
- **Crack detection display**: boxes, confidence and estimated length are drawn on
  the video; each detection is saved as a snapshot and a database row.
- **Logging**: telemetry and detections are stored in SQLite.

## How it fits together

```
 Laptop (this repo: topside/)         Raspberry Pi 5              XIAO ESP32-S3
 GUI + TCP link + SQLite   <--Cat6--> bridge, camera, YOLOv9, <--> sensors, thruster PWM,
                            TCP :5760  ORB-SLAM3 (ROS 2)   USB     failsafe
                                                         serial
```

The GUI talks to the vehicle with one TCP connection and newline-delimited JSON.
The full contract (messages, units, limits, failsafe rule) is in
[`docs/INTERFACE.md`](docs/INTERFACE.md). Block diagrams and flow charts are in the
PDF in `docs/`.

## Repository layout

```
topside/    laptop application: main.py (GUI), neptune_link.py (TCP link)
tools/      fake_rov_server.py - pretends to be the ROV for testing
docs/       INTERFACE.md, block diagrams and implementation guide (PDF)
pi/         (planned) program for the Raspberry Pi
firmware/   (planned) ESP32-S3 firmware
```

## Quick start

Requires Python 3.10 or newer.

```bash
pip install -r requirements.txt
```

Run from the repository root, in two terminals:

```bash
# terminal 1 - the fake ROV
python tools/fake_rov_server.py

# terminal 2 - the GUI
python topside/main.py
```

The header should show **LINK OK**. Use `python topside/main.py --mock` to run the GUI
with built-in fake data and no network, and `--host` / `--port` to connect to a real
vehicle (for example `--host 192.168.10.2`).

The GUI writes `neptune_log.db` and `neptune_snapshots/` into the folder you run it
from; both are git-ignored.

### Controls

| Key | Action |
|---|---|
| Up / Down | forward / backward |
| Left / Right | turn left / right |
| W / S | ascend / descend |
| Q / E | pitch up / pitch down |
| Space | stop |
| + / - | thruster power +/- 5 % |

### Testing failure handling

The fake ROV can break things on purpose:

```bash
python tools/fake_rov_server.py --fault garbage,partial,stall,disconnect,slow
```

| Fault | What it does |
|---|---|
| `garbage` | sends malformed and impossible messages |
| `partial` | leaves sensor groups out of packets |
| `stall` | stops telemetry for a while without closing the link |
| `disconnect` | drops the connection every 15 s |
| `slow` | delays telemetry by 300 ms |

## Configuration

Switches near the top of `topside/main.py` adapt the screen to the real vehicle:
`HAS_ULTRASONIC`, `HAS_LASERS`, `HAS_PAYLOAD`, `THRUSTER_NAMES`, `BATTERY_TYPE` and the
`LIMITS` block (depth, range and battery thresholds). The limits are **placeholders**
and must be set from real hardware tests before any water trial.

## Planned hardware

Raspberry Pi 5 (ROS 2, YOLOv9, ORB-SLAM3), XIAO ESP32-S3, IMX219 camera, JY901S IMU,
0-20 m pressure transducer, pH / TDS / turbidity / DS18B20 water sensors, ADS1115 ADC,
PCA9685 PWM driver and six 12 V bilge-pump thrusters, tethered with Cat6 Ethernet.

## Roadmap

- [x] GUI: layout, sensors, keyboard control, logging
- [x] Interface contract, TCP link, failsafe and fake ROV
- [ ] Video streaming (laptop webcam first, then the Pi camera)
- [ ] Crack-detection model (YOLOv9)
- [ ] Real Raspberry Pi bridge program
- [ ] ESP32 firmware and bench bring-up
- [ ] Dry integration, hull sealing, tank trials
- [ ] Dam trials, SLAM and ML tuning

## Safety

This vehicle will be operated in water. The failsafe must be implemented **on the
vehicle** (zero thrusters if no command for 1 s), not only in the GUI. Test thrusters
with the propellers removed first.

## Author

Harikrishnan M - [GitHub](https://github.com/HARIKRISHNAN-M1547) |
[LinkedIn](https://www.linkedin.com/in/harikrishnan1547)
