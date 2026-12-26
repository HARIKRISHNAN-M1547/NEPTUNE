# NEPTUNE - Dam Inspection ROV

Software for **NEPTUNE**, an underwater ROV (remotely operated vehicle) designed to
inspect concrete dams: find cracks with a camera and AI, measure the water, and log
everything. B.Tech ECE main project, Sree Narayana Guru College of Engineering and
Technology, Payyanur.

> **Status: work in progress.** The operator application (GUI), the control link, the
> video link and a fake ROV for testing are built and tested. The crack-detection
> training pipeline is ready. The onboard programs (Raspberry Pi, ESP32) and the
> hardware are still to come - see the [roadmap](#roadmap).

<!-- After adding a screenshot as docs/screenshot.png, remove the comment markers around the next line:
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
- **Validation**: every message from the ROV is checked; bad or impossible values are
  dropped, so a faulty packet cannot crash the GUI.
- **Video link**: camera frames on a separate connection, newest frame only, with
  frame rate shown and a "VIDEO STALE" warning if frames stop.
- **Crack detection display**: boxes, confidence and estimated length are drawn on the
  video; each detection is saved as a snapshot and a database row.
- **Logging**: telemetry and detections are stored in SQLite.

## How it fits together

```
 Laptop (this repo: topside/)         Raspberry Pi 5              XIAO ESP32-S3
 GUI + links + SQLite      <--Cat6--> bridge, camera, YOLOv9, <--> sensors, thruster PWM,
                            TCP :5760  ORB-SLAM3 (ROS 2)   USB     failsafe
                            video :5761                    serial
```

The GUI talks to the vehicle over TCP with newline-delimited JSON (control and
telemetry, port 5760) and a separate video connection (port 5761). The full contract
(messages, units, limits, failsafe rule, video format) is in
[`docs/INTERFACE.md`](docs/INTERFACE.md). Block diagrams and flow charts are in the PDF
in `docs/`.

## Repository layout

```
common/     thruster_mixer.py + thrusters.json (8-thruster layout and mixing), esp32_protocol.py (Pi-ESP32 serial protocol)
pi/         rov_bridge.py (runs on the Raspberry Pi), esp32_link.py, calibration.py + calibration.json,
            imu_wit.py, thruster_bench.py (spin one thruster at low power, props removed)
firmware/   neptune_esp32/ (ESP32-S3 sketch + protocol.h, safety.h), test/ (C++ tests on the PC)
topside/    laptop application: main.py (GUI), neptune_link.py (control link),
            neptune_video.py (video receiver)
tools/      fake_rov_server.py   pretends to be the ROV for testing
            video_sender.py      camera / test-pattern stream
            prepare_dataset.py   builds the crack-training dataset
            preview_labels.py    draws dataset boxes per class id
            test_model.py        try the trained detector on a webcam, video or photos
            fake_esp32.py        pretends to be the ESP32 for testing the Pi bridge
tests/      unit and end-to-end tests; run everything with:  python tests/run_all.py
training/   train_crack_detector.ipynb   Google Colab notebook for the crack model
docs/       INTERFACE.md, CRACK_MODEL.md, TRAINING_LOG.md, block diagrams and guide (PDF)
data/       datasets and zips   (git-ignored, create it yourself)
models/     trained weights     (git-ignored)
```

## Quick start

Requires Python 3.10 or newer.

```bash
pip install -r requirements.txt
```

Run from the repository root, in three terminals:

```bash
# terminal 1 - the fake ROV (telemetry, commands, failsafe)
python tools/fake_rov_server.py

# terminal 2 - the camera (built-in test pattern; use --source 0 for the laptop webcam)
python tools/video_sender.py

# terminal 3 - the GUI
python topside/main.py
```

The header should show **LINK OK** and the video panel should show the picture. Add
`--no-video` to the GUI if you do not want video, `--mock` to run with built-in fake
data and no network, and `--host` / `--port` to connect to a real vehicle (for example
`--host 192.168.10.2`).

The GUI writes `neptune_log.db` and `neptune_snapshots/` into the folder you run it
from; both are git-ignored.

### Try the Raspberry Pi bridge without hardware

```bash
python tools/fake_esp32.py                                        # the ESP32 stand-in
python pi/rov_bridge.py --esp32-port socket://127.0.0.1:5770      # replaces fake_rov_server.py
python tools/video_sender.py                                      # (optional) video
python topside/main.py                                            # GUI, same as before
```
On the real vehicle: `python pi/rov_bridge.py --esp32-port /dev/ttyACM0 --max-output 30`
(see `docs/PI_SETUP.md` and `docs/ESP32_PROTOCOL.md`). The ESP32 firmware and the Pi setup are
**not yet tested on real hardware**.

### Controls

| Key | Action |
|---|---|
| Up / Down | forward / backward |
| Left / Right | turn left / right |
| W / S | ascend / descend |
| A / D | sway left / right (sideways) |
| Q / E | pitch up / pitch down |
| Z / C | roll left / right |
| Space | stop |
| + / - | thruster power +/- 5 % |

### Testing failure handling

The fake ROV and the video sender can break things on purpose:

```bash
python tools/fake_rov_server.py --fault garbage,partial,stall,disconnect,slow
python tools/video_sender.py --fault corrupt,garbage,truncate,stall,slowfps,disconnect
```

The GUI must keep running, show NO LINK or VIDEO STALE, and recover by itself.

## Crack model: from data to training

Details and the reasoning are in [`docs/CRACK_MODEL.md`](docs/CRACK_MODEL.md).
Commands below are for Windows PowerShell, run from the repository root.

**1. Get the data.** Download DamSegment (see [Data and licences](#data-and-licences))
and unzip the *Damage Detection* part into `data\raw\DamSegment\Damage Detection`, and
the *Damage Classification* part into `data\raw\DamSegment\Classification`.

**2. See which class id is the crack.** The label files only contain numbers:
```
python tools\preview_labels.py --src 'data\raw\DamSegment\Damage Detection' --n 12
```
Open `preview.png`. In DamSegment, class **0 = crack** (red), class **1 = spalling**.

**3. Build one clean dataset** (crack only, crack-free negatives from the
`Non-Crack` folder, leak-safe split, underwater-style copies of half the training
images). Check with `--dry-run` first, then run without it:
```
python tools\prepare_dataset.py --src 'damseg=data\raw\DamSegment\Damage Detection@0' --neg 'nocrack=data\raw\DamSegment\Classification\Non-Crack' --max-negative-ratio 0.3 --underwater 0.5 --out data\crack --dry-run
```
Result with DamSegment: 1,313 train (plus about 635 underwater-style copies), 375 val and
187 test images.

**4. Zip it** with Python (keeps the folder structure correct for Colab):
```
python -c "import shutil; shutil.make_archive(r'data\crack_dataset','zip',r'data\crack')"
```

**5. Upload the zip to Google Drive.** In Google Drive create a folder `neptune`
and put the zip inside, so the path is `My Drive > neptune > crack_dataset.zip`.
The notebook looks for exactly this path.

**6. Train in Google Colab.** Open `training/train_crack_detector.ipynb` in Colab
(File > Upload notebook), set Runtime > Change runtime type > **GPU**, and run the
cells from the top. Results are saved to `My Drive > neptune > runs`. Download
`best.pt` into `models\` when done.

**7. Evaluate honestly** on the test set and, when you have them, on your own
underwater photos kept out of training (`--test-only`). Then export on the Raspberry Pi
(NCNN) and measure the frame rate.

**8. Try the model yourself** on a webcam, a video or a folder of your own photos
(every box on a crack-free photo is a false alarm):
```
pip install ultralytics opencv-python
python tools\test_model.py --weights models\best.pt --source 0
python tools\test_model.py --weights models\best.pt --source my_photos --conf 0.25
```

### Baseline result (YOLOv9s, DamSegment)

Held-out test set of 187 images (145 with cracks, 42 crack-free):

| confidence | cracked images where a crack was found | false alarms on crack-free images |
|---|---|---|
| 0.15 | 99 % | 2 % |
| 0.25 | 97 % | 0 % |
| 0.50 | 79 % | 0 % |

Box-level scores are modest (mAP50 about 0.45) because the dataset labels are
inconsistent. These numbers are above-water only and the crack-free test images come from
a different folder than the cracked ones, so they are **not yet proof** the detector
works underwater. Details, caveats and next experiments: [`docs/TRAINING_LOG.md`](docs/TRAINING_LOG.md).

## Configuration

Switches near the top of `topside/main.py` adapt the screen to the real vehicle:
`HAS_ULTRASONIC`, `HAS_LASERS`, `HAS_PAYLOAD`, `THRUSTER_NAMES`, `BATTERY_TYPE` and the
`LIMITS` block (depth, range and battery thresholds). The limits are **placeholders**
and must be set from real hardware tests before any water trial.

## Data and licences

Crack data: **DamSegment** (concrete dam cracks and spalling), licensed CC BY 4.0.
Gharehbaghi, V., Bennett, C.R., Lequesne, R., Zhao, H., Li, J. (2025), *DamSegment*,
Mendeley Data, V1, doi:10.17632/z5z6gtt5t4.1.
Check the licence of any other dataset before use and cite it. Datasets and trained
weights are not stored in this repository.

## Planned hardware

Raspberry Pi 5 (ROS 2, YOLOv9, ORB-SLAM3), XIAO ESP32-S3, IMX219 camera, JY901S IMU,
0-20 m pressure transducer, pH / TDS / turbidity / DS18B20 water sensors, ADS1115 ADC,
PCA9685 PWM driver and eight 12 V thrusters (4 horizontal at 45 degrees, 4 vertical), tethered with Cat6 Ethernet.

## Roadmap

- [x] GUI: layout, sensors, keyboard control, logging
- [x] Interface contract, TCP control link, failsafe and fake ROV
- [x] Video link: GUI receiver and test sender (test pattern or laptop webcam)
- [x] Crack-model data pipeline and Colab notebook
- [x] Baseline crack detector trained (YOLOv9s): finds cracks in 97 % of cracked test images, 0 false alarms on crack-free test images
- [ ] Test the detector on own wall photos and underwater tank images, then improve it (labels, image size, more data)
- [ ] Pi camera sender (same video protocol)
- [x] Pi bridge, Pi-ESP32 protocol, fake ESP32, bench tool, firmware sketch (tested on a PC only)
- [ ] Test the bridge on the real Pi, flash and bench-test the ESP32 firmware
- [ ] Dry integration, hull sealing, tank trials
- [ ] Dam trials, SLAM and ML tuning

## Safety

This vehicle will be operated in water. The failsafe must be implemented **on the
vehicle** (zero thrusters if no command for 1 s), not only in the GUI. Test thrusters
with the propellers removed first.

## Author

Harikrishnan M - [GitHub](https://github.com/HARIKRISHNAN-M1547) |
[LinkedIn](https://www.linkedin.com/in/harikrishnan1547)
