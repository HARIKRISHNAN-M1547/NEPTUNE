# NEPTUNE ROV: Gazebo Simulation

Simulation of the NEPTUNE dam inspection ROV in Gazebo Sim (Ubuntu under WSL), controlled from the existing Windows GUI.

## 1. How to run

From `NEPTUNE_GUI`, double-click one of these:

| File | Opens |
|---|---|
| `start_neptune.bat` | Test pool |
| `start_dam.bat` | Dam world, on the NVIDIA GPU |

Each opens four tabs: Simulator, Bridge, GUI and Detector. Set Thruster Power above 0% (about 35–40%). To stop, close the GUI and press Ctrl+C in the other tabs.

Manual start, in this order:

```
# Ubuntu 1
cd "/mnt/d/FINALY YEAR PROJECT/software/NEPTUNE_GUI/SIMULATION/neptune_gz"
GALLIUM_DRIVER=d3d12 gz sim -r neptune_dam.sdf

# Ubuntu 2
cd "/mnt/d/FINALY YEAR PROJECT/software/NEPTUNE_GUI/tools"
python3 gazebo_rov_server.py

# PowerShell 1 and 2, from NEPTUNE_GUI
.venv\Scripts\python.exe topside\main.py
.venv\Scripts\python.exe tools\crack_detector.py
```

## 2. How it connects

| Port | Data |
|---|---|
| 5760 | GUI commands and telemetry |
| 5761 | Camera video |
| 5762 | Crack boxes from the detector to the bridge |

## 3. Files created

### `SIMULATION/neptune_gz/`
| File | Purpose |
|---|---|
| `body.stl` | Rover body, merged from the SolidWorks STL parts |
| `h_fl/h_fr/h_rl/h_rr.stl` | Four horizontal propellers |
| `v_fl/v_fr/v_rl/v_rr.stl` | Four vertical propellers |
| `neptune.sdf` | First rover world with 8 thrusters |
| `move.sh` | Moves the rover without the GUI (`bash move.sh forward`), for `neptune.sdf` |
| `neptune_pool.sdf` | Pool, crack, camera, rover and components |
| `add_components.py` | Added battery, computers, drivers and probes (already applied) |
| `make_dam.py` | Builds the dam world from `neptune_pool.sdf` |
| `neptune_dam.sdf` | Dam world (generated) |
| `dam_face.png` | Concrete texture with three cracks (generated) |
| `dam_face/body/metal/rocks/bed.obj` | Dam shapes (generated) |

### Elsewhere
| File | Purpose |
|---|---|
| `tools/gazebo_rov_server.py` | Bridge between GUI and Gazebo; reuses `fake_rov_server.py` and the thruster mixer |
| `tools/crack_detector.py` | Runs `best.pt` on the simulator video |
| `common/depth_hold.py` | Depth hold controller for the real rover |
| `tests/test_depth_hold.py` | Test for that controller |
| `start_neptune.bat`, `start_dam.bat` | One-click start |

## 4. Existing files changed

| File | Change |
|---|---|
| `pi/rov_bridge.py` | Added depth hold and the `--no-depth-hold` option |
| `tests/run_all.py` | Runs the depth hold test |
| `tools/fake_esp32.py` | Waits 0.3 s before its start-up message (test timing fix) |
| `topside/main.py` | `HAS_ULTRASONIC` was to be changed by hand. Keep it `False`, as the circuit has no distance sensors |

## 5. Later adjustments

| Setting | Value |
|---|---|
| Camera field of view | 120° (2.094 rad) |
| Thrust at 100% power (simulation) | 5 N per thruster |
| Battery reading | Made-up 4S value, about 16.4 V |
| Water readings | Vary with depth, pool floor and crack position (made-up) |
| Probe height on rover | z = -0.045 m |
| Detector minimum confidence | 0.4 |
| Detector image size | 800, or 640 if you lowered it for lag |
| Detector dark-line filter | On; simulation only |
| Dam camera resolution | 480×270 or 640×360, depending on your last change |

## 6. Software installed

- Ubuntu: `python3-pil`, `mesa-utils`
- Windows `.venv`: `pyserial`

## 7. Warnings

- **Running `make_dam.py` again** resets the dam camera to 480×270 and rewrites `start_dam.bat` without the GPU setting. Add `GALLIUM_DRIVER=d3d12 ` before `gz sim` in that file again.
- In the simulation, Stop keeps the vertical thrusters holding depth. Power 0% turns all thrusters off.
- Range readings are calculated for the pool walls, not the dam.

## 8. Simulated versus real

- Movement, depth and orientation come from Gazebo physics.
- Water quality and battery values are made up.
- Mass (8 kg), drag and thrust are estimates.
- Electronics on the rover are visual blocks; no firmware runs in Gazebo.

## 9. Before using the real rover

- [ ] Check the pressure sensor input: diagram shows ADS1115 A1, `calibration.json` uses A3.
- [ ] Check the DS18B20 pin: diagram D0, firmware D2.
- [ ] Review the TVS diode, motor voltage, drivers and BMS for the 4S battery (up to 16.8 V). Keep `--max-output` at 70 or lower.
- [ ] Test with propellers removed, then tune depth hold in a tank. It passed software tests only (12 of 12 checks).
- [ ] Add a leak sensor.
