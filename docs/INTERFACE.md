# NEPTUNE - GUI <-> ROV Interface (protocol v1)

This is the contract between the topside GUI and the vehicle. The fake ROV
(`fake_rov_server.py`) and the real ROV must both follow it. If this file and
the code disagree, fix one of them - never leave them different.

## 1. Transport
- One **TCP** connection, laptop (client) -> Raspberry Pi / fake ROV (server).
- Default port **5760**. Suggested fixed IPs on the Cat6 cable:
  laptop `192.168.10.1`, Pi `192.168.10.2` (netmask 255.255.255.0).
- Framing: **one JSON object per line**, UTF-8, ending with `\n`. Max 64 KB per line.
- Receivers must ignore unknown message types, unknown groups and unknown keys
  (so the protocol can grow without breaking old code).

## 2. GUI -> ROV : control (sent 10 x per second)
```json
{"type":"ctrl","seq":123,"t":4567890,"cmd":"FORWARD","power":45,"servo":90}
```
| field | meaning |
|---|---|
| `seq` | counter, +1 per message |
| `t` | GUI clock in ms, echoed back by the ROV to measure round-trip time |
| `cmd` | what to do now (table below). `STOP` = all thrusters zero |
| `power` | thruster power limit 0-100 % |
| `servo` | payload servo angle 0-180 (ignored if no payload) |

The GUI sends the **current state, not events**: while a key is held it keeps
sending `FORWARD`; when released it sends `STOP`. A lost message therefore
fixes itself on the next one.

| `cmd` | action |
|---|---|
| `FORWARD` `BACKWARD` | surge |
| `LEFT` `RIGHT` | yaw |
| `ASCEND` `DESCEND` | heave |
| `PITCH_UP` `PITCH_DOWN` | pitch (nose up / down) |
| `SWAY_LEFT` `SWAY_RIGHT` | sway (sideways) |
| `ROLL_LEFT` `ROLL_RIGHT` | roll |
| `ACT_EXTEND` `ACT_RETRACT` `ACT_STOP` | linear actuator (optional hardware) |
| `STOP` | zero all thrusters |

Unknown `cmd` or invalid numbers -> the ROV must treat it as `STOP`.

## 3. FAILSAFE (must be implemented on the vehicle)
- If **no `ctrl` message arrives for 1.0 s** the ROV sets every thruster to zero,
  reports `status.failsafe = true`, and keeps doing so until control resumes.
- This runs on the ROV itself (ESP32 firmware and/or Pi), never only in the GUI,
  because a dead cable means the GUI cannot send a stop.
- Also recommended: the ESP32 zeroes its thrusters if the Pi stops talking to it.

## 4. ROV -> GUI messages
**hello** (once, on connect)
`{"type":"hello","v":1,"name":"fake-rov","telemetry_hz":5}`

**telemetry** (about 5 x per second)
`{"type":"telemetry","data":{...groups...},"echo":{"seq":123,"t":4567890}}`
`echo` repeats the latest `seq`/`t` received, so the GUI can show RTT.
Any group may be missing in any packet. (Measured RTT includes up to one
telemetry period, ~200 ms at 5 Hz, so it slightly over-reads.)

**detections** (with each telemetry packet, empty list when nothing found)
`{"type":"detections","dets":[{"cls":"crack","conf":0.87,"box":[x1,y1,x2,y2]}]}`
Box coordinates are **0..1 fractions of the image** (not pixels).

**event** (anything the operator should see in the log)
`{"type":"event","level":"warn","text":"..."}`  level: `info warn alert`

## 5. Telemetry groups (units and accepted range)
The GUI drops any value that is not a finite number inside its range.

| group | keys | unit | range |
|---|---|---|---|
| `imu` | `roll` `pitch` | deg | -180..180 |
| | `yaw` | deg | -720..720 (GUI wraps to 0-360) |
| | `ax` `ay` `az` | g | -20..20 |
| | `gx` `gy` `gz` | deg/s | -2500..2500 |
| `depth` | `depth_m` | m | -2..60 |
| | `pressure_kpa` (gauge) | kPa | -50..1000 |
| | `volts` (transducer output) | V | 0..6 |
| `range` | `left_m` `right_m` (only if ultrasonic fitted) | m | 0..10 |
| `water` | `ph` | pH | 0..14 |
| | `tds_ppm` | ppm | 0..5000 |
| | `turbidity_ntu` | NTU | 0..5000 |
| | `temp_c` (DS18B20) | deg C | -5..80 |
| | `raw` : `ph` `tds` `turb` | ADS1115 counts | -32768..65535 |
| `thrusters` | `t1`..`t8` | % demand | -100..100 |
| `battery` | `v` (only if a monitor exists) | V | 0..60 |
| `slam` | `state` | text | `INIT TRACKING LOST OFF` |
| | `x` `y` `z` | m | -10000..10000 |
| `status` | `failsafe` | bool | true / false |

Depth sensor: 0.5-4.5 V = 0-20 m, gauge, zeroed at the surface.

## 6. Timing
| item | rate |
|---|---|
| `ctrl` GUI -> ROV | 10 Hz (and immediately on change) |
| telemetry + detections ROV -> GUI | 5 Hz (raise later if the link allows) |
| failsafe timeout on ROV | 1.0 s |
| GUI declares NO LINK | 2.0 s without telemetry |
| GUI reconnect attempt | every 2 s |

## 7. What changes when the hardware arrives
Nothing in the GUI. The real ROV program (on the Pi) replaces
`fake_rov_server.py`: same port, same messages. Inside it, instead of
simulated numbers it reads the ESP32 over USB serial/I2C and the camera/YOLO/SLAM
nodes, and puts the values into the groups above. The ESP32 firmware applies
`cmd` + `power` to the six thrusters through the PCA9685.

## 8. Test checklist (do these with the fake ROV first)
1. Normal run: keys move depth/range/thruster bars, RTT shows in the header.
2. `--fault garbage` : GUI keeps running, log says malformed messages ignored.
3. `--fault partial` : sensor chips go red when a group stops arriving.
4. `--fault stall`   : NO LINK appears, then recovers by itself.
5. `--fault disconnect` : GUI reconnects automatically every time.
6. Stop sending `ctrl` for 2 s : ROV reports FAILSAFE, GUI shows ALARM, then recovers.
7. Start the GUI before the server : it connects as soon as the server appears.

## 9. Video link (second TCP connection, port 5761)
Video uses its **own** connection, so a slow or broken picture can never delay the
control messages or the failsafe.

- Direction: GUI (client) connects to the ROV (server) on port **5761**; the ROV only sends.
- One frame = 12-byte header + JPEG data:

| bytes | field |
|---|---|
| 0-3 | magic `NEPV` |
| 4-7 | `seq` frame counter, unsigned 32-bit, big endian |
| 8-11 | `length` of the JPEG data in bytes, unsigned 32-bit, big endian |
| 12.. | `length` bytes of JPEG |

- Suggested starting point: 640 x 480, 15 frames per second, JPEG quality 70
  (about 1 Mbit/s). Raise it later if the link and the Pi allow.
- **Send only the newest frame.** If the GUI cannot keep up, skip frames; never queue
  them. The picture then never falls behind.
- Receiver rules (implemented in `neptune_video.py`): wrong magic = search for the next
  `NEPV`; `length` of 0 or above 4 MB = garbage; a JPEG that cannot be decoded is
  counted and skipped; no data for 8 s = reconnect; reconnect every 2 s.
- Detections (boxes) travel on the **control link** (section 4), not in the video, as
  0..1 fractions, so they stay correct whatever the picture size.
- Frame-to-box timing: boxes and frames are not synchronised yet. Add a shared frame
  number later if the boxes seem to lag the image.

### Video test checklist
1. `python tools/video_sender.py` (test pattern) then the GUI: picture and fps shown.
2. `--source 0` for the laptop webcam.
3. `--fault corrupt,garbage,truncate,stall,slowfps,disconnect` : the GUI keeps running,
   shows VIDEO STALE when frames stop, and reconnects by itself.

## 10. Thrusters: 8 thrusters, 6 directions (rough CAD, Dec 2026)
| key | name | where | pushes the vehicle (positive command) |
|---|---|---|---|
| `t1` | H-FL | horizontal, front-left corner | forward-left (45 deg) |
| `t2` | H-FR | horizontal, front-right corner | forward-right |
| `t3` | H-RL | horizontal, rear-left corner | forward-right |
| `t4` | H-RR | horizontal, rear-right corner | forward-left |
| `t5` | V-FL | vertical, front-left of the plate | up |
| `t6` | V-FR | vertical, front-right | up |
| `t7` | V-RL | vertical, rear-left | up |
| `t8` | V-RR | vertical, rear-right | up |

This table is **provisional**: it is a guess from rough CAD pictures. The real positions,
axis directions and motor wiring signs live in `common/thrusters.json`; this table must be
brought in line with it (and with the CAD) before the first bench test.

- Body frame: x forward (camera dome side), y right, z down. Positive roll = right side down,
  positive pitch = nose up, positive yaw = nose turns right.
- `common/thruster_mixer.py` turns a command + power into the 8 values (the 6x8 matrix
  inverted in the minimum-effort sense). The same matrix can be exported for the ESP32:
  `python common/thruster_mixer.py --c-header mix.h`.
- **Who mixes:** the Pi bridge (or the ESP32). The GUI only sends the command and power.
  The `thrusters` group in telemetry reports what was actually demanded, -100..100 %.
- **Bench test, propellers OFF:** drive each thruster alone, check which one turns and in
  which direction, and set `"sign": -1` in `thrusters.json` for any that run backwards.
  Then check every command: FORWARD must move water backwards on all four horizontal
  thrusters, ASCEND must push all four vertical ones up, and so on.
- **Electrical:** 8 motors x 2 signals (speed + direction) = 16 outputs; the PCA9685 has
  exactly 16 channels, so use ESP32 GPIO pins for the direction signals if the servo or
  actuator must stay possible. Check the pump's rated current: the total at full thrust is
  about 8 x that value, so the fuse, wiring and battery must be sized for it.

## 11. The Raspberry Pi bridge (`pi/rov_bridge.py`) and the ESP32 link
The bridge replaces `tools/fake_rov_server.py` on the real vehicle: **same TCP messages, same
port, same failsafe rule**, so the GUI does not change. Differences you will see:
- hello name is `neptune-pi-bridge`;
- `thrusters` in telemetry = what was actually sent to the ESP32 (after `--max-output` and failsafe);
- `depth` / `water` come from the ESP32's ADS1115 counts via `pi/calibration.json`; if the ESP32
  stops answering these groups disappear and an alert event is sent;
- extra events: `UNCALIBRATED (placeholder values): ...`, ESP32 watchdog / ADS1115 / DS18B20 /
  PCA9685 faults, ESP32 lost / back;
- the bridge arms the ESP32 only while GUI control messages are arriving.
The serial protocol between the Pi and the ESP32 is in `docs/ESP32_PROTOCOL.md`.
Video is NOT served by the bridge (separate program, port 5761).

