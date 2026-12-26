# Raspberry Pi <-> ESP32-S3 serial protocol (version 1)

Code: `common/esp32_protocol.py` (Python) and `firmware/neptune_esp32/protocol.h` (C++).
**Both must stay identical.** `tests/parity_python_vs_cpp.py` checks that automatically
(thousands of random good and damaged frames give the same result on both sides).

## Link
USB serial (the XIAO ESP32-S3's native USB shows up on the Pi as `/dev/ttyACM0`; the baud rate
setting is ignored by USB CDC but 115200 is used). One text line per frame, 8-bit ASCII.

## Frame
```
$<type>,<field>,<field>,...*<checksum>\n
```
`checksum` = XOR of every byte between `$` and `*`, as 2 UPPERCASE hex digits. A line is
**ignored** if the checksum is wrong, a number has spaces / `+` / `_`, a value is out of range,
the field count is wrong, or the line is longer than 160 characters. Only `\r\n` or `\n` may
follow the checksum.

## Pi -> ESP32
| frame | meaning |
|---|---|
| `$CMD,<seq>,<arm>,<t1>,...,<t8>,<servo>*CS` | every 50 ms. `seq` 0-65535, `arm` 0/1, `t1..t8` thruster demand in permille -1000..1000, `servo` 0-180 |
| `$PING,<seq>*CS` | ESP32 answers `$PONG,<seq>` |

Example: `$CMD,12,1,500,500,500,500,0,0,0,0,90*5D`

## ESP32 -> Pi
| frame | meaning |
|---|---|
| `$BOOT,<firmware>,<protocol>*CS` | after every reset |
| `$TEL,<seq>,<ms>,<a0>,<a1>,<a2>,<a3>,<temp_c100>,<flags>,<bad>*CS` | every 100 ms |
| `$PONG,<seq>*CS` | answer to PING |
| `$EVT,<code>,<text>*CS` | an event. Codes starting `ERR` are shown as alerts, others as warnings |

`TEL` fields: `seq` = last valid CMD received; `ms` = ESP32 uptime; `a0..a3` = raw ADS1115 counts
(signed 16 bit); `temp_c100` = DS18B20 in 1/100 degC, -32768 = no reading; `bad` = invalid lines
since boot; `flags`: bit0 armed, bit1 watchdog tripped, bit2 ADS1115 fault, bit3 DS18B20 fault,
bit4 PCA9685 fault.
Example: `$TEL,12,4021,5400,8200,11000,7300,2850,1,0*44`

## Safety rules the firmware must keep (implemented in `safety.h`, tested in `firmware/test/`)
1. After reset: disarmed, all thrusters zero.
2. `arm = 0` -> all thrusters zero **immediately**.
3. No valid `CMD` for **500 ms** -> all thrusters zero **immediately**, watchdog flag set; the next
   valid `CMD` clears it. (The Pi bridge's own failsafe is 1.0 s after the last GUI message; the
   ESP32's 500 ms protects against a dead Pi, cable or program.)
4. Otherwise the outputs follow the demand at most **3000 permille/s** (0 to 100 % in 0.33 s),
   passing through zero when the direction changes. Demands below 3 % are treated as zero.

## Sensor channels (assumption - check against your wiring)
`a0` pH, `a1` TDS, `a2` turbidity, `a3` pressure transducer. The mapping and the ADS1115 gain
(2/3 = +-6.144 V, 187.5 uV per count) are set in `pi/calibration.json`.

## Thruster outputs (PCA9685, 1000 Hz, address 0x40; from the spec sheet)
| thruster | driver board | PCA9685 PWM | PCA9685 DIR |
|---|---|---|---|
| t1 H-FL | SmartElex #1 ch1 | CH0 | CH1 |
| t2 H-FR | SmartElex #1 ch2 | CH2 | CH3 |
| t3 H-RL | SmartElex #2 ch1 | CH4 | CH5 |
| t4 H-RR | SmartElex #2 ch2 | CH6 | CH7 |
| t5 V-FL | SmartElex #3 ch1 | CH8 | CH9 |
| t6 V-FR | SmartElex #3 ch2 | CH10 | CH11 |
| t7 V-RL | SmartElex #4 ch1 | CH12 | CH13 |
| t8 V-RR | SmartElex #4 ch2 | CH14 | CH15 |

Direction: DIR full-ON = forward, full-OFF = reverse (`setPWM(ch, 4096, 0)` / `setPWM(ch, 0, 4096)`).
Check the real input scheme of the SmartElex 15D (PWM + direction, or two PWM inputs) in its data
sheet before wiring. All 16 channels are used; to keep room for a servo, move the direction lines
to ESP32 pins.

## Bring-up order (always: propellers REMOVED, bench supply with current limit)
1. Flash `firmware/neptune_esp32/neptune_esp32.ino` with only USB connected; open the serial monitor:
   you should see `$BOOT,...` and `$TEL,...` lines (checksums are visible but harmless).
2. `python pi/thruster_bench.py --port /dev/ttyACM0 --thruster 1 --percent 10` for each thruster:
   right motor? right direction? (flip `"sign"` in `common/thrusters.json` if not)
3. Sensors one at a time against a reference; fill in `pi/calibration.json`.
4. Run the bridge with `--max-output 30`, GUI on the laptop, test every command and the failsafe
   (unplug the Cat6 cable: thrusters must stop within about 1 s).
