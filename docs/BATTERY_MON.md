# rover1 battery monitoring

The Maker-ESP32-Pro can't measure its own input voltage. Its VIN divider (R1 10k / R2 20k) only drives the
USB/VIN power-path MOSFET and goes to no ESP32 pin. So we add a two-resistor divider to GPIO 32. Only ADC1
pins can be read while WiFi is on, and of those, GPIO 34/35/36/39 are the encoders and 37/38 aren't brought
out, which leaves 32 and 33. **The tilt servo moves from the jack marked 32 to the jack marked 33**, and
the divider takes over the jack marked 32.

## 1. Wiring (about 10 minutes)

```
G/VIN jack, VIN pin ---[100k 1%]---+--- jack "32", S pin (GPIO 32)
                                   |
                                   +---[22k 1%]---+--- jack "32", G pin
                                   +---[100 nF]---+
Jack "32" middle pin (+5 V): leave unconnected. The G/VIN jack's signal pin is GPIO 0 (boot pin): leave it alone.
Servo: plug it into the jack marked 33, same orientation as before.
```

* 12.6 V (full 3S) gives 2.27 V at the pin and 16 V gives 2.87 V, both safely under the 3.3 V limit.
  The divider draws about 0.1 mA.
* Any resistors in the ratio 4.5:1 to 5:1 work, for example 47k/10k. If you use different values, change
  `BATT_DIVIDER` in rover_hw.h.
* VIN is after the power switch, so the reading is 0 V on USB power alone. The firmware calls that state "X"
  and gives no warnings in it.
* Before you flash, check with a meter that the jack-32 S pin reads about 0.18 x the pack voltage.

## 2. Firmware (llc 0.3.0, rover_hw 1.3.0)

Files: `firmware/src/llc/main.cpp` and `firmware/lib/rover_hw/rover_hw.h`. Copy them over the ones in
`E:\Projects\rover1\firmware`. Flash with **env:llc** selected in the status bar.

**Move the servo plug to the jack marked 33 before flashing.** This flash also includes the pending tilt change: `U` now accepts 800..1800 us and `C` accepts -40..+60 deg.
Before using `C -40`, try `U 900` and then `U 800` by hand, to make sure the cradle doesn't hit anything.

If you flash before wiring the divider, set `BATT_SENSE_FITTED = false` in rover_hw.h. Otherwise GPIO 32
floats and could stop the motors.

New serial protocol:

| Line | Meaning |
|---|---|
| `B` | Report: `A,batt=11.83,cell=3.94,state=N,cutoff=on,pin_mv=2133,scale=5.5455` |
| `B CAL 11.95` | Type what your meter reads across the pack. The firmware calculates the scale and saves it in flash. `B CAL 0` resets it. |
| `B OFF` / `B ON` | Turn the motor cutoff off or on. It is always on after a boot. |
| `B,11834,N,1*HH` | Sent once a second while telemetry is on: mV, state, cutoff |
| mode `B` in the T line | The motors were stopped by a critical battery. V commands are ignored. |

Battery states, for a 3S pack:

| State | Voltage | What happens |
|---|---|---|
| N | above 10.5 V | Normal |
| L | below 10.5 V (3.5 V/cell) for 3 s | One `E,battery low` line, and a ROS warning |
| C | below 9.9 V (3.3 V/cell) for 3 s | Motors stop until the pack is back above 10.7 V, or until `B OFF` |
| X | below 5 V | No pack connected (USB power only) |

The 3 s debounce stops brief sag under motor load from triggering a warning. A critical state stays
latched until the pack recovers, so a pack that bounces back at rest doesn't restart the motors.

Thresholds are in rover_hw.h (`BATT_WARN_V`, `BATT_CRIT_V`, `BATT_CLEAR_V`).

### Check after flashing

```
miniterm /dev/rover1_llc 115200     (stop the rover launch first)
T 0
B                 -> batt should match your meter within ~5 %
B CAL <meter V>   -> brings it to ~1 %
I                 -> shows 0.3.0, tilt_lim=-40..60, batt=...
```

## 3. ROS (rover1_hardware in /mnt/project-files/rover1/ros2)

* It publishes `sensor_msgs/BatteryState` on **/battery_state** once a second: voltage, a rough percentage
  from a LiPo curve (resting voltage, so it reads low while driving), `present`, and health DEAD when
  critical.
* It logs INFO, WARN or ERROR when the state changes, and repeats the warning every 60 s (low) or every 10 s
  (critical). An ERROR is also logged while the ESP32 has the motors stopped.
* Optional `<hardware>` parameters: `battery_cells` (3) and `battery_topic` (battery_state).
* Old firmware (0.2.0) still works with the new driver. It just publishes nothing on /battery_state. The old
  driver also works with the new firmware, because it ignores the B lines.
* Install it by copying `src/rover1_hardware` to `~/ros2_ws/src/` on the Jetson and running
  `cbp rover1_hardware`. It now also depends on `sensor_msgs`, which is already installed with ROS.

```
ros2 topic echo /battery_state --field voltage
```

## Stopgap until then

Get a balance-plug LiPo alarm (a 1S-8S buzzer), set it to 3.5 V per cell, and leave it plugged into the
balance lead while driving.
