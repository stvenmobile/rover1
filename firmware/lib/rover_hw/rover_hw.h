/*
  rover_hw.h - rover1's wiring and drive-train constants, shared by every firmware program.

  Board: emakefun Maker-ESP32-Pro, schematic V1.6 (docs/maker-esp32-pro.pdf). Motor ports use RZ7889
  H-bridges: two inputs per motor, PWM on one with the other low; both low = coast, both high = brake.
  DIP switch SW1 must connect GPIO 12/14/15/17 to the motor drivers.

  Motor ports (6-pin connectors: motor -, encoder VCC/B/A/GND, motor +), from schematic sheet 4:
      port  driver  FI   BI   enc A  enc B
      E3    U7      15   14   34     39      <- rover1 LEFT
      E2    U8      17   12   35     36      <- rover1 RIGHT
      E0    U4      27   13   18     19      (unused; 13/27 free)
      E1    U11      4    2    5     23      (unused; GPIO 2 and 5 are boot strapping pins)

  Servo headers (3-pin: signal, +5 V from the on-board buck converter, GND through a 1 A fuse):
      JP12 GPIO 32   <- battery sense (S + G)   JP14 GPIO 33   <- camera tilt servo (moved from JP12 2026-12-02)
      JP16 GPIO 26   JP19 GPIO 25              JP9: pin 1 GPIO 0 (boot pin), pin 2 VIN, pin 3 GND

  Battery sense: the board has no ADC on VIN (its R1/R2 divider only drives the power-path MOSFET), so an
  external divider feeds GPIO 32 (ADC1; ADC2 can't be read while WiFi is on; 32/33 are the only free ADC1 pins):
      JP9 pin 2 (VIN) --[100k 1%]--+-- JP12 pin 1 (S, GPIO 32)
                                   +--[22k 1%]--+-- JP12 pin 3 (G)        JP12 pin 2 (+5 V): not connected
                                   +--[100 nF]--+
  12.6 V (full 3S) -> 2.27 V at the pin. VIN is after the power switch K1, so it reads 0 on USB power.

  IMU: GY-BNO08X (BNO085) breakout on the I2C bus, IIC jack JP3-JP6 (pin 1 SCL GPIO 22, pin 2 SDA GPIO 21,
  pin 4 GND). VCC from +3V3 (JP7 pin 2), NOT the jack's +5 V: the purple GY board has no regulator.
  Optional RST -> GPIO 16 (JP8 pin 1). ADO/CS/INT/PS0/PS1 open (I2C mode, address 0x4A or 0x4B).
  Mounted on a brass M3 standoff on the front battery-holder screw, chip X axis pointing forward.

  Version 1.4.0 - created 2026-11-24, last modified 2026-12-16
  History:
    1.4.0  2026-12-16  BNO085 IMU on I2C (IMU_* constants). TCA9548A multiplexer plan dropped.
    1.3.2  2026-12-04  Tilt limits -30..+40 deg (tested on the assembled rover). BATT_SENSE_FITTED true (divider wired).
    1.3.1  2026-12-03  v6 tilt cradle: level back at 1500 us (servo centred at boot = level), limits -40..+40 deg
                       (1100..1900 us; the v6 cradle touches the frame above ~+45 and the cover below ~-45),
                       U range 1000..2000 us. BATT_SENSE_FITTED false until the divider is wired.
    1.3.0  2026-12-02  Battery sense divider on GPIO 32 (JP12), tilt servo moved to JP14 (GPIO 33). Tilt range widened to
                       -40..+60 deg (800..1800 us).
    1.2.1  2026-12-02  Tilt calibrated: level at 1200 us; limits -20 deg (1000 us) to +60 deg (1800 us).
    1.2.0  2026-11-26  Camera tilt servo on JP12 (GPIO 32): pin, pulse calibration and angle limits.
    1.1.1  2026-11-24  COUNTS_PER_REV confirmed: 10 hand turns = 39586 counts (3958.6 per turn).
    1.1.0  2026-11-24  Directions and PWM confirmed by motor_test 1.0.10: invert flags, brake-mode PWM
                       at 20 kHz, measured top speed. (Coast-mode PWM was erratic below ~70 %.)
    1.0.1  2026-11-24  Left FI/BI corrected from the schematic (FI = 15, BI = 14); port table.
    1.0.0  2026-11-24  Pins and constants from the old Rover1_LLC sketch and the schematic.
*/
#pragma once

#include <stdint.h>

namespace rover {

// motors (FI = forward input, BI = backward input)
constexpr int L_FI = 15, L_BI = 14;      // port E3
constexpr int R_FI = 17, R_BI = 12;      // port E2. GPIO 12 is a boot strapping pin: drive it LOW first thing

// encoders: GPIO 34-39 are input-only, with no internal pull-ups
constexpr int L_ENC_A = 34, L_ENC_B = 39;
constexpr int R_ENC_A = 35, R_ENC_B = 36;

// I2C: BNO085 IMU (GY-BNO08X), see the header comment
constexpr int I2C_SDA = 21, I2C_SCL = 22;
constexpr uint32_t I2C_HZ = 400000;
constexpr uint8_t IMU_ADDR_A = 0x4A, IMU_ADDR_B = 0x4B;   // ADO low / high; both are tried
constexpr int IMU_RST_PIN = 16;             // JP8 pin 1; harmless if not wired (the board pulls RST up). -1 = unused
constexpr uint32_t IMU_REPORT_US = 10000;   // 100 Hz game rotation vector, gyro and accelerometer reports

// directions (motor_test 1.0.10): forward = caster at the back; forward counts are positive
constexpr bool LEFT_MOTOR_INVERT  = true;   // FI high turns the left wheel backwards
constexpr bool RIGHT_MOTOR_INVERT = false;
constexpr bool LEFT_ENC_INVERT    = false;
constexpr bool RIGHT_ENC_INVERT   = true;   // right encoder counts up going backwards

// PWM: brake mode (one input held HIGH, the other pulsed = drive/brake), 20 kHz, 10-bit.
// Measured speed is smooth and even from 30 % to 100 %; the two motors match within ~3 %.
constexpr unsigned PWM_FREQ_HZ = 20000;
constexpr unsigned PWM_BITS = 10;

// drive train
constexpr float COUNTS_PER_REV = 3960.0f;  // 11 x 90:1 x 4 edges; confirmed 10 turns = 39586
constexpr float WHEEL_DIAMETER_M = 0.0876f;  // measured 2026-11-26 (was 0.085 nominal)
constexpr float MAX_COUNTS_PER_S = 6800.0f; // measured at 100 %, 12 V, wheels off the ground (~103 rpm)

// camera tilt servo (Corona DS-929MG; DFRobot SER0011 also fits). Angle 0 = camera level, + = up.
// Calibrate after assembly: send U <us> until the camera is level, put that value in TILT_CENTER_US,
// then check that C -40 / C 40 reach the limits; adjust TILT_US_PER_DEG (and TILT_INVERT if up is down).
constexpr int   TILT_PIN = 33;              // servo header JP14 (was JP12 / GPIO 32 until rover_hw 1.3)
constexpr float TILT_CENTER_US = 1500.0f;   // pulse for a level camera (v6 cradle assembled with the servo at 1500)
constexpr float TILT_US_PER_DEG = 10.0f;    // typical micro servo: ~1000 us for ~100 deg
constexpr bool  TILT_INVERT = false;        // true if a bigger pulse tilts the camera down
constexpr float TILT_MIN_DEG = -30.0f;      // 1200 us, looking down (tested 2026-12-04; was -40)
constexpr float TILT_MAX_DEG = 40.0f;       // 1900 us, looking up (v6 cradle hits the frame near +45)
constexpr float TILT_SPEED_DPS = 90.0f;     // default slew rate, deg/s
constexpr float TILT_RAW_MIN_US = 1000.0f;   // U command range (calibration pulses)
constexpr float TILT_RAW_MAX_US = 2000.0f;

// battery: 3S LiPo on VIN, measured through the divider above. Set BATT_SENSE_FITTED false if the
// divider is not wired (GPIO 32 would float and could read anything).
constexpr bool  BATT_SENSE_FITTED = true;    // 100k/22k divider wired to GPIO 32 (jack 32)
constexpr int   BATT_PIN = 32;              // servo header JP12 signal pin, ADC1 channel 4
constexpr float BATT_DIVIDER = (100.0f + 22.0f) / 22.0f;   // VIN / pin voltage; fine-tune with "B CAL <V>"
constexpr int   BATT_CELLS = 3;
constexpr float BATT_PRESENT_V = 5.0f;      // below this: no pack (USB power only), no warnings
constexpr float BATT_WARN_V = 10.5f;        // 3.5 V/cell: time to stop and recharge
constexpr float BATT_CRIT_V = 9.9f;         // 3.3 V/cell: motors stopped (B OFF overrides)
constexpr float BATT_CLEAR_V = 10.7f;       // warnings clear above this (hysteresis)
constexpr uint32_t BATT_DEBOUNCE_MS = 3000; // a level must hold this long (motor current sags the pack)

}  // namespace rover
