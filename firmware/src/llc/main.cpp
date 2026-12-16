 /*
  llc - rover1 low-level controller (ESP32, emakefun Maker-ESP32-Pro)

  Closed-loop wheel speed control for ROS. The Jetson sends wheel speeds; the ESP32 holds them with a
  PI controller per wheel at 100 Hz and reports encoder counts at 50 Hz. If commands stop arriving
  the motors stop (watchdog).

  Serial: 115200 baud, text lines ending in newline. Fields are separated by commas or spaces.
  A line may end in *HH, the XOR of every character before the '*', in hex (NMEA style). If present it
  is checked and a bad line is ignored; if absent the line is accepted (so commands can be typed by
  hand). The ROS driver always sends it.

  Commands (Jetson -> ESP32):
    V <left> <right>      wheel speed targets, counts/s (forward +). Closed loop. Resets the watchdog.
    P <left> <right>      open-loop power, -100..100 %. Bypasses the controller. Resets the watchdog.
    S                     stop (coast) and reset the controllers
    Z                     zero the encoder counts
    K <kp> <ki> <kf> <ks> controller gains (see below); replies with the gains in use
    W <ms>                watchdog timeout, 100..5000 ms (default 300). Raise it for typing by hand.
    T <ms>                telemetry period, 0 = off, else 10..1000 ms (default 20 = 50 Hz)
    I                     info: name, version, build time, settings
    C <deg> [<deg/s>]     camera tilt angle (0 = level, + = up), limited to TILT_MIN_DEG..TILT_MAX_DEG.
                          Moves at TILT_SPEED_DPS unless a speed (1..600 deg/s) is given. C alone reports.
                          The camera is not affected by S or the watchdog: it holds its last angle.
    U <us>                raw tilt servo pulse, 1000..2000 us, for calibration (see rover_hw.h). C ends it.
    B                     battery report (A line below)
    B OFF | B ON          low-battery motor cutoff off / on (on at every boot)
    B CAL <volts>         calibrate: the pack measures <volts> on a meter right now. Saved in flash.
                          B CAL 0 goes back to the nominal divider ratio.
    Q <ms>                IMU line period, 0 = off, else 10..1000 ms (default 20 = 50 Hz). Q alone: IMU status (A line).

  Replies (ESP32 -> Jetson):
    T,<ms>,<left count>,<right count>,<left c/s>,<right c/s>,<left %>,<right %>,<mode>*HH
        ms = ESP32 uptime; counts are cumulative (forward +); c/s = measured speed over the last 40 ms;
        % = power applied; mode: I idle, V speed control, P open loop, W stopped by the watchdog,
        B stopped by a critical battery (V and P are ignored until it recovers or B OFF).
    B,<pack mV>,<state>,<cutoff 0/1>*HH      once a second while telemetry is on
        state: N normal, L low (< BATT_WARN_V), C critical (< BATT_CRIT_V), X no pack (USB power) or no
        sensor. Levels must hold BATT_DEBOUNCE_MS before L or C is reported; C stays until the pack is
        back above BATT_CLEAR_V. Entering L or C also sends one E line.
    A,batt=<V>,cell=<V>,state=<c>,cutoff=<on|off>,pin_mv=<mV>,scale=<ratio>     reply to B
    Q,<ms>,<qw>,<qx>,<qy>,<qz>,<gx>,<gy>,<gz>,<ax>,<ay>,<az>,<acc>*HH      IMU, every Q period while telemetry is on
        Only sent when the IMU is working and has a new sample. In the IMU chip's axes (X forward as mounted):
        q = game rotation vector (gravity-referenced roll/pitch, yaw relative to power-up, no magnetometer),
        g = calibrated gyro, rad/s; a = accelerometer including gravity, m/s^2 (about +9.8 on Z when level);
        acc = the gyro's calibration accuracy 0..3; ms = ESP32 uptime when the orientation sample arrived.
    A,imu=<none|ok|lost>,addr=<0x4A|0x4B|->,q_ms=<period>,samples=<n>,resets=<n>     reply to Q
    I,rover1 llc,<version>,<build>,...    A,<what was set>    E,<error>
    A,tilt=<target deg>,at=<current deg>,us=<pulse>     reply to C and U

  Units: 3960 counts per wheel turn (rover_hw.h). rad/s = counts/s x 2 pi / 3960. Full speed is about
  6800 counts/s (about 103 rpm, 0.46 m/s) with the wheels off the ground at 12 V.

  Controller, per wheel, every 10 ms:
    power % = kf x target + ks x sign(target) + kp x error + integral(ki x error)
  kf and ks come from the motor_test sweep (brake PWM, 20 kHz): about 68 counts/s per % above a 2.4 %
  offset. kp and ki correct the rest (load, battery voltage, the motors' 3 % difference). Target 0 =
  coast, integral cleared. The target changes at most ACCEL_CPS2 per second.

  Tilt servo: 50 Hz PWM on TILT_PIN (servo header JP14, GPIO 33), its own LEDC channel and timer, so the
  20 kHz motor PWM is untouched. The angle ramps toward the target in the 100 Hz control tick.

  Battery: GPIO 32 (JP12) through a 100k/22k divider (rover_hw.h). One ADC sample per control tick, filtered
  with a ~0.5 s time constant.

  IMU: BNO085 (GY-BNO08X) on I2C, see rover_hw.h. A FreeRTOS task on core 0 polls it (the main loop runs on
  core 1), so I2C never delays the control loop. No IMU = no Q lines; everything else works as before. The
  task looks for it every 5 s, so it can be plugged in later, and re-initialises it if samples stop for 1 s
  (E line "imu lost", then "A,imu=ok" when it is back).

  Version 0.4.0 - created 2026-11-25, last modified 2026-12-16
  History:
    0.4.0  2026-12-16  BNO085 IMU: Q line (game rotation vector, gyro, accel), Q command, imu= in the I line
                       (rover_hw 1.4.0). T and B lines unchanged. Needs the Adafruit BNO08x library (platformio.ini).
    0.3.2  2026-12-04  C limits -30..+40 (rover_hw 1.3.2)
    0.3.1  2026-12-03  Tilt center 1500 us (boot = level), C limits -40..+40, U 1000..2000
    0.3.0  2026-12-02  Battery voltage: B line once a second, B command, low/critical E lines, motors stop
                       at critical (mode B). U range 1000..2000 us, tilt limits -40..+40 deg (level = 1500 us),
                       tilt servo moved to JP14 / GPIO 33 (rover_hw 1.3).
                       T line unchanged.
    0.2.0  2026-11-26  Camera tilt servo: C (angle, optional speed) and U (raw pulse) commands; tilt in I.
                       Telemetry (T line) unchanged.
    0.1.0  2026-11-25  First version: V/P/S/Z/K/W/T/I commands, PI + feedforward speed control at
                       100 Hz, 300 ms watchdog, 50 Hz telemetry, optional checksums. Bench test only.
*/
#include <Arduino.h>
#include "driver/pulse_cnt.h"
#include "esp_log.h"
#include <Preferences.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include <rover_hw.h>

#define FW_NAME    "rover1 llc"
#define FW_VERSION "0.4.0"

using namespace rover;

// ---- settings ---------------------------------------------------------------------------------
const uint32_t CONTROL_US = 10000;        // 100 Hz control loop
const int      VEL_WINDOW = 4;            // speed measured over 4 control ticks = 40 ms
const float    ACCEL_CPS2 = 20000.0f;     // target slew limit, counts/s per second (0 to full in ~0.35 s)
const float    MAX_TARGET = 7000.0f;      // counts/s
uint32_t watchdog_ms  = 300;
uint32_t telemetry_ms = 20;
uint32_t imu_ms       = 20;

float kp = 0.008f, ki = 0.05f, kf = 1.0f / 68.0f, ks = 2.4f;

// ---- hardware ---------------------------------------------------------------------------------
const uint32_t PWM_FULL = 1u << PWM_BITS;   // ledcWrite(pin, PWM_FULL) = steady HIGH

void motorPinsSafe() {                      // first thing at boot: all motor inputs LOW (GPIO 12!)
  for (int p : {L_FI, L_BI, R_FI, R_BI}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
}

void setupPwm() {
  for (int p : {L_FI, L_BI, R_FI, R_BI}) {
    if (!ledcAttach(p, PWM_FREQ_HZ, PWM_BITS)) Serial.printf("E,PWM attach failed on GPIO %d\n", p);
    ledcWrite(p, 0);
  }
}

// Brake-mode PWM: forward = FI held HIGH, BI pulsed with the inverse duty (drive / brake).
// pct -100..100; 0 = coast (both LOW).
void drive(int fi, int bi, bool invert, float pct) {
  if (invert) pct = -pct;
  pct = constrain(pct, -100.0f, 100.0f);
  uint32_t duty = (uint32_t)(fabsf(pct) * PWM_FULL / 100.0f + 0.5f);
  if (duty == 0) { ledcWrite(fi, 0); ledcWrite(bi, 0); return; }
  int on = pct > 0 ? fi : bi, other = pct > 0 ? bi : fi;
  ledcWrite(on, PWM_FULL);
  ledcWrite(other, PWM_FULL - duty);
}

pcnt_unit_handle_t makeEncoder(int pin_a, int pin_b) {
  pcnt_unit_config_t uc = {};
  uc.low_limit = -30000;
  uc.high_limit = 30000;
  uc.flags.accum_count = 1;                       // keep counting past +-30000
  pcnt_unit_handle_t unit = nullptr;
  ESP_ERROR_CHECK(pcnt_new_unit(&uc, &unit));
  pcnt_glitch_filter_config_t fc = {};
  fc.max_glitch_ns = 1000;
  ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(unit, &fc));
  pcnt_chan_config_t ca = {}; ca.edge_gpio_num = pin_a; ca.level_gpio_num = pin_b;
  pcnt_chan_config_t cb = {}; cb.edge_gpio_num = pin_b; cb.level_gpio_num = pin_a;
  pcnt_channel_handle_t ch_a = nullptr, ch_b = nullptr;
  ESP_ERROR_CHECK(pcnt_new_channel(unit, &ca, &ch_a));
  ESP_ERROR_CHECK(pcnt_new_channel(unit, &cb, &ch_b));
  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(ch_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(ch_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(ch_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(ch_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit, uc.high_limit));
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit, uc.low_limit));
  ESP_ERROR_CHECK(pcnt_unit_enable(unit));
  ESP_ERROR_CHECK(pcnt_unit_clear_count(unit));
  ESP_ERROR_CHECK(pcnt_unit_start(unit));
  return unit;
}

// ---- camera tilt servo -------------------------------------------------------------------------
const uint32_t SERVO_HZ = 50, SERVO_BITS = 14;            // 20 ms period, ~1.2 us steps
const float    SERVO_PERIOD_US = 1e6f / SERVO_HZ;

struct Tilt {
  float target = 0, at = 0;          // degrees, + = up
  float speed = TILT_SPEED_DPS;      // deg/s
  float raw_us = 0;                  // > 0: calibration pulse from U, angle control paused
  bool ok = false;

  static float toUs(float deg) { return TILT_CENTER_US + (TILT_INVERT ? -deg : deg) * TILT_US_PER_DEG; }
  float pulseUs() const { return raw_us > 0 ? raw_us : toUs(at); }
  void write() {
    if (!ok) return;
    float us = constrain(pulseUs(), 500.0f, 2500.0f);
    ledcWrite(TILT_PIN, (uint32_t)(us * (1u << SERVO_BITS) / SERVO_PERIOD_US + 0.5f));
  }
  void begin() {
    ok = ledcAttach(TILT_PIN, SERVO_HZ, SERVO_BITS);
    if (!ok) Serial.printf("E,PWM attach failed on GPIO %d\n", TILT_PIN);
    write();                         // start level
  }
  void update(float dt) {            // every control tick
    if (raw_us > 0 || at == target) return;
    float step = speed * dt;
    at += constrain(target - at, -step, step);
    write();
  }
};
Tilt tilt;

// ---- battery ----------------------------------------------------------------------------------
struct Battery {
  float volts = 0;                   // filtered pack voltage
  float scale = BATT_DIVIDER;        // pack volts per pin volt (B CAL adjusts it)
  char state = 'X';                  // N normal, L low, C critical, X no pack / no sensor
  bool cutoff = true;                // stop the motors at C
  bool primed = false;
  uint32_t worse_since = 0;          // debounce for N -> L -> C

  static int severity(char s) { return s == 'C' ? 2 : s == 'L' ? 1 : 0; }

  void begin() {                     // ADC default attenuation (11 dB) reads up to ~3.1 V
    Preferences p;
    if (p.begin("rover1", true)) { scale = p.getFloat("batt_scale", BATT_DIVIDER); p.end(); }
  }
  void saveScale() {
    Preferences p;
    if (p.begin("rover1", false)) { p.putFloat("batt_scale", scale); p.end(); }
  }
  float pinMv() const { return volts * 1000.0f / scale; }

  // every control tick; returns true when the state changed
  bool update(uint32_t now_ms) {
    if (!BATT_SENSE_FITTED) return false;
    float v = analogReadMilliVolts(BATT_PIN) * scale / 1000.0f;
    if (!primed || fabsf(v - volts) > 2.0f) { volts = v; primed = true; }  // pack plugged / unplugged
    else volts += (v - volts) * 0.02f;                                     // ~0.5 s at 100 Hz
    char want;
    if (volts < BATT_PRESENT_V)   want = 'X';
    else if (volts < BATT_CRIT_V) want = 'C';
    else if (volts < BATT_WARN_V) want = 'L';
    else if (volts > BATT_CLEAR_V) want = 'N';
    else want = (state == 'X') ? 'N' : state;   // hysteresis band: keep N or L (or C)
    if (state == 'C' && want == 'L') want = 'C'; // critical stays until the pack is really back
    if (want == state) { worse_since = 0; return false; }
    if (want != 'X' && state != 'X' && severity(want) > severity(state)) {  // getting worse: debounce
      if (worse_since == 0) { worse_since = now_ms | 1; return false; }
      if (now_ms - worse_since < BATT_DEBOUNCE_MS) return false;
    }
    state = want;
    worse_since = 0;
    return true;
  }
};
Battery batt;

// ---- IMU (BNO085) -----------------------------------------------------------------------------
// The task below owns the I2C bus and the sh2 driver; the main loop only copies the latest sample under
// the spinlock. Serial output stays in the main loop (flags tell it what happened).
struct ImuSample {
  uint32_t ms = 0, seq = 0;
  float qw = 1, qx = 0, qy = 0, qz = 0;   // game rotation vector
  float gx = 0, gy = 0, gz = 0;           // rad/s
  float ax = 0, ay = 0, az = 0;           // m/s^2
  uint8_t gyro_acc = 0;                   // 0..3
};

struct Imu {
  Adafruit_BNO08x bno{IMU_RST_PIN};
  portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
  ImuSample shared;                       // guarded by lock
  ImuSample work;                         // the task's own copy, filled by the sh2 callback
  volatile char state = 'N';              // N none found, K ok, L lost (looking again)
  volatile uint8_t addr = 0;
  volatile uint32_t resets = 0;           // BNO resets seen (reports re-enabled each time)
  volatile bool announce = false;         // state changed: main loop reports it
  bool sh2_open = false;
  uint32_t last_event_ms = 0;

  static bool probe(uint8_t a) {
    Wire.beginTransmission(a);
    return Wire.endTransmission() == 0;
  }

  bool enableReports() {
    return bno.enableReport(SH2_GAME_ROTATION_VECTOR, IMU_REPORT_US) &&
           bno.enableReport(SH2_GYROSCOPE_CALIBRATED, IMU_REPORT_US) &&
           bno.enableReport(SH2_ACCELEROMETER, IMU_REPORT_US);
  }

  // sh2 calls this for every sensor report (several can arrive in one I2C packet)
  static void onEvent(void *cookie, sh2_SensorEvent_t *ev) {
    Imu *self = static_cast<Imu *>(cookie);
    sh2_SensorValue_t v;
    if (sh2_decodeSensorEvent(&v, ev) != SH2_OK) return;
    ImuSample &w = self->work;
    self->last_event_ms = millis();
    switch (v.sensorId) {
      case SH2_GAME_ROTATION_VECTOR: {
        w.qw = v.un.gameRotationVector.real; w.qx = v.un.gameRotationVector.i;
        w.qy = v.un.gameRotationVector.j;    w.qz = v.un.gameRotationVector.k;
        w.ms = millis(); w.seq++;
        portENTER_CRITICAL(&self->lock);   // publish on each orientation sample (gyro/accel: latest)
        self->shared = w;
        portEXIT_CRITICAL(&self->lock);
        break;
      }
      case SH2_GYROSCOPE_CALIBRATED:
        w.gx = v.un.gyroscope.x; w.gy = v.un.gyroscope.y; w.gz = v.un.gyroscope.z;
        w.gyro_acc = v.status & 0x03;
        break;
      case SH2_ACCELEROMETER:
        w.ax = v.un.accelerometer.x; w.ay = v.un.accelerometer.y; w.az = v.un.accelerometer.z;
        break;
    }
  }

  bool start() {
    uint8_t a = probe(IMU_ADDR_A) ? IMU_ADDR_A : probe(IMU_ADDR_B) ? IMU_ADDR_B : 0;
    if (!a) return false;
    if (sh2_open) { sh2_close(); sh2_open = false; }   // the sh2 driver allows one open instance
    bool ok = bno.begin_I2C(a, &Wire);
    sh2_open = true;                                   // past the probe, begin_I2C always opens sh2
    if (!ok) return false;
    sh2_setSensorCallback(onEvent, this);              // our handler: keeps every report, not just the last
    bno.wasReset();                                    // clear the flag from the start-up reset
    if (!enableReports()) return false;
    addr = a;
    last_event_ms = millis();
    return true;
  }

  void setState(char s) { if (s != state) { state = s; announce = true; } }

  static void task(void *arg) {
    Imu *self = static_cast<Imu *>(arg);
    Wire.begin(I2C_SDA, I2C_SCL, I2C_HZ);
    uint32_t next_try = 0;
    for (;;) {
      if (self->state != 'K') {
        if ((int32_t)(millis() - next_try) >= 0) {
          next_try = millis() + 5000;
          if (self->start()) self->setState('K');
        }
        vTaskDelay(pdMS_TO_TICKS(100));
        continue;
      }
      sh2_service();
      if (self->bno.wasReset()) {                      // the BNO restarted: its reports are off again
        self->resets = self->resets + 1;
        self->enableReports();
        self->last_event_ms = millis();
      }
      if (millis() - self->last_event_ms > 1000) {     // nothing for 1 s: unplugged or hung
        self->setState('L');
        next_try = millis() + 1000;
      }
      vTaskDelay(1);                                   // 1 ms; reports come every 10 ms
    }
  }

  void begin() {
    if (IMU_RST_PIN >= 0) { pinMode(IMU_RST_PIN, OUTPUT); digitalWrite(IMU_RST_PIN, HIGH); }
    xTaskCreatePinnedToCore(task, "imu", 4096, this, 1, nullptr, 0);   // core 0; loop() runs on core 1
  }

  ImuSample latest() {
    portENTER_CRITICAL(&lock);
    ImuSample s = shared;
    portEXIT_CRITICAL(&lock);
    return s;
  }
};
Imu imu;

// ---- one wheel --------------------------------------------------------------------------------
struct Wheel {
  int fi, bi;
  bool motor_invert, enc_invert;
  pcnt_unit_handle_t unit = nullptr;
  long hist[VEL_WINDOW + 1] = {};   // counts at the last ticks, for the speed window
  int  hist_i = 0;
  long count = 0;                   // cumulative, forward +
  float speed = 0;                  // measured counts/s
  float target = 0;                 // requested counts/s
  float ramped = 0;                 // target after the slew limit
  float integ = 0;                  // integral term, %
  float out = 0;                    // applied power, %

  long read() {
    int c = 0;
    pcnt_unit_get_count(unit, &c);
    return enc_invert ? -c : c;
  }
  void zero() {
    pcnt_unit_clear_count(unit);
    count = 0;
    for (long &h : hist) h = 0;
  }
  void apply(float pct) { out = pct; drive(fi, bi, motor_invert, pct); }
  void reset() { target = ramped = integ = 0; apply(0); }

  void measure() {                   // every control tick
    count = read();
    hist_i = (hist_i + 1) % (VEL_WINDOW + 1);
    hist[hist_i] = count;
    long oldest = hist[(hist_i + 1) % (VEL_WINDOW + 1)];
    speed = (count - oldest) * (1e6f / (CONTROL_US * VEL_WINDOW));
  }

  void control(float dt) {           // closed loop, every control tick
    float step = ACCEL_CPS2 * dt;
    ramped += constrain(target - ramped, -step, step);
    if (ramped == 0.0f) { integ = 0; apply(0); return; }
    float err = ramped - speed;
    float base = kf * ramped + (ramped > 0 ? ks : -ks) + kp * err;
    float next_integ = integ + ki * err * dt;
    float u = base + next_integ;
    if (u > 100.0f || u < -100.0f) {               // saturated: keep the integral unless it unwinds
      if ((u > 100.0f && err < 0) || (u < -100.0f && err > 0)) integ = next_integ;
    } else {
      integ = next_integ;
    }
    integ = constrain(integ, -50.0f, 50.0f);
    apply(constrain(base + integ, -100.0f, 100.0f));
  }
};

Wheel left  {L_FI, L_BI, LEFT_MOTOR_INVERT,  LEFT_ENC_INVERT};
Wheel right {R_FI, R_BI, RIGHT_MOTOR_INVERT, RIGHT_ENC_INVERT};

// ---- state ------------------------------------------------------------------------------------
enum Mode : char { IDLE = 'I', SPEED = 'V', OPEN = 'P', TRIPPED = 'W', LOWBATT = 'B' };
Mode mode = IDLE;
uint32_t last_cmd_ms = 0;

void stopAll(Mode m) { left.reset(); right.reset(); mode = m; }

// ---- serial out (with checksum) ---------------------------------------------------------------
void sendLine(const char *body) {
  uint8_t cs = 0;
  for (const char *p = body; *p; p++) cs ^= (uint8_t)*p;
  Serial.printf("%s*%02X\n", body, cs);
}

void sendInfo() {
  char b[300];
  snprintf(b, sizeof b, "I,%s,%s,%s %s,cpr=%.0f,wd=%lu,tel=%lu,kp=%.4f,ki=%.4f,kf=%.5f,ks=%.2f,tilt=%.1f,"
           "tilt_lim=%.0f..%.0f,tilt_us=%.0f,batt=%.2f,batt_state=%c,imu=%s",
           FW_NAME, FW_VERSION, __DATE__, __TIME__, COUNTS_PER_REV, (unsigned long)watchdog_ms,
           (unsigned long)telemetry_ms, kp, ki, kf, ks, tilt.at, TILT_MIN_DEG, TILT_MAX_DEG, tilt.pulseUs(),
           batt.volts, batt.state, imu.state == 'K' ? (imu.addr == IMU_ADDR_A ? "0x4A" : "0x4B") : "none");
  sendLine(b);
}

void sendTelemetry() {
  char b[120];
  snprintf(b, sizeof b, "T,%lu,%ld,%ld,%d,%d,%d,%d,%c", (unsigned long)millis(), left.count, right.count,
           (int)lroundf(left.speed), (int)lroundf(right.speed), (int)lroundf(left.out),
           (int)lroundf(right.out), (char)mode);
  sendLine(b);
}

void sendTilt() {
  char b[80];
  snprintf(b, sizeof b, "A,tilt=%.1f,at=%.1f,us=%.0f", tilt.target, tilt.at, tilt.pulseUs());
  sendLine(b);
}

void sendBatteryLine() {
  char b[40];
  snprintf(b, sizeof b, "B,%ld,%c,%d", lroundf(batt.volts * 1000.0f), batt.state, batt.cutoff ? 1 : 0);
  sendLine(b);
}

void sendBatteryReport() {
  char b[120];
  snprintf(b, sizeof b, "A,batt=%.2f,cell=%.2f,state=%c,cutoff=%s,pin_mv=%.0f,scale=%.4f", batt.volts,
           batt.volts / BATT_CELLS, batt.state, batt.cutoff ? "on" : "off", batt.pinMv(), batt.scale);
  sendLine(b);
}

void sendImu(const ImuSample &q) {
  char b[160];
  snprintf(b, sizeof b, "Q,%lu,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%u", (unsigned long)q.ms,
           q.qw, q.qx, q.qy, q.qz, q.gx, q.gy, q.gz, q.ax, q.ay, q.az, (unsigned)q.gyro_acc);
  sendLine(b);
}

void sendImuStatus() {
  char b[100];
  const char *st = imu.state == 'K' ? "ok" : imu.state == 'L' ? "lost" : "none";
  const char *ad = imu.addr == IMU_ADDR_A ? "0x4A" : imu.addr == IMU_ADDR_B ? "0x4B" : "-";
  snprintf(b, sizeof b, "A,imu=%s,addr=%s,q_ms=%lu,samples=%lu,resets=%lu", st, ad, (unsigned long)imu_ms,
           (unsigned long)imu.latest().seq, (unsigned long)imu.resets);
  sendLine(b);
}

void sendError(const char *what) {
  char b[100];
  snprintf(b, sizeof b, "E,%s", what);
  sendLine(b);
}

// ---- serial in --------------------------------------------------------------------------------
char line[96];
size_t line_len = 0;
bool line_overflow = false;

void handleLine(char *s) {
  // checksum, if present
  char *star = strchr(s, '*');
  if (star) {
    uint8_t cs = 0;
    for (char *p = s; p < star; p++) cs ^= (uint8_t)*p;
    if (strtoul(star + 1, nullptr, 16) != cs || strlen(star + 1) != 2) { sendError("checksum"); return; }
    *star = 0;
  }
  // split into fields
  char *f[6]; int n = 0;
  for (char *tok = strtok(s, ", \t"); tok && n < 6; tok = strtok(nullptr, ", \t")) f[n++] = tok;
  if (n == 0) return;
  char cmd = toupper(f[0][0]);
  if (f[0][1] != 0) { sendError("unknown command"); return; }

  switch (cmd) {
    case 'V':
      if (n != 3) { sendError("V needs 2 values"); return; }
      if (mode == LOWBATT) break;    // silently: ROS sends V every cycle; the T line shows mode B
      left.target  = constrain(strtof(f[1], nullptr), -MAX_TARGET, MAX_TARGET);
      right.target = constrain(strtof(f[2], nullptr), -MAX_TARGET, MAX_TARGET);
      if (mode != SPEED) { left.integ = right.integ = 0; left.ramped = left.speed; right.ramped = right.speed; }
      mode = SPEED;
      last_cmd_ms = millis();
      break;
    case 'P':
      if (n != 3) { sendError("P needs 2 values"); return; }
      if (mode == LOWBATT) { sendError("battery critical, motors stopped (B OFF overrides)"); return; }
      mode = OPEN;
      left.target = right.target = left.ramped = right.ramped = left.integ = right.integ = 0;
      left.apply(constrain(strtof(f[1], nullptr), -100.0f, 100.0f));
      right.apply(constrain(strtof(f[2], nullptr), -100.0f, 100.0f));
      last_cmd_ms = millis();
      break;
    case 'S':
      stopAll(IDLE);
      sendLine("A,stopped");
      break;
    case 'Z':
      left.zero(); right.zero();
      sendLine("A,counts zeroed");
      break;
    case 'K': {
      if (n != 5) { sendError("K needs kp ki kf ks"); return; }
      kp = strtof(f[1], nullptr); ki = strtof(f[2], nullptr);
      kf = strtof(f[3], nullptr); ks = strtof(f[4], nullptr);
      left.integ = right.integ = 0;
      char b[100];
      snprintf(b, sizeof b, "A,kp=%.4f,ki=%.4f,kf=%.5f,ks=%.2f", kp, ki, kf, ks);
      sendLine(b);
      break;
    }
    case 'W': {
      if (n != 2) { sendError("W needs ms"); return; }
      watchdog_ms = constrain(strtoul(f[1], nullptr, 10), 100UL, 5000UL);
      char b[40]; snprintf(b, sizeof b, "A,wd=%lu", (unsigned long)watchdog_ms); sendLine(b);
      break;
    }
    case 'T': {
      if (n != 2) { sendError("T needs ms"); return; }
      unsigned long t = strtoul(f[1], nullptr, 10);
      telemetry_ms = (t == 0) ? 0 : constrain(t, 10UL, 1000UL);
      char b[40]; snprintf(b, sizeof b, "A,tel=%lu", (unsigned long)telemetry_ms); sendLine(b);
      break;
    }
    case 'I':
      sendInfo();
      break;
    case 'C': {
      if (n == 1) { sendTilt(); break; }
      if (n > 3) { sendError("C needs deg [deg/s]"); return; }
      char *end;
      float deg = strtof(f[1], &end);
      if (end == f[1]) { sendError("C needs a number"); return; }
      if (n == 3) tilt.speed = constrain(strtof(f[2], nullptr), 1.0f, 600.0f);
      else tilt.speed = TILT_SPEED_DPS;
      if (tilt.raw_us > 0) {         // leaving calibration: continue from where the servo is
        tilt.at = constrain((TILT_INVERT ? -1 : 1) * (tilt.raw_us - TILT_CENTER_US) / TILT_US_PER_DEG,
                            TILT_MIN_DEG, TILT_MAX_DEG);
        tilt.raw_us = 0;
        tilt.write();
      }
      tilt.target = constrain(deg, TILT_MIN_DEG, TILT_MAX_DEG);
      sendTilt();
      break;
    }
    case 'U': {
      if (n != 2) { sendError("U needs us"); return; }
      tilt.raw_us = constrain(strtof(f[1], nullptr), TILT_RAW_MIN_US, TILT_RAW_MAX_US);
      tilt.write();
      sendTilt();
      break;
    }
    case 'B': {
      if (!BATT_SENSE_FITTED) { sendError("no battery sensor (BATT_SENSE_FITTED)"); return; }
      if (n == 1) { sendBatteryReport(); break; }
      if (n == 2 && !strcasecmp(f[1], "OFF")) { batt.cutoff = false; sendBatteryReport(); break; }
      if (n == 2 && !strcasecmp(f[1], "ON"))  { batt.cutoff = true;  sendBatteryReport(); break; }
      if (n == 3 && !strcasecmp(f[1], "CAL")) {
        float v = strtof(f[2], nullptr);
        if (v == 0) {
          batt.scale = BATT_DIVIDER;
        } else {
          if (batt.pinMv() < 500 || v < BATT_PRESENT_V || v > 30) { sendError("B CAL: no pack reading"); return; }
          float s2 = batt.scale * v / batt.volts;
          if (s2 < BATT_DIVIDER * 0.8f || s2 > BATT_DIVIDER * 1.2f) { sendError("B CAL: more than 20% off, check wiring"); return; }
          batt.scale = s2;
        }
        batt.saveScale();
        batt.primed = false;         // next sample starts the filter at the new scale
        sendBatteryReport();
        break;
      }
      sendError("B, B ON, B OFF or B CAL <volts>");
      return;
    }
    case 'Q': {
      if (n == 1) { sendImuStatus(); break; }
      if (n != 2) { sendError("Q needs ms"); return; }
      unsigned long t = strtoul(f[1], nullptr, 10);
      imu_ms = (t == 0) ? 0 : constrain(t, 10UL, 1000UL);
      sendImuStatus();
      break;
    }
    default:
      sendError("unknown command");
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (!line_overflow && line_len > 0) { line[line_len] = 0; handleLine(line); }
      else if (line_overflow) sendError("line too long");
      line_len = 0; line_overflow = false;
    } else if (line_len < sizeof(line) - 1) {
      line[line_len++] = c;
    } else {
      line_overflow = true;
    }
  }
}

// ---- main -------------------------------------------------------------------------------------
uint32_t next_control_us = 0, last_tel_ms = 0;

void setup() {
  motorPinsSafe();                                  // first: GPIO 12 low before anything else
  Serial.setRxBufferSize(512);
  Serial.setTxBufferSize(1024);                     // telemetry must never block the control loop
  Serial.begin(115200);
  setupPwm();
  tilt.begin();                                     // after the motors: its own channel and timer
  batt.begin();
  imu.begin();                                      // its own task on core 0; fine if no IMU is fitted
  for (int p : {L_ENC_A, L_ENC_B, R_ENC_A, R_ENC_B}) pinMode(p, INPUT);
  esp_log_level_set("gpio", ESP_LOG_NONE);          // PCNT tries pull-ups on input-only pins: harmless
  left.unit = makeEncoder(L_ENC_A, L_ENC_B);
  right.unit = makeEncoder(R_ENC_A, R_ENC_B);
  esp_log_level_set("gpio", ESP_LOG_ERROR);
  delay(200);
  sendInfo();
  next_control_us = micros();
}

void loop() {
  readSerial();

  if ((mode == SPEED || mode == OPEN) && millis() - last_cmd_ms > watchdog_ms) stopAll(TRIPPED);

  uint32_t now = micros();
  if ((int32_t)(now - next_control_us) >= 0) {
    next_control_us += CONTROL_US;
    if ((int32_t)(now - next_control_us) > (int32_t)CONTROL_US) next_control_us = now + CONTROL_US;  // fell behind
    left.measure(); right.measure();
    if (mode == SPEED) { left.control(CONTROL_US / 1e6f); right.control(CONTROL_US / 1e6f); }
    tilt.update(CONTROL_US / 1e6f);
    if (batt.update(millis())) {
      if (batt.state == 'L') sendError("battery low, recharge soon");
      if (batt.state == 'C') sendError(batt.cutoff ? "battery critical, motors stopped" : "battery critical");
    }
    if (mode == LOWBATT && (batt.state != 'C' || !batt.cutoff)) mode = IDLE;
    else if (mode != LOWBATT && batt.state == 'C' && batt.cutoff) stopAll(LOWBATT);
  }

  if (telemetry_ms && millis() - last_tel_ms >= telemetry_ms) {
    last_tel_ms += telemetry_ms;
    if (millis() - last_tel_ms > telemetry_ms) last_tel_ms = millis();
    sendTelemetry();
  }

  static uint32_t last_imu_ms = 0, last_imu_seq = 0;
  if (telemetry_ms && imu_ms && imu.state == 'K' && millis() - last_imu_ms >= imu_ms) {
    last_imu_ms = millis();
    ImuSample q = imu.latest();
    if (q.seq != last_imu_seq) { last_imu_seq = q.seq; sendImu(q); }
  }
  if (imu.announce) {
    imu.announce = false;
    if (imu.state == 'L') sendError("imu lost, looking for it again");
    else sendImuStatus();
  }

  static uint32_t last_batt_ms = 0;
  if (BATT_SENSE_FITTED && telemetry_ms && millis() - last_batt_ms >= 1000) {
    last_batt_ms = millis();
    sendBatteryLine();
  }
}
