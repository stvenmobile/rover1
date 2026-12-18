/*
  eye_test - test sketch for rover1's eyes: DIYMall Jewel X7 rings (7 x WS2812 RGB each).
  Runs on any ESP32, ESP32-S3 or ESP32-C3. Cycles through colors and animations and prints each step.

  Wiring (power off while connecting):
      ring 5V / VCC  -> 5 V
      ring GND       -> ESP32 GND (must be shared, also with a separate 5 V supply)
      ring IN / DIN  -> ~330 ohm resistor -> DATA_PIN (default GPIO 4)
      second ring    -> its 5V and GND as above, its IN to the first ring's OUT (no resistor needed)
  One ring alone works with the same settings; the data for the missing ring goes nowhere.

  On the Maker-ESP32-Pro, use servo header JP19 (GPIO 25, +5 V, GND) and send: p 25

  Serial monitor: 115200 baud, commands end with Enter:
      p <gpio>    data pin             n <count>   number of LEDs (7 per ring)
      b <1-255>   brightness           s           skip to the next step
      h           help and settings

  Version 1.0.0 - 2026-12-18
*/
#include <Adafruit_NeoPixel.h>

#ifndef DATA_PIN
#define DATA_PIN 4
#endif
#ifndef LED_COUNT
#define LED_COUNT 14      // two chained rings
#endif
#ifndef BRIGHTNESS
#define BRIGHTNESS 40     // of 255. Keep it low on USB power: 14 LEDs at full white can draw about 0.8 A
#endif

const int LEDS_PER_RING = 7;   // LED 0 is the centre, 1-6 the outside
const int MAX_LEDS = 64;

int dataPin = DATA_PIN;
int ledCount = LED_COUNT;
int brightness = BRIGHTNESS;
Adafruit_NeoPixel strip(LED_COUNT, DATA_PIN, NEO_GRB + NEO_KHZ800);

enum Kind { SOLID, EACH_LED, EACH_RING, SPIN, BREATHE, RAINBOW, BLINK };
struct Step {
  const char *name;
  Kind kind;
  uint32_t color;
  uint32_t ms;
};

const Step STEPS[] = {
  {"all RED",                               SOLID,     0xFF0000, 1500},
  {"all GREEN",                             SOLID,     0x00FF00, 1500},
  {"all BLUE",                              SOLID,     0x0000FF, 1500},
  {"all WHITE",                             SOLID,     0xFFFFFF, 1500},
  {"one LED at a time, in data order",      EACH_LED,  0xFFFFFF, 0},      // 0 = 300 ms per LED
  {"one ring at a time, ring 1 first",      EACH_RING, 0xFF8000, 0},      // 0 = 1 s per ring
  {"spin, cyan",                            SPIN,      0x00FFFF, 4000},
  {"breathe, purple",                       BREATHE,   0x8000FF, 6000},
  {"rainbow",                               RAINBOW,   0,        6000},
  {"eyes: white, blinking",                 BLINK,     0xFFFFFF, 6000},
};
const int STEP_COUNT = sizeof(STEPS) / sizeof(STEPS[0]);

int stepIndex = -1;
uint32_t stepStart = 0;
uint32_t lastFrame = 0;
int lastItem = -1;       // last LED / ring printed by the one-at-a-time steps
char line[24];
int lineLen = 0;

int ringCount() { return (ledCount + LEDS_PER_RING - 1) / LEDS_PER_RING; }

uint32_t scaled(uint32_t c, float k) {
  return strip.Color(((c >> 16) & 0xFF) * k, ((c >> 8) & 0xFF) * k, (c & 0xFF) * k);
}

uint32_t stepLength(const Step &s) {
  if (s.kind == EACH_LED) return 300UL * ledCount;
  if (s.kind == EACH_RING) return 1000UL * ringCount();
  return s.ms;
}

void nextStep() {
  stepIndex = (stepIndex + 1) % STEP_COUNT;
  stepStart = millis();
  lastItem = -1;
  if (stepIndex == 0) {
    Serial.printf("\n--- GPIO %d, %d LEDs, brightness %d (h = help) ---\n", dataPin, ledCount, brightness);
  }
  Serial.printf("[%d/%d] %s\n", stepIndex + 1, STEP_COUNT, STEPS[stepIndex].name);
}

void drawFrame(const Step &s, uint32_t t) {
  strip.clear();
  switch (s.kind) {
    case SOLID:
      strip.fill(s.color);
      break;

    case EACH_LED: {
      int i = min((int)(t / 300), ledCount - 1);
      strip.setPixelColor(i, s.color);
      if (i != lastItem) {
        Serial.printf("  ring %d, LED %d\n", i / LEDS_PER_RING + 1, i % LEDS_PER_RING);
        lastItem = i;
      }
      break;
    }

    case EACH_RING: {
      int r = min((int)(t / 1000), ringCount() - 1);
      for (int i = r * LEDS_PER_RING; i < (r + 1) * LEDS_PER_RING && i < ledCount; i++) {
        strip.setPixelColor(i, s.color);
      }
      if (r != lastItem) {
        Serial.printf("  ring %d\n", r + 1);
        lastItem = r;
      }
      break;
    }

    case SPIN: {   // a bright LED with a fading tail around the six outside LEDs
      int head = (t / 100) % 6;
      for (int i = 0; i < ledCount; i++) {
        int k = i % LEDS_PER_RING;
        if (k == 0) continue;
        int behind = (head - (k - 1) + 6) % 6;
        if (behind < 3) strip.setPixelColor(i, scaled(s.color, behind == 0 ? 1.0f : behind == 1 ? 0.35f : 0.1f));
      }
      break;
    }

    case BREATHE:
      strip.fill(scaled(s.color, 0.5f - 0.5f * cosf(t * 2.0f * PI / 3000.0f)));
      break;

    case RAINBOW:
      for (int i = 0; i < ledCount; i++) {
        uint16_t hue = t * 20 + (i % LEDS_PER_RING) * 65536UL / LEDS_PER_RING;
        strip.setPixelColor(i, strip.gamma32(strip.ColorHSV(hue)));
      }
      break;

    case BLINK:    // on, with a 150 ms blink every 2 s
      if (t % 2000 < 1850) strip.fill(s.color);
      break;
  }
  strip.show();
}

// Refuses pins that don't exist, can't be outputs, or carry the flash, PSRAM or serial port.
bool pinUsable(int pin) {
  if (pin < 0 || pin >= GPIO_NUM_MAX || !GPIO_IS_VALID_OUTPUT_GPIO(pin)) return false;
#if CONFIG_IDF_TARGET_ESP32
  if ((pin >= 6 && pin <= 11) || pin == 1 || pin == 3) return false;
#elif CONFIG_IDF_TARGET_ESP32S3
  if ((pin >= 26 && pin <= 37) || pin == 43 || pin == 44 || pin == 19 || pin == 20) return false;
#elif CONFIG_IDF_TARGET_ESP32C3
  if (pin >= 11 && pin <= 21) return false;
#endif
  return true;
}

void printHelp() {
  Serial.println("\nCommands (end with Enter):");
  Serial.println("  p <gpio>   data pin        n <count>  number of LEDs (7 per ring)");
  Serial.println("  b <1-255>  brightness      s          next step        h  help");
  Serial.printf("Now: GPIO %d, %d LEDs, brightness %d, chip %s\n", dataPin, ledCount, brightness, ESP.getChipModel());
}

void runCommand(char *cmd) {
  char c = tolower(cmd[0]);
  char *end;
  long v = strtol(cmd + 1, &end, 10);
  bool hasValue = end != cmd + 1;

  if (c == 's') {
    nextStep();
  } else if (c == 'h' || c == '?') {
    printHelp();
  } else if (c == 'p' && hasValue && pinUsable(v)) {
    strip.clear();
    strip.show();            // leave the LEDs on the old pin dark
    dataPin = v;
    strip.setPin(dataPin);
    stepIndex = -1;
    nextStep();
  } else if (c == 'n' && hasValue && v >= 1 && v <= MAX_LEDS) {
    strip.clear();
    strip.show();
    ledCount = v;
    strip.updateLength(ledCount);
    stepIndex = -1;
    nextStep();
  } else if (c == 'b' && hasValue && v >= 1 && v <= 255) {
    brightness = v;
    strip.setBrightness(brightness);
    Serial.printf("brightness %d\n", brightness);
  } else {
    Serial.printf("Not understood, or a value that can't be used here: \"%s\"\n", cmd);
    printHelp();
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      line[lineLen] = 0;
      if (lineLen) runCommand(line);
      lineLen = 0;
    } else if (lineLen < (int)sizeof(line) - 1) {
      line[lineLen++] = c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\neye_test 1.0.0 - WS2812 eye rings");
  strip.begin();
  strip.setBrightness(brightness);
  strip.show();
  printHelp();
  nextStep();
}

void loop() {
  readSerial();
  if (millis() - stepStart >= stepLength(STEPS[stepIndex])) nextStep();
  if (millis() - lastFrame >= 20) {
    lastFrame = millis();
    drawFrame(STEPS[stepIndex], millis() - stepStart);
  }
}
