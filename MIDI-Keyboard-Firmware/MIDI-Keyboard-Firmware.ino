// =============================================================================
// Capacitive-touch USB MIDI keyboard  -  Seeed XIAO ESP32-S3
//
// ARDUINO IDE SETUP (Tools menu):
//   Board:            "XIAO_ESP32S3"   (esp32 core by Espressif, version 3.x)
//   USB Mode:         "USB-OTG (TinyUSB)"      <-- required for USB MIDI
//   USB CDC On Boot:  "Enabled"                (keeps Serial Monitor working)
//   Library needed:   "Adafruit NeoPixel"  (Library Manager)
//
// If upload can't find the port after the first flash: hold BOOT, tap RESET
// (or plug in USB while holding BOOT), then upload again.
//
// CONTROLS
//   TOUCH1-7   -> 7 notes of a C major scale
//   Slider 1   -> MIDI volume (CC7)
//   Slider 2   -> LED brightness
//   Button     -> short press: next LED combination (binary count 000..111)
//                 long press:  octave up (wraps)
//
// Serial Monitor (115200): 'd' toggles raw touch debug, 'r' recalibrates.
// =============================================================================

#include <Arduino.h>
#include <USB.h>
#include <USBMIDI.h>
#include <Adafruit_NeoPixel.h>
#include <soc/soc.h>
#include <soc/gpio_reg.h>

// ----------------------------- Pin map (GPIO numbers) ------------------------
// XIAO ESP32-S3: D0..D5 = GPIO1..6, D6 = GPIO43, D7 = GPIO44,
//                D8 = GPIO7, D9 = GPIO8, D10 = GPIO9
const uint8_t NUM_KEYS = 7;
const uint8_t TOUCH_PINS[NUM_KEYS] = { 1, 2, 3, 4, 5, 6, 43 };
//                                     T1 T2 T3 T4 T5 T6 T7
// NOTE: GPIO43 (TOUCH7) is not a hardware touch pin (only GPIO1-14 are), so a
// software RC-charge-time fallback is used for it. If you can still change the
// PCB, swap the SWITCH and TOUCH7 nets so TOUCH7 lands on D10 (GPIO9) and the
// button on D6 (GPIO43), then set TOUCH_PINS[6] = 9 and PIN_SWITCH = 43.

#define PIN_SLIDE1   8    // D9  -> volume
#define PIN_SLIDE2   7    // D8  -> LED brightness
#define PIN_SWITCH   9    // D10 -> button to GND (internal pull-up)
#define PIN_LED      44   // D7  -> SK6812 data
#define NUM_LEDS     3

// ----------------------------- MIDI settings ---------------------------------
#define MIDI_CHANNEL     1
#define VOLUME_CC        7      // 7 = channel volume
#define NOTE_VELOCITY    100
#define SLIDE_INVERT     false  // set true if the sliders feel backwards
#define DEFAULT_OCTAVE   4      // C4 = MIDI note 60
#define MIN_OCTAVE       1
#define MAX_OCTAVE       6
#define LONG_PRESS_MS    600

const int8_t SCALE[NUM_KEYS] = { 0, 2, 4, 5, 7, 9, 11 };  // C major

// ----------------------------- Touch tuning ----------------------------------
// Thresholds are in permille above the tracked untouched baseline.
// Use the 'd' serial command to see raw values and tune these.
#define TOUCH_ON_PERMILLE    40
#define TOUCH_OFF_PERMILLE   20
#define SOFT_ON_PERMILLE     80     // software pad (GPIO43)
#define SOFT_OFF_PERMILLE    40
#define SOFT_SAMPLES         24
#define BASELINE_SHIFT       6      // baseline drift rate (higher = slower)
#define DEBOUNCE_SAMPLES     2

// ----------------------------- LED settings ----------------------------------
#define LED_IDLE_HUE         43000  // 0..65535 (about blue) for the resting colour

USBMIDI MIDI;
Adafruit_NeoPixel leds(NUM_LEDS, PIN_LED, NEO_GRB + NEO_KHZ800);

int8_t  octave = DEFAULT_OCTAVE;
bool    debugTouch = false;

// LED combination, read as a binary number: bit pattern (D1, D2, D3)
// e.g. 0b001 = only D3 on, 0b010 = only D2 on, 0b011 = D2 and D3 on.
uint8_t ledMask = 0b111;    // start with all three on

// ----------------------------- Touch sensing ---------------------------------
struct Pad {
  uint32_t base;
  bool     down;
  uint8_t  count;
  int16_t  note;
  uint32_t raw;
};
Pad pads[NUM_KEYS];

inline bool isHwTouchPin(uint8_t pin) { return pin >= 1 && pin <= 14; }

inline int fastRead(uint8_t pin) {
  return pin < 32 ? (REG_READ(GPIO_IN_REG) >> pin) & 1
                  : (REG_READ(GPIO_IN1_REG) >> (pin - 32)) & 1;
}

// Software capacitive sensing for pins with no touch peripheral: discharge the
// pad, then time how long the internal pull-up takes to charge it back to HIGH.
// Returns CPU cycles; higher = touched (same direction as touchRead on the S3).
uint32_t softTouchRead(uint8_t pin) {
  uint32_t total = 0;
  const uint32_t timeout = 400000;
  for (int i = 0; i < SOFT_SAMPLES; i++) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
    delayMicroseconds(10);
    noInterrupts();
    pinMode(pin, INPUT_PULLUP);
    uint32_t t0 = ESP.getCycleCount();
    while (!fastRead(pin)) {
      if (ESP.getCycleCount() - t0 > timeout) break;
    }
    total += ESP.getCycleCount() - t0;
    interrupts();
  }
  return total;
}

uint32_t readPad(uint8_t i) {
  uint8_t pin = TOUCH_PINS[i];
  return isHwTouchPin(pin) ? touchRead(pin) : softTouchRead(pin);
}

void calibrate() {
  for (uint8_t i = 0; i < NUM_KEYS; i++) {
    uint64_t sum = 0;
    const int n = 32;
    for (int s = 0; s < n; s++) { sum += readPad(i); delay(4); }
    pads[i].base  = sum / n;
    pads[i].down  = false;
    pads[i].count = 0;
    pads[i].note  = -1;
  }
}

// ----------------------------- Sliders ---------------------------------------
struct Slider { uint8_t pin; float ema; int lastSent; };
Slider slide1 = { PIN_SLIDE1, 0, -1 };   // volume
Slider slide2 = { PIN_SLIDE2, 0, -1 };   // LED brightness

int readSlider(Slider &s) {              // returns 0..127
  s.ema += (analogRead(s.pin) - s.ema) * 0.2f;
  int v = (int)(s.ema * 127.0f / 4095.0f + 0.5f);
  v = constrain(v, 0, 127);
  return SLIDE_INVERT ? 127 - v : v;
}

int ledLevel = 127;                      // 0..127 from slider 2

void handleSliders() {
  // Slider 1 -> volume CC
  int vol = readSlider(slide1);
  bool changed = abs(vol - slide1.lastSent) >= 2 ||
                 (vol != slide1.lastSent && (vol == 0 || vol == 127));
  if (changed) {
    slide1.lastSent = vol;
    MIDI.controlChange(VOLUME_CC, vol, MIDI_CHANNEL);
  }

  // Slider 2 -> LED brightness (local only, no MIDI)
  ledLevel = readSlider(slide2);
}

// ----------------------------- LEDs ------------------------------------------
float    glow = 0;        // 0..1 flash amount
uint16_t glowHue = 0;

// LED index 0 = D1 ... 2 = D3.  D1 is the most significant bit of ledMask.
inline bool ledEnabled(uint8_t i) { return ledMask & (1 << (NUM_LEDS - 1 - i)); }

void updateLeds() {
  float br = ledLevel / 127.0f;
  float v  = br * 255.0f * (0.25f + 0.75f * glow);
  uint8_t val = (uint8_t)constrain((int)v, 0, 255);
  uint16_t hue = (glow > 0.02f) ? glowHue : LED_IDLE_HUE;

  for (uint8_t i = 0; i < NUM_LEDS; i++) {
    if (ledEnabled(i)) leds.setPixelColor(i, leds.gamma32(leds.ColorHSV(hue, 255, val)));
    else               leds.setPixelColor(i, 0);
  }
  leds.show();
}

// ----------------------------- Keys -> MIDI ----------------------------------
void keyDown(uint8_t i) {
  int note = constrain((octave + 1) * 12 + SCALE[i], 0, 127);
  pads[i].note = note;
  MIDI.noteOn(note, NOTE_VELOCITY, MIDI_CHANNEL);
  glow = 1.0f;
  glowHue = (uint16_t)(i * (65536UL / NUM_KEYS));
}

void keyUp(uint8_t i) {
  if (pads[i].note >= 0) {
    MIDI.noteOff(pads[i].note, 0, MIDI_CHANNEL);
    pads[i].note = -1;
  }
}

void allNotesOff() {
  for (uint8_t i = 0; i < NUM_KEYS; i++) keyUp(i);
}

void scanKeys() {
  for (uint8_t i = 0; i < NUM_KEYS; i++) {
    Pad &p = pads[i];
    bool soft = !isHwTouchPin(TOUCH_PINS[i]);
    p.raw = readPad(i);

    uint32_t onT  = p.base + (uint64_t)p.base * (soft ? SOFT_ON_PERMILLE  : TOUCH_ON_PERMILLE)  / 1000;
    uint32_t offT = p.base + (uint64_t)p.base * (soft ? SOFT_OFF_PERMILLE : TOUCH_OFF_PERMILLE) / 1000;

    bool want = p.down ? (p.raw > offT) : (p.raw > onT);

    if (want != p.down) {
      if (++p.count >= DEBOUNCE_SAMPLES) {
        p.down = want;
        p.count = 0;
        if (p.down) keyDown(i); else keyUp(i);
      }
    } else {
      p.count = 0;
      if (!p.down) {   // slowly track baseline drift while untouched
        int32_t d = (int32_t)p.raw - (int32_t)p.base;
        p.base += d / (1 << BASELINE_SHIFT);
      }
    }
  }
}

// ----------------------------- Button ----------------------------------------
void printMask() {
  Serial.printf("LEDs (D1,D2,D3) = (%d,%d,%d)\n",
                (ledMask >> 2) & 1, (ledMask >> 1) & 1, ledMask & 1);
}

void handleButton() {
  static bool     last = HIGH, stable = HIGH, longDone = false;
  static uint32_t lastChange = 0, pressedAt = 0;

  bool r = digitalRead(PIN_SWITCH);
  uint32_t now = millis();
  if (r != last) { last = r; lastChange = now; }

  if ((now - lastChange) > 25 && r != stable) {
    stable = r;
    if (stable == LOW) {                       // pressed
      pressedAt = now;
      longDone = false;
    } else if (!longDone) {                    // short press released
      ledMask = (ledMask + 1) & 0b111;         // 000,001,010,011,...,111,000...
      printMask();
    }
  }

  if (stable == LOW && !longDone && (now - pressedAt) > LONG_PRESS_MS) {
    longDone = true;                           // long press: octave up
    allNotesOff();
    octave = (octave >= MAX_OCTAVE) ? MIN_OCTAVE : octave + 1;
    Serial.printf("Octave: %d\n", octave);
  }
}

// ----------------------------- Serial debug ----------------------------------
void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'd') { debugTouch = !debugTouch; Serial.println(debugTouch ? "debug on" : "debug off"); }
    if (c == 'r') { allNotesOff(); calibrate(); Serial.println("recalibrated"); }
  }
  static uint32_t lastPrint = 0;
  if (debugTouch && millis() - lastPrint > 100) {
    lastPrint = millis();
    for (uint8_t i = 0; i < NUM_KEYS; i++)
      Serial.printf("T%u raw=%lu base=%lu %s | ", i + 1,
                    (unsigned long)pads[i].raw, (unsigned long)pads[i].base,
                    pads[i].down ? "DOWN" : "up");
    Serial.printf("vol=%d ledLevel=%d\n", slide1.lastSent, ledLevel);
  }
}

// ----------------------------- Arduino entry points --------------------------
void setup() {
  Serial.begin(115200);

  USB.productName("Touch MIDI Keyboard");
  USB.manufacturerName("Raghav Singhal");
  MIDI.begin();
  USB.begin();

  pinMode(PIN_SWITCH, INPUT_PULLUP);
  analogReadResolution(12);

  leds.begin();
  leds.clear();
  leds.show();

  delay(300);        // let pads settle - don't touch the keys during boot
  calibrate();

  slide1.ema = analogRead(PIN_SLIDE1);
  slide2.ema = analogRead(PIN_SLIDE2);
}

void loop() {
  static uint32_t lastLed = 0;

  scanKeys();
  handleSliders();
  handleButton();
  handleSerial();

  uint32_t now = millis();
  if (now - lastLed >= 15) {
    lastLed = now;
    bool anyDown = false;
    for (uint8_t i = 0; i < NUM_KEYS; i++) anyDown |= pads[i].down;
    if (!anyDown) glow *= 0.90f;
    updateLeds();
  }
  delay(2);
}