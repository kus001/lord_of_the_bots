// SIEGEBOT Bluetooth gamepad drive, LoR Core V3 (ESP32).
// Board package: "esp32_bluepad32" 4.1.0 by Ricardo Quesada (Arduino-ESP32 2.0.17 inside).
// Board: Tools > Board > esp32_bluepad32 > ESP32 Dev Module.
// Same pin map, motor slots, mixing and polarity switch as SIEGEBOT_WiFi_Core V8.
// IMPORTANT: speed-motor ports ONLY. Disconnect any position servos first.
// Test with wheels off the ground. NOT compiled or hardware tested by its author.
#include <Arduino.h>
#include <Bluepad32.h>

// ---------------- Settings you may change ----------------
// Steering layout: false = left stick does both (like the V8 on-screen joystick),
//                  true  = left stick Y throttle, right stick X steering ("split arcade").
constexpr bool SPLIT_ARCADE = false;
// Match V8 defaults (both "Invert" boxes ticked). Flip one if that direction is backwards.
constexpr bool INVERT_THROTTLE = true;
constexpr bool INVERT_STEERING = true;
constexpr int START_CAP = 30;      // Max output % at boot (D-pad up/down changes it, 10..100).
constexpr int BOOST_CAP = 100;     // Triangle / Y (top face button): boost mode max output %.
constexpr int SLOW_CAP = 40;       // Cross / A (bottom face button): slow (precision) mode max output %.
constexpr int DEADZONE = 7;        // Stick deadzone in %.
// Flipper / weapon output. 0 = none fitted (flipper steps do nothing).
// Otherwise a motor-port slot 7..12 (pins 13,15,2,4,22,21). The value is sent like a drive
// motor: -100..100 -> 1000..2000 us, so it works for a speed controller OR a position servo.
// Servo: set REST and FIRE to the two end positions (e.g. -100 and 100). Speed controller: REST 0.
constexpr uint8_t FLIPPER_SLOT = 7;   // placeholder: motor port 7 (pin 13). Change when the real flipper is wired.
constexpr int FLIPPER_REST = 0;
constexpr int FLIPPER_FIRE = 100;
// Optional extra watchdog: stop if no new controller report for this long (ms).
// 0 = off. Only enable for controllers that stream reports constantly (e.g. PS4/PS5);
// Xbox pads only send when something changes, so they would trip it while cruising.
constexpr uint32_t INPUT_TIMEOUT_MS = 0;
// Set true, upload, boot once, then set back to false: makes the robot forget all paired pads.
constexpr bool FORGET_PAIRED_PADS_ON_BOOT = false;
// ----------------------------------------------------------

constexpr uint8_t USER_SW = 36;
constexpr uint8_t IO_PINS[] = {0,32,25,26,27,14,12,13,15,2,4,22,21};
// Left front to rear: 1, 2, 3. Right side: 4, 5, 6. Slots 7-12 untouched.
constexpr uint8_t RIGHT_SLOTS[] = {4,5,6};
constexpr uint8_t LEFT_SLOTS[] = {1,2,3};
constexpr uint8_t PWM_BITS = 16;
constexpr uint32_t PWM_MAX = (1UL<<PWM_BITS)-1;

ControllerPtr driver = nullptr;     // Only one controller may drive.
bool attached[13] = {};
int8_t channelOf[13];
bool hardwareOK = true, armed = false;
enum Mode { NORMAL, SLOW, BOOST };
Mode mode = NORMAL;
int polarity = 1, cap = START_CAP, lastLeft = 0, lastRight = 0;
uint32_t lastReport = 0;
uint16_t prevMisc = 0, prevButtons = 0; uint8_t prevDpad = 0;
int activeCap() { return mode == BOOST ? BOOST_CAP : mode == SLOW ? SLOW_CAP : cap; }

void writeSlot(uint8_t slot, int speed) {
  if (slot < 1 || slot > 12 || !attached[slot]) return;
  int us = 1500 + 5*constrain(speed, -100, 100);
  uint32_t duty = ((uint32_t)us*PWM_MAX + 10000)/20000;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(IO_PINS[slot], duty);
#else
  ledcWrite(channelOf[slot], duty);
#endif
}
void drive(int l, int r) {
  for (uint8_t s : RIGHT_SLOTS) writeSlot(s, r);
  for (uint8_t s : LEFT_SLOTS) writeSlot(s, l);
  lastLeft = l; lastRight = r;
}
// ---------- Timed routines (no sensors: tune the ms values on your own robot) ----------
// Each step holds for ms: fwd/turn in % (stick-up = +), fire = flipper fired.
struct Step { int8_t fwd; int8_t turn; bool fire; uint16_t ms; };
const Step R1[] = {   // PLATFORM CAPTURE: drive onto platform, sit 3.5 s (capture needs 3.0 s), back off
  { 60, 0, false, 700 }, { 0, 0, false, 3500 }, { -40, 0, false, 400 } };
const Step R2[] = {   // TILE FLIP: approach, fire flipper, reset it, back away
  { 50, 0, false, 600 }, { 0, 0, true, 500 }, { 0, 0, false, 300 }, { -50, 0, false, 500 } };
const Step R3[] = {   // ENDGAME PARK: drive onto a platform and stay (occupancy is read at time 0)
  { 60, 0, false, 900 } };
struct Routine { const char* name; const Step* steps; uint8_t count; };
const Routine ROUTINES[] = {
  { "PLATFORM CAPTURE", R1, sizeof(R1)/sizeof(R1[0]) },
  { "TILE FLIP",        R2, sizeof(R2)/sizeof(R2[0]) },
  { "ENDGAME PARK",     R3, sizeof(R3)/sizeof(R3[0]) } };
constexpr uint8_t NUM_ROUTINES = sizeof(ROUTINES)/sizeof(ROUTINES[0]);
uint8_t selected = 0; bool routineRunning = false; uint8_t stepIdx = 0; uint32_t stepStart = 0;
void setFlipper(bool fire) { if (FLIPPER_SLOT) writeSlot(FLIPPER_SLOT, fire ? FLIPPER_FIRE : FLIPPER_REST); }
void cancelRoutine(const char* why) {
  if (routineRunning) Serial.printf("Routine cancelled: %s\n", why);
  routineRunning = false; setFlipper(false);
}
void showState() {
  if (!driver) return;
  if (!armed) driver->setColorLED(255, 0, 0);          // red    = disarmed
  else if (mode == BOOST) driver->setColorLED(255, 0, 255); // purple = boost
  else if (mode == SLOW) driver->setColorLED(0, 0, 255);    // blue   = slow
  else driver->setColorLED(0, 255, 0);                  // green  = normal
  driver->setPlayerLEDs(armed ? ((1 << (selected + 1)) - 1) : 0x01);  // armed: LEDs = routine number
}
void disarm(const char* why) {
  drive(0, 0); cancelRoutine(why);
  if (armed) Serial.printf("DISARMED: %s\n", why);
  armed = false;
  showState();
}
void attachSlot(uint8_t s) {
  static uint8_t nextChannel = 0;
  if (s < 1 || s > 12 || attached[s]) { hardwareOK = false; return; }
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  attached[s] = ledcAttach(IO_PINS[s], 50, PWM_BITS);
#else
  channelOf[s] = nextChannel++;
  attached[s] = ledcSetup(channelOf[s], 50, PWM_BITS) != 0;
  if (attached[s]) ledcAttachPin(IO_PINS[s], channelOf[s]);
#endif
  if (!attached[s]) { hardwareOK = false; Serial.printf("PWM attach failed slot %u\n", s); }
  else writeSlot(s, 0);
}
bool attachFlipper() {
  if (!FLIPPER_SLOT) return true;
  attachSlot(FLIPPER_SLOT);
  setFlipper(false);
  return attached[FLIPPER_SLOT];
}

void onConnected(ControllerPtr ctl) {
  if (driver) {                       // Someone else already drives: refuse extra pads.
    Serial.println("Extra controller refused");
    ctl->disconnect();
    return;
  }
  driver = ctl; armed = false; drive(0, 0);
  prevMisc = 0; prevButtons = 0; prevDpad = 0; mode = NORMAL; lastReport = millis();
  BP32.enableNewBluetoothConnections(false);   // Nobody else can pair while connected.
  Serial.printf("Controller connected: %s\n", ctl->getModelName().c_str());
  showState();
}
void onDisconnected(ControllerPtr ctl) {
  if (ctl != driver) return;
  drive(0, 0); armed = false; driver = nullptr;   // FAILSAFE: motors neutral at once.
  Serial.println("Controller DISCONNECTED -> motors stopped");
  BP32.enableNewBluetoothConnections(true);
}

int stickPercent(int32_t raw) {         // Bluepad32 axes are about -512..511.
  int v = constrain((int)(raw*100/512), -100, 100);
  if (abs(v) <= DEADZONE) return 0;
  return (v > 0 ? 1 : -1) * (abs(v) - DEADZONE) * 100 / (100 - DEADZONE);
}

void handleController() {
  ControllerPtr c = driver;
  if (!c->isConnected() || !c->isGamepad()) { disarm("controller lost"); return; }
  if (c->hasData()) lastReport = millis();
  if (INPUT_TIMEOUT_MS && (uint32_t)(millis()-lastReport) > INPUT_TIMEOUT_MS) { disarm("no reports"); return; }

  int fwd = -stickPercent(c->axisY());   // Stick up = positive.
  int turn = stickPercent(SPLIT_ARCADE ? c->axisRX() : c->axisX());
  int f = INVERT_THROTTLE ? -fwd : fwd;
  int t = INVERT_STEERING ? -turn : turn;

  uint16_t misc = c->miscButtons(); uint8_t dpad = c->dpad();
  uint16_t pressed = misc & ~prevMisc; uint8_t dpadPressed = dpad & ~prevDpad;
  uint16_t buttons = c->buttons(); uint16_t btnPressed = buttons & ~prevButtons;
  prevMisc = misc; prevDpad = dpad; prevButtons = buttons;

  // Triangle/Y toggles BOOST, Cross/A toggles SLOW. Pressing the active one again -> NORMAL.
  if (btnPressed & (BUTTON_Y | BUTTON_A)) {
    Mode want = (btnPressed & BUTTON_Y) ? BOOST : SLOW;
    mode = (mode == want) ? NORMAL : want;
    Serial.printf("Mode %s (max %d%%)\n", mode == BOOST ? "BOOST" : mode == SLOW ? "SLOW" : "NORMAL", activeCap());
    if (mode == BOOST) c->playDualRumble(0, 150, 0xFF, 0xFF);
    else c->playDualRumble(0, 60, 0x40, 0x00);
    showState();
  }

  // D-pad sets the NORMAL-mode speed (also drops you back into NORMAL mode).
  if (dpadPressed & (DPAD_UP | DPAD_DOWN)) {
    cap = (dpadPressed & DPAD_UP) ? min(100, cap + 10) : max(10, cap - 10);
    mode = NORMAL; Serial.printf("Normal max output %d%%\n", cap);
    c->playDualRumble(0, 60, 0x40, 0x40); showState();
  }

  if (pressed & MISC_BUTTON_SELECT) disarm("Share/View/Select pressed");
  else if ((pressed & MISC_BUTTON_START) && !armed) {
    // Arm only with both sticks centred, like the Wi-Fi firmware's neutral deadman rule.
    if (!hardwareOK) Serial.println("Cannot arm: PWM error");
    else if (f == 0 && t == 0 && stickPercent(c->axisRX()) == 0 && stickPercent(c->axisX()) == 0) {
      armed = true; polarity = digitalRead(USER_SW) == HIGH ? 1 : -1; drive(0, 0);
      Serial.println("ARMED"); c->playDualRumble(0, 200, 0x80, 0x80); showState();
    } else Serial.println("Cannot arm: centre the sticks first");
  }
  if (!armed) { drive(0, 0); return; }

  // ---- Routines: D-pad left/right = pick, X = start/stop, B = fire flipper by hand ----
  bool stickActive = fwd != 0 || turn != 0 || stickPercent(c->axisRX()) != 0 || stickPercent(c->axisX()) != 0;
  if ((dpadPressed & (DPAD_LEFT | DPAD_RIGHT)) && !routineRunning) {
    selected = (dpadPressed & DPAD_RIGHT) ? (selected + 1) % NUM_ROUTINES : (selected + NUM_ROUTINES - 1) % NUM_ROUTINES;
    Serial.printf("Routine %d selected: %s\n", selected + 1, ROUTINES[selected].name);
    c->playDualRumble(0, 60, 0x40, 0x40); showState();
  }
  if (btnPressed & BUTTON_X) {
    if (routineRunning) cancelRoutine("X pressed");
    else if (!stickActive) {
      routineRunning = true; stepIdx = 0; stepStart = millis();
      Serial.printf("Routine started: %s\n", ROUTINES[selected].name);
    } else Serial.println("Centre the sticks to start a routine");
  }
  if (routineRunning && stickActive) cancelRoutine("stick moved");   // driver always wins

  int useCap = activeCap(); bool fire = (buttons & BUTTON_B) != 0;
  if (routineRunning) {
    const Routine& rt = ROUTINES[selected];
    if ((uint32_t)(millis() - stepStart) >= rt.steps[stepIdx].ms) {
      if (++stepIdx >= rt.count) { routineRunning = false; Serial.println("Routine finished"); }
      else stepStart = millis();
    }
    if (routineRunning) {
      const Step& st = rt.steps[stepIdx];
      fwd = st.fwd; turn = st.turn; fire = st.fire; useCap = 100;   // step percentages are used as-is
    } else { fwd = 0; turn = 0; fire = false; }
  }
  setFlipper(fire);
  f = INVERT_THROTTLE ? -fwd : fwd;
  t = INVERT_STEERING ? -turn : turn;

  int l = f + t, r = f - t, peak = max(100, max(abs(l), abs(r)));
  drive((l*useCap/peak)*polarity, -(r*useCap/peak)*polarity);
}

void setup() {
  Serial.begin(115200); pinMode(USER_SW, INPUT);
  for (uint8_t s : RIGHT_SLOTS) attachSlot(s);
  for (uint8_t s : LEFT_SLOTS) attachSlot(s);
  drive(0, 0);
  if (!attachFlipper()) Serial.println("Flipper attach failed");
  BP32.setup(&onConnected, &onDisconnected);
  if (FORGET_PAIRED_PADS_ON_BOOT) BP32.forgetBluetoothKeys();
  BP32.enableVirtualDevice(false);   // Don't treat the DS4 touchpad as a mouse.
  BP32.enableNewBluetoothConnections(true);
  const uint8_t* a = BP32.localBdAddress();
  Serial.printf("SIEGEBOT BT | PWM=%s | BT addr %02X:%02X:%02X:%02X:%02X:%02X | waiting for controller\n",
                hardwareOK ? "OK" : "ERROR", a[0], a[1], a[2], a[3], a[4], a[5]);
}

void loop() {
  BP32.update();
  int currentPolarity = digitalRead(USER_SW) == HIGH ? 1 : -1;
  if (armed && currentPolarity != polarity) disarm("polarity switch changed");
  if (driver) handleController(); else if (armed || lastLeft || lastRight) disarm("no controller");

  static uint32_t lastLog = 0;
  if ((uint32_t)(millis()-lastLog) >= 1000) {
    lastLog = millis();
    Serial.printf("pad=%d armed=%d mode=%d cap=%d left=%d right=%d\n", driver != nullptr, armed, (int)mode, activeCap(), lastLeft, lastRight);
  }
  delay(2);
}