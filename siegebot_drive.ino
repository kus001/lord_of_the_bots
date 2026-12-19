// SIEGEBOT driving sketch (clean version), LoR Core V3 (ESP32) + Bluetooth gamepad.
// Board: Tools > Board > esp32_bluepad32 > ESP32 Dev Module.
//
// CONTROLS (Xbox names; PlayStation: RT/LT = R2/L2, RB/LB = R1/L1)
//   Start ........ arm (sticks must be centred)       Share/View/Select ... disarm
//   Left stick ... forward / backward                 Right stick ......... turn
//   RT ........... V flipper OPEN                      RB .................. V flipper CLOSE
//   LT / LB ...... flat plate open / close (OFF while PLATE_LOCKED_CLOSED = true)
//   Y ............ boost on/off   A ... slow on/off    D-pad up/down ....... speed limit
//
// The servos and motors are powered by the BATTERY (V+). On USB alone they get NO power and will not move.
// The Serial Monitor (115200) prints the battery voltage every second.
#include <Arduino.h>
#include <Bluepad32.h>

// ======================= SETTINGS =======================
// --- Servo ports (the number printed on the board, 7..11). Left first, then right, looking from above. ---
constexpr uint8_t V_LEFT_PORT = 10,  V_RIGHT_PORT = 11;      // V flipper servos.  If you moved the right servo to port 7, write 7 here.
constexpr uint8_t PLATE_LEFT_PORT = 8, PLATE_RIGHT_PORT = 9; // flat plate servos
constexpr bool V_RIGHT_INVERTED = true;                      // the right servo is mounted as the mirror image
constexpr bool PLATE_RIGHT_INVERTED = true;
// Trim (degrees, + or -) added to ONE servo of a pair. Two servos on the same hinge must agree exactly, or they
// fight each other and jitter. If one side buzzes, nudge its trim 3-5 degrees at a time until the buzz stops.
constexpr int V_LEFT_TRIM_DEG = 0, V_RIGHT_TRIM_DEG = 0;
constexpr int PLATE_LEFT_TRIM_DEG = 0, PLATE_RIGHT_TRIM_DEG = 0;
// --- Angles in degrees (0..180). V: 0 = closed, 180 = open (down on the floor). Plate: 180 = closed, 0 = open. ---
constexpr int V_CLOSED_DEG = 0,  V_OPEN_DEG = 180,  V_START_DEG = 90;
// PLATE_CLOSED_DEG is 160, not 180: at 180 the flap hits its stop before the servo gets there, so the servo
// stalls and jitters. If the flap doesn't close fully, raise it 5 at a time; if it still buzzes when closed, lower it.
constexpr int PLATE_CLOSED_DEG = 160, PLATE_OPEN_DEG = 0, PLATE_START_DEG = 90;
// --- Speeds ---
constexpr int V_SPEED_PCT = 100;                // V flipper speed, 1..100 % (100 = as fast as the servo goes)
constexpr int PLATE_SPEED_PCT = 40;             // flat plate speed, 1..100 % (40 = under 1 s; slower makes the servos stutter while lifting the lid)
constexpr int WHEELS_WHILE_FLIPPING_PCT = 30;   // wheel limit while a flipper moves (protects against power dips); 0 = wheels stop
constexpr int START_CAP = 30;                   // wheel limit at power-up in % (D-pad up/down changes it)
constexpr int BOOST_CAP = 100, SLOW_CAP = 40;   // Y = boost, A = slow
// --- Stop the servos buzzing/jittering when they are not moving ---
// true = once the flipper has reached its position, its servo signal is switched off (pin held low), so the
// servo goes slack and can't jitter. It wakes up again on the next open/close command.
// Set false if the mechanism falls or springs back when the servo is slack.
constexpr bool PLATE_RELEASE_WHEN_IDLE = true;   // ports 8 + 9 (the back servos)
// true = the back flap pins (ports 8 + 9) are BLOCKED: they never get any signal (pins held low), the servos stay
// slack, and LT / LB do nothing. Close the flap by hand before power-up. Set false to use the flap again.
constexpr bool PLATE_LOCKED_CLOSED = true;
constexpr bool V_RELEASE_WHEN_IDLE = false;      // ports 10 + 11
// --- Sticks ---
constexpr bool INVERT_THROTTLE = true;          // forward/backward wrong way round? flip this
constexpr bool INVERT_STEERING = true;          // left/right wrong way round? flip this
constexpr int DEADZONE = 7;                     // stick dead zone in %
// ========================================================

// Port -> pin on the board (index = port number). Ports 1-3 left wheels, 4-6 right wheels.
constexpr uint8_t PORT_PIN[] = {0, 32, 25, 26, 27, 14, 12, 13, 15, 2, 4, 22, 21};
constexpr uint8_t LEFT_WHEELS[] = {1, 2, 3}, RIGHT_WHEELS[] = {4, 5, 6};
constexpr uint8_t USER_SW = 36, VIN_SENSE = 34;
constexpr uint8_t PWM_BITS = 16;
constexpr uint32_t PWM_MAX = (1UL << PWM_BITS) - 1;
constexpr int TRIGGER_ON = 600, TRIGGER_OFF = 300;     // RT / LT count as pressed above ON, released below OFF
constexpr uint32_t FLIPPER_SETTLE_MS = 400;
constexpr uint32_t WHEELS_STOPPED_MS = 120;
constexpr float FULL_SERVO_DPS = 600;                  // MG90S-class servo speed, only used to turn the % into degrees per second
#define PORT_OK(p) ((p) >= 7 && (p) <= 11)
static_assert(PORT_OK(V_LEFT_PORT) && PORT_OK(V_RIGHT_PORT) && PORT_OK(PLATE_LEFT_PORT) && PORT_OK(PLATE_RIGHT_PORT), "servo ports must be 7-11");

// ------------------------------------------------------------ PWM output
bool attached[13] = {};
int8_t channelOf[13];
bool pwmOK = true;
void attachPort(uint8_t p) {
  static uint8_t nextChannel = 0;
  if (attached[p]) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  attached[p] = ledcAttach(PORT_PIN[p], 50, PWM_BITS);
#else
  channelOf[p] = nextChannel++;
  attached[p] = ledcSetup(channelOf[p], 50, PWM_BITS) != 0;
  if (attached[p]) ledcAttachPin(PORT_PIN[p], channelOf[p]);
#endif
  if (!attached[p]) { pwmOK = false; Serial.printf("PWM attach failed on port %u\n", p); }
}
void pulseUs(uint8_t p, int us) {
  if (!attached[p]) return;
  uint32_t duty = ((uint32_t)us * PWM_MAX + 10000) / 20000;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PORT_PIN[p], duty);
#else
  ledcWrite(channelOf[p], duty);
#endif
}

// ------------------------------------------------------------ wheels
int polarity = 1, lastLeft = 0, lastRight = 0;
uint32_t lastWheelMs = 0;
void drive(int left, int right) {                       // -100..100, the sign convention of the wheel controllers
  left = constrain(left, -100, 100); right = constrain(right, -100, 100);
  for (uint8_t p : LEFT_WHEELS) pulseUs(p, 1500 + 5 * left);
  for (uint8_t p : RIGHT_WHEELS) pulseUs(p, 1500 + 5 * right);
  lastLeft = left; lastRight = right;
  if (left || right) lastWheelMs = millis();
}

// ------------------------------------------------------------ flippers (two servos each, one angle)
void servoWrite(uint8_t port, float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  pulseUs(port, 500 + (int)lroundf(deg * 2000.0f / 180.0f));      // 0..180 degrees = 500..2500 us
}
// All functions live INSIDE the struct on purpose: the Arduino IDE's auto-prototypes break on functions that take a struct.
struct Flipper {
  uint8_t leftPort, rightPort; bool rightInverted; int leftTrim, rightTrim;
  int closedDeg, openDeg, startDeg, speedPct;
  float now, goal;                                      // logical angle in degrees
  int8_t cmd;                                           // -1 = start position, 0 = closed, 1 = open
  uint32_t movedAt;
  bool releaseWhenIdle, released;

  void write() {
    servoWrite(leftPort, now + leftTrim);
    servoWrite(rightPort, (rightInverted ? 180 - now : now) + rightTrim);
  }
  void command(int8_t c) {
    cmd = c;
    goal = c < 0 ? startDeg : c ? openDeg : closedDeg;
  }
  void release() {                                      // no pulses: servo goes slack, no jitter
    pulseUs(leftPort, 0); pulseUs(rightPort, 0); released = true;
  }
  void update(float dt, bool wheelsQuiet) {
    if (goal == now) {
      if (releaseWhenIdle && !released && (uint32_t)(millis() - movedAt) >= FLIPPER_SETTLE_MS) release();
      return;
    }
    released = false;
    if (WHEELS_WHILE_FLIPPING_PCT == 0 && !wheelsQuiet) return;   // wait until the wheels have stopped
    float speed = speedPct >= 100 ? 0 : FULL_SERVO_DPS * max(speedPct, 1) / 100.0f;   // 0 = no limit
    float step = speed > 0 ? speed * dt : 360.0f, d = goal - now;
    now = fabsf(d) <= step ? goal : now + (d > 0 ? step : -step);
    write();
    movedAt = millis();
  }
  bool busy() { return goal != now || (uint32_t)(millis() - movedAt) < FLIPPER_SETTLE_MS; }
};
Flipper V     = {V_LEFT_PORT, V_RIGHT_PORT, V_RIGHT_INVERTED, V_LEFT_TRIM_DEG, V_RIGHT_TRIM_DEG, V_CLOSED_DEG, V_OPEN_DEG, V_START_DEG, V_SPEED_PCT, 0, 0, -1, 0, V_RELEASE_WHEN_IDLE, false};
Flipper PLATE = {PLATE_LEFT_PORT, PLATE_RIGHT_PORT, PLATE_RIGHT_INVERTED, PLATE_LEFT_TRIM_DEG, PLATE_RIGHT_TRIM_DEG, PLATE_CLOSED_DEG, PLATE_OPEN_DEG, PLATE_LOCKED_CLOSED ? PLATE_CLOSED_DEG : PLATE_START_DEG, PLATE_SPEED_PCT, 0, 0, -1, 0, PLATE_RELEASE_WHEN_IDLE, false};

uint32_t servoLastMs = 0;
void updateFlippers() {
  if ((uint32_t)(millis() - servoLastMs) < 20) return;   // one servo update per 20 ms PWM frame: smooth slow moves
  uint32_t t = millis(); float dt = min((t - servoLastMs) / 1000.0f, 0.1f); servoLastMs = t;
  bool quiet = (uint32_t)(t - lastWheelMs) >= WHEELS_STOPPED_MS;
  V.update(dt, quiet); PLATE.update(dt, quiet);
}
void homeFlippers() { V.command(-1); PLATE.command(-1); }      // start position

// ------------------------------------------------------------ state
ControllerPtr pad = nullptr;
bool armed = false, rtDown = false, ltDown = false;
enum Mode { NORMAL, SLOW, BOOST };
Mode mode = NORMAL;
int cap = START_CAP;
uint16_t prevMisc = 0, prevButtons = 0; uint8_t prevDpad = 0;
int activeCap() { return mode == BOOST ? BOOST_CAP : mode == SLOW ? SLOW_CAP : cap; }

float batteryVolts() {                                  // from the Core V3 datasheet: VIN = ADC * 0.0063492 + 0.697
  uint32_t sum = 0; for (int i = 0; i < 8; i++) sum += analogRead(VIN_SENSE);
  return (sum / 8.0f) * 0.0063492f + 0.697f;
}
void showLed() {
  if (!pad) return;
  if (!armed) pad->setColorLED(255, 0, 0);              // red = disarmed
  else if (mode == BOOST) pad->setColorLED(255, 0, 255);// purple = boost
  else if (mode == SLOW) pad->setColorLED(0, 0, 255);   // blue = slow
  else pad->setColorLED(0, 255, 0);                     // green = normal
}
void disarm(const char* why) {
  drive(0, 0); homeFlippers();
  if (armed) Serial.printf("DISARMED: %s\n", why);
  armed = false; showLed();
}
void onConnected(ControllerPtr c) {
  if (pad) { c->disconnect(); return; }                 // only one driver
  pad = c; armed = false; drive(0, 0);
  prevMisc = 0; prevButtons = 0; prevDpad = 0; rtDown = ltDown = false; mode = NORMAL;
  BP32.enableNewBluetoothConnections(false);
  Serial.printf("Controller connected: %s\n", c->getModelName().c_str());
  showLed();
}
void onDisconnected(ControllerPtr c) {
  if (c != pad) return;
  drive(0, 0); armed = false; pad = nullptr; homeFlippers();     // FAILSAFE: wheels stop at once
  Serial.println("Controller DISCONNECTED -> wheels stopped");
  BP32.enableNewBluetoothConnections(true);
}
int stick(int32_t raw) {                                // about -512..511 -> -100..100 with dead zone
  int v = constrain((int)(raw * 100 / 512), -100, 100);
  if (abs(v) <= DEADZONE) return 0;
  return (v > 0 ? 1 : -1) * (abs(v) - DEADZONE) * 100 / (100 - DEADZONE);
}

// ------------------------------------------------------------ controller -> robot
void handleController() {
  ControllerPtr c = pad;
  if (!c->isConnected() || !c->isGamepad()) { disarm("controller lost"); return; }

  int fwd = -stick(c->axisY());                         // left stick up = forward
  int turn = stick(c->axisRX());                        // right stick right = turn right
  uint16_t misc = c->miscButtons(), buttons = c->buttons(); uint8_t dpad = c->dpad();
  uint16_t miscNew = misc & ~prevMisc, btnNew = buttons & ~prevButtons; uint8_t dpadNew = dpad & ~prevDpad;
  prevMisc = misc; prevButtons = buttons; prevDpad = dpad;
  int rt = c->throttle(), lt = c->brake();              // triggers 0..1023
  bool rtNow = rtDown ? rt > TRIGGER_OFF : rt > TRIGGER_ON, ltNow = ltDown ? lt > TRIGGER_OFF : lt > TRIGGER_ON;
  bool rtNew = rtNow && !rtDown, ltNew = ltNow && !ltDown; rtDown = rtNow; ltDown = ltNow;

  if (btnNew & (BUTTON_Y | BUTTON_A)) {                 // Y = boost, A = slow; press again = normal
    Mode want = (btnNew & BUTTON_Y) ? BOOST : SLOW;
    mode = (mode == want) ? NORMAL : want;
    Serial.printf("Mode %s (max %d%%)\n", mode == BOOST ? "BOOST" : mode == SLOW ? "SLOW" : "NORMAL", activeCap());
    showLed();
  }
  if (dpadNew & (DPAD_UP | DPAD_DOWN)) {                // D-pad = normal speed limit
    cap = (dpadNew & DPAD_UP) ? min(100, cap + 10) : max(10, cap - 10);
    mode = NORMAL; Serial.printf("Normal max output %d%%\n", cap); showLed();
  }
  if (miscNew & MISC_BUTTON_SELECT) disarm("Select pressed");
  else if ((miscNew & MISC_BUTTON_START) && !armed) {
    bool centred = fwd == 0 && turn == 0 && stick(c->axisX()) == 0;
    if (!pwmOK) Serial.println("Cannot arm: PWM error");
    else if (centred) { armed = true; polarity = digitalRead(USER_SW) == HIGH ? 1 : -1; drive(0, 0); Serial.println("ARMED"); showLed(); }
    else Serial.println("Cannot arm: centre the sticks first");
  }
  if (!armed) { drive(0, 0); return; }

  if (rtNew) { V.command(1); Serial.println("V OPEN"); }
  if (btnNew & BUTTON_SHOULDER_R) { V.command(0); Serial.println("V CLOSE"); }
  if (!PLATE_LOCKED_CLOSED) {                             // flap locked closed -> LT / LB ignored
    if (ltNew) { PLATE.command(1); Serial.println("PLATE OPEN"); }
    if (btnNew & BUTTON_SHOULDER_L) { PLATE.command(0); Serial.println("PLATE CLOSE"); }
  }

  int limit = activeCap();
  if (V.busy() || PLATE.busy()) {           // a flipper is moving: limit the wheels to save power
    if (WHEELS_WHILE_FLIPPING_PCT <= 0) { drive(0, 0); return; }
    limit = min(limit, WHEELS_WHILE_FLIPPING_PCT);
  }
  int f = INVERT_THROTTLE ? -fwd : fwd, t = INVERT_STEERING ? -turn : turn;
  int l = f + t, r = f - t, peak = max(100, max(abs(l), abs(r)));
  drive((l * limit / peak) * polarity, -(r * limit / peak) * polarity);
}

// ------------------------------------------------------------ setup / loop
void setup() {
  Serial.begin(115200); pinMode(USER_SW, INPUT); analogReadResolution(12);
  for (uint8_t p : LEFT_WHEELS) attachPort(p);
  for (uint8_t p : RIGHT_WHEELS) attachPort(p);
  for (uint8_t p = 7; p <= 11; p++) attachPort(p);
  drive(0, 0);
  for (uint8_t p = 7; p <= 11; p++) {                                   // any unused servo port holds 90 degrees
    if (PLATE_LOCKED_CLOSED && (p == PLATE_LEFT_PORT || p == PLATE_RIGHT_PORT)) pulseUs(p, 0);   // blocked: no signal ever
    else servoWrite(p, 90);
  }
  homeFlippers(); V.now = V.goal; PLATE.now = PLATE.goal; V.write();
  if (PLATE_LOCKED_CLOSED) PLATE.released = true; else PLATE.write();   // locked flap: never sent a single pulse
  V.movedAt = PLATE.movedAt = millis();   // flippers start at their start position
  servoLastMs = millis();
  BP32.setup(&onConnected, &onDisconnected);
  BP32.enableVirtualDevice(false);
  BP32.enableNewBluetoothConnections(true);
  Serial.printf("SIEGEBOT drive | PWM %s | V servos on ports %u+%u, plate servos on ports %u+%u | waiting for controller\n",
                pwmOK ? "OK" : "ERROR", V_LEFT_PORT, V_RIGHT_PORT, PLATE_LEFT_PORT, PLATE_RIGHT_PORT);
}

void loop() {
  BP32.update();
  updateFlippers();
  int sw = digitalRead(USER_SW) == HIGH ? 1 : -1;
  if (armed && sw != polarity) disarm("polarity switch changed");
  if (pad) handleController(); else if (armed || lastLeft || lastRight) disarm("no controller");

  static uint32_t lastLog = 0;
  if ((uint32_t)(millis() - lastLog) >= 1000) {
    lastLog = millis();
    float vin = batteryVolts();
    Serial.printf("pad=%d armed=%d limit=%d%% wheels L=%d R=%d | V goal=%d now=%d | plate goal=%d now=%d | battery %.1f V%s\n",
                  pad != nullptr, armed, activeCap(), lastLeft, lastRight, (int)V.goal, (int)V.now, (int)PLATE.goal, (int)PLATE.now, vin,
                  vin < 5.0f ? "  <-- NO BATTERY POWER: switch the robot on, servos and wheels need the battery" : "");
  }
  delay(2);
}
