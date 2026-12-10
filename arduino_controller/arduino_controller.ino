#include <SoftwareSerial.h>

// =====================================================================================
//  Maze car firmware: manual driving + fault-tolerant execution of orders from the PC.
//
//  The PC sends one order per line, with the sensor readings the car should see when the
//  order is done:
//      @N3,L16,C8,R16   straight: drive 3 cells, keep 16 cm from the side walls,
//                       stop when the front sensor reads 8 cm
//      @R,L16,C48,R-    turn right, then rotate until left reads ~16 and front ~48
//  '-' means "no wall expected there". The car answers ACK:START, then ACK:DONE with
//  its final readings (or ACK:STOP if a stop byte arrived, ACK:ERR for a bad line).
// =====================================================================================

// ---------------- PINS ----------------
SoftwareSerial bt(A0, A1);                 // Arduino RX = A0, TX = A1
const int M1A = 5, M1B = 4;                // IN1, IN2 -> motor 1 (right wheel)
const int M2A = 3, M2B = 2;                // IN3, IN4 -> motor 2 (left wheel)
const int TRIG_R = 11, ECHO_R = 12;
const int TRIG_C = 9,  ECHO_C = 10;
const int TRIG_L = 7,  ECHO_L = 8;

// ------------- TUNABLE CONSTANTS -------------
// --- Motor power (PWM 0-255) ---
const int KICK_PWM        = 240;   // fast pulse: short burst that breaks static friction
const int CRAWL_PWM       = 100;   // fast pulse: sustained power after the kick
const int SLOW_KICK_PWM   = 180;   // slow pulse (final approach): kick
const int SLOW_CRAWL_PWM  = 70;    // slow pulse (final approach): sustained power, above stall
const int TURN_PWM        = 210;   // in-place spin (needs torque against wheel scrub)

// --- Timing (milliseconds) ---
const unsigned long KICK_MS        = 25;   // kick part of a forward pulse
const unsigned long PULSE_ROLL_MS  = 80;   // crawl part of a forward pulse
const unsigned long BRAKE_MS       = 50;   // active electrical brake (stops sliding on smooth floors)
const unsigned long SETTLE_MS      = 40;   // stationary rest before pinging
const unsigned long TURN_90_MS     = 300;  // 90 deg spin duration (CALIBRATE with the 'T' key)
const unsigned long NUDGE_MS       = 30;   // manual heading trim, about 5 deg
const unsigned long SQUARE_STEP_MS = 40;   // one rotation step of the square-up search (about 6-8 deg)
const unsigned long SENSE_MS       = 80;   // idle sensor sampling interval
const unsigned long TELEM_MS       = 200;  // idle telemetry interval
const unsigned long MANUAL_TIMEOUT_MS = 400;   // manual dead-man watchdog
const unsigned long PING_GAP_MS    = 8;    // gap between repeated pings of one sensor
const unsigned long ORDER_LINE_TIMEOUT_MS = 80;  // max gap between bytes of one order line

// --- Distances (cm). Maze cells are 40 x 40 cm. ---
const int MAX_CM             = 100;  // sensor range clip; a reading of 100 means "no echo"
const int CELL_CM            = 40;
const int FAST_PULSE_CM      = 6;    // distance of one fast pulse (calibrate: 5 fast + 3 slow = 1 cell)
const int SLOW_PULSE_CM      = 3;    // distance of one slow pulse
const int SLOW_ZONE_CM       = 12;   // use slow pulses for the last 12 cm of a straight
const int ARRIVED_CM         = 1;    // a straight is done when at most 1 cm remains
const int FRONT_RELIABLE_CM  = 60;   // farther front readings may come from side walls: not trusted
const int FRONT_SAFETY_CM    = 6;    // never drive closer than this to anything ahead
const int SPIN_ROOM_FRONT_CM = 8;    // the front corners clear the front wall in a spin only from 8 cm
const int BACKUP_MAX_PULSES  = 4;
const int MAX_PULSES_PER_CELL = 16;  // safety limit for a straight (a cell normally takes 8)
const int MAX_ORDER_CELLS    = 8;

// --- Matching readings against the expected ones (cm) ---
// The PC computes expected distances from approximate car measurements (side sensors about
// 8 cm apart), so these windows are deliberately generous.
const int FRONT_MATCH_CM        = 12;  // front reading within +-12 cm of the expected wall
const int SIDE_MATCH_CM         = 8;   // a side wall is "in view" if it reads at most expected + 8
const int SIDE_SUM_TOLERANCE_CM = 4;   // L + R within +-4 cm of the expected corridor width

// --- Lane keeping during straights ---
const int STEER_PWM_PER_CM        = 6;   // steering per cm of lateral error
const int STEER_PWM_PER_CM_CHANGE = 8;   // steering per cm the error changed since the last pulse
const int STEER_MAX_PWM           = 40;

// --- Square-up search ---
const int SQUARE_MAX_STEPS = 8;      // search at most 8 rotation steps to each side

// ---------------- DIRECTIONS AND TYPES ----------------
const int RIGHT = 1, LEFT = -1;          // spin directions
const int FORWARD = 1, BACKWARD = -1;    // drive directions
const int NO_WALL = -1;                  // "no wall expected" in an order field

// Readings an order expects, in cm (NO_WALL where no wall is expected or it is out of range).
struct View {
  int left;
  int front;
  int right;
};

struct Order {
  char action;    // 'N' straight, 'L' / 'R' 90 deg turn, 'U' 180 deg turn
  int cells;      // straight only
  View expect;    // straight: distances to hold to the side walls and front distance to stop at
                  // turn: readings to reach after the spin
};

struct PulsePower {
  int kick;
  int crawl;
};
const PulsePower FAST_PULSE = { KICK_PWM, CRAWL_PWM };
const PulsePower SLOW_PULSE = { SLOW_KICK_PWM, SLOW_CRAWL_PWM };

// Lane-keeping memory: which side walls were used at the previous pulse and the error then.
struct LaneMemory {
  int sidesUsed;   // 0 none, 1 left, 2 right, 3 both
  int error;
};

// ---------------- STATE ----------------
enum Mode { MANUAL, RPC_AUTO };
Mode mode = MANUAL;                  // boots in MANUAL

unsigned long lastSense = 0, lastTelem = 0, lastCmd = 0;
int dL = MAX_CM, dC = MAX_CM, dR = MAX_CM;
int speed = 100;                     // manual driving speed (PWM), level 1
bool stopRequested = false;          // set when a stop byte arrives while an order runs

// Elapsed time since `t`. Returns 0 instead of wrapping around when `t` was captured
// after `now` (e.g. a timestamp taken by millis() inside a command handler).
unsigned long since(unsigned long now, unsigned long t)
{
  return ((long)(now - t) < 0) ? 0UL : (now - t);
}

// ---------------- SERIAL OUTPUT ----------------
void sendLine(const char* text)
{
  bt.println(text);
  Serial.println(text);
}

void sendNote(const char* text)
{
  char buf[60];
  snprintf(buf, sizeof(buf), "NOTE: %s", text);
  sendLine(buf);
}

void sendTelemetry()
{
  char buf[40];
  snprintf(buf, sizeof(buf), "L:%d C:%d R:%d M:%c", dL, dC, dR, mode == RPC_AUTO ? 'A' : 'M');
  sendLine(buf);
}

// Reports a finished action with the latest stationary readings.
void sendAck(const char* action)
{
  char buf[50];
  snprintf(buf, sizeof(buf), "ACK:DONE %s L:%d C:%d R:%d", action, dL, dC, dR);
  sendLine(buf);
  lastTelem = millis();  // delay the next telemetry line so it does not collide with the next command
}

// ---------------- MOTORS & BRAKING ----------------
void motor(int pwmPin, int plainPin, int dir, int pwr)
{
  pwr = constrain(pwr, 0, 255);
  if (dir > 0) {
    analogWrite(pwmPin, pwr);
    digitalWrite(plainPin, LOW);
  } else if (dir < 0) {
    analogWrite(pwmPin, 255 - pwr);  // Inverted PWM for reverse
    digitalWrite(plainPin, HIGH);
  } else {
    // Active electrical brake: short motor windings to halt instantly
    digitalWrite(pwmPin, HIGH);
    digitalWrite(plainPin, HIGH);
  }
}

void drive(int m1, int m2)
{
  motor(M1A, M1B, m1, speed);        // Motor 1 = right wheel (D5 PWM, D4)
  motor(M2A, M2B, m2, speed);        // Motor 2 = left wheel  (D3 PWM, D2)
}

void driveSpeed(int m1, int m2, int pwr1, int pwr2)
{
  motor(M1A, M1B, m1, pwr1);
  motor(M2A, M2B, m2, pwr2);
}

void brake()
{
  motor(M1A, M1B, 0, 0);
  motor(M2A, M2B, 0, 0);
}

void spin(int dir, int pwr)
{
  if (dir > 0) {
    driveSpeed(-1, 1, pwr, pwr);     // Turn right: right wheel reverse, left wheel forward
  } else {
    driveSpeed(1, -1, pwr, pwr);     // Turn left: right wheel forward, left wheel reverse
  }
}

// ---------------- SENSORS ----------------
int pingCm(int trig, int echo)
{
  digitalWrite(trig, LOW);  delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long us = pulseIn(echo, HIGH, 6000UL);   // timeout ~ 100 cm
  if (us == 0) return MAX_CM;
  int cm = us / 58;
  if (cm < 2) cm = 2;                                // below 2 cm is unreliable
  return min(cm, MAX_CM);
}

// One ping, or the median of three pings (rejects a single bad echo).
int readCm(int trig, int echo, bool filtered)
{
  if (!filtered) return pingCm(trig, echo);

  int a = pingCm(trig, echo);  delay(PING_GAP_MS);
  int b = pingCm(trig, echo);  delay(PING_GAP_MS);
  int c = pingCm(trig, echo);
  int t;
  if (a > b) { t = a; a = b; b = t; }
  if (b > c) { t = b; b = c; c = t; }
  if (a > b) { t = a; a = b; b = t; }
  return b;
}

void sampleSensors(bool filtered)
{
  dR = readCm(TRIG_R, ECHO_R, filtered);  delay(15);   // sequential reads avoid echo crosstalk
  dC = readCm(TRIG_C, ECHO_C, filtered);  delay(15);
  dL = readCm(TRIG_L, ECHO_L, filtered);
}

void readSensors()          { sampleSensors(false); }  // fast: idle sensing and telemetry
void readSensorsFiltered()  { sampleSensors(true);  }  // median of 3: every decision taken during an order

// ---------------- STOP-AWARE WAITING ----------------
// While an order runs the PC only sends stop bytes, so any other byte is dropped.
bool stopArrived()
{
  while (bt.available() || Serial.available()) {
    char c = bt.available() ? bt.read() : Serial.read();
    if (c == 'S' || c == 's' || c == ' ') {
      brake();
      stopRequested = true;
    }
  }
  return stopRequested;
}

// Waits `ms` milliseconds. Returns false as soon as a stop byte arrives.
bool waitOrStop(unsigned long ms)
{
  unsigned long start = millis();
  while (millis() - start < ms) {
    if (stopArrived()) return false;
  }
  return !stopArrived();
}

// ---------------- MOTION PRIMITIVES (each ends stopped, with fresh filtered readings) ----------------
bool brakeAndRead()
{
  brake();
  if (!waitOrStop(BRAKE_MS + SETTLE_MS)) return false;
  readSensorsFiltered();
  sendTelemetry();
  return true;
}

// One forward or backward pulse: kick, crawl, brake, read.
// steerLeftPwm > 0 makes the right wheel faster, so the car drifts left.
bool drivePulse(int direction, const PulsePower &power, int steerLeftPwm)
{
  driveSpeed(direction, direction, power.kick + steerLeftPwm, power.kick - steerLeftPwm);
  if (!waitOrStop(KICK_MS)) return false;
  driveSpeed(direction, direction, power.crawl + steerLeftPwm, power.crawl - steerLeftPwm);
  if (!waitOrStop(PULSE_ROLL_MS)) return false;
  return brakeAndRead();
}

// Spins in place for `ms` milliseconds, then brakes and reads.
bool spinFor(int direction, unsigned long ms)
{
  spin(direction, TURN_PWM);
  if (!waitOrStop(ms)) return false;
  return brakeAndRead();
}

// ---------------- COMPARING READINGS WITH AN ORDER ----------------
bool sideWallInView(int reading, int expected)
{
  return expected != NO_WALL && reading <= expected + SIDE_MATCH_CM;
}

bool hasAnyWall(const View &view)
{
  return view.left != NO_WALL || view.front != NO_WALL || view.right != NO_WALL;
}

// Front distances beyond FRONT_RELIABLE_CM cannot be trusted, so they are not used as references.
int reliableFront(int expectedFront)
{
  return (expectedFront != NO_WALL && expectedFront <= FRONT_RELIABLE_CM) ? expectedFront : NO_WALL;
}

// True when the current readings show every wall of `view`:
//   front wall at about its expected distance,
//   each expected side wall in view,
//   with both side walls, L + R about the expected corridor width (this sum does not depend on
//   where the car is across the corridor, only on its tilt).
bool readingsMatch(const View &view)
{
  if (view.front != NO_WALL && abs(dC - view.front) > FRONT_MATCH_CM) return false;
  if (view.left  != NO_WALL && !sideWallInView(dL, view.left))  return false;
  if (view.right != NO_WALL && !sideWallInView(dR, view.right)) return false;
  if (view.left != NO_WALL && view.right != NO_WALL) {
    int expectedWidth = view.left + view.right;
    if (abs((dL + dR) - expectedWidth) > SIDE_SUM_TOLERANCE_CM) return false;
  }
  return true;
}

// ---------------- SQUARE-UP: rotate in place until the expected walls are seen straight ----------------
// A flat wall keeps returning an echo at almost the same distance until it is tilted about
// 30-45 degrees, then the echo is lost. That range of headings is centred on the square
// heading, so the car finds both ends of the range and stops in the middle.
// It searches at most SQUARE_MAX_STEPS steps to each side. If the walls never match, it goes
// back to the heading it started from. Returns false only when a stop byte arrived.
bool searchStep(int direction, int &step)
{
  step += direction;
  return spinFor(direction, SQUARE_STEP_MS);
}

bool squareUp(const View &view)
{
  int step = 0;                        // current heading, in steps right (+) or left (-) of the start
  bool matches = readingsMatch(view);  // readings are fresh from the previous move

  // 1. Turn right until the matching range has been crossed, or the right limit is reached.
  bool matchedSomewhere = matches;
  while (step < SQUARE_MAX_STEPS && !(matchedSomewhere && !matches)) {
    if (!searchStep(RIGHT, step)) return false;
    matches = readingsMatch(view);
    matchedSomewhere = matchedSomewhere || matches;
  }

  // 2. Turn left across the matching range, remembering where it begins and ends.
  bool found = matches;
  int rightEnd = step, leftEnd = step;
  while (step > -SQUARE_MAX_STEPS) {
    if (!searchStep(LEFT, step)) return false;
    if (readingsMatch(view)) {
      if (!found) rightEnd = step;
      found = true;
      leftEnd = step;
    } else if (found) {
      break;                           // just left the range on its left side
    }
  }

  // 3. Go to the middle of the range, or back to the start if it was never found.
  int target = found ? (rightEnd + leftEnd) / 2 : 0;
  while (step < target) { if (!searchStep(RIGHT, step)) return false; }
  while (step > target) { if (!searchStep(LEFT, step))  return false; }
  if (!found) sendNote("square-up: expected walls not found, kept heading");
  return true;
}

// ---------------- STRAIGHT ORDER ----------------
// Lateral error of the side sensors (cm). Positive: the car is right of its lane, or pointing
// right, so it must steer left. The side sensors sit about 11 cm ahead of the rear axle, so a
// tilt toward a wall also shows up as error, and correcting the error corrects the heading.
// Steering = proportional to the error + proportional to how fast it changes (damping).
int laneSteeringPwm(const View &hold, LaneMemory &memory)
{
  bool useLeft  = sideWallInView(dL, hold.left);
  bool useRight = sideWallInView(dR, hold.right);
  int sidesUsed = (useLeft ? 1 : 0) + (useRight ? 2 : 0);

  int error;
  if (useLeft && useRight) error = ((dL - hold.left) - (dR - hold.right)) / 2;
  else if (useLeft)        error = dL - hold.left;
  else if (useRight)       error = hold.right - dR;
  else {
    memory.sidesUsed = 0;
    return 0;                          // no side wall in view: drive straight
  }

  // The change is only meaningful if the same walls were used at the previous pulse.
  int change = (sidesUsed == memory.sidesUsed) ? error - memory.error : 0;
  memory.sidesUsed = sidesUsed;
  memory.error = error;
  return constrain(STEER_PWM_PER_CM * error + STEER_PWM_PER_CM_CHANGE * change,
                   -STEER_MAX_PWM, STEER_MAX_PWM);
}

// Distance still to drive (cm). The front wall is the most precise reference, so it takes over
// as soon as it is close enough to trust; before that the pulse count estimates the distance.
// Whatever the plan says, the car never drives closer than FRONT_SAFETY_CM to anything ahead.
int remainingCm(int frontTarget, int remainingByPulses)
{
  int remaining = remainingByPulses;
  if (frontTarget != NO_WALL && dC <= FRONT_RELIABLE_CM) remaining = dC - frontTarget;
  return min(remaining, dC - FRONT_SAFETY_CM);
}

// Before driving, make sure the car points along the corridor:
//   - Both side walls in view: if L + R is larger than the expected corridor width, the car is
//     diagonal, so it squares up between the side walls.
//   - Otherwise, if a front wall should be in reliable range and is not seen, it squares up on it.
// Then the front sensor validates the start position; a mismatch is reported to the PC.
bool alignBeforeStraight(const Order &order)
{
  View sides = { order.expect.left, NO_WALL, order.expect.right };
  int frontNow = (order.expect.front == NO_WALL) ? NO_WALL
                 : reliableFront(order.expect.front + order.cells * CELL_CM);
  View front = { NO_WALL, frontNow, NO_WALL };

  bool bothSidesInView = sideWallInView(dL, sides.left) && sideWallInView(dR, sides.right);
  if (bothSidesInView) {
    int expectedWidth = sides.left + sides.right;
    if (dL + dR > expectedWidth + SIDE_SUM_TOLERANCE_CM && !squareUp(sides)) return false;
  } else if (frontNow != NO_WALL && !readingsMatch(front)) {
    if (!squareUp(front)) return false;
  }

  if (frontNow != NO_WALL && !readingsMatch(front)) sendNote("front reading differs from plan at start");
  return true;
}

bool runStraight(const Order &order)
{
  readSensorsFiltered();
  if (!alignBeforeStraight(order)) return false;

  int frontTarget = reliableFront(order.expect.front);
  int plannedCm = order.cells * CELL_CM;
  int travelledCm = 0;
  LaneMemory lane = { 0, 0 };

  for (int pulse = 0; pulse < order.cells * MAX_PULSES_PER_CELL; pulse++) {
    int remaining = remainingCm(frontTarget, plannedCm - travelledCm);
    if (remaining <= ARRIVED_CM) return true;

    bool slow = remaining <= SLOW_ZONE_CM;
    int steer = laneSteeringPwm(order.expect, lane);
    if (!drivePulse(FORWARD, slow ? SLOW_PULSE : FAST_PULSE, steer)) return false;
    travelledCm += slow ? SLOW_PULSE_CM : FAST_PULSE_CM;
  }
  sendNote("straight: pulse limit reached");
  return true;
}

// ---------------- TURN ORDER ----------------
// The front corners swing 18.8 cm around the rear axle, so they clear the front wall only if
// the front sensor reads at least SPIN_ROOM_FRONT_CM. A car that stopped closer backs up first.
bool makeRoomToSpin()
{
  for (int i = 0; i < BACKUP_MAX_PULSES && dC < SPIN_ROOM_FRONT_CM; i++) {
    if (!drivePulse(BACKWARD, SLOW_PULSE, 0)) return false;
  }
  return true;
}

// Spins the calibrated time, then rotates in place to the nearest heading where the readings
// match the expected ones. If the car started the turn diagonally, the search still finds the
// closest matching heading. Without any wall in reach, the next straight corrects the heading.
bool runTurn(const Order &order)
{
  readSensorsFiltered();
  if (!makeRoomToSpin()) return false;

  int direction = (order.action == 'L') ? LEFT : RIGHT;
  unsigned long spinMs = (order.action == 'U') ? 2 * TURN_90_MS : TURN_90_MS;
  if (!spinFor(direction, spinMs)) return false;

  View target = { order.expect.left, reliableFront(order.expect.front), order.expect.right };
  if (!hasAnyWall(target)) {
    sendNote("turn: no wall in reach to check the heading");
    return true;
  }
  return squareUp(target);
}

// ---------------- ORDER LINES ----------------
// Reads the rest of an order line (after '@') from `input`, upper-cased, without the newline.
bool readOrderLine(Stream &input, char *line, int size)
{
  int length = 0;
  unsigned long lastByte = millis();
  while (millis() - lastByte < ORDER_LINE_TIMEOUT_MS) {
    if (!input.available()) continue;
    char c = toupper(input.read());
    lastByte = millis();
    if (c == '\n' || c == '\r') {
      line[length] = '\0';
      return length > 0;
    }
    if (length >= size - 1) return false;   // too long
    line[length++] = c;
  }
  return false;                             // the line never ended
}

// Reads a number or '-' (NO_WALL). Moves `p` past it.
bool parseDistance(const char *&p, int &value)
{
  if (*p == '-') { value = NO_WALL; p++; return true; }
  if (!isdigit(*p)) return false;
  value = 0;
  while (isdigit(*p)) value = value * 10 + (*p++ - '0');
  return value <= 2 * MAX_CM;
}

// Parses "N3,L16,C8,R16" or "R,L16,C48,R-". Missing fields mean NO_WALL.
bool parseOrder(const char *text, Order &order)
{
  const char *p = text;
  order.action = *p++;
  if (order.action != 'N' && order.action != 'L' && order.action != 'R' && order.action != 'U') return false;

  order.cells = 0;
  if (order.action == 'N') {
    order.cells = 1;
    if (isdigit(*p) && !parseDistance(p, order.cells)) return false;
    if (order.cells < 1 || order.cells > MAX_ORDER_CELLS) return false;
  }

  order.expect.left = order.expect.front = order.expect.right = NO_WALL;
  while (*p) {
    if (*p == ',') { p++; continue; }
    char key = *p++;
    int value;
    if (!parseDistance(p, value)) return false;
    if (key == 'L')      order.expect.left = value;
    else if (key == 'C') order.expect.front = value;
    else if (key == 'R') order.expect.right = value;
    else return false;
  }
  return true;
}

void runOrder(const Order &order)
{
  mode = RPC_AUTO;
  stopRequested = false;
  char name[2] = { order.action, '\0' };
  char started[20];
  snprintf(started, sizeof(started), "ACK:START %s", name);
  sendLine(started);

  bool finished = (order.action == 'N') ? runStraight(order) : runTurn(order);
  brake();
  if (finished) {
    sendAck(name);
  } else {
    sendLine("ACK:STOP");
    lastTelem = millis();
  }
}

void receiveOrder(Stream &input)
{
  char line[24];
  Order order;
  if (readOrderLine(input, line, sizeof(line)) && parseOrder(line, order)) {
    runOrder(order);
  } else {
    sendLine("ACK:ERR bad order line");
  }
}

// ---------------- SINGLE-BYTE COMMANDS ----------------
// Calibration turn and manual heading trims: one spin, then ACK (or ACK:STOP if interrupted).
void runSpinCommand(int direction, unsigned long ms, const char *ackName)
{
  stopRequested = false;
  if (spinFor(direction, ms)) {
    sendAck(ackName);
  } else {
    brake();
    sendLine("ACK:STOP");
  }
}

void handleCommands()
{
  while (bt.available() || Serial.available())
  {
    Stream &input = bt.available() ? (Stream &)bt : (Stream &)Serial;
    char c = toupper(input.read());

    if (c == '@') {
      receiveOrder(input);              // orders from the PC brain
    }
    else if (c == 'S' || c == ' ') {
      brake();
      sendLine("ACK:STOP");
    }
    else if (c == 'M') {
      mode = MANUAL;
      brake();
      sendLine("MODE: MANUAL");
    }
    else if (c == 'P') {
      mode = RPC_AUTO;
      sendLine("MODE: RPC_AUTO");
    }
    else if (c == 'T') {
      runSpinCommand(RIGHT, TURN_90_MS, "T");
    }
    else if (c == '<' || c == '[') {
      runSpinCommand(LEFT, NUDGE_MS, "<");
    }
    else if (c == '>' || c == ']') {
      runSpinCommand(RIGHT, NUDGE_MS, ">");
    }
    else if (c >= '1' && c <= '9') {
      speed = map(c - '0', 1, 9, 100, 255);
      bt.print("SPEED: "); bt.println(speed);
      Serial.print("SPEED: "); Serial.println(speed);
    }
    // Manual movement commands: auto-switch to MANUAL mode on receipt.
    // 'A'/'D' = continuous spin left/right. Bare 'N', 'L', 'R', 'U' are ignored: turns and
    // straights only come as '@' order lines, so a corrupted line can never start a move.
    else if (c == 'F' || c == 'B' || c == 'A' || c == 'D' || c == 'G' || c == 'I' || c == 'H' || c == 'J')
    {
      mode = MANUAL;
      lastCmd = millis();
      switch (c)
      {
        case 'F': drive( 1,  1); break;
        case 'B': drive(-1, -1); break;
        case 'A': drive( 1, -1); break;   // spin left
        case 'D': drive(-1,  1); break;   // spin right
        case 'G': drive( 1,  0); break;
        case 'I': drive( 0,  1); break;
        case 'H': drive(-1,  0); break;
        case 'J': drive( 0, -1); break;
      }
    }
  }
}

// ---------------- SETUP & LOOP ----------------
void setup()
{
  Serial.begin(9600);
  bt.begin(9600);
  pinMode(M1A, OUTPUT); pinMode(M1B, OUTPUT);
  pinMode(M2A, OUTPUT); pinMode(M2B, OUTPUT);
  pinMode(TRIG_R, OUTPUT); pinMode(ECHO_R, INPUT);
  pinMode(TRIG_C, OUTPUT); pinMode(ECHO_C, INPUT);
  pinMode(TRIG_L, OUTPUT); pinMode(ECHO_L, INPUT);
  brake();
  sendLine("Ready - Manual & fault-tolerant order controller");
}

void loop()
{
  handleCommands();                // orders run to completion inside this call
  unsigned long now = millis();    // after handleCommands(), so timestamps set there are never newer than now

  if (since(now, lastSense) >= SENSE_MS) {
    lastSense = now;
    readSensors();
  }

  if (since(now, lastTelem) >= TELEM_MS) {
    lastTelem = now;
    sendTelemetry();
  }

  // Dead-man watchdog for manual driving (stops motors if no command received for 400 ms)
  if (mode == MANUAL && since(now, lastCmd) > MANUAL_TIMEOUT_MS) {
    brake();
  }
}
