#include <SoftwareSerial.h>

// ---------------- PINS ----------------
SoftwareSerial bt(A0, A1);                 // Arduino RX = A0, TX = A1
const int M1A = 5, M1B = 4;                // IN1, IN2 -> motor 1 (right wheel)
const int M2A = 3, M2B = 2;                // IN3, IN4 -> motor 2 (left wheel)
const int TRIG_R = 11, ECHO_R = 12;
const int TRIG_C = 9,  ECHO_C = 10;
const int TRIG_L = 7,  ECHO_L = 8;

// ------------- TUNABLE CONSTANTS -------------
// --- Motor & Smooth-Floor Traction Tuning ---
const int KICK_PWM        = 240;   // High-PWM kick to break static friction
const int CRAWL_PWM       = 100;   // Sustained forward crawl PWM (default minimum speed)
const int TURN_PWM        = 210;   // In-place spin PWM (needs higher torque for wheel scrub)
const int STEER_BIAS      = 25;    // Differential PWM offset for corridor wall centering

// --- Timing (milliseconds) ---
const unsigned long KICK_MS        = 25;   // Keep short (20-30 ms) to avoid burnout on smooth floor
const unsigned long PULSE_ROLL_MS  = 80;   // Sustained forward crawl duration per step
const unsigned long BRAKE_MS       = 50;   // Active electrical brake (stops inertial sliding)
const unsigned long SETTLE_MS      = 40;   // Stationary settle time before ultrasonic ping
const unsigned long TURN_90_MS     = 170;  // 90 deg spin duration (CALIBRATE with 'T' key)
const unsigned long SENSE_MS       = 80;   // Sensor period in manual mode
const unsigned long TELEM_MS       = 200;  // Telemetry stream interval
const unsigned long MANUAL_TIMEOUT_MS = 400; // Dead-man watchdog for manual driving

// --- Maze Geometry & Distances (40x40 cm cells, 23x16 cm chassis) ---
// Note: Drive axle is in the rear third (~12 cm behind side sensors).
// Front corner swing radius is ~18.8 cm, leaving ~1.2 cm outer clearance in 40 cm cells.
const int MAX_CM          = 100;   // Range clip
const int FRONT_STOP_CM   = 8;     // Stop target when facing front wall (~8 cm keeps axle centered)
const int OPEN_CM         = 24;    // Side reading > 24 cm indicates an opening / cross-corridor
const int SIDE_MIN_CM     = 5;     // Too close to side wall (< 5 cm -> steer away)
const int BALANCE_CM      = 3;     // Tolerated left/right difference for corridor centering
const int EXIT_CM         = 60;    // All 3 sensors > 60 cm = maze solved / exit reached

// --- Geometry Advance Pulses ---
// Side sensors detect opening ~12 cm before rear drive wheels reach the junction.
// Advancing ~20-25 cm aligns the drive axle with the side corridor before turning.
const int SIDE_OPEN_ADVANCE_PULSES = 2;  // Forward steps past side opening before right turn
const int POST_TURN_PULSES         = 2;  // Forward steps after a turn to clear the junction corner

// ---------------- STATE ----------------
enum Mode { MANUAL, AUTO };
enum AutoState {
  AUTO_DECIDE,           // Stopped & reading sensors: decide next action
  AUTO_STEP_FORWARD,     // Executing 1 discrete pulse (kick -> roll -> brake -> settle)
  AUTO_ADVANCE_JUNCTION, // Advancing past a side opening to align rear drive axle
  AUTO_TURNING,          // In-place spin turn
  AUTO_POST_TURN         // Forward pulses into the new corridor
};
enum PulsePhase { PHASE_KICK, PHASE_ROLL, PHASE_BRAKE, PHASE_SETTLE, PHASE_DONE };

Mode mode = MANUAL;
AutoState autoState = AUTO_DECIDE;
PulsePhase pulsePhase = PHASE_DONE;

unsigned long stateStart = 0;
unsigned long pulseStart = 0;
unsigned long lastSense = 0, lastTelem = 0, lastCmd = 0;
unsigned long turnMs = 0;
int turnDir = 1;                     // +1 = right, -1 = left

int advanceRemaining = 0;
int postTurnRemaining = 0;
int pulseBiasL = 0, pulseBiasR = 0;

int dL = MAX_CM, dC = MAX_CM, dR = MAX_CM;
int speed = 100;                     // Manual mode speed (0-255, default 100 = minimum level 1)

// ---------------- MOTORS & BRAKING ----------------
// dir: 1 forward, -1 reverse, 0 active brake.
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
int readCm(int trig, int echo)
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

void readSensors()
{
  dR = readCm(TRIG_R, ECHO_R);  delay(15);           // sequential reads avoid echo crosstalk
  dC = readCm(TRIG_C, ECHO_C);  delay(15);
  dL = readCm(TRIG_L, ECHO_L);
}

void sendTelemetry()
{
  char buf[40];
  snprintf(buf, sizeof(buf), "L:%d C:%d R:%d M:%c", dL, dC, dR, mode == AUTO ? 'A' : 'M');
  bt.println(buf);
  Serial.println(buf);
}

// ---------------- PULSED STEP GENERATOR ----------------
// Non-blocking discrete step: KICK -> ROLL -> BRAKE -> SETTLE
void startPulse(int biasL, int biasR)
{
  pulseBiasL = biasL;
  pulseBiasR = biasR;
  pulseStart = millis();
  pulsePhase = PHASE_KICK;
}

bool updatePulse(unsigned long now)
{
  unsigned long elapsed = now - pulseStart;

  switch (pulsePhase)
  {
    case PHASE_KICK:
      driveSpeed(1, 1, KICK_PWM + pulseBiasR, KICK_PWM + pulseBiasL);
      if (elapsed >= KICK_MS) pulsePhase = PHASE_ROLL;
      break;

    case PHASE_ROLL:
      driveSpeed(1, 1, CRAWL_PWM + pulseBiasR, CRAWL_PWM + pulseBiasL);
      if (elapsed >= KICK_MS + PULSE_ROLL_MS) pulsePhase = PHASE_BRAKE;
      break;

    case PHASE_BRAKE:
      brake();
      if (elapsed >= KICK_MS + PULSE_ROLL_MS + BRAKE_MS) pulsePhase = PHASE_SETTLE;
      break;

    case PHASE_SETTLE:
      brake();
      if (elapsed >= KICK_MS + PULSE_ROLL_MS + BRAKE_MS + SETTLE_MS) {
        readSensors();                // Clean stationary sensor reading
        pulsePhase = PHASE_DONE;
        return true;                  // Step completed
      }
      break;

    case PHASE_DONE:
      return true;
  }
  return false;
}

// ---------------- COMMAND HANDLING ----------------
void enterAuto(AutoState s)
{
  autoState = s;
  stateStart = millis();
}

void handleCommands()
{
  while (bt.available() || Serial.available())
  {
    char c = bt.available() ? bt.read() : Serial.read();
    c = toupper(c);

    if (c == 'P') {
      mode = AUTO;
      enterAuto(AUTO_DECIDE);
      bt.println("MODE: AUTONOMOUS");
    }
    else if (c == 'M') {
      mode = MANUAL;
      brake();
      bt.println("MODE: MANUAL");
    }
    else if (c == 'T') {
      // Calibration key: execute one timed 90-deg spin right, then brake
      spin(1, TURN_PWM);
      delay(TURN_90_MS);
      brake();
      bt.println("CAL: TURN_90_DONE");
    }
    else if (c >= '1' && c <= '9') {
      speed = map(c - '0', 1, 9, 100, 255);
      bt.print("SPEED: "); bt.println(speed);
    }
    else if (mode == MANUAL) {
      lastCmd = millis();
      switch (c)
      {
        case 'F': drive( 1,  1); break;   // forward
        case 'B': drive(-1, -1); break;   // reverse
        case 'L': drive( 1, -1); break;   // spin left
        case 'R': drive(-1,  1); break;   // spin right
        case 'G': drive( 1,  0); break;   // curve left
        case 'I': drive( 0,  1); break;   // curve right
        case 'H': drive(-1,  0); break;   // reverse left
        case 'J': drive( 0, -1); break;   // reverse right
        case 'S': brake();       break;   // active brake
      }
    }
  }
}

// ---------------- AUTONOMOUS DECISION LOGIC ----------------
void autonomous(unsigned long now)
{
  switch (autoState)
  {
    case AUTO_DECIDE:
      // Priority 1: Exit condition (all directions open)
      if (dL > EXIT_CM && dC > EXIT_CM && dR > EXIT_CM) {
        brake();
        mode = MANUAL;
        bt.println("EXIT FOUND");
        return;
      }

      // Priority 2: Right side is open (Right-hand wall rule)
      if (dR > OPEN_CM) {
        turnDir = 1;
        turnMs = TURN_90_MS;
        // If front is already close, cannot advance; turn right immediately
        if (dC <= FRONT_STOP_CM + 4) {
          enterAuto(AUTO_TURNING);
        } else {
          // Advance drive axle to align with side corridor before turning
          advanceRemaining = SIDE_OPEN_ADVANCE_PULSES;
          startPulse(0, 0);
          enterAuto(AUTO_ADVANCE_JUNCTION);
        }
        return;
      }

      // Priority 3: Front is blocked -> turn left or U-turn
      if (dC <= FRONT_STOP_CM) {
        if (dL > OPEN_CM) {
          turnDir = -1; turnMs = TURN_90_MS;       // Turn left
        } else {
          turnDir =  1; turnMs = 2 * TURN_90_MS;   // Dead end: 180 deg U-turn
        }
        enterAuto(AUTO_TURNING);
        return;
      }

      // Priority 4: Corridor traversal - advance 1 pulse with centering bias
      {
        int biasL = 0, biasR = 0;
        if (dR < SIDE_MIN_CM) {
          // Too close to right wall -> bias left
          biasL = -STEER_BIAS; biasR = STEER_BIAS;
        } else if (dL < SIDE_MIN_CM) {
          // Too close to left wall -> bias right
          biasL = STEER_BIAS; biasR = -STEER_BIAS;
        } else if (dL < OPEN_CM && dR < OPEN_CM) {
          // Balance between walls
          if (dR - dL > BALANCE_CM) {
            biasL = STEER_BIAS; biasR = -STEER_BIAS; // nudge right
          } else if (dL - dR > BALANCE_CM) {
            biasL = -STEER_BIAS; biasR = STEER_BIAS; // nudge left
          }
        }
        startPulse(biasL, biasR);
        enterAuto(AUTO_STEP_FORWARD);
      }
      break;

    case AUTO_STEP_FORWARD:
      if (updatePulse(now)) {
        enterAuto(AUTO_DECIDE);
      }
      break;

    case AUTO_ADVANCE_JUNCTION:
      if (updatePulse(now)) {
        advanceRemaining--;
        // If front wall approached or advance complete, initiate turn
        if (dC <= FRONT_STOP_CM || advanceRemaining <= 0) {
          enterAuto(AUTO_TURNING);
        } else {
          startPulse(0, 0);
        }
      }
      break;

    case AUTO_TURNING:
      spin(turnDir, TURN_PWM);
      if (now - stateStart >= turnMs) {
        brake();
        postTurnRemaining = POST_TURN_PULSES;
        startPulse(0, 0);
        enterAuto(AUTO_POST_TURN);
      }
      break;

    case AUTO_POST_TURN:
      if (updatePulse(now)) {
        postTurnRemaining--;
        if (dC <= FRONT_STOP_CM || postTurnRemaining <= 0) {
          enterAuto(AUTO_DECIDE);
        } else {
          startPulse(0, 0);
        }
      }
      break;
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
  bt.println("Ready - P: auto, M: manual, T: test turn");
}

void loop()
{
  unsigned long now = millis();
  handleCommands();

  // In manual mode, periodically read sensors
  if (mode == MANUAL && now - lastSense >= SENSE_MS) {
    lastSense = now;
    readSensors();
  }

  // Periodic telemetry stream in both modes
  if (now - lastTelem >= TELEM_MS) {
    lastTelem = now;
    sendTelemetry();
  }

  if (mode == AUTO) {
    autonomous(now);
  } else if (now - lastCmd > MANUAL_TIMEOUT_MS) {
    brake();  // Dead-man watchdog for manual mode
  }
}
