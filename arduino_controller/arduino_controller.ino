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
const unsigned long TURN_90_MS     = 300;  // 90 deg spin duration (CALIBRATE with 'T' key)
const unsigned long NUDGE_MS       = 30;   // ~5 deg micro-turn nudge pulse duration
const unsigned long SENSE_MS       = 80;   // Continuous sensor sampling interval
const unsigned long TELEM_MS       = 200;  // Stable telemetry stream interval (avoids serial saturation)
const unsigned long MANUAL_TIMEOUT_MS = 400; // Dead-man watchdog for manual driving
const unsigned long PING_GAP_MS    = 8;    // Gap between repeated pings of the same sensor (echo decay)

// --- Maze Geometry & Distances (40x40 cm cells, 23x16 cm chassis) ---
const int MAX_CM          = 100;   // Range clip
const int FRONT_STOP_CM   = 8;     // Stop target when facing front wall (~8 cm keeps axle centered)
const int OPEN_CM         = 30;    // Side reading > 30 cm indicates a true open corridor
const int SIDE_MIN_CM     = 5;     // Too close to side wall (< 5 cm -> steer away)
const int BALANCE_CM      = 3;     // Tolerated left/right difference for corridor centering

// 5 pulses @ ~7-8 cm per pulse gives ~38-40 cm (exactly 1 cell)
const int PULSES_PER_CELL = 5;

// --- Two-Phase Cell Advance ---
// Fast phase covers bulk distance; slow phase for precision approach & wall finding.
const int CELL_FAST_PULSES  = 5;     // Pulses at full speed (bulk distance ~28-32 cm)
const int CELL_SLOW_PULSES  = 3;     // Pulses at reduced speed (precision approach ~8-12 cm)
const int SLOW_KICK_PWM     = 180;   // Kick PWM for slow-phase pulses (overcomes static friction)
const int SLOW_CRAWL_PWM    = 70;    // Sustained crawl PWM for slow-phase pulses (above motor stall threshold)

// ---------------- STATE ----------------
enum Mode { MANUAL, RPC_AUTO };
enum PulsePhase { PHASE_KICK, PHASE_ROLL, PHASE_BRAKE, PHASE_SETTLE, PHASE_DONE };

Mode mode = MANUAL;                  // Default to MANUAL on boot
PulsePhase pulsePhase = PHASE_DONE;

unsigned long pulseStart = 0;
unsigned long lastSense = 0, lastTelem = 0, lastCmd = 0;

int cellPulsesRemaining = 0;
bool advancingCell = false;
int pulseBiasL = 0, pulseBiasR = 0;

int dL = MAX_CM, dC = MAX_CM, dR = MAX_CM;
int speed = 100;                     // Manual mode speed (0-255, default 100 = minimum level 1)

// Elapsed time since `t`. Returns 0 instead of wrapping around when `t` was captured
// after `now` (e.g. a timestamp taken by millis() inside a command handler).
unsigned long since(unsigned long now, unsigned long t)
{
  return ((long)(now - t) < 0) ? 0UL : (now - t);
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

void readSensors()          { sampleSensors(false); }  // fast: continuous sensing and telemetry
void readSensorsFiltered()  { sampleSensors(true);  }  // median of 3: ACKs and end-of-pulse stop decisions

void sendTelemetry()
{
  char buf[40];
  snprintf(buf, sizeof(buf), "L:%d C:%d R:%d M:%c", dL, dC, dR, mode == RPC_AUTO ? 'A' : 'M');
  bt.println(buf);
  Serial.println(buf);
}

void sendAck(const char* action)
{
  readSensorsFiltered();
  char buf[50];
  snprintf(buf, sizeof(buf), "ACK:DONE %s L:%d C:%d R:%d", action, dL, dC, dR);
  bt.println(buf);
  Serial.println(buf);
  lastTelem = millis();  // Reset telemetry timer to prevent transmission collision with next command
}

// ---------------- PULSED STEP GENERATOR ----------------
int pulseKickPwr = KICK_PWM;
int pulseCrawlPwr = CRAWL_PWM;

void startPulse(int biasL, int biasR, int kickPwr, int crawlPwr)
{
  pulseBiasL = biasL;
  pulseBiasR = biasR;
  pulseKickPwr = kickPwr;
  pulseCrawlPwr = crawlPwr;
  pulseStart = millis();
  pulsePhase = PHASE_KICK;
}

bool updatePulse(unsigned long now)
{
  unsigned long elapsed = since(now, pulseStart);

  switch (pulsePhase)
  {
    case PHASE_KICK:
      driveSpeed(1, 1, pulseKickPwr + pulseBiasR, pulseKickPwr + pulseBiasL);
      if (elapsed >= KICK_MS) pulsePhase = PHASE_ROLL;
      break;

    case PHASE_ROLL:
      driveSpeed(1, 1, pulseCrawlPwr + pulseBiasR, pulseCrawlPwr + pulseBiasL);
      if (elapsed >= KICK_MS + PULSE_ROLL_MS) pulsePhase = PHASE_BRAKE;
      break;

    case PHASE_BRAKE:
      brake();
      if (elapsed >= KICK_MS + PULSE_ROLL_MS + BRAKE_MS) pulsePhase = PHASE_SETTLE;
      break;

    case PHASE_SETTLE:
      brake();
      if (elapsed >= KICK_MS + PULSE_ROLL_MS + BRAKE_MS + SETTLE_MS) {
        readSensorsFiltered();
        sendTelemetry();              // Stream live sensor update after each pulse
        pulsePhase = PHASE_DONE;
        return true;
      }
      break;

    case PHASE_DONE:
      return true;
  }
  return false;
}

// ---------------- CELL STEPPER & COMMAND HANDLING ----------------
void startAdvanceCell()
{
  cellPulsesRemaining = CELL_FAST_PULSES + CELL_SLOW_PULSES;
  advancingCell = true;
  startPulse(0, 0, KICK_PWM, CRAWL_PWM);  // Start in fast phase
}

void updateAdvanceCell(unsigned long now)
{
  if (!advancingCell) return;

  if (updatePulse(now)) {
    cellPulsesRemaining--;

    // Safety check: stop advance immediately if front wall is reached
    if (dC <= FRONT_STOP_CM || cellPulsesRemaining <= 0) {
      advancingCell = false;
      brake();
      sendAck("N");
    } else {
      // Calculate corridor centering bias for next pulse
      int biasL = 0, biasR = 0;
      if (dR < SIDE_MIN_CM) {
        biasL = -STEER_BIAS; biasR = STEER_BIAS;
      } else if (dL < SIDE_MIN_CM) {
        biasL = STEER_BIAS; biasR = -STEER_BIAS;
      } else if (dL < OPEN_CM && dR < OPEN_CM) {
        if (dR - dL > BALANCE_CM) {
          biasL = STEER_BIAS; biasR = -STEER_BIAS;
        } else if (dL - dR > BALANCE_CM) {
          biasL = -STEER_BIAS; biasR = STEER_BIAS;
        }
      }

      // Two-phase speed selection: fast bulk, then slow precision approach
      if (cellPulsesRemaining > CELL_SLOW_PULSES) {
        startPulse(biasL, biasR, KICK_PWM, CRAWL_PWM);
      } else {
        startPulse(biasL, biasR, SLOW_KICK_PWM, SLOW_CRAWL_PWM);
      }
    }
  }
}

void handleCommands()
{
  while (bt.available() || Serial.available())
  {
    char c = bt.available() ? bt.read() : Serial.read();
    c = toupper(c);

    // High-Level RPC Actions from Python Brain
    if (c == 'N') {
      mode = RPC_AUTO;
      if (!advancingCell) {
        startAdvanceCell();
      }
    }
    else if (c == 'L') {
      mode = RPC_AUTO;
      advancingCell = false;
      spin(-1, TURN_PWM);
      delay(TURN_90_MS);
      brake();
      delay(SETTLE_MS);
      sendAck("L");
    }
    else if (c == 'R') {
      mode = RPC_AUTO;
      advancingCell = false;
      spin(1, TURN_PWM);
      delay(TURN_90_MS);
      brake();
      delay(SETTLE_MS);
      sendAck("R");
    }
    else if (c == 'U') {
      mode = RPC_AUTO;
      advancingCell = false;
      spin(1, TURN_PWM);
      delay(2 * TURN_90_MS);
      brake();
      delay(SETTLE_MS);
      sendAck("U");
    }
    else if (c == 'S' || c == ' ') {
      // Emergency Stop / Brake
      advancingCell = false;
      brake();
      bt.println("ACK:STOP");
      Serial.println("ACK:STOP");
    }
    else if (c == 'M') {
      mode = MANUAL;
      advancingCell = false;
      brake();
      bt.println("MODE: MANUAL");
      Serial.println("MODE: MANUAL");
    }
    else if (c == 'P') {
      mode = RPC_AUTO;
      bt.println("MODE: RPC_AUTO");
      Serial.println("MODE: RPC_AUTO");
    }
    else if (c == 'T') {
      spin(1, TURN_PWM);
      delay(TURN_90_MS);
      brake();
      delay(SETTLE_MS);
      sendAck("T");
    }
    else if (c == '<' || c == '[') {
      spin(-1, TURN_PWM);
      delay(NUDGE_MS);
      brake();
      delay(SETTLE_MS);
      sendAck("<");
    }
    else if (c == '>' || c == ']') {
      spin(1, TURN_PWM);
      delay(NUDGE_MS);
      brake();
      delay(SETTLE_MS);
      sendAck(">");
    }
    else if (c >= '1' && c <= '9') {
      speed = map(c - '0', 1, 9, 100, 255);
      bt.print("SPEED: "); bt.println(speed);
      Serial.print("SPEED: "); Serial.println(speed);
    }
    // Manual movement commands: auto-switch to MANUAL mode on receipt!
    // 'A'/'D' = continuous spin left/right. 'L'/'R' are reserved for the 90-degree RPC turns above.
    else if (c == 'F' || c == 'B' || c == 'A' || c == 'D' || c == 'G' || c == 'I' || c == 'H' || c == 'J')
    {
      mode = MANUAL;
      advancingCell = false;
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
  bt.println("Ready - Manual & RPC Controller");
  Serial.println("Ready - Manual & RPC Controller");
}

void loop()
{
  handleCommands();
  unsigned long now = millis();   // after handleCommands(), so timestamps set there are never newer than now

  // If executing a cell advance, update its pulsed steps
  if (advancingCell) {
    updateAdvanceCell(now);
  }
  // When idle (not in the middle of a forward pulse), sample sensors periodically in BOTH modes!
  else if (since(now, lastSense) >= SENSE_MS) {
    lastSense = now;
    readSensors();
  }

  // Periodic telemetry stream in both modes
  if (since(now, lastTelem) >= TELEM_MS) {
    lastTelem = now;
    sendTelemetry();
  }

  // Dead-man watchdog for manual driving (stops motors if no command received for 400 ms)
  if (mode == MANUAL && !advancingCell && since(now, lastCmd) > MANUAL_TIMEOUT_MS) {
    brake();
  }
}
