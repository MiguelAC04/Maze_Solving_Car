#include <SoftwareSerial.h>

// ---------------- PINS ----------------
SoftwareSerial bt(A0, A1);                 // Arduino RX = A0, TX = A1
const int M1A = 5, M1B = 4;                // IN1, IN2 -> motor 1 (right wheel)
const int M2A = 3, M2B = 2;                // IN3, IN4 -> motor 2 (left wheel)
const int TRIG_R = 11, ECHO_R = 12;
const int TRIG_C = 9,  ECHO_C = 10;
const int TRIG_L = 7,  ECHO_L = 8;

// ------------- TUNABLE CONSTANTS -------------
const int MAX_CM        = 100;   // readings are clipped to this range
const int FRONT_STOP_CM = 8;     // wall in front (kept well above the 2 cm limit)
const int OPEN_CM       = 20;    // side farther than this = opening (> corridor width)
const int SIDE_MIN_CM   = 4;     // too close to a side wall -> steer away
const int BALANCE_CM    = 3;     // tolerated left/right difference when centering
const int EXIT_CM       = 60;    // all three sensors beyond this = out of the maze

const unsigned long TURN_90_MS   = 350;   // CALIBRATE on your car
const unsigned long ADVANCE_MS   = 250;   // drive forward before turning (center the car on the junction)
const unsigned long POST_TURN_MS = 400;   // drive forward after turning (leave the junction)
const unsigned long SENSE_MS     = 80;
const unsigned long TELEM_MS     = 200;
const unsigned long MANUAL_TIMEOUT_MS = 400;

// ---------------- STATE ----------------
enum Mode  { MANUAL, AUTO };
enum State { FOLLOW, PRE_TURN, TURNING, POST_TURN };

Mode  mode  = MANUAL;
State state = FOLLOW;
unsigned long stateStart = 0, lastSense = 0, lastTelem = 0, lastCmd = 0;
unsigned long turnMs = 0;
int turnDir = 1;                 // +1 = right, -1 = left
int dL = MAX_CM, dC = MAX_CM, dR = MAX_CM;

// ---------------- MOTORS ----------------
int speed = 200;                       // 0-255 (255 = full power)

// dir: 1 forward, -1 reverse, 0 stop. pwmPin must be a PWM-capable pin.
void motor(int pwmPin, int plainPin, int dir)
{
  if (dir > 0)      { analogWrite(pwmPin, speed);       digitalWrite(plainPin, LOW);  }
  else if (dir < 0) { analogWrite(pwmPin, 255 - speed); digitalWrite(plainPin, HIGH); }  // inverted PWM
  else              { digitalWrite(pwmPin, HIGH);       digitalWrite(plainPin, HIGH); }  // brake
}

void drive(int m1, int m2)
{
  motor(M1A, M1B, m1);                 // M1A = D5 (PWM), M1B = D4
  motor(M2A, M2B, m2);                 // M2A = D3 (PWM), M2B = D2
}
void steerLeft()  { drive(1, 0); }   // only right wheel runs -> curves left
void steerRight() { drive(0, 1); }   // only left wheel runs  -> curves right

// ---------------- SENSORS ----------------
int readCm(int trig, int echo)
{
  digitalWrite(trig, LOW);  delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long us = pulseIn(echo, HIGH, 6000UL);   // timeout ~ 100 cm
  if (us == 0) return MAX_CM;                        // no echo = nothing in range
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
  Serial.println(buf);                               // same line on the USB monitor
}

// ---------------- COMMANDS ----------------
void enter(State s) { state = s; stateStart = millis(); }

void handleCommands()
{
  while (bt.available() || Serial.available())
  {
    char c = bt.available() ? bt.read() : Serial.read();
    c = toupper(c);

    if (c == 'P')      { mode = AUTO;   enter(FOLLOW); bt.println("MODE: AUTONOMOUS"); }
    else if (c == 'M') { mode = MANUAL; drive(0, 0);   bt.println("MODE: MANUAL"); }
    else if (c >= '1' && c <= '9')
    {
      speed = map(c - '0', 1, 9, 100, 255);       // keys 1..9 -> power 100..255
      bt.print("SPEED: "); bt.println(speed);
    }
    else if (mode == MANUAL)
    {
      lastCmd = millis();
      switch (c)
      {
        case 'F': drive( 1,  1); break;   // forward
        case 'B': drive(-1, -1); break;   // reverse
        case 'L': drive( 1, -1); break;   // spin left
        case 'R': drive(-1,  1); break;   // spin right
        case 'G': drive( 1,  0); break;   // forward-left
        case 'I': drive( 0,  1); break;   // forward-right
        case 'H': drive(-1,  0); break;   // reverse-left
        case 'J': drive( 0, -1); break;   // reverse-right
        case 'S': drive( 0,  0); break;   // stop
      }
    }
  }
}

// ---------------- AUTONOMOUS (right-hand rule) ----------------
void spin(int dir) { if (dir > 0) drive(-1, 1); else drive(1, -1); }

void autonomous(unsigned long now)
{
  switch (state)
  {
    case FOLLOW:
      if (dL > EXIT_CM && dC > EXIT_CM && dR > EXIT_CM) {      // open space everywhere
        drive(0, 0); mode = MANUAL; bt.println("EXIT FOUND"); return;
      }
      if (dR > OPEN_CM) {                                      // 1) right is open: turn right
        turnDir = 1; turnMs = TURN_90_MS;
        enter(dC > FRONT_STOP_CM + 5 ? PRE_TURN : TURNING);    //    skip advance if front is close
      }
      else if (dC < FRONT_STOP_CM) {                           // 2) front blocked
        if (dL > OPEN_CM) { turnDir = -1; turnMs = TURN_90_MS; }       // turn left
        else              { turnDir =  1; turnMs = 2 * TURN_90_MS; }   // dead end: U-turn
        enter(TURNING);
      }
      else {                                                   // 3) go straight, keep centered
        if      (dR < SIDE_MIN_CM)                      steerLeft();
        else if (dL < SIDE_MIN_CM)                      steerRight();
        else if (dL < OPEN_CM && dR - dL >  BALANCE_CM) steerRight();
        else if (dL < OPEN_CM && dL - dR >  BALANCE_CM) steerLeft();
        else                                            drive(1, 1);
      }
      break;

    case PRE_TURN:
      drive(1, 1);
      if (dC < FRONT_STOP_CM || now - stateStart >= ADVANCE_MS) enter(TURNING);
      break;

    case TURNING:
      spin(turnDir);
      if (now - stateStart >= turnMs) enter(POST_TURN);
      break;

    case POST_TURN:                                            // ignore openings while leaving the junction
      drive(1, 1);
      if (dC < FRONT_STOP_CM || now - stateStart >= POST_TURN_MS) enter(FOLLOW);
      break;
  }
}

// ---------------- SETUP / LOOP ----------------
void setup()
{
  Serial.begin(9600);
  bt.begin(9600);
  pinMode(M1A, OUTPUT); pinMode(M1B, OUTPUT);
  pinMode(M2A, OUTPUT); pinMode(M2B, OUTPUT);
  pinMode(TRIG_R, OUTPUT); pinMode(ECHO_R, INPUT);
  pinMode(TRIG_C, OUTPUT); pinMode(ECHO_C, INPUT);
  pinMode(TRIG_L, OUTPUT); pinMode(ECHO_L, INPUT);
  drive(0, 0);
  bt.println("Ready - P: autonomous, M: manual");
}

void loop()
{
  unsigned long now = millis();
  handleCommands();

  if (now - lastSense >= SENSE_MS) { lastSense = now; readSensors(); }
  if (now - lastTelem >= TELEM_MS) { lastTelem = now; sendTelemetry(); }

  if (mode == AUTO) autonomous(now);
  else if (now - lastCmd > MANUAL_TIMEOUT_MS) drive(0, 0);     // dead-man watchdog
}