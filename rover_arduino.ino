#include <SoftwareSerial.h>

// ===== PIN DEFINITIONS =====
// PWM-capable pins for speed control
#define ENA 3   // PWM pin D3 → L298N ENA (left pair speed)
#define ENB 5   // PWM pin D5 → L298N ENB (right pair speed)

// Direction pins
#define IN1 6   // D6 → L298N IN1
#define IN2 7   // D7 → L298N IN2
#define IN3 8   // D8 → L298N IN3
#define IN4 9   // D9 → L298N IN4

// Peripherals
#define BUZZER 2  // D2 — must NOT be D8 (conflicts with IN3)

// ===== CONFIGURATION =====
#define DEFAULT_SPEED 180   // Default PWM (0–255)
#define MIN_SPEED     80    // Minimum usable PWM
#define MAX_SPEED     255   // Maximum PWM
#define SOFT_START_STEP  15 // PWM increment per soft-start step
#define SOFT_START_DELAY 20 // ms between soft-start steps
#define HEARTBEAT_TIMEOUT 600  // ms — stop motors if no heartbeat for 600ms (3x safety margin over 200ms interval)
#define MOTION_TIMEOUT   10000  // ms — auto-stop after 10s of continuous same-direction motion
#define COAST_DELAY_REVERSE 80  // ms coast for full reversal (F↔B)
#define COAST_DELAY_TURN    40  // ms coast for turn transitions

// ===== STATE =====
SoftwareSerial espSerial(10, 11); // RX=D10, TX=D11 → ESP32-CAM GPIO12/GPIO13

int  currentSpeed   = DEFAULT_SPEED;
int  currentPWM_A   = 0;  // current PWM on ENA
int  currentPWM_B   = 0;  // current PWM on ENB
unsigned long lastCmdTime       = 0;
unsigned long lastHeartbeatTime = 0;
bool motorsRunning  = false;
bool heartbeatActive = false;  // becomes true after first 'K' received
int  driveTrim      = 0;       // L/R trim from ESP32 calibration (-50 to +50)
unsigned long motionStartTime = 0;  // when current continuous motion began
char lastMotionDir  = 'S';          // last motion direction for watchdog

// Direction tracking — stores last direction pin states to detect reversals
int prevDir[4] = {0, 0, 0, 0};  // IN1, IN2, IN3, IN4

void setup() {
  // Motor pins
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Buzzer
  pinMode(BUZZER, OUTPUT);

  // Serial
  espSerial.begin(9600);
  Serial.begin(9600);

  // Stop motors at startup
  stopMotors();

  // Startup beep pattern (two short beeps)
  buzz(100);
  delay(100);
  buzz(100);

  Serial.println(F("4WD Land Rover — Arduino Ready"));
  Serial.println(F("Waiting for ESP32 heartbeat..."));
}

void loop() {
  // Process incoming commands from ESP32-CAM
  if (espSerial.available()) {
    char cmd = espSerial.read();

    switch (cmd) {
      // === Heartbeat keep-alive ===
      case 'K':
        lastHeartbeatTime = millis();
        lastCmdTime = millis();  // heartbeat also resets command timer
        if (!heartbeatActive) {
          heartbeatActive = true;
          Serial.println(F("Heartbeat received — ESP32 link active"));
        }
        break;

      // === Movement commands ===
      case 'F': moveForward();  lastCmdTime = millis(); trackMotion('F'); break;
      case 'B': moveBackward(); lastCmdTime = millis(); trackMotion('B'); break;
      case 'L': turnLeft();     lastCmdTime = millis(); trackMotion('L'); break;
      case 'R': turnRight();    lastCmdTime = millis(); trackMotion('R'); break;
      case 'S': stopMotors();   lastCmdTime = millis(); trackMotion('S'); break;

      // Speed control: '1'–'9' mapped to speed levels
      case '1': setSpeed(map(1, 1, 9, MIN_SPEED, MAX_SPEED)); break;
      case '2': setSpeed(map(2, 1, 9, MIN_SPEED, MAX_SPEED)); break;
      case '3': setSpeed(map(3, 1, 9, MIN_SPEED, MAX_SPEED)); break;
      case '4': setSpeed(map(4, 1, 9, MIN_SPEED, MAX_SPEED)); break;
      case '5': setSpeed(map(5, 1, 9, MIN_SPEED, MAX_SPEED)); break;
      case '6': setSpeed(map(6, 1, 9, MIN_SPEED, MAX_SPEED)); break;
      case '7': setSpeed(map(7, 1, 9, MIN_SPEED, MAX_SPEED)); break;
      case '8': setSpeed(map(8, 1, 9, MIN_SPEED, MAX_SPEED)); break;
      case '9': setSpeed(MAX_SPEED); break;

      // Buzzer
      case 'H': buzz(150); break;  // Horn (kept short to avoid blocking heartbeat processing)

      // Trim from ESP32 calibration: 'T' followed by byte [0..100] (50 = center)
      case 'T': {
        unsigned long tWait = millis();
        while (!espSerial.available() && (millis() - tWait < 100)) {}
        if (espSerial.available()) {
          driveTrim = (int)espSerial.read() - 50;
          driveTrim = constrain(driveTrim, -50, 50);
          Serial.print(F("Trim set: "));
          Serial.println(driveTrim);
          if (motorsRunning) softStartTo(currentSpeed);
        }
        break;
      }

      default: break;
    }
  }

  // Heartbeat watchdog: if heartbeat was active but now missing → stop motors
  if (heartbeatActive && motorsRunning &&
      (millis() - lastHeartbeatTime > HEARTBEAT_TIMEOUT)) {
    stopMotors();
    trackMotion('S');
    Serial.println(F("Watchdog: heartbeat lost — motors stopped"));
  }

  // Motion watchdog: auto-stop after 10s continuous same-direction motion
  if (motorsRunning && lastMotionDir != 'S' &&
      (millis() - motionStartTime > MOTION_TIMEOUT)) {
    stopMotors();
    trackMotion('S');
    Serial.println(F("Motion watchdog: auto-stop (10s limit)"));
  }
}

// ===== MOTION TRACKING (for watchdog) =====
void trackMotion(char dir) {
  if (dir != lastMotionDir) {
    lastMotionDir = dir;
    motionStartTime = millis();  // reset timer on direction change
  }
}

// ===== MOVEMENT FUNCTIONS =====
void moveForward() {
  Serial.println(F(">> Forward"));
  setMotors(HIGH, LOW, HIGH, LOW);
}

void moveBackward() {
  Serial.println(F(">> Backward"));
  setMotors(LOW, HIGH, LOW, HIGH);
}

void turnLeft() {
  Serial.println(F(">> Left"));
  setMotors(LOW, HIGH, HIGH, LOW);
}

void turnRight() {
  Serial.println(F(">> Right"));
  setMotors(HIGH, LOW, LOW, HIGH);
}

void stopMotors() {
  // Kill PWM first — cut power before touching direction pins
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  // Set all direction pins LOW — true free-wheel (not active braking)
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  currentPWM_A = 0;
  currentPWM_B = 0;
  motorsRunning = false;
  prevDir[0] = 0; prevDir[1] = 0;
  prevDir[2] = 0; prevDir[3] = 0;
}

// ===== MOTOR DRIVER =====
// Checks if any motor is being asked to reverse (not just change direction)
bool isReversal(int a, int b, int c, int d) {
  // A motor reverses when its two direction pins both flip
  // Left motor: IN1/IN2 swapped, Right motor: IN3/IN4 swapped
  bool leftReversed  = (prevDir[0] != a && prevDir[1] != b);
  bool rightReversed = (prevDir[2] != c && prevDir[3] != d);
  return leftReversed || rightReversed;
}

bool isSameDirection(int a, int b, int c, int d) {
  return (prevDir[0] == a && prevDir[1] == b &&
          prevDir[2] == c && prevDir[3] == d);
}

void setMotors(int a, int b, int c, int d) {
  if (motorsRunning) {
    // Same direction? Skip coast entirely — just keep driving
    if (isSameDirection(a, b, c, d)) {
      return;
    }

    // --- SAFE COAST SEQUENCE ---
    // 1) Kill PWM (cut power to motors)
    analogWrite(ENA, 0);
    analogWrite(ENB, 0);
    // 2) Set all direction pins LOW (true free-wheel, not braking)
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    currentPWM_A = 0;
    currentPWM_B = 0;

    // 3) Wait — longer for reversals (F↔B) where back-EMF is highest
    if (isReversal(a, b, c, d)) {
      Serial.println(F("   [coast: reversal 80ms]"));
      delay(COAST_DELAY_REVERSE);
    } else {
      Serial.println(F("   [coast: turn 40ms]"));
      delay(COAST_DELAY_TURN);
    }
  }

  // Set new direction
  digitalWrite(IN1, a);
  digitalWrite(IN2, b);
  digitalWrite(IN3, c);
  digitalWrite(IN4, d);

  // Track direction for next call
  prevDir[0] = a; prevDir[1] = b;
  prevDir[2] = c; prevDir[3] = d;

  // Soft-start: ramp PWM up gradually to reduce current spikes
  // and protect the battery/boost converter
  softStartTo(currentSpeed);
  motorsRunning = true;
}

void softStartTo(int targetPWM) {
  // Apply trim: positive trim boosts right (ENB), reduces left (ENA)
  int leftTarget  = constrain(targetPWM - driveTrim, 0, MAX_SPEED);
  int rightTarget = constrain(targetPWM + driveTrim, 0, MAX_SPEED);

  int startPWM = max(currentPWM_A, currentPWM_B);

  if (startPWM >= targetPWM) {
    // Already at or above target — set immediately with trim
    analogWrite(ENA, leftTarget);
    analogWrite(ENB, rightTarget);
    currentPWM_A = leftTarget;
    currentPWM_B = rightTarget;
    return;
  }

  // Gradual ramp-up (apply trim at each step)
  for (int pwm = startPWM; pwm <= targetPWM; pwm += SOFT_START_STEP) {
    analogWrite(ENA, constrain(pwm - driveTrim, 0, MAX_SPEED));
    analogWrite(ENB, constrain(pwm + driveTrim, 0, MAX_SPEED));
    delay(SOFT_START_DELAY);
  }
  // Ensure we hit exact target with trim
  analogWrite(ENA, leftTarget);
  analogWrite(ENB, rightTarget);
  currentPWM_A = leftTarget;
  currentPWM_B = rightTarget;
}

// ===== SPEED CONTROL =====
void setSpeed(int speed) {
  currentSpeed = constrain(speed, MIN_SPEED, MAX_SPEED);
  Serial.print(F("Speed set to: "));
  Serial.println(currentSpeed);

  // If motors are currently running, update speed immediately
  if (motorsRunning) {
    softStartTo(currentSpeed);
  }
}

// ===== BUZZER =====
void buzz(int ms) {
  digitalWrite(BUZZER, HIGH);
  delay(ms);
  digitalWrite(BUZZER, LOW);
}
