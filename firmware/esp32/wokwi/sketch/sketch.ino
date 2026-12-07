#if __has_include(<esp_arduino_version.h>)
  #include <esp_arduino_version.h>
#endif

// ============================================================
//  FARM NPK TANK - ESP32 Wokwi Simulation (Zero External Libraries)
//  - 4 synchronized tracked wheels (left pair + right pair)
//  - 3-needle soil NPK probe lift actuator (Servo on GPIO 23 via LEDC PWM)
//  - Custom NPK UART sensor on Serial2 (RX=16, TX=17)
// ============================================================

// ---------- Tracked Wheel Motor Pins ----------
// Left side tracks (drv1 -> stepper2 Front-Left, drv2 -> stepper4 Rear-Left)
#define FL_STEP 32
#define FL_DIR  33
#define RL_STEP 25
#define RL_DIR  26

// Right side tracks (drv3 -> stepper1 Front-Right, drv4 -> stepper3 Rear-Right)
#define FR_STEP 27
#define FR_DIR  14
#define RR_STEP 18
#define RR_DIR  19

// Direction polarity for forward motion (flip if a side spins opposite)
#define LEFT_FWD_DIR  LOW
#define RIGHT_FWD_DIR HIGH

// Step timing (microseconds per half-pulse; larger = slower)
#define STEP_DELAY_US 1500
#define DRIVE_STEPS   200   // 200 steps = 1 full revolution
#define TURN_STEPS    120   // Steps for a ~90 deg skid-steer turn

// ---------- 3-Needle NPK Probe Lift Servo (Built-in LEDC PWM) ----------
#define PROBE_SERVO_PIN  23
#define PROBE_UP_ANGLE   0     // Needles raised safely above ground
#define PROBE_DOWN_ANGLE 90    // Needles pushed into soil
#define SERVO_LEDC_CH    0
#define SERVO_FREQ_HZ    50    // Standard 50 Hz RC servo signal (20 ms period)
#define SERVO_RES_BITS   16    // 16-bit PWM resolution

int currentProbeAngle = PROBE_UP_ANGLE;
bool probeIsDown = false;

// ---------- NPK Sensor (UART2) ----------
#define NPK_RX_PIN 16
#define NPK_TX_PIN 17
const uint8_t CMD_N = 0x01;
const uint8_t CMD_P = 0x03;
const uint8_t CMD_K = 0x05;

// ---------- Patrol State ----------
bool autoPatrol = true;
int samplePoint = 0;

// ============================================================
//  PROBE ACTUATOR FUNCTIONS (3-Needle Lift/Insert)
// ============================================================
void writeServoAngle(int angle) {
  angle = constrain(angle, 0, 180);
  uint32_t pulseUs = 500UL + ((uint32_t)angle * 1900UL) / 180UL; // 500..2400 us
  uint32_t duty = (pulseUs * 65536UL) / 20000UL;                 // 16-bit duty @ 50 Hz
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PROBE_SERVO_PIN, duty);
#else
  ledcWrite(SERVO_LEDC_CH, duty);
#endif
}

void moveProbeSmooth(int targetAngle) {
  int step = (targetAngle > currentProbeAngle) ? 2 : -2;
  while (currentProbeAngle != targetAngle) {
    currentProbeAngle += step;
    if ((step > 0 && currentProbeAngle > targetAngle) ||
        (step < 0 && currentProbeAngle < targetAngle)) {
      currentProbeAngle = targetAngle;
    }
    writeServoAngle(currentProbeAngle);
    delay(15);
  }
}

void raiseProbe() {
  if (!probeIsDown && currentProbeAngle == PROBE_UP_ANGLE) return;
  Serial.println("[PROBE] Raising 3-needle NPK sensor...");
  moveProbeSmooth(PROBE_UP_ANGLE);
  probeIsDown = false;
  Serial.println("[PROBE] Needles UP (safe to drive).");
}

void lowerProbe() {
  if (probeIsDown && currentProbeAngle == PROBE_DOWN_ANGLE) return;
  Serial.println("[PROBE] Lowering 3-needle NPK sensor into soil...");
  moveProbeSmooth(PROBE_DOWN_ANGLE);
  probeIsDown = true;
  delay(400); // Allow soil contact to stabilize
  Serial.println("[PROBE] Needles inserted in soil.");
}

// ============================================================
//  SYNCHRONIZED 4-TRACK TANK DRIVE
// ============================================================
void driveTracks(bool leftForward, bool rightForward, int steps) {
  // Safety interlock: NEVER drive while needles are in the soil!
  if (probeIsDown) {
    Serial.println("[SAFETY] Probe is in soil! Retracting before moving...");
    raiseProbe();
  }

  digitalWrite(FL_DIR, leftForward  ? LEFT_FWD_DIR  : !LEFT_FWD_DIR);
  digitalWrite(RL_DIR, leftForward  ? LEFT_FWD_DIR  : !LEFT_FWD_DIR);
  digitalWrite(FR_DIR, rightForward ? RIGHT_FWD_DIR : !RIGHT_FWD_DIR);
  digitalWrite(RR_DIR, rightForward ? RIGHT_FWD_DIR : !RIGHT_FWD_DIR);

  for (int i = 0; i < steps; i++) {
    // Pulse all 4 tracks simultaneously
    digitalWrite(FL_STEP, HIGH);
    digitalWrite(RL_STEP, HIGH);
    digitalWrite(FR_STEP, HIGH);
    digitalWrite(RR_STEP, HIGH);
    delayMicroseconds(STEP_DELAY_US);

    digitalWrite(FL_STEP, LOW);
    digitalWrite(RL_STEP, LOW);
    digitalWrite(FR_STEP, LOW);
    digitalWrite(RR_STEP, LOW);
    delayMicroseconds(STEP_DELAY_US);

    // Allow manual Serial command to interrupt auto movement
    if (Serial.available()) break;
  }
}

void moveForward(int steps = DRIVE_STEPS) {
  Serial.println("[TANK] Driving FORWARD (all 4 tracks)...");
  driveTracks(true, true, steps);
}

void moveBackward(int steps = DRIVE_STEPS) {
  Serial.println("[TANK] Driving BACKWARD (all 4 tracks)...");
  driveTracks(false, false, steps);
}

void turnLeft(int steps = TURN_STEPS) {
  Serial.println("[TANK] Turning LEFT (skid-steer)...");
  driveTracks(false, true, steps);
}

void turnRight(int steps = TURN_STEPS) {
  Serial.println("[TANK] Turning RIGHT (skid-steer)...");
  driveTracks(true, false, steps);
}

// ============================================================
//  NPK SENSOR READING & SOIL STATUS
// ============================================================
int readNpkByte(uint8_t cmd) {
  while (Serial2.available()) Serial2.read(); // Flush stale bytes
  Serial2.write(cmd);

  unsigned long start = millis();
  while (!Serial2.available()) {
    if (millis() - start > 400) return -1; // Timeout
    delay(5);
  }
  return Serial2.read();
}

const char* nutrientStatus(int val) {
  if (val < 0)  return "ERR";
  if (val < 30) return "LOW";
  if (val <= 70) return "OPTIMAL";
  return "HIGH";
}

void measureSoilNPK() {
  samplePoint++;
  Serial.println("----------------------------------------");
  Serial.printf("[SAMPLE #%d] Starting soil measurement\n", samplePoint);

  // 1) Lower the 3 needles into the soil
  lowerProbe();

  // 2) Query N, P, K from the custom chip
  int nVal = readNpkByte(CMD_N);
  delay(100);
  int pVal = readNpkByte(CMD_P);
  delay(100);
  int kVal = readNpkByte(CMD_K);

  // 3) Print results
  if (nVal < 0 || pVal < 0 || kVal < 0) {
    Serial.println("[NPK] Sensor timeout! Check chip1 wiring (GPIO 16/17).");
  } else {
    Serial.printf("  Nitrogen   (N): %3d mg/kg  [%s]\n", nVal, nutrientStatus(nVal));
    Serial.printf("  Phosphorus (P): %3d mg/kg  [%s]\n", pVal, nutrientStatus(pVal));
    Serial.printf("  Potassium  (K): %3d mg/kg  [%s]\n", kVal, nutrientStatus(kVal));
  }

  // 4) Retract the 3 needles before driving away
  raiseProbe();
  Serial.println("----------------------------------------");
}

// ============================================================
//  SERIAL COMMAND MENU
// ============================================================
void printHelp() {
  Serial.println("\n=== FARM NPK TANK CONTROLS ===");
  Serial.println("  w = Forward     s = Backward");
  Serial.println("  a = Turn Left   d = Turn Right");
  Serial.println("  m = Measure NPK (lower -> read -> raise)");
  Serial.println("  u = Probe UP    j = Probe DOWN");
  Serial.println("  p = Toggle Auto Farm Patrol (ON/OFF)");
  Serial.println("==============================\n");
}

void handleSerialCommand(char cmd) {
  cmd = tolower(cmd);
  if (cmd == '\n' || cmd == '\r' || cmd == ' ') return;

  if (cmd == 'p') {
    autoPatrol = !autoPatrol;
    Serial.printf("[MODE] Auto Farm Patrol: %s\n", autoPatrol ? "ON" : "OFF");
    return;
  }

  // Any manual command pauses auto patrol
  if (autoPatrol) {
    autoPatrol = false;
    Serial.println("[MODE] Switched to MANUAL mode (press 'p' for Auto Patrol).");
  }

  switch (cmd) {
    case 'w': moveForward();    break;
    case 's': moveBackward();   break;
    case 'a': turnLeft();       break;
    case 'd': turnRight();      break;
    case 'm': measureSoilNPK(); break;
    case 'u': raiseProbe();     break;
    case 'j': lowerProbe();     break;
    case 'h': printHelp();      break;
    default:
      Serial.printf("[CMD] Unknown command '%c' (press 'h' for help)\n", cmd);
      break;
  }
}

// ============================================================
//  SETUP & MAIN LOOP
// ============================================================
void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1, NPK_RX_PIN, NPK_TX_PIN);

  // Configure 4 stepper drivers
  pinMode(FL_STEP, OUTPUT); pinMode(FL_DIR, OUTPUT);
  pinMode(RL_STEP, OUTPUT); pinMode(RL_DIR, OUTPUT);
  pinMode(FR_STEP, OUTPUT); pinMode(FR_DIR, OUTPUT);
  pinMode(RR_STEP, OUTPUT); pinMode(RR_DIR, OUTPUT);

  // Configure 3-needle probe lift servo (built-in ESP32 LEDC PWM)
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PROBE_SERVO_PIN, SERVO_FREQ_HZ, SERVO_RES_BITS);
#else
  ledcSetup(SERVO_LEDC_CH, SERVO_FREQ_HZ, SERVO_RES_BITS);
  ledcAttachPin(PROBE_SERVO_PIN, SERVO_LEDC_CH);
#endif
  writeServoAngle(PROBE_UP_ANGLE);
  delay(400);

  Serial.println("\nFarm NPK Tank Ready!");
  printHelp();
  Serial.println("[MODE] Starting Auto Farm Patrol (send any key to take manual control)...");
}

void loop() {
  if (Serial.available()) {
    handleSerialCommand(Serial.read());
    return;
  }

  if (autoPatrol) {
    // 1) Drive to next field spot
    moveForward(DRIVE_STEPS);
    if (Serial.available()) return;
    delay(300);

    // 2) Stop, insert 3 needles, read N/P/K, lift needles
    measureSoilNPK();
    if (Serial.available()) return;
    delay(500);

    // 3) Every 2 samples, turn to sweep the next farm lane
    if (samplePoint % 2 == 0) {
      turnRight(TURN_STEPS);
      if (Serial.available()) return;
      delay(300);
    }
  }
}


