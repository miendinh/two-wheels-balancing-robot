#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_tockn.h>
#include <Dabble.h>

// ==================== Forward Declarations ====================
void initializeHardware();
void initializeMotorPins();
void initializeEncoders();
void initializeMPU6050();
void runMotorTests();
void testMotor(const char* description, int leftSpeed, int rightSpeed, int duration);
void stopAllMotors();
void printStartupInfo();
void runMPU6050AxisTest();
void runBalancingLoop();
void readAngle();
void calculatePID();
void controlMotors();
void setMotors(int leftSpeed, int rightSpeed);
void calibrateSensor();
void leftEncoderISR();
void rightEncoderISR();
void readJoystick();
void processPIDTuning();
void logEncoderData();

// ==================== Pin Configuration ====================
// HM-10 Bluetooth Pins
constexpr uint8_t HM10_RX = 12;  // Arduino pin 12 → HM-10 TX
constexpr uint8_t HM10_TX = 13;  // Arduino pin 13 → HM-10 RX (use voltage divider)

// L298N Motor Driver Pins
constexpr uint8_t ENA = 5;   // PWM pin for Motor A (left motor)
constexpr uint8_t IN1 = 6;   // Direction pin 1 for Motor A
constexpr uint8_t IN2 = 7;   // Direction pin 2 for Motor A
constexpr uint8_t IN3 = 8;   // Direction pin 1 for Motor B
constexpr uint8_t IN4 = 9;   // Direction pin 2 for Motor B
constexpr uint8_t ENB = 10;  // PWM pin for Motor B (right motor)

// Encoder Pins
constexpr uint8_t ENCODER_LEFT_A = 2;   // Interrupt pin
constexpr uint8_t ENCODER_LEFT_B = 4;   // Digital pin
constexpr uint8_t ENCODER_RIGHT_A = 3;  // Interrupt pin
constexpr uint8_t ENCODER_RIGHT_B = 11; // Digital pin

// ==================== Configuration Constants ====================
// PID Tuning Constants
// Conservative: Kp=20.0, Ki=0.3, Kd=0.8 (very stable, slower response)
// Balanced: Kp=50.0, Ki=3.0, Kd=2.5 (good stability, moderate response)
// Aggressive: Kp=50.0, Ki=3.0, Kd=2.5 (fast response, needs careful tuning)
float Kp = 45.0;  // Proportional gain - main stability force
float Ki = 0.8;   // Integral gain - eliminates drift (keep LOW!)
float Kd = 3.0;   // Derivative gain - dampens oscillations

// Motor Configuration
constexpr int MIN_PWM = 100;              // Minimum PWM to overcome motor friction
constexpr int MAX_PWM = 255;              // Maximum PWM value
constexpr int TEST_MOTOR_SPEED = 200;     // Speed for motor testing
constexpr int TEST_DURATION_MS = 3000;    // Duration for each motor test phase
constexpr int TEST_PAUSE_MS = 1000;       // Pause between test phases

// Bluetooth Control
constexpr bool BLUETOOTH_ENABLED = false; // Disable Bluetooth during motor test
constexpr float MAX_LEAN_ANGLE = 12.0;    // Maximum lean angle from joystick (degrees)
constexpr float MAX_TURN_RATE = 30.0;     // Maximum turn rate (speed differential)

// Debug and Test Modes
constexpr bool TEST_MODE = false;         // MOTOR TEST MODE
constexpr bool TEST_MPU6050 = false;      // MPU6050 axes orientation test
constexpr bool PID_TUNING_MODE = false;   // Enable PID tuning via Serial
constexpr bool VERBOSE_LOGGING = false;   // Enable verbose debug logging

// Safety Limits
constexpr float FALL_ANGLE_THRESHOLD = 45.0;     // Degrees - stop motors if robot falls
constexpr float INTEGRAL_LIMIT = 100.0;          // Anti-windup limit
constexpr float ANTI_WINDUP_TURN_RATE = 15.0;    // Turn rate threshold for anti-windup
constexpr float ANTI_WINDUP_FACTOR = 0.8;        // Integral reduction during turns

// Timing Constants
constexpr unsigned long LOOP_INTERVAL_MS = 10;      // 10ms loop (100Hz)
constexpr unsigned long MPU_TEST_INTERVAL = 100;    // MPU test print interval
constexpr unsigned long STATUS_PRINT_INTERVAL = 500; // Status print interval
constexpr int JOYSTICK_DEADZONE = 1;                // Joystick center deadzone

// ==================== Global State ====================
MPU6050 mpu(Wire);

// PID Variables
float baseSetpoint = 0.0;      // Base target angle (upright position)
float joystickSetpoint = 0.0;  // Adjustment from joystick
float setpoint = 0.0;          // Combined target angle
float input = 0.0;             // Current angle
float output = 0.0;            // Motor speed from PID
float error = 0.0;
float lastError = 0.0;
float integral = 0.0;
float derivative = 0.0;

// Control Variables
float turnRate = 0.0;          // Turning rate from joystick
float angle = 0.0;             // Current tilt angle

// Encoder State
volatile long encoderLeftCount = 0;
volatile long encoderRightCount = 0;

// Timing
unsigned long lastTime = 0;
float dt = 0.01;               // Delta time in seconds

// ==================== Setup ====================
void setup() {
  Serial.begin(115200);
  
  initializeHardware();
  printStartupInfo();
  
  if (TEST_MODE) {
    runMotorTests();
  }
  
  lastTime = millis();
}

// ==================== Main Loop ====================
void loop() {
  if (TEST_MPU6050) {
    runMPU6050AxisTest();
    return;
  }
  
  if (TEST_MODE) {
    // Continuous motor testing
    static int phase = 0;
    static unsigned long timer = 0;
    unsigned long currentTime = millis();
    
    if (currentTime - timer >= 4000) {
      timer = currentTime;
      Serial.print(F("\n[CYCLE TEST] Phase "));
      Serial.println(phase % 6 + 1);
      
      const int speeds[][2] = {{200, 0}, {-200, 0}, {0, 200}, {0, -200}, {200, 200}, {-200, -200}};
      const char* labels[] = {"LEFT FORWARD", "LEFT BACKWARD", "RIGHT FORWARD", 
                              "RIGHT BACKWARD", "BOTH FORWARD", "BOTH BACKWARD"};
      
      int idx = phase++ % 6;
      Serial.println(labels[idx]);
      setMotors(speeds[idx][0], speeds[idx][1]);
    }
    return;
  }
  
  runBalancingLoop();
}

// ==================== Hardware Initialization ====================
void initializeHardware() {
  if (BLUETOOTH_ENABLED) {
    Dabble.begin(9600, HM10_RX, HM10_TX);
    Serial.println(F("\n========================================"));
    Serial.println(F("   ROBOT INITIALIZATION"));
    Serial.println(F("========================================"));
    Serial.println(F("[BT] Bluetooth initialized"));
    Serial.println(F("[BT] Connect Dabble app to control"));
    Serial.println(F("[BT] HM-10: Pin12(RX), Pin13(TX+divider)"));
  }
  
  initializeMotorPins();
  initializeEncoders();
  initializeMPU6050();
}

void initializeMotorPins() {
  Serial.println(F("\n[MOTOR] Initializing L298N pins..."));
  
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);
  
  stopAllMotors();
  
  Serial.println(F("[MOTOR] L298N pins configured"));
}

void initializeEncoders() {
  Serial.println(F("\n[ENCODER] Initializing encoders..."));
  
  pinMode(ENCODER_LEFT_A, INPUT);
  pinMode(ENCODER_LEFT_B, INPUT);
  pinMode(ENCODER_RIGHT_A, INPUT);
  pinMode(ENCODER_RIGHT_B, INPUT);
  
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_A), leftEncoderISR, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCODER_RIGHT_A), rightEncoderISR, RISING);
  
  Serial.println(F("[ENCODER] Left: Pin2(A), Pin4(B)"));
  Serial.println(F("[ENCODER] Right: Pin3(A), Pin11(B)"));
  Serial.println(F("[ENCODER] Interrupts attached"));
}

void initializeMPU6050() {
  Serial.println(F("\n[MPU6050] Initializing gyro/accelerometer..."));
  
  Wire.begin();
  mpu.begin();
  
  Serial.println(F("[MPU6050] Sensor found!"));
  Serial.println(F("[MPU6050] I2C: A4(SDA), A5(SCL)"));
  
  delay(100);
  calibrateSensor();
}

void stopAllMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

// ==================== Test Functions ====================
void testMotor(const char* description, int leftSpeed, int rightSpeed, int duration) {
  Serial.println(description);
  setMotors(leftSpeed, rightSpeed);
  delay(duration);
  
  Serial.println(F("[STOP] All motors OFF"));
  stopAllMotors();
  delay(TEST_PAUSE_MS);
}

void runMotorTests() {
  Serial.println(F("=== MOTOR TEST MODE ==="));
  Serial.println(F("Testing each motor INDEPENDENTLY..."));
  Serial.println(F("Pin Configuration:"));
  Serial.println(F("  Left Motor:  ENA=5, IN1=6, IN2=7"));
  Serial.println(F("  Right Motor: ENB=10, IN3=8, IN4=9"));
  Serial.println(F("========================================"));
  delay(2000);
  
  stopAllMotors();
  delay(500);
  
  testMotor("\n[TEST 1/6] LEFT MOTOR ONLY - FORWARD", TEST_MOTOR_SPEED, 0, TEST_DURATION_MS);
  testMotor("\n[TEST 2/6] LEFT MOTOR ONLY - BACKWARD", -TEST_MOTOR_SPEED, 0, TEST_DURATION_MS);
  testMotor("\n[TEST 3/6] RIGHT MOTOR ONLY - FORWARD", 0, TEST_MOTOR_SPEED, TEST_DURATION_MS);
  testMotor("\n[TEST 4/6] RIGHT MOTOR ONLY - BACKWARD", 0, -TEST_MOTOR_SPEED, TEST_DURATION_MS);
  testMotor("\n[TEST 5/6] BOTH MOTORS FORWARD", TEST_MOTOR_SPEED, TEST_MOTOR_SPEED, TEST_DURATION_MS);
  testMotor("\n[TEST 6/6] BOTH MOTORS BACKWARD", -TEST_MOTOR_SPEED, -TEST_MOTOR_SPEED, TEST_DURATION_MS);
  
  Serial.println(F("\n========================================"));
  Serial.println(F("MOTOR TEST COMPLETE!"));
  Serial.println(F("========================================"));
  Serial.println(F("\n⚠️  TROUBLESHOOTING:"));
  Serial.println(F("\nIf BOTH motors move when testing ONE:"));
  Serial.println(F("  → Check L298N wiring:"));
  Serial.println(F("    - OUT1,OUT2 should go to LEFT motor"));
  Serial.println(F("    - OUT3,OUT4 should go to RIGHT motor"));
  Serial.println(F("  → Check Arduino pins:"));
  Serial.println(F("    - Pin 5 → ENA (left motor speed)"));
  Serial.println(F("    - Pin 10 → ENB (right motor speed)"));
  Serial.println(F("  → Motors might be wired in PARALLEL"));
  Serial.println(F("    (both connected to same OUT pair)"));
  Serial.println(F("\nIf NO motors move:"));
  Serial.println(F("  1. L298N power supply (7-12V connected?)"));
  Serial.println(F("  2. L298N GND connected to Arduino GND?"));
  Serial.println(F("  3. ENA/ENB jumpers REMOVED on L298N?"));
  Serial.println(F("  4. Check voltage at L298N +12V pin"));
  Serial.println();
  
  stopAllMotors();
  Serial.println(F("Test will repeat in 5 seconds..."));
  delay(5000);
}

void runMPU6050AxisTest() {
  static unsigned long lastTestPrint = 0;
  unsigned long currentTime = millis();
  
  if (currentTime - lastTestPrint >= MPU_TEST_INTERVAL) {
    lastTestPrint = currentTime;
    mpu.update();
    
    Serial.print(F("[MPU TEST] "));
    Serial.print(F("AngleX:"));
    Serial.print(mpu.getAngleX(), 1);
    Serial.print(F("°  AngleY:"));
    Serial.print(mpu.getAngleY(), 1);
    Serial.print(F("°  AngleZ:"));
    Serial.print(mpu.getAngleZ(), 1);
    Serial.print(F("° | "));
    Serial.print(F("AccX:"));
    Serial.print(mpu.getAccX(), 2);
    Serial.print(F(" AccY:"));
    Serial.print(mpu.getAccY(), 2);
    Serial.print(F(" AccZ:"));
    Serial.print(mpu.getAccZ(), 2);
    Serial.print(F(" | "));
    Serial.print(F("GyroX:"));
    Serial.print(mpu.getGyroX(), 1);
    Serial.print(F(" GyroY:"));
    Serial.print(mpu.getGyroY(), 1);
    Serial.print(F(" GyroZ:"));
    Serial.println(mpu.getGyroZ(), 1);
  }
}

void printStartupInfo() {
  if (TEST_MPU6050) {
    Serial.println(F("\n========================================"));
    Serial.println(F("   MPU6050 AXIS TEST MODE"));
    Serial.println(F("========================================"));
    Serial.println(F("Testing all axes - move robot to verify:"));
    Serial.println(F("1. Tilt FORWARD  → AngleX should INCREASE (+)"));
    Serial.println(F("2. Tilt BACKWARD → AngleX should DECREASE (-)"));
    Serial.println(F("3. Tilt LEFT     → AngleY should change"));
    Serial.println(F("4. Tilt RIGHT    → AngleY should change"));
    Serial.println(F("5. Rotate CW/CCW → AngleZ should change"));
    Serial.println(F("\nCorrect axis for balancing: AngleX"));
    Serial.println(F("========================================\n"));
    delay(2000);
  }
  
  Serial.println(F("\n========================================"));
  Serial.println(F("   ROBOT READY!"));
  Serial.println(F("========================================"));
  
  if (VERBOSE_LOGGING) Serial.println(F("[LOG] Verbose logging ENABLED"));
  if (TEST_MPU6050) Serial.println(F("[TEST] MPU6050 axis test ENABLED"));
  
  if (PID_TUNING_MODE) {
    Serial.println(F("[PID TUNING] Serial commands enabled"));
    Serial.println(F("Commands:"));
    Serial.println(F("  P<value> - Set Kp (e.g., P40.5)"));
    Serial.println(F("  I<value> - Set Ki (e.g., I2.5)"));
    Serial.println(F("  D<value> - Set Kd (e.g., D1.8)"));
    Serial.println(F("  S - Show current PID values"));
    Serial.println(F("  R - Reset integral term"));
  }
  Serial.println();
}

// ==================== Main Control Loop ====================
void runBalancingLoop() {
  unsigned long currentTime = millis();
  
  if (BLUETOOTH_ENABLED) {
    Dabble.processInput();
    readJoystick();
  }
  
  if (PID_TUNING_MODE) {
    processPIDTuning();
  }
  
  if (currentTime - lastTime >= LOOP_INTERVAL_MS) {
    dt = (currentTime - lastTime) / 1000.0;
    lastTime = currentTime;
    
    readAngle();
    calculatePID();
    controlMotors();
    logEncoderData();
    
    // Status output
    static unsigned long lastPrint = 0;
    if (currentTime - lastPrint >= STATUS_PRINT_INTERVAL) {
      lastPrint = currentTime;
      
      int leftMotorSpeed = constrain((int)(output + turnRate), -MAX_PWM, MAX_PWM);
      int rightMotorSpeed = constrain((int)(output - turnRate), -MAX_PWM, MAX_PWM);
      
      Serial.print(F("[STATUS] A:"));
      Serial.print(angle, 1);
      Serial.print(F("° SP:"));
      Serial.print(setpoint, 1);
      Serial.print(F("° T:"));
      Serial.print((int)turnRate);
      Serial.print(F(" | Motors L:"));
      Serial.print(leftMotorSpeed);
      Serial.print(F(" R:"));
      Serial.print(rightMotorSpeed);
      
      if (abs(angle) > 30) Serial.print(F(" ⚠️ "));
      if (turnRate != 0) Serial.print(F(" 🔄"));
      if (joystickSetpoint != 0) Serial.print(F(" 🎮"));
      
      Serial.println();
    }
  }
}

// ==================== Sensor Reading ====================
void readAngle() {
  mpu.update();
  
  // X axis angle for pitch (INVERTED) - sensor mounted 90° rotated
  angle = -mpu.getAngleX();
  input = angle;
  
  if (VERBOSE_LOGGING) {
    static unsigned long lastMPULog = 0;
    if (millis() - lastMPULog >= 1000) {
      lastMPULog = millis();
      Serial.print(F("[MPU6050] Angle: "));
      Serial.print(angle, 2);
      Serial.print(F("° | AccX: "));
      Serial.print(mpu.getAccX(), 2);
      Serial.print(F(" | AccY: "));
      Serial.print(mpu.getAccY(), 2);
      Serial.print(F(" | GyroY: "));
      Serial.println(mpu.getGyroY(), 2);
    }
  }
}

void calibrateSensor() {
  Serial.println(F("[MPU6050] Calibrating gyro offsets..."));
  Serial.println(F("[MPU6050] Keep robot steady!"));
  delay(1000);
  mpu.calcGyroOffsets(false);
  Serial.println(F("[MPU6050] Calibration complete!"));
}

// ==================== PID Control ====================
void calculatePID() {
  setpoint = baseSetpoint + joystickSetpoint;
  error = setpoint - input;
  
  // Proportional term
  float P = Kp * error;
  
  // Integral term with anti-windup
  integral += error * dt;
  
  // Anti-windup: reduce integral during aggressive turning
  bool antiWindupActive = (abs(turnRate) > ANTI_WINDUP_TURN_RATE);
  if (antiWindupActive) {
    integral *= ANTI_WINDUP_FACTOR;
  }
  
  integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  float I = Ki * integral;
  
  // Derivative term
  derivative = (error - lastError) / dt;
  float D = Kd * derivative;
  
  // Calculate output
  output = P + I + D;
  output = constrain(output, -MAX_PWM, MAX_PWM);
  
  lastError = error;
  
  // Safety: stop motors if robot falls
  if (abs(angle) > FALL_ANGLE_THRESHOLD) {
    output = 0;
    integral = 0;
    if (VERBOSE_LOGGING) {
      Serial.println(F("[PID] ⚠️  FALL DETECTED - MOTORS STOPPED"));
    }
  }
  
  // Verbose PID logging
  if (VERBOSE_LOGGING) {
    static unsigned long lastPIDLog = 0;
    if (millis() - lastPIDLog >= 1000) {
      lastPIDLog = millis();
      Serial.print(F("[PID] P="));
      Serial.print(P, 1);
      Serial.print(F(" I="));
      Serial.print(I, 1);
      Serial.print(F(" D="));
      Serial.print(D, 1);
      Serial.print(F(" | Out="));
      Serial.print((int)output);
      if (antiWindupActive) Serial.print(F(" [ANTI-WINDUP]"));
      Serial.println();
    }
  }
}

// ==================== Motor Control ====================
void controlMotors() {
  // Calculate differential drive: turnRate > 0 turns right, < 0 turns left
  int leftMotorSpeed = constrain((int)(output + turnRate), -MAX_PWM, MAX_PWM);
  int rightMotorSpeed = constrain((int)(output - turnRate), -MAX_PWM, MAX_PWM);
  
  // Apply minimum PWM threshold to overcome motor friction
  if (abs(leftMotorSpeed) > 0 && abs(leftMotorSpeed) < MIN_PWM) {
    leftMotorSpeed = (leftMotorSpeed > 0) ? MIN_PWM : -MIN_PWM;
  }
  if (abs(rightMotorSpeed) > 0 && abs(rightMotorSpeed) < MIN_PWM) {
    rightMotorSpeed = (rightMotorSpeed > 0) ? MIN_PWM : -MIN_PWM;
  }
  
  setMotors(leftMotorSpeed, rightMotorSpeed);
}

void setMotors(int leftSpeed, int rightSpeed) {
  // Constrain speeds
  leftSpeed = constrain(leftSpeed, -MAX_PWM, MAX_PWM);
  rightSpeed = constrain(rightSpeed, -MAX_PWM, MAX_PWM);
  
  // Left motor
  int leftPWM = abs(leftSpeed);
  if (leftSpeed > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else if (leftSpeed < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
  }
  analogWrite(ENA, leftPWM);
  
  // Right motor
  int rightPWM = abs(rightSpeed);
  if (rightSpeed > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else if (rightSpeed < 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
  }
  analogWrite(ENB, rightPWM);
}

// ==================== Encoder Handling ====================
void leftEncoderISR() {
  encoderLeftCount += (digitalRead(ENCODER_LEFT_B) == HIGH) ? 1 : -1;
}

void rightEncoderISR() {
  encoderRightCount += (digitalRead(ENCODER_RIGHT_B) == HIGH) ? 1 : -1;
}

void logEncoderData() {
  if (VERBOSE_LOGGING) {
    static unsigned long lastEncLog = 0;
    if (millis() - lastEncLog >= 2000) {
      lastEncLog = millis();
      Serial.print(F("[ENCODER] Left: "));
      Serial.print(encoderLeftCount);
      Serial.print(F(" | Right: "));
      Serial.print(encoderRightCount);
      Serial.print(F(" | Diff: "));
      Serial.println(encoderLeftCount - encoderRightCount);
    }
  }
}

// ==================== Joystick Control ====================
void readJoystick() {
  int xValue = GamePad.getXaxisData();  // -7 to +7 (left/right for turning)
  int yValue = GamePad.getYaxisData();  // -7 to +7 (forward/backward)
  
  // Apply deadzone and map joystick input
  joystickSetpoint = (abs(yValue) <= JOYSTICK_DEADZONE) ? 0.0 : 
                     map(yValue, -7, 7, -MAX_LEAN_ANGLE * 10, MAX_LEAN_ANGLE * 10) / 10.0;
  
  turnRate = (abs(xValue) <= JOYSTICK_DEADZONE) ? 0.0 : 
             map(xValue, -7, 7, -MAX_TURN_RATE * 10, MAX_TURN_RATE * 10) / 10.0;
  
  // Verbose joystick logging
  if (VERBOSE_LOGGING && (xValue != 0 || yValue != 0)) {
    static unsigned long lastJoyLog = 0;
    if (millis() - lastJoyLog >= 500) {
      lastJoyLog = millis();
      Serial.print(F("[JOYSTICK] X:"));
      Serial.print(xValue);
      Serial.print(F(" Y:"));
      Serial.print(yValue);
      Serial.print(F(" → Lean:"));
      Serial.print(joystickSetpoint, 1);
      Serial.print(F("° Turn:"));
      Serial.println(turnRate, 1);
    }
  }
  
  // Emergency stop button
  if (GamePad.isSquarePressed()) {
    output = 0;
    integral = 0;
    baseSetpoint = 0;
    joystickSetpoint = 0;
    turnRate = 0;
    Serial.println(F("[EMERGENCY STOP]"));
  }
  
  // Fine-tune base setpoint with buttons
  if (GamePad.isTrianglePressed()) {
    baseSetpoint += 0.1;
    Serial.print(F("Base setpoint: "));
    Serial.println(baseSetpoint, 2);
  }
  if (GamePad.isCrossPressed()) {
    baseSetpoint -= 0.1;
    Serial.print(F("Base setpoint: "));
    Serial.println(baseSetpoint, 2);
  }
  
  // PID tuning via Dabble buttons
  if (PID_TUNING_MODE) {
    static unsigned long lastPIDButton = 0;
    if (millis() - lastPIDButton >= 200) {
      if (GamePad.isCirclePressed()) {
        Kp += 1.0;
        lastPIDButton = millis();
        Serial.print(F("[PID] Kp increased to: "));
        Serial.println(Kp, 2);
      }
      if (GamePad.isStartPressed()) {
        Kp = max(0.0f, Kp - 1.0);
        lastPIDButton = millis();
        Serial.print(F("[PID] Kp decreased to: "));
        Serial.println(Kp, 2);
      }
    }
  }
}

// ==================== PID Tuning via Serial ====================
void processPIDTuning() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    
    switch(cmd) {
      case 'P':
      case 'p': {
        float value = Serial.parseFloat();
        if (value >= 0 && value <= 200) {
          Kp = value;
          integral = 0;
          Serial.print(F("[PID] Kp set to: "));
          Serial.println(Kp, 2);
        } else {
          Serial.println(F("[ERROR] Kp must be 0-200"));
        }
        break;
      }
      
      case 'I':
      case 'i': {
        float value = Serial.parseFloat();
        if (value >= 0 && value <= 50) {
          Ki = value;
          integral = 0;
          Serial.print(F("[PID] Ki set to: "));
          Serial.println(Ki, 2);
        } else {
          Serial.println(F("[ERROR] Ki must be 0-50"));
        }
        break;
      }
      
      case 'D':
      case 'd': {
        float value = Serial.parseFloat();
        if (value >= 0 && value <= 50) {
          Kd = value;
          Serial.print(F("[PID] Kd set to: "));
          Serial.println(Kd, 2);
        } else {
          Serial.println(F("[ERROR] Kd must be 0-50"));
        }
        break;
      }
      
      case 'S':
      case 's': {
        Serial.println(F("\n[PID VALUES]"));
        Serial.print(F("  Kp = "));
        Serial.println(Kp, 3);
        Serial.print(F("  Ki = "));
        Serial.println(Ki, 3);
        Serial.print(F("  Kd = "));
        Serial.println(Kd, 3);
        Serial.print(F("  Current Angle = "));
        Serial.print(angle, 2);
        Serial.println(F("°"));
        Serial.print(F("  Integral = "));
        Serial.println(integral, 2);
        Serial.print(F("  Output = "));
        Serial.println((int)output);
        Serial.println();
        break;
      }
      
      case 'R':
      case 'r': {
        integral = 0;
        Serial.println(F("[PID] Integral term reset"));
        break;
      }
      
      case 'H':
      case 'h':
      case '?': {
        Serial.println(F("\n[PID TUNING HELP]"));
        Serial.println(F("Commands:"));
        Serial.println(F("  P<value> - Set Kp (0-200)   Example: P35.5"));
        Serial.println(F("  I<value> - Set Ki (0-50)    Example: I1.5"));
        Serial.println(F("  D<value> - Set Kd (0-50)    Example: D2.0"));
        Serial.println(F("  S        - Show current values"));
        Serial.println(F("  R        - Reset integral"));
        Serial.println(F("  H or ?   - Show this help"));
        Serial.println(F("\nTuning Guide:"));
        Serial.println(F("1. Start: P20, I0, D0 - Increase P until oscillation"));
        Serial.println(F("2. Add D to dampen oscillation"));
        Serial.println(F("3. Add small Ki (0.5-2.0) to eliminate drift"));
        Serial.println(F("4. Fine-tune all three"));
        Serial.println();
        break;
      }
      
      default:
        // Ignore whitespace
        if (cmd != '\n' && cmd != '\r' && cmd != ' ') {
          Serial.println(F("[ERROR] Unknown command. Type H for help"));
        }
        break;
    }
    
    // Clear remaining bytes
    while(Serial.available() > 0) {
      Serial.read();
    }
  }
}
