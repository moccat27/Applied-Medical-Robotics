/*
 * Dual Motor PID Controller for 2-DOF Robot Arm
 * Applied Medical Robotics - King's College London
 */

#include <stdlib.h>

// Jog parameters
const int JOG_PWM_A = 80;
const int JOG_PWM_B = 80;
const unsigned long JOG_PULSE_MS = 60;

// Motor A pins
const int ENA = 5;
const int IN1 = 7;
const int IN2 = 8;
const int ENC_A = 2;
const int ENC_B = 9;

// Motor B pins
const int ENB = 6;
const int IN3 = 11;
const int IN4 = 12;
const int ENC_BA = 3;
const int ENC_BB = 10;

// Motor A encoder and PID
volatile long encoderTicksA = 0;
const long TICKS_PER_REV_A = 1500;
float Kp_A = 0.25f;
float Ki_A = 0.0f;
float Kd_A = 0.002f;

float integralTermA = 0.0f;
float previousErrorTicksA = 0.0f;
unsigned long lastPidTimeA = 0;
const unsigned long PID_INTERVAL_MS_A = 10;

const int MIN_PWM_A = 60;
const int MAX_PWM_A = 80;
const long DEAD_TICKS_A = 5;
const long TARGET_TOL_TICKS_A = (long)(0.01f * TICKS_PER_REV_A);

long targetTicksA = 0;
bool activeA = false;
bool doneA = false;
int lastPWMA = 0;

// Motor B encoder and PID
volatile long encoderTicksB = 0;
const long TICKS_PER_REV_B = 1500;
float Kp_B = 0.25f;
float Ki_B = 0.0f;
float Kd_B = 0.002f;

float integralTermB = 0.0f;
float previousErrorTicksB = 0.0f;
unsigned long lastPidTimeB = 0;
const unsigned long PID_INTERVAL_MS_B = 10;

const int MIN_PWM_B = 70;
const int MAX_PWM_B = 100;
const long DEAD_TICKS_B = 5;
const long TARGET_TOL_TICKS_B = (long)(0.01f * TICKS_PER_REV_B);

long targetTicksB = 0;
bool activeB = false;
bool doneB = false;
int lastPWMB = 0;

// Serial command buffer
const int CMD_BUF_SIZE = 64;
char cmdBuf[CMD_BUF_SIZE];
byte cmdPos = 0;
bool finalReported = false;

void setMotorAPWM(int pwm) {
  lastPWMA = pwm;
  if (pwm > 255) pwm = 255;
  if (pwm < -255) pwm = -255;

  if (pwm > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, pwm);
  } else if (pwm < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, -pwm);
  } else {
    analogWrite(ENA, 0);
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
  }
}

void encoderISR_A() {
  int a = digitalRead(ENC_A);
  int b = digitalRead(ENC_B);
  if (a == b) encoderTicksA++;
  else encoderTicksA--;
}

void setMotorBPWM(int pwm) {
  lastPWMB = pwm;
  if (pwm > 255) pwm = 255;
  if (pwm < -255) pwm = -255;

  if (pwm > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, pwm);
  } else if (pwm < 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, -pwm);
  } else {
    analogWrite(ENB, 0);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
  }
}

void encoderISR_B() {
  int a = digitalRead(ENC_BA);
  int b = digitalRead(ENC_BB);
  if (a == b) encoderTicksB++;
  else encoderTicksB--;
}

void processCommand(char *cmd) {
  Serial.print("RX CMD RAW: '");
  Serial.print(cmd);
  Serial.println("'");

  while (*cmd == ' ') cmd++;
  if (*cmd == '\0') return;

  char c = *cmd;

  // Motor A jog commands
  if (c == 'a' || c == 'A' || c == 'd' || c == 'D') {
    activeA = false;
    doneA = false;
    setMotorAPWM(0);
    activeB = false;
    doneB = false;
    setMotorBPWM(0);

    int pwm = (c == 'a' || c == 'A') ? -JOG_PWM_A : JOG_PWM_A;
    Serial.print("JOG A (timed pulse), pwm = ");
    Serial.println(pwm);

    setMotorAPWM(pwm);
    delay(JOG_PULSE_MS);
    setMotorAPWM(0);

    long currentTicksA;
    noInterrupts();
    currentTicksA = encoderTicksA;
    interrupts();
    targetTicksA = currentTicksA;
    doneA = true;
    return;
  }

  // Motor B jog commands
  if (c == 's' || c == 'S' || c == 'w' || c == 'W') {
    activeB = false;
    doneB = false;
    setMotorBPWM(0);
    activeA = false;
    doneA = false;
    setMotorAPWM(0);

    int pwm = (c == 's' || c == 'S') ? -JOG_PWM_B : JOG_PWM_B;
    Serial.print("JOG B (timed pulse), pwm = ");
    Serial.println(pwm);

    setMotorBPWM(pwm);
    delay(JOG_PULSE_MS);
    setMotorBPWM(0);

    long currentTicksB;
    noInterrupts();
    currentTicksB = encoderTicksB;
    interrupts();
    targetTicksB = currentTicksB;
    doneB = true;
    return;
  }

  // Target angle command: T theta1 theta2
  if (c != 'T' && c != 't') {
    Serial.println("CMD ERROR: Unknown command (use T or a/d/w/s).");
    return;
  }

  cmd++;
  while (*cmd == ' ') cmd++;

  char *arg1 = strtok(cmd, " ,");
  char *arg2 = strtok(NULL, " ,");

  if (!arg1 || !arg2) {
    Serial.println("CMD ERROR: Missing angle arguments.");
    return;
  }

  float t1_deg = atof(arg1);
  float t2_deg = atof(arg2);

  targetTicksA = (long)((t1_deg / 360.0f) * (float)TICKS_PER_REV_A);
  targetTicksB = (long)((t2_deg / 360.0f) * (float)TICKS_PER_REV_B);

  activeA = true;
  activeB = true;
  doneA = false;
  doneB = false;
  finalReported = false;

  integralTermA = 0.0f;
  previousErrorTicksA = 0.0f;
  integralTermB = 0.0f;
  previousErrorTicksB = 0.0f;

  lastPidTimeA = millis();
  lastPidTimeB = lastPidTimeA;

  Serial.print("CMD: New target angles (deg) => A: ");
  Serial.print(t1_deg);
  Serial.print(", B: ");
  Serial.println(t2_deg);
}

void handleSerialInput() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\r') continue;
    
    if (c == '\n') {
      cmdBuf[cmdPos] = '\0';
      processCommand(cmdBuf);
      cmdPos = 0;
    } else {
      if (cmdPos < CMD_BUF_SIZE - 1) {
        cmdBuf[cmdPos++] = c;
      }
    }
  }
}

void setup() {
  Serial.begin(115200);

  // Motor A setup
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encoderISR_A, CHANGE);
  encoderTicksA = 0;
  setMotorAPWM(0);

  // Motor B setup
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENC_BA, INPUT_PULLUP);
  pinMode(ENC_BB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_BA), encoderISR_B, CHANGE);
  encoderTicksB = 0;
  setMotorBPWM(0);

  lastPidTimeA = millis();
  lastPidTimeB = lastPidTimeA;

  Serial.println("=== Dual PID ready ===");
  Serial.println("Send: T <theta1_deg> <theta2_deg>");
  Serial.println("Example: T 30 45");
  Serial.println();
}

unsigned long lastPrintTime = 0;
const unsigned long PRINT_INTERVAL_MS = 50;

void loop() {
  unsigned long now = millis();

  handleSerialInput();

  // Motor A PID control
  if (now - lastPidTimeA >= PID_INTERVAL_MS_A) {
    float dtA = (now - lastPidTimeA) / 1000.0f;
    lastPidTimeA = now;

    long currentTicksA;
    noInterrupts();
    currentTicksA = encoderTicksA;
    interrupts();

    long errorTicksLongA = targetTicksA - currentTicksA;
    float errorTicksA = (float)errorTicksLongA;

    if (activeA && (errorTicksLongA <= TARGET_TOL_TICKS_A) &&
        (errorTicksLongA >= -TARGET_TOL_TICKS_A)) {
      doneA = true;
    } else if (activeA) {
      doneA = false;
    }

    if (errorTicksLongA <= DEAD_TICKS_A && errorTicksLongA >= -DEAD_TICKS_A) {
      setMotorAPWM(0);
      integralTermA = 0.0f;
      previousErrorTicksA = 0.0f;
    } else if (activeA) {
      integralTermA += errorTicksA * dtA;
      float derivativeTicksA = (errorTicksA - previousErrorTicksA) / dtA;
      previousErrorTicksA = errorTicksA;

      float outputA = Kp_A * errorTicksA + Ki_A * integralTermA + Kd_A * derivativeTicksA;
      int pwmA = (int)outputA;

      if (pwmA > MAX_PWM_A) pwmA = MAX_PWM_A;
      if (pwmA < -MAX_PWM_A) pwmA = -MAX_PWM_A;

      if (pwmA > 0 && pwmA < MIN_PWM_A) {
        pwmA = MIN_PWM_A;
      } else if (pwmA < 0 && pwmA > -MIN_PWM_A) {
        pwmA = -MIN_PWM_A;
      }
      setMotorAPWM(pwmA);
    }
  }

  // Motor B PID control
  if (now - lastPidTimeB >= PID_INTERVAL_MS_B) {
    float dtB = (now - lastPidTimeB) / 1000.0f;
    lastPidTimeB = now;

    if (activeB) {
      long currentTicksB;
      noInterrupts();
      currentTicksB = encoderTicksB;
      interrupts();

      long errorTicksLongB = targetTicksB - currentTicksB;
      float errorTicksB = (float)errorTicksLongB;

      if ((errorTicksLongB <= TARGET_TOL_TICKS_B) &&
          (errorTicksLongB >= -TARGET_TOL_TICKS_B)) {
        doneB = true;
      } else {
        doneB = false;
      }

      if (errorTicksLongB <= DEAD_TICKS_B && errorTicksLongB >= -DEAD_TICKS_B) {
        setMotorBPWM(0);
        integralTermB = 0.0f;
        previousErrorTicksB = 0.0f;
      } else {
        integralTermB += errorTicksB * dtB;
        float derivativeTicksB = (errorTicksB - previousErrorTicksB) / dtB;
        previousErrorTicksB = errorTicksB;

        float outputB = Kp_B * errorTicksB + Ki_B * integralTermB + Kd_B * derivativeTicksB;
        int pwmB = (int)outputB;

        if (pwmB > MAX_PWM_B) pwmB = MAX_PWM_B;
        if (pwmB < -MAX_PWM_B) pwmB = -MAX_PWM_B;

        if (pwmB > 0 && pwmB < MIN_PWM_B) {
          pwmB = MIN_PWM_B;
        } else if (pwmB < 0 && pwmB > -MIN_PWM_B) {
          pwmB = -MIN_PWM_B;
        }
        setMotorBPWM(pwmB);
      }
    } else {
      setMotorBPWM(0);
      doneB = false;
    }
  }

  // Status output
  if (now - lastPrintTime >= PRINT_INTERVAL_MS) {
    lastPrintTime = now;

    long currentTicksA;
    noInterrupts();
    currentTicksA = encoderTicksA;
    interrupts();

    long currentTicksB;
    noInterrupts();
    currentTicksB = encoderTicksB;
    interrupts();

    float currentDegA = (currentTicksA / (float)TICKS_PER_REV_A) * 360.0f;
    float targetDegA = (targetTicksA / (float)TICKS_PER_REV_A) * 360.0f;
    float currentDegB = (currentTicksB / (float)TICKS_PER_REV_B) * 360.0f;
    float targetDegB = (targetTicksB / (float)TICKS_PER_REV_B) * 360.0f;

    Serial.print("S,");
    Serial.print(currentTicksA);
    Serial.print(",");
    Serial.print(currentDegA);
    Serial.print(",");
    Serial.print(targetDegA);
    Serial.print(",");
    Serial.print(currentTicksB);
    Serial.print(",");
    Serial.print(currentDegB);
    Serial.print(",");
    Serial.print(targetDegB);
    Serial.print(",");
    Serial.print(doneA ? 1 : 0);
    Serial.print(",");
    Serial.println(doneB ? 1 : 0);
  }

  // Report when move completes
  if (activeA && activeB && doneA && doneB && !finalReported) {
    long currentTicksA;
    noInterrupts();
    currentTicksA = encoderTicksA;
    interrupts();

    long currentTicksB;
    noInterrupts();
    currentTicksB = encoderTicksB;
    interrupts();

    float currentDegA = (currentTicksA / (float)TICKS_PER_REV_A) * 360.0f;
    float targetDegA = (targetTicksA / (float)TICKS_PER_REV_A) * 360.0f;
    float currentDegB = (currentTicksB / (float)TICKS_PER_REV_B) * 360.0f;
    float targetDegB = (targetTicksB / (float)TICKS_PER_REV_B) * 360.0f;

    Serial.print("D,");
    Serial.print(currentTicksA);
    Serial.print(",");
    Serial.print(currentDegA);
    Serial.print(",");
    Serial.print(targetDegA);
    Serial.print(",");
    Serial.print(currentTicksB);
    Serial.print(",");
    Serial.print(currentDegB);
    Serial.print(",");
    Serial.println(targetDegB);

    finalReported = true;
  }
}
