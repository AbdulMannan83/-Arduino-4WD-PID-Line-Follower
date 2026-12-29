// Self-setting line follower with PID | Arduino Uno + L298N + 5 digital IR outputs
// Keep the wiring that already runs forward. Set the centre sensor on tape,
// the two end sensors on the floor and allow space for the steering test.
// Serial Monitor = 115200. The five raw bits are always in A0..A4 order.
// Set USE_PID to false and upload again to compare the original steering.
#include <Arduino.h>

const byte ENA = 9,  IN1 = 2, IN2 = 3;
const byte ENB = 10, IN3 = 4, IN4 = 5;
const byte SENSOR[5] = {A0, A1, A2, A3, A4};

// Original drive, trim and recovery settings
const int SPEED = 180, TURN = 220;
const int TRIM_A = -8, TRIM_B = 0;
const int BACK = 170;
const unsigned long WAIT_MS = 80, BACK_MS = 700;
const int CORNER_MS = 60;

// PID settings for the original -4 to +4 sensor scale. dt is in seconds.
// These are trial values. Set KI to 0 to tune P and D first.
const bool USE_PID = true;
const float KP = 32.0f;       // PWM per position unit
const float KI = 2.0f;        // PWM per position-unit second
const float KD = 0.18f;       // PWM seconds per position unit
const unsigned long PID_MS = 5;
const float FILTER_S = 0.025f;
const float I_LIMIT = 6.0f;  // max PWM contributed by I
const float D_LIMIT = 18.0f; // max PWM contributed by D
const int STEER_LIMIT = 90;
const int SLOWDOWN = 12;     // reduce base PWM per position unit

bool black;
int fix = 1, turnPower = TURN;
int side = 0, endSide = 0;
bool backing = false;
byte backCount = 0;
unsigned long lostAt = 0, endTime = 0, turnedAt = 0;
unsigned long lineTime = 0, clearTime = 0, printTime = 0;

// PID memory
bool pidActive = false;
unsigned long pidAt = 0;
float priorError = 0, filteredRate = 0, iPWM = 0;
float trackPosition = 0; // unrounded weighted mean for PID
float lastCorrection = 0;
int lastA = 0, lastB = 0;

void resetPID() {
  pidActive = false;
  priorError = filteredRate = iPWM = lastCorrection = 0;
}

void motor(byte en, byte inA, byte inB, int speed, int trim) {
  int pwm = speed == 0 ? 0 : constrain(abs(speed) + trim, 0, 255);
  digitalWrite(inA, speed > 0 ? HIGH : LOW);
  digitalWrite(inB, speed < 0 ? HIGH : LOW);
  analogWrite(en, pwm);
}

void drive(int a, int b) {
  lastA = a; lastB = b; // signed commands before trim
  motor(ENA, IN1, IN2, a, TRIM_A);
  motor(ENB, IN3, IN4, b, TRIM_B);
}

void spin(int way, int power) {
  drive(way * power, -way * power);
}

// Keep integer pos for the original learning and recovery decisions.
// PID also gets the fractional position, from the SAME five readings.
byte readLine(int &pos) {
  int sum = 0;
  byte count = 0;
  for (byte i = 0; i < 5; ++i) {
    if (digitalRead(SENSOR[i]) == black) {
      sum += 2 * i - 4;
      ++count;
    }
  }
  trackPosition = count ? (float)sum / count : 0.0f;
  if (count) pos = sum / count;
  return count;
}

bool onBlack(byte i) { return digitalRead(SENSOR[i]) == black; }

// Normal following only. A positive error requires A faster than B.
// The steering calibration already determined which direction that is.
void followPID(float position) {
  unsigned long now = millis();
  unsigned long elapsed = now - pidAt;
  if (pidActive && elapsed < PID_MS) return;

  float error = fix * position;
  int base = SPEED - (int)(SLOWDOWN * abs(error) + 0.5f);
  base = constrain(base, 0, 255);
  // Keep both normal commands between 0 and 255 even if SPEED changes.
  int limit = min(STEER_LIMIT, min(base, 255 - base));
  float pPWM = KP * error;
  float dPWM = 0;

  if (!pidActive || elapsed > 50) {
    // First sample after a spin, gap or pause. No stale integral or derivative.
    filteredRate = 0;
    iPWM = 0;
  } else {
    float dt = elapsed * 0.001f;
    float rate = (error - priorError) / dt;
    float alpha = dt / (FILTER_S + dt);
    filteredRate += alpha * (rate - filteredRate);
    dPWM = constrain(KD * filteredRate, -D_LIMIT, D_LIMIT);

    // Forget old bias when crossing the line. Bleed it away on centre.
    if (error * priorError < 0) iPWM = 0;
    if (error == 0) iPWM *= 0.5f / (0.5f + dt);

    // Conditional integration prevents windup at the steering limit.
    float candidate = iPWM + KI * error * dt;
    candidate = constrain(candidate, -I_LIMIT, I_LIMIT);
    float trial = pPWM + candidate + dPWM;
    if ((trial <= limit || error < 0) && (trial >= -limit || error > 0)) {
      iPWM = candidate;
    }
  }

  float u = pPWM + iPWM + dPWM;
  lastCorrection = constrain(u, -limit, limit);
  int steer = (int)(lastCorrection + (lastCorrection >= 0 ? 0.5f : -0.5f));
  drive(base + steer, base - steer);

  priorError = error;
  pidAt = now;
  pidActive = true;
}

// The original turn and recovery routines have priority over PID.
void turnTo(int way) {
  resetPID();
  spin(way * fix, turnPower);
  unsigned long t = millis();
  while (onBlack(2) && millis() - t < 500) {}   // leave the old line
  while (!onBlack(2) && millis() - t < 2000) {} // same timer, seek next line
  side = way;
  endSide = 0;
  lineTime = clearTime = turnedAt = millis();
}

void takeCorner(int way) {
  resetPID();
  byte endSensor = way < 0 ? 0 : 4;
  unsigned long t = millis();
  drive(SPEED, SPEED);
  while (onBlack(endSensor) && millis() - t < 500) {}
  delay(CORNER_MS);
  turnTo(way);
}

// A and B below are signed commands BEFORE trim. Negative means reverse.
// The sensor string is sampled live. Logging pauses inside blocking turns.
void printSensors() {
  if (millis() - printTime < 300) return;
  printTime = millis();
  Serial.print(F("A0-A4: "));
  for (byte i = 0; i < 5; i++) Serial.print(digitalRead(SENSOR[i]));
  if (pidActive) {
    Serial.print(F(" | Error: ")); Serial.print(priorError, 2);
    Serial.print(F(" | PID: ")); Serial.print(lastCorrection, 1);
  }
  Serial.print(F(" | Motor A: ")); Serial.print(lastA);
  Serial.print(F(" | Motor B: ")); Serial.println(lastB);
}

void learnBlack() {
  byte good = 0;
  while (good < 20) {
    bool floorValue = digitalRead(SENSOR[0]);
    bool found = digitalRead(SENSOR[4]) == floorValue &&
                 (digitalRead(SENSOR[1]) != floorValue ||
                  digitalRead(SENSOR[2]) != floorValue ||
                  digitalRead(SENSOR[3]) != floorValue);
    if (found) { black = !floorValue; good++; }
    else good = 0;
    digitalWrite(LED_BUILTIN, (millis() / 300) % 2);
    printSensors();
    delay(50);
  }
  digitalWrite(LED_BUILTIN, HIGH);
  Serial.print(F("Line found. Black = ")); Serial.println(black);
}

void learnSteering() {
  int start = 0, p = 0;
  readLine(start);
  for (int power = 130; power <= 230; power += 5) {
    unsigned long t = millis();
    spin(1, power);
    while (millis() - t < 60) {
      if (readLine(p) && abs(p - start) >= 2) {
        drive(0, 0);
        fix = (p < start) ? 1 : -1;
        turnPower = constrain(power + 40, TURN, 255);
        Serial.print(F("fix = ")); Serial.print(fix);
        Serial.print(F(" turnPower = ")); Serial.println(turnPower);
        delay(300);
        spin(-1, power + 10);
        t = millis();
        while (millis() - t < 1000) {
          if (readLine(p) && abs(p - start) <= 1) break;
        }
        drive(0, 0);
        delay(500);
        return;
      }
    }
    drive(0, 0);
    delay(120);
  }
  Serial.println(F("Turn test FAILED"));
  while (true) {
    digitalWrite(LED_BUILTIN, (millis() / 80) % 2);
    printSensors();
    delay(10);
  }
}

void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  for (byte i = 0; i < 5; i++) pinMode(SENSOR[i], INPUT);
  drive(0, 0);
  Serial.begin(115200);
  Serial.println(F("Starting calibration"));
  learnBlack();
  delay(1000);
  learnSteering();
  lineTime = clearTime = millis();
  Serial.println(F("LINE FOLLOWING STARTED"));
}

void loop() {
  int pos = 0;
  byte count = readLine(pos);
  if (count > 0) lineTime = millis();
  if (count < 5) clearTime = millis();

  // Same side-branch rules and 700 ms cooldown as the working sketch.
  bool endA = onBlack(0), endB = onBlack(4);
  if (millis() - turnedAt > 700) {
    if (endA && !endB && (onBlack(2) || onBlack(3))) { takeCorner(-1); return; }
    if (endB && !endA && (onBlack(2) || onBlack(1))) { takeCorner(1); return; }
  }
  if (endA != endB) { endSide = endA ? -1 : 1; endTime = millis(); }

  if (millis() - clearTime > 500) {
    resetPID();
    drive(0, 0);
  } else if (count > 0) {
    if (backing) { backing = false; backCount++; }
    if (millis() - lostAt > 1000) backCount = 0;
    if (abs(pos) >= 2) side = pos > 0 ? 1 : -1;

    // This is the main change to the original control decision.
    if (!USE_PID) {
      if (abs(pos) <= 1) drive(SPEED, SPEED);
      else spin((pos > 0) ? fix : -fix, turnPower);
    } else if (count == 5) {
      resetPID();
      drive(SPEED, SPEED); // wide black area, subject to 500 ms stop above
    } else if (abs(trackPosition) >= 3.0f) {
      resetPID();
      spin((pos > 0) ? fix : -fix, turnPower);
    } else {
      followPID(trackPosition);
    }
  } else {
    resetPID();
    unsigned long lost = millis() - lineTime;
    lostAt = millis();
    if (endSide != 0 && lineTime - endTime < 200) {
      turnTo(endSide);
    } else if (lost < WAIT_MS) {
      // Keep the previous motor command through a short gap.
    } else if (lost < WAIT_MS + BACK_MS && backCount < 3) {
      backing = true;
      drive(-BACK, -BACK);
    } else if (side != 0 && lost < 3000) {
      spin(side * fix, turnPower);
    } else {
      drive(0, 0);
    }
  }
  printSensors();
}
