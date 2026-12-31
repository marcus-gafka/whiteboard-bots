// Two-motor stepper firmware for the whiteboard robots (Uno R3 or Mega 2560).
// Needs one STEP/DIR driver per motor (A4988, DRV8825, TMC2208...).
// Pins match the Arduino CNC Shield: motor 1 = X socket, motor 2 = Y socket.
//
// Commands, one per line at 9600 baud. Each move is answered with "DONE":
//   <steps1> <steps2> <ms>        both motors, constant speed, over <ms>
//   T <steps1> <steps2> <steps/s> <accel>
//                                 both motors, with speed ramps (gearbox test);
//                                 the busier motor runs at <steps/s>
//   S                             ramp a T move down to a stop early
//   R                             release the motors (no holding torque)

const byte STEP_PIN[2] = {2, 3};
const byte DIR_PIN[2] = {5, 6};
const byte ENABLE_PIN = 8;  // LOW = motors on

const float MIN_SPEED = 100;  // steps/s a ramp starts and ends at

char line[48];
byte len = 0;

void setup() {
  for (byte m = 0; m < 2; m++) {
    pinMode(STEP_PIN[m], OUTPUT);
    pinMode(DIR_PIN[m], OUTPUT);
  }
  digitalWrite(ENABLE_PIN, HIGH);
  pinMode(ENABLE_PIN, OUTPUT);
  Serial.begin(9600);
}

void pulse(byte m) {
  digitalWrite(STEP_PIN[m], HIGH);
  delayMicroseconds(3);
  digitalWrite(STEP_PIN[m], LOW);
}

void aim(byte m, long steps) {
  digitalWrite(DIR_PIN[m], steps >= 0 ? HIGH : LOW);
}

// One step of the busier motor; the other keeps pace.
void stepBoth(const long n[2], long total, long err[2]) {
  for (byte m = 0; m < 2; m++) {
    err[m] -= n[m];
    if (err[m] < 0) {
      err[m] += total;
      pulse(m);
    }
  }
}

void moveBoth(long s1, long s2, unsigned long ms) {
  aim(0, s1);
  aim(1, s2);
  digitalWrite(ENABLE_PIN, LOW);
  const long n[2] = {labs(s1), labs(s2)};
  const long total = max(n[0], n[1]);
  if (total == 0) {
    delay(ms);
    return;
  }
  const float period = ms * 1000.0 / total;
  long err[2] = {total / 2, total / 2};
  const unsigned long start = micros();
  for (long i = 0; i < total; i++) {
    const unsigned long due = (unsigned long)(i * period);
    while (micros() - start < due) {}
    stepBoth(n, total, err);
  }
  while (micros() - start < ms * 1000UL) {}
}

void moveRamped(long s1, long s2, float top, float accel) {
  aim(0, s1);
  aim(1, s2);
  digitalWrite(ENABLE_PIN, LOW);
  const long n[2] = {labs(s1), labs(s2)};
  const long total = max(n[0], n[1]);
  const float dv = accel / 1000;  // speed change per 1 ms update
  float v = min(MIN_SPEED, top);
  const float slowest = v;
  unsigned long period = 1000000.0 / v;
  unsigned long lastStep = micros(), lastUpdate = lastStep;
  long err[2] = {total / 2, total / 2};
  long done = 0;
  bool stopping = false;

  while (done < total) {
    if (micros() - lastUpdate >= 1000) {
      lastUpdate += 1000;
      while (Serial.available()) {
        if (Serial.read() == 'S') stopping = true;
      }
      if (stopping && v <= slowest) return;
      if (stopping || v * v >= 2 * accel * (total - done)) v = max(v - dv, slowest);
      else v = min(v + dv, top);
      period = 1000000.0 / v;
    }
    if (micros() - lastStep >= period) {
      lastStep += period;
      stepBoth(n, total, err);
      done++;
    }
  }
}

void run(char *cmd) {
  char *p = cmd + 1;
  if (cmd[0] == 'T') {
    const long s1 = strtol(p, &p, 10);
    const long s2 = strtol(p, &p, 10);
    const long top = strtol(p, &p, 10);
    const long accel = strtol(p, &p, 10);
    if (top <= 0 || accel <= 0) return;
    moveRamped(s1, s2, top, accel);
  } else if (cmd[0] == 'R') {
    digitalWrite(ENABLE_PIN, HIGH);
  } else if (cmd[0] == '-' || isDigit(cmd[0])) {
    p = cmd;
    const long s1 = strtol(p, &p, 10);
    const long s2 = strtol(p, &p, 10);
    moveBoth(s1, s2, strtoul(p, &p, 10));
  } else {
    return;  // a late "S" or line noise: nothing to acknowledge
  }
  Serial.println(F("DONE"));
}

void loop() {
  while (Serial.available()) {
    const char ch = Serial.read();
    if (ch == '\n') {
      line[len] = 0;
      len = 0;
      run(line);
    } else if (ch != '\r' && len < sizeof(line) - 1) {
      line[len++] = ch;
    }
  }
}
