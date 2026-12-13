// ================================================================
//  EOG-Controlled Smart Wheelchair - Motion Control Firmware (V8.2)
//  Target : Arduino Uno
//  Library: MPU6050_light
//
//  - Forward motion: each wheel runs its own closed-loop speed
//    controller towards a common 2.0 km/h target.
//    Speed is measured from the time between encoder ticks.
//  - Turning: closed-loop 90 deg pivot turn using MPU6050 yaw.
//    DONUS_ACI = 70 deg is an experimentally calibrated threshold:
//    a 70 deg measured yaw change produced an ~90 deg physical turn
//    (a 90 deg threshold over-rotated the chair).
//  - Serial commands: f = forward/stop toggle, r = right, l = left
//  - Deterministic stop: PWM = 0 + motor-driver EN lines toggled.
//
//  Identifiers are kept in Turkish for traceability to the thesis
//  report. Glossary:
//    sol = left, sag = right, hedef = target, hiz = speed,
//    tik = encoder tick, teker capi = wheel diameter,
//    donus = turn, aci = angle, kesin dur = hard stop,
//    komut = command, hareket var = motion active
// ================================================================

#include <Wire.h>
#include <MPU6050_light.h>

MPU6050 mpu(Wire);

// ---------------- PINS ----------------
const int EN1 = 8, M1_RPWM = 9, M1_LPWM = 10;   // LEFT motor (BTS7960 #1)
const int EN2 = 7, M2_RPWM = 5, M2_LPWM = 6;    // RIGHT motor (BTS7960 #2)
const int ENC_SOL = 2, ENC_SAG = 3;             // encoder inputs (external interrupts)
// MPU6050: VCC->5V  GND->GND  SCL->A5  SDA->A4

// ---------------- SPEED / WHEEL SETTINGS ----------------
const float HEDEF_HIZ_KMH = 2.0;    // target speed [km/h]
const float TEKER_CAP_M = 0.56;     // drive wheel diameter [m]
const int ENC_TIK_DEVIR = 16;       // encoder ticks per wheel revolution

const int KONTROL_MS = 100;         // control loop period [ms] (10 Hz)
const float KP = 1.5;               // proportional gain
const float FILTRE = 0.4;           // exponential speed filter coefficient
const unsigned long DUR_TIMEOUT_US = 800000UL;  // no tick for 800 ms -> speed = 0

// Encoder noise filter: ignore ticks closer than 20 ms
const unsigned long ENCODER_DEBOUNCE_US = 20000UL;

// Serial command debounce: ignore the same command repeated within 300 ms
const unsigned long KOMUT_DEBOUNCE_MS = 300UL;

const int MIN_PWM = 55;             // duty-cycle floor (overcomes static friction)
const int MAX_PWM = 200;            // duty-cycle ceiling
const int BASLANGIC_PWM = 90;       // start-up PWM on "f"

const int DONUS_PWM = 80;           // fixed PWM during pivot turns
const int DONUS_ACI = 70;           // yaw threshold [deg], calibrated for ~90 deg physical turn
const unsigned long DONUS_TIMEOUT = 3000;  // turn safety timeout [ms]

// Serial print interval
const int YAZDIRMA_MS = 500;
unsigned long yazdirmaZaman = 0;

// ---------------- STATE ----------------
volatile long solTik = 0, sagTik = 0;
volatile unsigned long solSonMikro = 0, sagSonMikro = 0;   // time of last valid tick [us]
volatile unsigned long solPeriyot = 0, sagPeriyot = 0;     // inter-tick period [us]

float solPWM = BASLANGIC_PWM, sagPWM = BASLANGIC_PWM;
float solHizF = 0, sagHizF = 0;     // filtered speeds [ticks/s]

bool hareketVar = false;            // forward motion active

volatile bool encoderAktif = false; // encoders only counted while driving forward

unsigned long kontrolZaman = 0;

// Last processed command and its time (for debounce)
char sonKomut = 0;
unsigned long sonKomutZaman = 0;

// ================================================================
//  ENCODER INTERRUPTS
// ================================================================

void encoderSolISR() {
  if (!encoderAktif) {
    return;
  }

  unsigned long t = micros();

  if (solSonMikro != 0 && (t - solSonMikro) < ENCODER_DEBOUNCE_US) {
    return;
  }

  if (solSonMikro != 0) {
    solPeriyot = t - solSonMikro;
  }

  solSonMikro = t;
  solTik++;
}

void encoderSagISR() {
  if (!encoderAktif) {
    return;
  }

  unsigned long t = micros();

  if (sagSonMikro != 0 && (t - sagSonMikro) < ENCODER_DEBOUNCE_US) {
    return;
  }

  if (sagSonMikro != 0) {
    sagPeriyot = t - sagSonMikro;
  }

  sagSonMikro = t;
  sagTik++;
}

// ================================================================
//  TARGET TICK RATE  (2.0 km/h -> ~5.05 ticks/s)
// ================================================================

float hedefTikSn() {
  float hiz_ms = HEDEF_HIZ_KMH / 3.6;
  float cevre = PI * TEKER_CAP_M;

  return (hiz_ms / cevre) * ENC_TIK_DEVIR;
}

// ================================================================
//  MEASURED TICK RATE  (1 / inter-tick period)
// ================================================================

float olcTikSn(volatile unsigned long &periyot, volatile unsigned long &sonMikro) {
  noInterrupts();
  unsigned long p = periyot;
  unsigned long son = sonMikro;
  interrupts();

  if (p == 0) {
    return 0.0;
  }

  if ((unsigned long)(micros() - son) > DUR_TIMEOUT_US) {
    return 0.0;
  }

  return 1000000.0 / (float)p;
}

// ================================================================
//  SETUP
// ================================================================

void setup() {
  Serial.begin(9600);
  Serial.setTimeout(20);

  pinMode(EN1, OUTPUT);
  pinMode(M1_RPWM, OUTPUT);
  pinMode(M1_LPWM, OUTPUT);

  pinMode(EN2, OUTPUT);
  pinMode(M2_RPWM, OUTPUT);
  pinMode(M2_LPWM, OUTPUT);

  pinMode(ENC_SOL, INPUT_PULLUP);
  pinMode(ENC_SAG, INPUT_PULLUP);

  encoderAktif = false;

  tumMotorlarDur();

  // The system is ready from power-on:
  // motor-driver enable lines are switched on immediately.
  digitalWrite(EN1, HIGH);
  digitalWrite(EN2, HIGH);

  attachInterrupt(digitalPinToInterrupt(ENC_SOL), encoderSolISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(ENC_SAG), encoderSagISR, FALLING);

  Wire.begin();

  byte durum = mpu.begin();

  Serial.print(F("MPU6050 durum: "));
  Serial.println(durum);

  Serial.println(F("Kalibrasyon... sandalyeyi 2 sn kipirdatma"));
  delay(1000);

  mpu.calcOffsets();   // gyro/accel offset calibration - keep the chair still

  Serial.println(F("Hazir."));
  Serial.println(F("Komutlar: f=ileri/dur | r=sag | l=sol"));
}

// ================================================================
//  LOOP
// ================================================================

void loop() {
  mpu.update();

  komutOku();

  if (hareketVar) {
    ileriHizKontrol();
  }
}

// ================================================================
//  COMMAND READING
// ================================================================

void komutOku() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n' || c == '\r' || c == ' ') {
      continue;
    }

    // Accept only known command characters.
    // Random bytes caused by electrical noise are discarded here.
    if (c != 'f' && c != 'F' && c != 'r' && c != 'R' &&
        c != 'l' && c != 'L') {
      continue;
    }

    // DEBOUNCE: ignore the same command if it repeats within a short time.
    // This prevents a noise-induced double trigger from processing the
    // same command twice (e.g. start + immediate stop).
    unsigned long simdi = millis();
    if (c == sonKomut && (simdi - sonKomutZaman) < KOMUT_DEBOUNCE_MS) {
      continue;
    }

    sonKomut = c;
    sonKomutZaman = simdi;

    komutIsle(c);
  }
}

// ================================================================
//  FORWARD SPEED CONTROL  (per-wheel, cumulative P law, 10 Hz)
// ================================================================

void ileriHizKontrol() {
  if (millis() - kontrolZaman < KONTROL_MS) {
    return;
  }

  float hedef = hedefTikSn();

  float solHiz = olcTikSn(solPeriyot, solSonMikro);
  float sagHiz = olcTikSn(sagPeriyot, sagSonMikro);

  // First-order exponential filter on measured speed
  solHizF = (1 - FILTRE) * solHizF + FILTRE * solHiz;
  sagHizF = (1 - FILTRE) * sagHizF + FILTRE * sagHiz;

  // Cumulative proportional update: PWM[k] = PWM[k-1] + Kp * e[k]
  solPWM += KP * (hedef - solHizF);
  sagPWM += KP * (hedef - sagHizF);

  solPWM = constrain(solPWM, (float)MIN_PWM, (float)MAX_PWM);
  sagPWM = constrain(sagPWM, (float)MIN_PWM, (float)MAX_PWM);

  motorSur((int)solPWM, (int)sagPWM);

  if (millis() - yazdirmaZaman >= YAZDIRMA_MS) {
    Serial.print(F("SolHiz tick/s: "));
    Serial.print(solHizF, 2);

    Serial.print(F(" | SagHiz tick/s: "));
    Serial.print(sagHizF, 2);

    Serial.print(F(" | SolPWM: "));
    Serial.print(solPWM, 1);

    Serial.print(F(" | SagPWM: "));
    Serial.println(sagPWM, 1);

    yazdirmaZaman = millis();
  }

  kontrolZaman = millis();
}

// ================================================================
//  RIGHT TURN  (pivot turn, MPU6050 yaw feedback)
// ================================================================

void sagDon90() {
  encoderAktif = false;
  tumMotorlarDur();
  delay(200);

  mpu.update();
  float bas = mpu.getAngleZ();   // reference heading

  unsigned long t0 = millis();

  while (millis() - t0 < DONUS_TIMEOUT) {
    mpu.update();

    // "f" cancels the turn immediately
    if (Serial.available() > 0) {
      char c = Serial.read();

      if (c == 'f' || c == 'F') {
        hareketVar = false;
        encoderAktif = false;
        kesinDur();
        Serial.println(F("Donus durduruldu."));
        return;
      }
    }

    float aciFarki = mpu.getAngleZ() - bas;

    if (aciFarki < 0) {
      aciFarki = -aciFarki;
    }

    if (aciFarki >= DONUS_ACI) {
      break;
    }

    // RIGHT TURN:
    // Left motor forward
    analogWrite(M1_RPWM, 0);
    analogWrite(M1_LPWM, DONUS_PWM);

    // Right motor backward
    analogWrite(M2_RPWM, 0);
    analogWrite(M2_LPWM, DONUS_PWM);
  }

  tumMotorlarDur();

  Serial.print(F("R Done. Aci: "));
  Serial.println(mpu.getAngleZ() - bas);
}

// ================================================================
//  LEFT TURN  (pivot turn, MPU6050 yaw feedback)
// ================================================================

void solDon90() {
  encoderAktif = false;
  tumMotorlarDur();
  delay(200);

  mpu.update();
  float bas = mpu.getAngleZ();   // reference heading

  unsigned long t0 = millis();

  while (millis() - t0 < DONUS_TIMEOUT) {
    mpu.update();

    // "f" cancels the turn immediately
    if (Serial.available() > 0) {
      char c = Serial.read();

      if (c == 'f' || c == 'F') {
        hareketVar = false;
        encoderAktif = false;
        kesinDur();
        Serial.println(F("Donus durduruldu."));
        return;
      }
    }

    float aciFarki = mpu.getAngleZ() - bas;

    if (aciFarki < 0) {
      aciFarki = -aciFarki;
    }

    if (aciFarki >= DONUS_ACI) {
      break;
    }

    // LEFT TURN:
    // Left motor backward
    analogWrite(M1_RPWM, DONUS_PWM);
    analogWrite(M1_LPWM, 0);

    // Right motor forward
    analogWrite(M2_RPWM, DONUS_PWM);
    analogWrite(M2_LPWM, 0);
  }

  tumMotorlarDur();

  Serial.print(F("L Done. Aci: "));
  Serial.println(mpu.getAngleZ() - bas);
}

// ================================================================
//  MOTOR DRIVE
// ================================================================

void motorSur(int s, int g) {
  // Left motor forward
  analogWrite(M1_RPWM, 0);
  analogWrite(M1_LPWM, s);

  // Right motor forward
  analogWrite(M2_RPWM, g);
  analogWrite(M2_LPWM, 0);
}

void tumMotorlarDur() {
  analogWrite(M1_RPWM, 0);
  analogWrite(M1_LPWM, 0);

  analogWrite(M2_RPWM, 0);
  analogWrite(M2_LPWM, 0);
}

// ================================================================
//  HARD STOP  (PWM off + driver EN lines low for 100 ms)
// ================================================================

void kesinDur() {
  hareketVar = false;
  encoderAktif = false;

  // Cut PWM
  analogWrite(M1_RPWM, 0);
  analogWrite(M1_LPWM, 0);

  analogWrite(M2_RPWM, 0);
  analogWrite(M2_LPWM, 0);

  // Disable motor drivers (fully de-energize both bridges)
  digitalWrite(EN1, LOW);
  digitalWrite(EN2, LOW);

  delay(100);

  // The system is always ready, so re-enable the drivers
  digitalWrite(EN1, HIGH);
  digitalWrite(EN2, HIGH);

  Serial.println(F("DURDU"));
}

// ================================================================
//  COMMAND HANDLING
// ================================================================

void komutIsle(char komut) {
  if (komut == 'f' || komut == 'F') {
    // MOVING -> STOP (toggle)
    if (hareketVar) {
      kesinDur();
      return;
    }

    // STOPPED -> START FORWARD MOTION
    digitalWrite(EN1, HIGH);
    digitalWrite(EN2, HIGH);

    hareketVar = true;

    solPWM = BASLANGIC_PWM;
    sagPWM = BASLANGIC_PWM;

    solHizF = 0;
    sagHizF = 0;

    noInterrupts();
    solTik = 0;
    sagTik = 0;
    solPeriyot = 0;
    sagPeriyot = 0;
    solSonMikro = 0;
    sagSonMikro = 0;
    interrupts();

    encoderAktif = true;

    kontrolZaman = millis();
    yazdirmaZaman = millis();

    Serial.println(F("Moving Forward..."));
  }

  else if (komut == 'r' || komut == 'R') {
    hareketVar = false;
    encoderAktif = false;
    tumMotorlarDur();

    Serial.println(F("Turning Right..."));
    sagDon90();
  }

  else if (komut == 'l' || komut == 'L') {
    hareketVar = false;
    encoderAktif = false;
    tumMotorlarDur();

    Serial.println(F("Turning Left..."));
    solDon90();
  }
}
