// ================================================================
//  ATALAY TEKERLEKLI SANDALYE - V8.1
//  - DONUS: MPU6050 jiroskop (yaw acisi) ile tam 90 derece
//  - ILERI: her teker BAGIMSIZ, kendi hedef hizina (2 km/h) kilitli
//           Hiz olcumu SURE-BAZLI (tiklar arasi sure)
//  Kutuphane: "MPU6050_light"
//  Teker capi 0.56 m, 16 tik/tur
//  ENCODER PARAZIT FILTRESI EKLI
//  KOMUT OKUMA DUZELTILDI
//  ENCODER SADECE ILERI GIDERKEN AKTIF
//  KESIN DUR: PWM + EN pinleri kapat-aç
// ================================================================

#include <Wire.h>
#include <MPU6050_light.h>

MPU6050 mpu(Wire);

// ---------------- PINLER ----------------
const int EN1 = 8, M1_RPWM = 9,  M1_LPWM = 10;   // SOL motor
const int EN2 = 7, M2_RPWM = 5,  M2_LPWM = 6;    // SAG motor
const int ENC_SOL = 2, ENC_SAG = 3;
// MPU6050:  VCC->5V  GND->GND  SCL->A5  SDA->A4

// ---------------- HIZ / TEKER AYARLARI ----------------
const float HEDEF_HIZ_KMH = 2.0;
const float TEKER_CAP_M   = 0.56;
const int   ENC_TIK_DEVIR = 16;

const int   KONTROL_MS   = 100;
const float KP           = 1.5;
const float FILTRE       = 0.4;
const unsigned long DUR_TIMEOUT_US = 800000UL;

// Encoder parazit filtresi
const unsigned long ENCODER_DEBOUNCE_US = 20000UL;

const int   MIN_PWM       = 55;
const int   MAX_PWM       = 200;
const int   BASLANGIC_PWM = 90;

const int   DONUS_PWM     = 80;
const int   DONUS_ACI     = 70;
const unsigned long DONUS_TIMEOUT = 3000;

// Serial yazdirma araligi
const int YAZDIRMA_MS = 500;
unsigned long yazdirmaZaman = 0;

// ---------------- DEGISKENLER ----------------
volatile long solTik = 0, sagTik = 0;
volatile unsigned long solSonMikro = 0, sagSonMikro = 0;
volatile unsigned long solPeriyot = 0, sagPeriyot = 0;

float solPWM = BASLANGIC_PWM, sagPWM = BASLANGIC_PWM;
float solHizF = 0, sagHizF = 0;

bool sistemHazir = false;
bool hareketVar = false;

volatile bool encoderAktif = false;

unsigned long kontrolZaman = 0;

// ================================================================
//  ENCODER INTERRUPT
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
//  HEDEF TICK/SANIYE
// ================================================================

float hedefTikSn() {
  float hiz_ms = HEDEF_HIZ_KMH / 3.6;
  float cevre  = PI * TEKER_CAP_M;

  return (hiz_ms / cevre) * ENC_TIK_DEVIR;
}

// ================================================================
//  TIK/SANIYE OLCUMU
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

  digitalWrite(EN1, LOW);
  digitalWrite(EN2, LOW);

  encoderAktif = false;

  tumMotorlarDur();

  attachInterrupt(digitalPinToInterrupt(ENC_SOL), encoderSolISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(ENC_SAG), encoderSagISR, FALLING);

  Wire.begin();

  byte durum = mpu.begin();

  Serial.print(F("MPU6050 durum: "));
  Serial.println(durum);

  Serial.println(F("Kalibrasyon... sandalyeyi 2 sn kipirdatma"));
  delay(1000);

  mpu.calcOffsets();

  Serial.println(F("Hazir."));
  Serial.println(F("Komutlar: b=start | f=ileri/dur | r=sag | l=sol | s=acil stop | x=off"));
}

// ================================================================
//  LOOP
// ================================================================

void loop() {
  mpu.update();

  komutOku();

  if (sistemHazir && hareketVar) {
    ileriHizKontrol();
  }
}

// ================================================================
//  KOMUT OKUMA
// ================================================================

void komutOku() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n' || c == '\r' || c == ' ') {
      continue;
    }

    komutIsle(c);
  }
}

// ================================================================
//  ILERI HIZ KONTROL
// ================================================================

void ileriHizKontrol() {
  if (millis() - kontrolZaman < KONTROL_MS) {
    return;
  }

  float hedef = hedefTikSn();

  float solHiz = olcTikSn(solPeriyot, solSonMikro);
  float sagHiz = olcTikSn(sagPeriyot, sagSonMikro);

  solHizF = (1 - FILTRE) * solHizF + FILTRE * solHiz;
  sagHizF = (1 - FILTRE) * sagHizF + FILTRE * sagHiz;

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
//  SAG DONUS
// ================================================================

void sagDon90() {
  encoderAktif = false;
  tumMotorlarDur();
  delay(200);

  mpu.update();
  float bas = mpu.getAngleZ();

  unsigned long t0 = millis();

  while (millis() - t0 < DONUS_TIMEOUT) {
    mpu.update();

    if (Serial.available() > 0) {
      char c = Serial.read();

      if (c == 's' || c == 'S' || c == 'f' || c == 'F' || c == 'x' || c == 'X') {
        hareketVar = false;
        encoderAktif = false;
        kesinDur();

        if (c == 'x' || c == 'X') {
          sistemHazir = false;
          digitalWrite(EN1, LOW);
          digitalWrite(EN2, LOW);
          Serial.println(F("SYSTEM OFF"));
        }
        else {
          Serial.println(F("Donus durduruldu."));
        }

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

    // SAG DONUS:
    // Sol motor ileri
    analogWrite(M1_RPWM, 0);
    analogWrite(M1_LPWM, DONUS_PWM);

    // Sag motor geri
    analogWrite(M2_RPWM, 0);
    analogWrite(M2_LPWM, DONUS_PWM);
  }

  tumMotorlarDur();

  Serial.print(F("R Done. Aci: "));
  Serial.println(mpu.getAngleZ() - bas);
}

// ================================================================
//  SOL DONUS
// ================================================================

void solDon90() {
  encoderAktif = false;
  tumMotorlarDur();
  delay(200);

  mpu.update();
  float bas = mpu.getAngleZ();

  unsigned long t0 = millis();

  while (millis() - t0 < DONUS_TIMEOUT) {
    mpu.update();

    if (Serial.available() > 0) {
      char c = Serial.read();

      if (c == 's' || c == 'S' || c == 'f' || c == 'F' || c == 'x' || c == 'X') {
        hareketVar = false;
        encoderAktif = false;
        kesinDur();

        if (c == 'x' || c == 'X') {
          sistemHazir = false;
          digitalWrite(EN1, LOW);
          digitalWrite(EN2, LOW);
          Serial.println(F("SYSTEM OFF"));
        }
        else {
          Serial.println(F("Donus durduruldu."));
        }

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

    // SOL DONUS:
    // Sol motor geri
    analogWrite(M1_RPWM, DONUS_PWM);
    analogWrite(M1_LPWM, 0);

    // Sag motor ileri
    analogWrite(M2_RPWM, DONUS_PWM);
    analogWrite(M2_LPWM, 0);
  }

  tumMotorlarDur();

  Serial.print(F("L Done. Aci: "));
  Serial.println(mpu.getAngleZ() - bas);
}

// ================================================================
//  MOTOR SURME
// ================================================================

void motorSur(int s, int g) {
  // Sol motor ileri
  analogWrite(M1_RPWM, 0);
  analogWrite(M1_LPWM, s);

  // Sag motor ileri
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
//  KESIN DUR
// ================================================================

void kesinDur() {
  hareketVar = false;
  encoderAktif = false;

  // PWM'leri kes
  analogWrite(M1_RPWM, 0);
  analogWrite(M1_LPWM, 0);

  analogWrite(M2_RPWM, 0);
  analogWrite(M2_LPWM, 0);

  // Motor driver enable kapat
  digitalWrite(EN1, LOW);
  digitalWrite(EN2, LOW);

  delay(100);

  // Sistem hazirsa enable tekrar acik kalsin
  if (sistemHazir) {
    digitalWrite(EN1, HIGH);
    digitalWrite(EN2, HIGH);
  }

  Serial.println(F("KESIN DURDU"));
}

// ================================================================
//  KOMUT ISLEME
// ================================================================

void komutIsle(char komut) {
  if (komut == 'b' || komut == 'B') {
    sistemHazir = true;
    hareketVar = false;
    encoderAktif = false;

    digitalWrite(EN1, HIGH);
    digitalWrite(EN2, HIGH);

    tumMotorlarDur();

    Serial.println(F("SYSTEM READY"));
  }

  else if (komut == 'f' || komut == 'F') {
    if (!sistemHazir) {
      Serial.println(F("Once b yaz."));
      return;
    }

    // HAREKET VARSA KESIN DUR
    if (hareketVar) {
      kesinDur();
      return;
    }

    // HAREKET YOKSA ILERI BASLAT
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
    if (!sistemHazir) {
      Serial.println(F("Once b yaz."));
      return;
    }

    hareketVar = false;
    encoderAktif = false;
    tumMotorlarDur();

    Serial.println(F("Turning Right..."));
    sagDon90();
  }

  else if (komut == 'l' || komut == 'L') {
    if (!sistemHazir) {
      Serial.println(F("Once b yaz."));
      return;
    }

    hareketVar = false;
    encoderAktif = false;
    tumMotorlarDur();

    Serial.println(F("Turning Left..."));
    solDon90();
  }

  else if (komut == 's' || komut == 'S') {
    kesinDur();
    Serial.println(F("ACIL STOP"));
  }

  else if (komut == 'x' || komut == 'X') {
    sistemHazir = false;
    hareketVar = false;
    encoderAktif = false;

    tumMotorlarDur();

    digitalWrite(EN1, LOW);
    digitalWrite(EN2, LOW);

    Serial.println(F("SYSTEM OFF"));
  }
}