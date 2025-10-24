#include <AccelStepper.h>
#include <SoftwareSerial.h>

// ---- MKS Servo 42C RS485 Haberleşme ----
#define RS485_RX_PIN 10  // RS485 RX pin
#define RS485_TX_PIN 11  // RS485 TX pin
#define RS485_EN_PIN 12  // RS485 Enable pin (DE/RE)

SoftwareSerial rs485(RS485_RX_PIN, RS485_TX_PIN);

// MKS Servo 42C ID'leri (her servo için farklı olmalı)
#define SERVO_X_ID 0x01
#define SERVO_Y_ID 0x02
#define SERVO_Z_ID 0x03
#define SERVO_A_ID 0x04  // A ekseni için yeni servo ID

// ---- CNC Shield pinleri (UNO uyumlu) ----
#define X_STEP_PIN 2
#define X_DIR_PIN  5
#define Y_STEP_PIN 3
#define Y_DIR_PIN  6
#define Z_STEP_PIN 4
#define Z_DIR_PIN  7
#define A_STEP_PIN 12  // A ekseni STEP pini
#define A_DIR_PIN  13  // A ekseni DIR pini
#define EN_PIN     8  // A4988/DRV8825 aktif-LOW enable

// ---- Stepper objeleri (DRIVER modu: STEP, DIR) ----
AccelStepper stepX(AccelStepper::DRIVER, X_STEP_PIN, X_DIR_PIN);
AccelStepper stepY(AccelStepper::DRIVER, Y_STEP_PIN, Y_DIR_PIN);
AccelStepper stepZ(AccelStepper::DRIVER, Z_STEP_PIN, Z_DIR_PIN);
AccelStepper stepA(AccelStepper::DRIVER, A_STEP_PIN, A_DIR_PIN);  // A ekseni stepper

// ---- Robot ID (her Arduino için farklı olmalı) ----
#define ROBOT_ID 1  // Bu değeri her Arduino için farklı yapın (1 veya 2)

// ---- AÇI KONTROLÜ AYARLARI ----
const int STEPS_PER_REVOLUTION = 200;  // Motor başına adım sayısı (1.8° step açısı)
const int MICROSTEPS = 16;            // Mikrostep ayarı (CNC Shield varsayılan)
const int TOTAL_STEPS_PER_REV = STEPS_PER_REVOLUTION * MICROSTEPS;  // 3200 steps/tur

// Açı pozisyonları (derece cinsinden)
float currentAngleX = 0.0;
float currentAngleY = 0.0;
float currentAngleZ = 0.0;
float currentAngleA = 0.0;  // A ekseni açısı

// MKS Servo'dan gelen gerçek açı değerleri
float realAngleX = 0.0;
float realAngleY = 0.0;
float realAngleZ = 0.0;
float realAngleA = 0.0;  // A ekseni gerçek açısı

// ---- MKS SERVO 42C HABERLEŞME FONKSİYONLARI ----
void setupRS485() {
  pinMode(RS485_EN_PIN, OUTPUT);
  digitalWrite(RS485_EN_PIN, LOW); // Receive mode
  rs485.begin(115200);
}

void enableTransmit() {
  digitalWrite(RS485_EN_PIN, HIGH); // Transmit mode
  delay(1);
}

void enableReceive() {
  digitalWrite(RS485_EN_PIN, LOW); // Receive mode
  delay(1);
}

// MKS Servo'dan pozisyon verisi oku
float readServoPosition(uint8_t servoId) {
  uint8_t cmd[] = {servoId, 0x03, 0x00, 0x00, 0x00, 0x01}; // Read position command
  uint8_t response[7];
  
  enableTransmit();
  rs485.write(cmd, 6);
  rs485.flush();
  enableReceive();
  
  delay(10); // Response için bekle
  
  if (rs485.available() >= 7) {
    for (int i = 0; i < 7; i++) {
      response[i] = rs485.read();
    }
    
    // CRC kontrolü (basit)
    if (response[0] == servoId && response[1] == 0x03) {
      uint16_t position = (response[3] << 8) | response[4];
      // MKS Servo 42C: 0-4095 arası değer, 0.088° çözünürlük
      return (position * 0.088); // Derece cinsinden
    }
  }
  
  return -999.0; // Hata durumu
}

// Tüm servo pozisyonlarını oku
void readAllServoPositions() {
  realAngleX = readServoPosition(SERVO_X_ID);
  realAngleY = readServoPosition(SERVO_Y_ID);
  realAngleZ = readServoPosition(SERVO_Z_ID);
  realAngleA = readServoPosition(SERVO_A_ID);  // A ekseni pozisyonu
}

// Servo'ya pozisyon komutu gönder
void setServoPosition(uint8_t servoId, float angle) {
  uint16_t position = (uint16_t)(angle / 0.088); // Açıyı servo değerine çevir
  if (position > 4095) position = 4095;
  
  uint8_t cmd[] = {
    servoId, 0x06, 0x00, 0x00, 
    (uint8_t)(position >> 8), 
    (uint8_t)(position & 0xFF)
  };
  
  enableTransmit();
  rs485.write(cmd, 6);
  rs485.flush();
  enableReceive();
  delay(10);
}

// ----- HIZ ARALIKLARI (steps/s) -----
const long X_MIN_SPS = 1200, X_MAX_SPS = 100000;
const long Y_MIN_SPS = 1200, Y_MAX_SPS = 100000;
const long Z_MIN_SPS =  300, Z_MAX_SPS = 100000;
const long A_MIN_SPS =  300, A_MAX_SPS = 100000;  // A ekseni hız aralığı

inline long mapSpeedDigitX(int d){ return map(d,0,9,X_MIN_SPS,X_MAX_SPS); }
inline long mapSpeedDigitY(int d){ return map(d,0,9,Y_MIN_SPS,Y_MAX_SPS); }
inline long mapSpeedDigitZ(int d){ return map(d,0,9,Z_MIN_SPS,Z_MAX_SPS); }
inline long mapSpeedDigitA(int d){ return map(d,0,9,A_MIN_SPS,A_MAX_SPS); }  // A ekseni hız mapping

// ---- Mutlak hız tavanları (güvenli sınırlar) ----
const long X_MAX_ABS = 100000;
const long Y_MAX_ABS = 100000;
const long Z_MAX_ABS = 100000;
const long A_MAX_ABS = 100000;  // A ekseni maksimum hız

// ---- Seçim durumu ----
bool selX = true, selY = false, selZ = false, selA = false;  // A ekseni seçim durumu

void printStatus() {
  Serial.print(F("ROBOT")); Serial.print(ROBOT_ID);
  Serial.print(F("[Secim] X=")); Serial.print(selX?"ON":"off");
  Serial.print(F("  Y="));        Serial.print(selY?"ON":"off");
  Serial.print(F("  Z="));        Serial.print(selZ?"ON":"off");
  Serial.print(F("  A="));        Serial.print(selA?"ON":"off");  // A ekseni durumu
  Serial.print(F("  |  Xspd="));  Serial.print(stepX.speed());
  Serial.print(F("  Yspd="));     Serial.print(stepY.speed());
  Serial.print(F("  Zspd="));     Serial.print(stepZ.speed());
  Serial.print(F("  Aspd="));     Serial.println(stepA.speed());  // A ekseni hızı
}

void printReady() {
  Serial.print(F("ROBOT")); Serial.print(ROBOT_ID);
  Serial.println(F("_READY"));
}

// ---- AÇI KONTROLÜ FONKSİYONLARI ----
long angleToSteps(float angle) {
  return (long)((angle / 360.0) * TOTAL_STEPS_PER_REV);
}

float stepsToAngle(long steps) {
  return (steps * 360.0) / TOTAL_STEPS_PER_REV;
}

void moveToAngle(char axis, float targetAngle) {
  long targetSteps = angleToSteps(targetAngle);
  
  if (axis == 'x' || axis == 'X') {
    stepX.moveTo(targetSteps);
    currentAngleX = targetAngle;
    // MKS Servo'ya da komut gönder
    setServoPosition(SERVO_X_ID, targetAngle);
  } else if (axis == 'y' || axis == 'Y') {
    stepY.moveTo(targetSteps);
    currentAngleY = targetAngle;
    setServoPosition(SERVO_Y_ID, targetAngle);
  } else if (axis == 'z' || axis == 'Z') {
    stepZ.moveTo(targetSteps);
    currentAngleZ = targetAngle;
    setServoPosition(SERVO_Z_ID, targetAngle);
  } else if (axis == 'a' || axis == 'A') {  // A ekseni desteği
    stepA.moveTo(targetSteps);
    currentAngleA = targetAngle;
    setServoPosition(SERVO_A_ID, targetAngle);
  }
}

void rotateByAngle(char axis, float angleDelta) {
  if (axis == 'x' || axis == 'X') {
    currentAngleX += angleDelta;
    moveToAngle('x', currentAngleX);
  } else if (axis == 'y' || axis == 'Y') {
    currentAngleY += angleDelta;
    moveToAngle('y', currentAngleY);
  } else if (axis == 'z' || axis == 'Z') {
    currentAngleZ += angleDelta;
    moveToAngle('z', currentAngleZ);
  } else if (axis == 'a' || axis == 'A') {  // A ekseni desteği
    currentAngleA += angleDelta;
    moveToAngle('a', currentAngleA);
  }
}

void printAngles() {
  Serial.print(F("ROBOT")); Serial.print(ROBOT_ID);
  Serial.print(F("[Aci] X=")); Serial.print(currentAngleX, 2);
  Serial.print(F("°  Y=")); Serial.print(currentAngleY, 2);
  Serial.print(F("°  Z=")); Serial.print(currentAngleZ, 2);
  Serial.print(F("°  A=")); Serial.println(currentAngleA, 2);  // A ekseni açısı
}

// MKS Servo'dan gelen gerçek açıları yazdır
void printRealAngles() {
  Serial.print(F("ROBOT")); Serial.print(ROBOT_ID);
  Serial.print(F("[Real] X=")); Serial.print(realAngleX, 2);
  Serial.print(F("°  Y=")); Serial.print(realAngleY, 2);
  Serial.print(F("°  Z=")); Serial.print(realAngleZ, 2);
  Serial.print(F("°  A=")); Serial.println(realAngleA, 2);  // A ekseni gerçek açısı
}

// MKS Servo'dan açı oku ve stepper'ı senkronize et
void syncWithServo(char axis) {
  float servoAngle;
  
  if (axis == 'x' || axis == 'X') {
    servoAngle = readServoPosition(SERVO_X_ID);
    if (servoAngle != -999.0) {
      realAngleX = servoAngle;
      // Stepper'ı servo pozisyonuna senkronize et
      long targetSteps = angleToSteps(servoAngle);
      stepX.moveTo(targetSteps);
      currentAngleX = servoAngle;
    }
  } else if (axis == 'y' || axis == 'Y') {
    servoAngle = readServoPosition(SERVO_Y_ID);
    if (servoAngle != -999.0) {
      realAngleY = servoAngle;
      long targetSteps = angleToSteps(servoAngle);
      stepY.moveTo(targetSteps);
      currentAngleY = servoAngle;
    }
  } else if (axis == 'z' || axis == 'Z') {
    servoAngle = readServoPosition(SERVO_Z_ID);
    if (servoAngle != -999.0) {
      realAngleZ = servoAngle;
      long targetSteps = angleToSteps(servoAngle);
      stepZ.moveTo(targetSteps);
      currentAngleZ = servoAngle;
    }
  } else if (axis == 'a' || axis == 'A') {  // A ekseni desteği
    servoAngle = readServoPosition(SERVO_A_ID);
    if (servoAngle != -999.0) {
      realAngleA = servoAngle;
      long targetSteps = angleToSteps(servoAngle);
      stepA.moveTo(targetSteps);
      currentAngleA = servoAngle;
    }
  }
}

// Tüm eksenleri servo ile senkronize et
void syncAllWithServo() {
  syncWithServo('x');
  syncWithServo('y');
  syncWithServo('z');
  syncWithServo('a');  // A ekseni senkronizasyonu
}

// --- yardımcılar ---
long clampAbs(long v, long vmax){        // -vmax..+vmax aralığına sıkıştır
  if (v >  vmax) v =  vmax;
  if (v < -vmax) v = -vmax;
  return v;
}

void setAbsSpeedSelected(long v){
  if (selX){ stepX.setSpeed( clampAbs(v, X_MAX_ABS) ); }
  if (selY){ stepY.setSpeed( clampAbs(v, Y_MAX_ABS) ); }
  if (selZ){ stepZ.setSpeed( clampAbs(v, Z_MAX_ABS) ); }
  if (selA){ stepA.setSpeed( clampAbs(v, A_MAX_ABS) ); }  // A ekseni hız kontrolü
  printStatus();
}

void setAbsSpeedAxis(char axis, long v){
  if (axis=='x' || axis=='X'){ stepX.setSpeed( clampAbs(v, X_MAX_ABS) ); }
  else if (axis=='y' || axis=='Y'){ stepY.setSpeed( clampAbs(v, Y_MAX_ABS) ); }
  else if (axis=='z' || axis=='Z'){ stepZ.setSpeed( clampAbs(v, Z_MAX_ABS) ); }
  else if (axis=='a' || axis=='A'){ stepA.setSpeed( clampAbs(v, A_MAX_ABS) ); }  // A ekseni hız kontrolü
  printStatus();
}

// "v" komutunun parselenmesi (v1200 | v-800 | vx=5000 | vy -3000 | vz2000)
void handleVCommand() {
  String rest = Serial.readStringUntil('\n'); // 'v' den sonrası
  rest.trim();                                // boşlukları kırp
  rest.toLowerCase();

  if (rest.length()==0){
    Serial.println(F("V komutu bos: ornekler -> v1200 | v-800 | vx=5000 | vy -3000 | vz2000 | va=1000"));
    return;
  }

  // Sadece sayı ise -> seçili eksen(ler)
  if (isDigit(rest[0]) || rest[0]=='-' || rest[0]=='+'){
    long v = rest.toInt();
    setAbsSpeedSelected(v);
    return;
  }

  // Eksen belirtilmis: "vx=1200", "vy -3000", "vz2000" gibi
  char axis = rest[0];
  // kalan kısımda ayırıcıları (= veya boşluk) tolere et
  int eq = rest.indexOf('=');
  int sp = rest.indexOf(' ');
  int start = 1;
  if (eq >= 1) start = eq+1;
  else if (sp >= 1) start = sp+1;
  // eğer ne '=' ne de ' ' yoksa doğrudan eksenden sonra sayı bekleriz
  String num = rest.substring(start);
  num.trim();

  if (num.length()==0){
    Serial.println(F("V komutu sayi eksik: ornek -> vx=5000"));
    return;
  }

  long v = num.toInt();
  setAbsSpeedAxis(axis, v);
}

// Açı komutlarını işle (a90.5 | ax=180 | ay-45 | az+90)
void handleAngleCommand() {
  String rest = Serial.readStringUntil('\n');
  rest.trim();
  rest.toLowerCase();

  if (rest.length() == 0) {
    Serial.println(F("A komutu bos: ornekler -> a90 | ax=180 | ay-45 | az+90 | aa=270"));
    return;
  }

  // Sadece sayı ise -> seçili eksen(ler)
  if (isDigit(rest[0]) || rest[0] == '-' || rest[0] == '+' || rest[0] == '.') {
    float angle = rest.toFloat();
    if (selX) moveToAngle('x', angle);
    if (selY) moveToAngle('y', angle);
    if (selZ) moveToAngle('z', angle);
    if (selA) moveToAngle('a', angle);  // A ekseni desteği
    printAngles();
    return;
  }

  // Eksen belirtilmiş: "ax=180", "ay-45", "az+90" gibi
  char axis = rest[0];
  int eq = rest.indexOf('=');
  int sp = rest.indexOf(' ');
  int start = 1;
  if (eq >= 1) start = eq + 1;
  else if (sp >= 1) start = sp + 1;
  
  String num = rest.substring(start);
  num.trim();

  if (num.length() == 0) {
    Serial.println(F("A komutu sayi eksik: ornek -> ax=180"));
    return;
  }

  float angle = num.toFloat();
  moveToAngle(axis, angle);
  printAngles();
}

// Relatif açı komutlarını işle (r90.5 | rx=180 | ry-45 | rz+90)
void handleRelativeAngleCommand() {
  String rest = Serial.readStringUntil('\n');
  rest.trim();
  rest.toLowerCase();

  if (rest.length() == 0) {
    Serial.println(F("R komutu bos: ornekler -> r90 | rx=180 | ry-45 | rz+90 | ra=270"));
    return;
  }

  // Sadece sayı ise -> seçili eksen(ler)
  if (isDigit(rest[0]) || rest[0] == '-' || rest[0] == '+' || rest[0] == '.') {
    float angleDelta = rest.toFloat();
    if (selX) rotateByAngle('x', angleDelta);
    if (selY) rotateByAngle('y', angleDelta);
    if (selZ) rotateByAngle('z', angleDelta);
    if (selA) rotateByAngle('a', angleDelta);  // A ekseni desteği
    printAngles();
    return;
  }

  // Eksen belirtilmiş: "rx=180", "ry-45", "rz+90" gibi
  char axis = rest[0];
  int eq = rest.indexOf('=');
  int sp = rest.indexOf(' ');
  int start = 1;
  if (eq >= 1) start = eq + 1;
  else if (sp >= 1) start = sp + 1;
  
  String num = rest.substring(start);
  num.trim();

  if (num.length() == 0) {
    Serial.println(F("R komutu sayi eksik: ornek -> rx=180"));
    return;
  }

  float angleDelta = num.toFloat();
  rotateByAngle(axis, angleDelta);
  printAngles();
}

void setup() {
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW); // sürücüleri etkinleştir (aktif-LOW)

  stepX.setMaxSpeed(100000);  stepX.setSpeed(0);
  stepY.setMaxSpeed(100000);  stepY.setSpeed(0);
  stepZ.setMaxSpeed(100000);  stepZ.setSpeed(0);
  stepA.setMaxSpeed(100000);  stepA.setSpeed(0);  // A ekseni başlatma

  // RS485 haberleşmesini başlat
  setupRS485();

  Serial.begin(115200);
  delay(1000); // Bağlantı için bekle
  
  Serial.println(F("=== ROBOT KONTROL SISTEMI ==="));
  Serial.print(F("Robot ID: ")); Serial.println(ROBOT_ID);
  Serial.println(F("Motor sec: MX (X), MY (Y), MZ (Z), MA (A), MB (hepsi)"));
  Serial.println(F("Secili eksen(ler): A=eksi, D=arti, W=dur, 0..9 hiz"));
  Serial.println(F("Kisayollar: X0..X9, Y0..Y9, Z0..Z9, A0..A9"));
  Serial.println(F("Hiz sayisal: S=#### | Sx=#### | Sy=#### | Sz=#### | Sa=#### (steps/s)"));
  Serial.println(F("Mutlak hiz: v1200 | v-800 | vx=5000 | vy=-3000 | vz=2000 | va=1000 (steps/s)"));
  Serial.println(F("Aci kontrol: a90 | ax=180 | ay-45 | az+90 | aa=270 (derece)"));
  Serial.println(F("Relatif aci: r90 | rx=180 | ry-45 | rz+90 | ra=270 (derece)"));
  Serial.println(F("MKS Servo: sx | sy | sz | sa (servo ile senkronize)"));
  Serial.println(F("Servo durum: q (gerçek açıları göster)"));
  Serial.println(F("====================================="));
  
  // İlk servo pozisyonlarını oku
  readAllServoPositions();
  
  printReady();
  printStatus();
  printRealAngles();
}

void applyDir(bool pos){
  if (selX){ long s = stepX.speed(); stepX.setSpeed( s==0 ? (pos? mapSpeedDigitX(5):-mapSpeedDigitX(5)) : (pos? labs(s):-labs(s)) ); }
  if (selY){ long s = stepY.speed(); stepY.setSpeed( s==0 ? (pos? mapSpeedDigitY(5):-mapSpeedDigitY(5)) : (pos? labs(s):-labs(s)) ); }
  if (selZ){ long s = stepZ.speed(); stepZ.setSpeed( s==0 ? (pos? mapSpeedDigitZ(5):-mapSpeedDigitZ(5)) : (pos? labs(s):-labs(s)) ); }
  if (selA){ long s = stepA.speed(); stepA.setSpeed( s==0 ? (pos? mapSpeedDigitA(5):-mapSpeedDigitA(5)) : (pos? labs(s):-labs(s)) ); }  // A ekseni yön kontrolü
  printStatus();
}

void setDigitSpeedSelected(int d){
  if (selX){ long s = mapSpeedDigitX(d); if (stepX.speed()<0) s=-s; stepX.setSpeed(s); }
  if (selY){ long s = mapSpeedDigitY(d); if (stepY.speed()<0) s=-s; stepY.setSpeed(s); }
  if (selZ){ long s = mapSpeedDigitZ(d); if (stepZ.speed()<0) s=-s; stepZ.setSpeed(s); }
  if (selA){ long s = mapSpeedDigitA(d); if (stepA.speed()<0) s=-s; stepA.setSpeed(s); }  // A ekseni hız kontrolü
  printStatus();
}

void loop() {
  // tüm eksenleri sürekli koştur
  stepX.runSpeed();
  stepY.runSpeed();
  stepZ.runSpeed();
  stepA.runSpeed();  // A ekseni çalıştırma

  if (!Serial.available()) return;
  char c = Serial.read();

  // ---- Motor seçimi ----
  if (c=='m' || c=='M'){
    while(!Serial.available()){}
    char which = Serial.read();
    if (which=='x'||which=='X'){ selX=true;  selY=false; selZ=false; selA=false; Serial.println(F(">> Secim: X")); }
    else if (which=='y'||which=='Y'){ selX=false; selY=true;  selZ=false; selA=false; Serial.println(F(">> Secim: Y")); }
    else if (which=='z'||which=='Z'){ selX=false; selY=false; selZ=true;  selA=false; Serial.println(F(">> Secim: Z")); }
    else if (which=='a'||which=='A'){ selX=false; selY=false; selZ=false; selA=true;  Serial.println(F(">> Secim: A")); }
    else if (which=='b'||which=='B'){ selX=selY=selZ=selA=true; Serial.println(F(">> Secim: X+Y+Z+A")); }
    printStatus(); return;
  }

  // ---- Yön ve dur ----
  if (c=='a'||c=='A'){ applyDir(false); return; } // eksi
  if (c=='d'||c=='D'){ applyDir(true);  return; } // arti
  if (c=='w'||c=='W'){
    if (selX) stepX.setSpeed(0);
    if (selY) stepY.setSpeed(0);
    if (selZ) stepZ.setSpeed(0);
    if (selA) stepA.setSpeed(0);  // A ekseni durdurma
    printStatus(); return;
  }

  // ---- Hız kademesi (0..9) seçili eksen(ler) ----
  if (c>='0' && c<='9'){ setDigitSpeedSelected(c-'0'); return; }

  // ---- Kısayollar tek eksen ----
  if (c=='x'||c=='X'){ while(!Serial.available()){} char d=Serial.read();
    if (d>='0'&&d<='9'){ long s=mapSpeedDigitX(d-'0'); if(stepX.speed()<0) s=-s; stepX.setSpeed(s); } printStatus(); return; }
  if (c=='y'||c=='Y'){ while(!Serial.available()){} char d=Serial.read();
    if (d>='0'&&d<='9'){ long s=mapSpeedDigitY(d-'0'); if(stepY.speed()<0) s=-s; stepY.setSpeed(s); } printStatus(); return; }
  if (c=='z'||c=='Z'){ while(!Serial.available()){} char d=Serial.read();
    if (d>='0'&&d<='9'){ long s=mapSpeedDigitZ(d-'0'); if(stepZ.speed()<0) s=-s; stepZ.setSpeed(s); } printStatus(); return; }
  if (c=='a'||c=='A'){ while(!Serial.available()){} char d=Serial.read();
    if (d>='0'&&d<='9'){ long s=mapSpeedDigitA(d-'0'); if(stepA.speed()<0) s=-s; stepA.setSpeed(s); } printStatus(); return; }  // A ekseni kısayolu

  // ---- Sayisal hız girisi (S komutu) ----
 // ---- Sayisal hız girisi (S komutu) ----
if (c=='S'){
  String key = Serial.readStringUntil('=');
  long val   = Serial.readStringUntil('\n').toInt();

  if (key.length()==0){ // "S=####" -> seçili grup
    if (selX){ long v=constrain(val,0L,X_MAX_ABS); long s=(stepX.speed()<0)?-v:v; stepX.setSpeed(s); }
    if (selY){ long v=constrain(val,0L,Y_MAX_ABS); long s=(stepY.speed()<0)?-v:v; stepY.setSpeed(s); }
    if (selZ){ long v=constrain(val,0L,Z_MAX_ABS); long s=(stepZ.speed()<0)?-v:v; stepZ.setSpeed(s); }
    if (selA){ long v=constrain(val,0L,A_MAX_ABS); long s=(stepA.speed()<0)?-v:v; stepA.setSpeed(s); }  // A ekseni hız kontrolü
  } else if (key.endsWith("x")||key.endsWith("X")){
    long v=constrain(val,0L,X_MAX_ABS); long s=(stepX.speed()<0)?-v:v; stepX.setSpeed(s);
  } else if (key.endsWith("y")||key.endsWith("Y")){
    long v=constrain(val,0L,Y_MAX_ABS); long s=(stepY.speed()<0)?-v:v; stepY.setSpeed(s);
  } else if (key.endsWith("z")||key.endsWith("Z")){
    long v=constrain(val,0L,Z_MAX_ABS); long s=(stepZ.speed()<0)?-v:v; stepZ.setSpeed(s);
  } else if (key.endsWith("a")||key.endsWith("A")){  // A ekseni hız kontrolü
    long v=constrain(val,0L,A_MAX_ABS); long s=(stepA.speed()<0)?-v:v; stepA.setSpeed(s);
  }
  printStatus();
  return;
}


  // ---- Yeni: V komutu (mutlak hiz, isaret yonu belirler) ----
  if (c=='v' || c=='V'){
    handleVCommand();
    return;
  }

  // ---- Açı komutları ----
  if (c=='a' || c=='A'){
    handleAngleCommand();
    return;
  }

  // ---- Relatif açı komutları ----
  if (c=='r' || c=='R'){
    handleRelativeAngleCommand();
    return;
  }

  // ---- Açı durumu sorgulama ----
  if (c=='p' || c=='P'){
    printAngles();
    return;
  }

  // ---- MKS Servo senkronizasyon komutları ----
  if (c=='s' || c=='S'){
    while(!Serial.available()){}
    char which = Serial.read();
    if (which=='x'||which=='X'){ syncWithServo('x'); Serial.println(F(">> X ekseni servo ile senkronize edildi")); }
    else if (which=='y'||which=='Y'){ syncWithServo('y'); Serial.println(F(">> Y ekseni servo ile senkronize edildi")); }
    else if (which=='z'||which=='Z'){ syncWithServo('z'); Serial.println(F(">> Z ekseni servo ile senkronize edildi")); }
    else if (which=='a'||which=='A'){ syncWithServo('a'); Serial.println(F(">> A ekseni servo ile senkronize edildi")); }
    else if (which=='b'||which=='B'){ syncAllWithServo(); Serial.println(F(">> Tüm eksenler servo ile senkronize edildi")); }
    printRealAngles();
    return;
  }

  // ---- MKS Servo durumu sorgulama ----
  if (c=='q' || c=='Q'){
    readAllServoPositions();
    printRealAngles();
    return;
  }
}
