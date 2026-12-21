/* =====================================================================
   AA-12V 탐사로버  —  Arduino Nano 메인 제어기
   PUMPKIN IDEA FACTORY MAKERSPACE / SRC 교육용
   ---------------------------------------------------------------------
   하드웨어
     - AA 8개 배터리홀더(알카라인 12V / 니켈수소 9.6V)
     - Arduino Nano (ATmega328P) + 나노 쉴드 단자대
     - L298N 모터드라이버 1개 : 왼쪽 TT모터 2개 병렬(OUT1/2), 오른쪽 2개 병렬(OUT3/4)
     - MPU6050(자이로/가속도), BME280(온도/습도/기압)  → I2C (A4 SDA, A5 SCL)
     - HM-10 BLE 모듈 → SoftwareSerial (D2=RX, D3=TX), 9600bps
     - ESP32-CAM 은 L298N 5V/GND 에서 전원만 받음 (데이터선 연결 없음)

   ■ ver4 수정 (모터를 돌리면 IMU 가 끊기고 궤적이 안 그려지던 문제)
     원인: HM-10 이 SoftwareSerial 이라, 수동주행 M 명령(0.15초마다)이 들어오는 동안
           나노가 1글자(약 1ms)씩 인터럽트를 막습니다. 그 사이 I2C(MPU6050) 통신이
           Wire 시간초과 3ms 를 넘겨 실패 → '시간초과 복구'가 1초마다 일어나고,
           복구 중 MPU 를 못 찾으면 mpuOk=false 가 되어 updateImu() 가 위치 계산 전에
           return → 자세·방향·궤적이 모두 멈췄습니다. 모터만 동작한 이유입니다.
     고침: ① Wire 시간초과 3ms → 25ms (명령 수신 중에도 I2C 가 끝까지 마치도록)
           ② 한 번 실패로 바로 복구하지 않고, 연속 실패일 때만 복구
           ③ IMU 가 없거나 읽기에 실패해도 바퀴 속도 모델로 방향·위치 계산을 계속
              (I 텔레메트리 마지막 값 imu = 1 자이로 / 0 바퀴추정)
           ④ 명령 검사 + 체크섬(*XX): SoftwareSerial 송신 중 들어온 글자가 빠져
              'M,180,180' 이 'M,18' 처럼 깨진 명령은 버림 (GCS 3.2 가 체크섬을 붙임,
              체크섬이 없는 예전 GCS 명령도 형식이 맞으면 받음)
           ⑤ 선택: BT_HW_SERIAL 1 로 HM-10 을 하드웨어 시리얼(D0/D1)로 옮기면
              위 충돌이 근본적으로 사라집니다 (아래 '선택 기능' 참고)

   핀 배치 (코드 기준 — 실제 배선과 같음)
     D2  ← HM-10 TXD          D3  → HM-10 RXD (1k/2k 분압 권장)
     D5  → L298N ENA (왼쪽 PWM)   D6 → IN1   D7 → IN2
     D10 → L298N ENB (오른쪽 PWM) D8 → IN3   D9 → IN4
     A4  ↔ SDA (MPU6050, BME280)  A5 ↔ SCL
     A0  ← 배터리 전압 분압(선택, USE_BATT 1)  D11/D12 초음파(선택, USE_SONAR 1)
     D13 → 상태 LED

   ■ I2C 자동 복구 (모터 잡음·접촉 불량·전압 강하 대비)
     ① 부팅 때 버스 풀기 : 나노만 리셋되고 센서는 켜진 채면 센서가 SDA 를 0V 로 잡고
                          멈춰 있을 수 있음 → SCL 을 최대 9번 흔들어 풀고 STOP 신호
     ② 읽기 실패 감시     : MPU6050 0.2초, BME280 3초 연속 실패하면 버스를 풀고 다시 초기화
     ③ 리셋 감지         : 전압이 순간 떨어지면 센서가 잠자기 상태로 돌아가 값이 멈춤
                          → 1초마다 설정 레지스터를 확인해 바뀌었으면 다시 초기화
     ④ 시간초과 감지      : Wire 통신이 3ms 안에 끝나지 않으면 버스를 풀고 다시 초기화
     ⑤ 다시 꽂기 감지      : 빠진(인식 안 된) 센서를 3초마다 찾아, 접촉이 돌아오면 자동 연결
     복구할 때마다 GCS 통신 로그에  N,I2C RECOVER #번호 원인 ...  이 표시됩니다.

   BLE 명령 (GCS → 로버, 한 줄 끝 '\n')
     M,l,r          수동주행 PWM(-255~255). 0.7초 안에 다시 안 오면 자동 정지
     S              즉시 정지(모든 동작 취소)
     T,dir,ms,pwm   시간 주행. dir = F/B/L/R (L/R은 제자리 회전)
     D,cm           직진 거리 주행(음수 = 후진), 자이로로 방향 유지
     A,deg          제자리 회전(+ 왼쪽/반시계, - 오른쪽/시계)
     R,cm,deg       회전반경 cm 로 deg 만큼 원호 주행 (0 이면 제자리 회전)
     G,trackmm,basemm  바퀴 접지점 간 거리 입력 → 회전 기하 계산, EEPROM 저장
     X              스키드 계수(chi) 자동 보정 — 2초 제자리 회전하며 자이로로 측정
     V,pwm,cm,ms    속도 보정 결과 입력 (pwm 으로 ms 동안 간 거리 cm)
     P,pwm          기본 주행 PWM          W,dead,max  PWM 데드밴드/최대값
     J,g100         충돌감지 임계값(×100 g, 0=끔)
     Y,sign         요(yaw) 방향 부호(1/-1)  Z  위치 원점 재설정   C  자이로 재보정
     Q              설정값·센서상태 요청  H  하트비트(응답 h)
     U              I2C 센서 다시 찾기 (배선을 고친 뒤 재부팅 없이)

   명령 끝에 *XX (앞 글자 전체 XOR, 16진수 2자리)를 붙이면 로버가 검사합니다. 예) M,150,150*5C

   텔레메트리 (로버 → GCS)
     I,roll10,pitch10,yaw10,x10,y10,mode,sonar,imu  5Hz  (각도·위치 ×10, imu 1=자이로 0=바퀴추정)
     E,temp100,hum10,press10,alt10,vib100,batt100   1Hz
     K,cmd  명령 접수   F,cmd 동작 완료   B,x10,y10 충돌/장애물 이벤트
     G,track,base,chi1000,beff,sweep,vcal10,pwmcal,dead,max,base,yawsign  기하/설정
     U,mpu,chip,bme,주소...  I2C 센서 상태 (16진수, 0=없음)
     N,...  안내 메시지 (I2C 자동 복구 기록 포함)
   ===================================================================== */
#include <Wire.h>
#include <SoftwareSerial.h>
#include <EEPROM.h>
#include <math.h>

// ---------------- 팀 설정 ----------------
#define TEAM_ID 5          // ESP32-CAM 의 TEAM_ID 와 같게. BLE 이름이 PUMPKIN-01 처럼 바뀝니다
#define HM10_SET_NAME 5    // 1 = 부팅 때 HM-10 이름을 자동으로 바꿈 (한 번 바뀌면 0 으로 해도 유지)

// ---------------- 선택 기능 ----------------
// HM-10 을 하드웨어 시리얼로: 0 = D2/D3 SoftwareSerial (기본, 지금 배선 그대로)
//                            1 = D0(RX)/D1(TX) 하드웨어 시리얼 — I2C 와 충돌이 전혀 없음 (가장 안정)
//   1 로 쓸 때 배선: HM-10 TXD → D0(RX0),  D1(TX1) → 1k/2k 분압 → HM-10 RXD
//   주의: 업로드할 때는 HM-10 TXD → D0 선을 잠시 빼야 합니다. 시리얼 모니터 디버그 출력은 꺼집니다.
#define BT_HW_SERIAL 0
#define USE_BATT   0      // A0 배터리 분압(10k/4.7k) 연결 시 1
#define USE_SONAR  0      // HC-SR04 추가 시 1 (D11 TRIG, D12 ECHO)
#define BATT_RATIO 3.128  // (10k+4.7k)/4.7k

// ---------------- 핀 ----------------
const uint8_t PIN_BT_RX = 2, PIN_BT_TX = 3;
const uint8_t ENA = 5, IN1 = 6, IN2 = 7;     // 왼쪽
const uint8_t ENB = 10, IN3 = 8, IN4 = 9;    // 오른쪽
const uint8_t PIN_LED = 13, PIN_TRIG = 11, PIN_ECHO = 12;

#if BT_HW_SERIAL
  #define bt Serial                 // HM-10 이 USB 시리얼 자리를 씀
  #define DBG if (0) Serial         // 디버그 출력 끔 (HM-10 으로 새어 나가지 않게)
#else
  SoftwareSerial bt(PIN_BT_RX, PIN_BT_TX);
  #define DBG Serial
#endif

// ---------------- 동작 모드 (함수보다 먼저 선언) ----------------
// Arduino IDE 는 함수 선언(프로토타입)을 첫 함수 앞에 자동으로 넣습니다.
// 함수 인자에 쓰는 자료형은 그보다 위에 있어야 컴파일됩니다.
enum Mode : uint8_t { IDLE = 0, MANUAL, TIMED, DIST, TURN, ARC, CALIB };
Mode mode = IDLE;
unsigned long lastImu = 0, lastTel = 0, lastEnv = 0, lastSonar = 0;   // 주기 작업 타이머

// ---------------- 설정(EEPROM) ----------------
struct Cfg {
  uint16_t magic;
  int16_t trackMm;   // 좌우 바퀴 접지점 간 거리(윤거)
  int16_t baseMm;    // 앞뒤 바퀴 접지점 간 거리(축거)
  float chi;         // 스키드 계수 (유효윤거 = chi × 윤거)
  float vcal;        // pwmCal 에서의 직진 속도 cm/s
  int16_t pwmCal;    // 속도 보정 PWM
  int16_t dead;      // 모터가 안 도는 PWM 하한
  int16_t maxPwm;    // 최대 PWM (TT모터 과전압 보호)
  int16_t basePwm;   // 자율주행 기본 PWM
  int8_t yawSign;    // 자이로 방향
};
const uint16_t CFG_MAGIC = 0xB0A7;
Cfg cfg;

void cfgDefault() {
  cfg.magic = CFG_MAGIC;
  cfg.trackMm = 150; cfg.baseMm = 120;
  float r = (float)cfg.baseMm / cfg.trackMm;
  cfg.chi = 1.0 + r * r;           // 초기 추정값, X 명령으로 실측 보정
  cfg.vcal = 25.0; cfg.pwmCal = 150;
  cfg.dead = 60; cfg.maxPwm = 180; cfg.basePwm = 140;
  cfg.yawSign = 1;
}
void cfgLoad() { EEPROM.get(0, cfg); if (cfg.magic != CFG_MAGIC) { cfgDefault(); EEPROM.put(0, cfg); } }
void cfgSave() { EEPROM.put(0, cfg); }

// ---------------- I2C 공통 ----------------
void i2cBegin() {
  Wire.begin();
  Wire.setClock(100000);    // 100kHz: 브레드보드·긴 점퍼선에서도 안정적
#if defined(ARDUINO_ARCH_AVR)     // AVR 보드 패키지 1.8.3 이상
  // 배선이 잘못돼 버스가 멈춰도 프로그램은 계속 동작.
  // ver3 의 3ms 는 너무 짧았습니다: BLE 명령 한 줄(약 10글자)을 SoftwareSerial 이 받는 동안
  // 인터럽트가 약 10ms 막혀 정상 I2C 읽기도 시간초과로 끊겼습니다 → 25ms 로 늘림.
  Wire.setWireTimeout(25000, true);
#endif
}
bool i2cHas(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }

// 센서가 SDA 를 0V 로 붙잡고 멈춘 버스를 풀어 줍니다.
// SCL 을 최대 9번 흔들면 센서가 보내던 바이트를 끝내고 SDA 를 놓습니다. 그 뒤 STOP 신호.
// 핀은 절대 HIGH 로 직접 밀지 않고 '놓기(INPUT_PULLUP)'만 합니다 → 3.3V 센서에도 안전.
// 반환: true = SDA·SCL 모두 HIGH 로 풀림, false = 여전히 잡혀 있음(배선·전원 문제)
bool i2cBusRecover() {
#if defined(WIRE_HAS_END)
  Wire.end();
#endif
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
  delayMicroseconds(20);
  for (uint8_t i = 0; i < 9 && digitalRead(SDA) == LOW; i++) {
    digitalWrite(SCL, LOW); pinMode(SCL, OUTPUT); delayMicroseconds(10);
    pinMode(SCL, INPUT_PULLUP); delayMicroseconds(10);
  }
  // STOP 신호: SCL 이 HIGH 인 동안 SDA 를 LOW → HIGH
  digitalWrite(SDA, LOW); pinMode(SDA, OUTPUT); delayMicroseconds(10);
  pinMode(SCL, INPUT_PULLUP); delayMicroseconds(10);
  pinMode(SDA, INPUT_PULLUP); delayMicroseconds(20);
  bool ok = digitalRead(SDA) == HIGH && digitalRead(SCL) == HIGH;
  i2cBegin();
  return ok;
}

// ---------------- MPU6050 ----------------
uint8_t MPU = 0;          // 찾은 주소 (0x68, AD0 핀이 HIGH 면 0x69). 0 = 없음
bool mpuOk = false;
float gzBias = 0, gxBias = 0, gyBias = 0;
float roll = 0, pitch = 0, yaw = 0, gzDps = 0;
float axG = 0, ayG = 0, azG = 1;
float vibSum = 0, vibSq = 0; uint16_t vibN = 0;   // 진동(지형 거칠기) 통계
float lastAccMag = 1.0;

void mpuWrite(uint8_t r, uint8_t v) { Wire.beginTransmission(MPU); Wire.write(r); Wire.write(v); Wire.endTransmission(); }
bool mpuReadReg(uint8_t r, uint8_t *v) {
  Wire.beginTransmission(MPU); Wire.write(r);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (uint8_t)1) != 1) return false;
  *v = Wire.read(); return true;
}
bool mpuRead(int16_t *d) {
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (uint8_t)14) != 14) return false;
  for (uint8_t i = 0; i < 7; i++) { int16_t h = Wire.read(); d[i] = (h << 8) | Wire.read(); }
  return true;
}
void mpuInit() {
  MPU = 0;
  for (uint8_t t = 0; t < 3 && !MPU; t++) {     // 모터 잡음으로 한 번 놓쳐도 다시 확인
    MPU = i2cHas(0x68) ? 0x68 : (i2cHas(0x69) ? 0x69 : 0);
    if (!MPU) delay(5);
  }
  mpuOk = (MPU != 0);
  if (!mpuOk) return;
  mpuWrite(0x6B, 0x00);   // 깨우기 (전압이 떨어져 리셋되면 0x40 잠자기 상태가 됨)
  mpuWrite(0x1A, 0x03);   // DLPF 44Hz
  mpuWrite(0x1B, 0x00);   // ±250 dps
  mpuWrite(0x1C, 0x00);   // ±2 g
  delay(50);
}
void gyroCalibrate() {
  if (!mpuOk) return;
  int16_t d[7]; float sx = 0, sy = 0, sz = 0; uint16_t n = 0;
  digitalWrite(PIN_LED, HIGH);
  for (uint16_t i = 0; i < 400; i++) {
    if (mpuRead(d)) { sx += d[4]; sy += d[5]; sz += d[6]; n++; }
    delay(3);
  }
  if (n) { gxBias = sx / n; gyBias = sy / n; gzBias = sz / n; }
  digitalWrite(PIN_LED, LOW);
}

// ---------------- BME280 / BMP280 (라이브러리 없이 데이터시트 보정식) ----------------
uint8_t bmeAddr = 0;
uint8_t bmeChip = 0;      // 0x60 = BME280 (온도·습도·기압), 0x58 = BMP280 (습도 없음)
uint16_t T1, P1; int16_t T2, T3, P2, P3, P4, P5, P6, P7, P8, P9;
uint8_t H1, H3; int16_t H2, H4, H5; int8_t H6;
float tempC = NAN, humP = NAN, pressHpa = NAN, altM = NAN;
float p0Hpa = 1013.25;   // 고도 기준(첫 측정값으로 0m 설정)
bool p0Set = false;

// 레지스터 읽기: 주소를 쓴 뒤 STOP 없이 바로 읽기(repeated start) — 데이터시트 권장 방식
uint8_t bmeR8(uint8_t r) { Wire.beginTransmission(bmeAddr); Wire.write(r); Wire.endTransmission(false); if (Wire.requestFrom(bmeAddr, (uint8_t)1) != 1) return 0; return Wire.read(); }
uint16_t bmeR16LE(uint8_t r) { uint16_t lo = bmeR8(r); uint16_t hi = bmeR8(r + 1); return (hi << 8) | lo; }
void bmeW8(uint8_t r, uint8_t v) { Wire.beginTransmission(bmeAddr); Wire.write(r); Wire.write(v); Wire.endTransmission(); }

void bmeInit() {
  uint8_t cands[2] = {0x76, 0x77};
  for (uint8_t i = 0; i < 2; i++) {
    bmeAddr = cands[i];
    Wire.beginTransmission(bmeAddr);
    if (Wire.endTransmission() == 0) {
      bmeChip = bmeR8(0xD0);
      if (bmeChip == 0x60 || bmeChip == 0x58) break;   // 0x60 BME280, 0x58 BMP280
    }
    bmeAddr = 0;
  }
  if (!bmeAddr) { bmeChip = 0; return; }
  T1 = bmeR16LE(0x88); T2 = bmeR16LE(0x8A); T3 = bmeR16LE(0x8C);
  P1 = bmeR16LE(0x8E); P2 = bmeR16LE(0x90); P3 = bmeR16LE(0x92); P4 = bmeR16LE(0x94);
  P5 = bmeR16LE(0x96); P6 = bmeR16LE(0x98); P7 = bmeR16LE(0x9A); P8 = bmeR16LE(0x9C); P9 = bmeR16LE(0x9E);
  if (bmeChip == 0x60) {
    H1 = bmeR8(0xA1); H2 = bmeR16LE(0xE1); H3 = bmeR8(0xE3);
    uint8_t e4 = bmeR8(0xE4), e5 = bmeR8(0xE5), e6 = bmeR8(0xE6);
    H4 = (int16_t)(((int16_t)(int8_t)e4 << 4) | (e5 & 0x0F));
    H5 = (int16_t)(((int16_t)(int8_t)e6 << 4) | (e5 >> 4));
    H6 = (int8_t)bmeR8(0xE7);
    bmeW8(0xF2, 0x01);   // 습도 x1  (ctrl_meas 보다 먼저)
  }
  bmeW8(0xF5, 0xA0);   // standby 1000ms
  bmeW8(0xF4, 0x27);   // 온도 x1, 기압 x1, normal mode  (리셋 감지에 이 값을 씀)
}

// 반환: true = 읽기 성공
bool bmeReadAll() {
  if (!bmeAddr) return false;
  Wire.beginTransmission(bmeAddr); Wire.write(0xF7);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t n = (bmeChip == 0x60) ? 8 : 6;            // BMP280 은 습도 레지스터가 없음
  if (Wire.requestFrom(bmeAddr, n) != n) return false;
  uint8_t d[8] = {0}; for (uint8_t i = 0; i < n; i++) d[i] = Wire.read();
  int32_t adcP = ((int32_t)d[0] << 12) | ((int32_t)d[1] << 4) | (d[2] >> 4);
  int32_t adcT = ((int32_t)d[3] << 12) | ((int32_t)d[4] << 4) | (d[5] >> 4);
  int32_t adcH = ((int32_t)d[6] << 8) | d[7];
  if (adcT == 0x80000) return false;                 // 측정값 없음(초기화 직후·리셋)
  // 온도
  int32_t v1 = ((((adcT >> 3) - ((int32_t)T1 << 1))) * ((int32_t)T2)) >> 11;
  int32_t v2 = (((((adcT >> 4) - ((int32_t)T1)) * ((adcT >> 4) - ((int32_t)T1))) >> 12) * ((int32_t)T3)) >> 14;
  int32_t tFine = v1 + v2;
  tempC = ((tFine * 5 + 128) >> 8) / 100.0;
  // 기압 (float 보정식)
  float f1 = tFine / 2.0 - 64000.0;
  float f2 = f1 * f1 * P6 / 32768.0;
  f2 = f2 + f1 * P5 * 2.0;
  f2 = f2 / 4.0 + P4 * 65536.0;
  f1 = (P3 * f1 * f1 / 524288.0 + P2 * f1) / 524288.0;
  f1 = (1.0 + f1 / 32768.0) * P1;
  if (f1 != 0) {
    float p = 1048576.0 - adcP;
    p = (p - f2 / 4096.0) * 6250.0 / f1;
    f1 = P9 * p * p / 2147483648.0;
    f2 = p * P8 / 32768.0;
    p = p + (f1 + f2 + P7) / 16.0;
    pressHpa = p / 100.0;
    if (!p0Set && pressHpa > 300) { p0Hpa = pressHpa; p0Set = true; }
    altM = 44330.0 * (1.0 - pow(pressHpa / p0Hpa, 0.1903));
  }
  // 습도 (BME280 만)
  if (bmeChip != 0x60) { humP = NAN; return true; }
  float h = tFine - 76800.0;
  h = (adcH - (H4 * 64.0 + H5 / 16384.0 * h)) *
      (H2 / 65536.0 * (1.0 + H6 / 67108864.0 * h * (1.0 + H3 / 67108864.0 * h)));
  h = h * (1.0 - H1 * h / 524288.0);
  if (h > 100) h = 100; if (h < 0) h = 0;
  humP = h;
  return true;
}

// ---------------- 모터 ----------------
int curL = 0, curR = 0;   // 실제 출력 PWM (부호 = 방향)
int tgtL = 0, tgtR = 0;   // 목표 PWM
// 소프트스타트: PWM 을 10ms 마다 RAMP_STEP 씩만 올립니다.
// 모터 기동전류가 한꺼번에 흐르지 않아 배터리 전압이 덜 떨어지고 센서·ESP32-CAM 이 안정됩니다.
// 줄이거나 멈추는 쪽은 즉시 반영 (안전). 방향이 바뀔 때는 한 번 0 을 거칩니다.
const int RAMP_STEP = 15;    // 0 → 180 까지 약 0.12초

void setSide(uint8_t en, uint8_t a, uint8_t b, int pwm) {
  if (pwm > 0) { digitalWrite(a, HIGH); digitalWrite(b, LOW); }
  else if (pwm < 0) { digitalWrite(a, LOW); digitalWrite(b, HIGH); }
  else { digitalWrite(a, LOW); digitalWrite(b, LOW); }
  analogWrite(en, abs(pwm));
}
int slew(int cur, int tgt) {
  if (tgt == 0) return 0;
  if (cur != 0 && ((cur > 0) != (tgt > 0))) return 0;          // 방향 전환: 먼저 정지
  if (abs(tgt) <= abs(cur)) return tgt;                          // 감속은 즉시
  int step = min(RAMP_STEP, abs(tgt) - abs(cur));
  return tgt > 0 ? cur + step : cur - step;
}
void applyMotors() {
  int l = slew(curL, tgtL), r = slew(curR, tgtR);
  if (l != curL) { curL = l; setSide(ENA, IN1, IN2, l); }
  if (r != curR) { curR = r; setSide(ENB, IN3, IN4, r); }
}
void drive(int l, int r) {
  tgtL = constrain(l, -cfg.maxPwm, cfg.maxPwm);
  tgtR = constrain(r, -cfg.maxPwm, cfg.maxPwm);
  applyMotors();             // 감속·정지는 여기서 바로 반영
}

// PWM → 바퀴 선속도(cm/s) 모델 (데드밴드 이상에서 선형)
float speedOf(int pwm) {
  int a = abs(pwm);
  if (a <= cfg.dead) return 0;
  float v = cfg.vcal * (float)(a - cfg.dead) / (float)(cfg.pwmCal - cfg.dead);
  return pwm > 0 ? v : -v;
}
// 바퀴 선속도 → PWM (역모델)
int pwmOf(float v) {
  if (fabs(v) < 0.05) return 0;
  float a = cfg.dead + fabs(v) / cfg.vcal * (cfg.pwmCal - cfg.dead);
  int p = (int)(a + 0.5);
  if (p > cfg.maxPwm) p = cfg.maxPwm;
  return v > 0 ? p : -p;
}

// ---------------- 회전 기하 ----------------
// 유효 윤거 B = chi × T.  반경 R 원호에서  vL = v(R - B/2)/R, vR = v(R + B/2)/R
float bEffCm() { return cfg.chi * cfg.trackMm / 10.0; }
float pivotSweepCm() {   // 제자리 회전 시 바퀴 접지점이 그리는 원의 반지름
  float t = cfg.trackMm / 20.0, b = cfg.baseMm / 20.0;
  return sqrt(t * t + b * b);
}

// ---------------- 위치(오도메트리) ----------------
float posX = 0, posY = 0;    // cm. x = 처음 앞방향, y = 처음 왼쪽
float travelCm = 0;          // 현재 동작 중 이동거리

// ---------------- 동작 상태 ----------------
// (enum Mode 와 변수 mode 는 파일 위쪽에 선언되어 있습니다)
char curCmd = 0;
unsigned long modeStart = 0, lastCmdMs = 0, timeout = 0;
float targetYaw = 0, targetVal = 0, holdYaw = 0;
int basePl = 0, basePr = 0;
bool headingHold = false;
float calYaw0 = 0; bool calMeasuring = false;
const float K_HEAD = 4.0;          // 직진 방향유지 비례 게인 (PWM/deg)
float bumpG = 0.60;                // 충돌 감지 가속도 급변 임계값(g). J 명령으로 변경, 0 = 끔

void reply(char c, char cmd) { bt.print(c); bt.print(','); bt.println(cmd); }

void stopAll(bool notify) {
  drive(0, 0);
  if (notify && mode != IDLE && mode != MANUAL) reply('F', curCmd);
  mode = IDLE; headingHold = false;
}

void startMode(Mode m, char cmd, unsigned long tmo) {
  mode = m; curCmd = cmd; modeStart = millis(); timeout = tmo; travelCm = 0;
  reply('K', cmd);
}

void sendGeo() {
  bt.print(F("G,")); bt.print(cfg.trackMm); bt.print(','); bt.print(cfg.baseMm); bt.print(',');
  bt.print((long)(cfg.chi * 1000)); bt.print(','); bt.print((long)(bEffCm() * 10)); bt.print(',');
  bt.print((long)(pivotSweepCm() * 10)); bt.print(','); bt.print((long)(cfg.vcal * 10)); bt.print(',');
  bt.print(cfg.pwmCal); bt.print(','); bt.print(cfg.dead); bt.print(','); bt.print(cfg.maxPwm); bt.print(',');
  bt.print(cfg.basePwm); bt.print(','); bt.println(cfg.yawSign);
}

// ---------------- I2C 센서 시작 · 진단 ----------------
void sensorsInit() {
  i2cBusRecover();          // 부팅 때 먼저 버스 풀기 (나노만 리셋된 경우 대비) + Wire 시작
  mpuInit();
  bmeInit();
  delay(300);
  gyroCalibrate();
  lastImu = micros();
}

// U,MPU주소,칩ID,BME주소,찾은주소들...   (16진수, 0 = 없음)
// 예) U,68,60,76,68,76   → MPU6050 0x68, BME280 0x76 정상
//     U,0,0,0            → I2C 장치가 하나도 없음 (A4/A5 배선·센서 전원 확인)
void sendSensors() {
  char line[64]; uint8_t n = snprintf(line, sizeof(line), "U,%X,%X,%X", MPU, bmeChip, bmeAddr);
  for (uint8_t a = 0x08; a < 0x78 && n < sizeof(line) - 4; a++)
    if (i2cHas(a)) n += snprintf(line + n, sizeof(line) - n, ",%X", a);
  bt.println(line);
  DBG.println(line);
  DBG.print(F("MPU6050: ")); DBG.println(mpuOk ? F("OK") : F("없음 - A4(SDA)/A5(SCL), VCC/GND 확인"));
  DBG.print(F("BME/BMP280: "));
  DBG.println(bmeChip == 0x60 ? F("BME280 OK") : bmeChip == 0x58 ? F("BMP280 (습도 없음)") : F("없음 - 3V3/GND, A4/A5 확인"));
}

// ---------------- I2C 자동 복구 ----------------
uint16_t i2cRecoverCount = 0;
uint8_t mpuFail = 0, bmeFail = 0;
unsigned long lastRecover = 0, lastHealth = 0, lastProbe = 0;

// 버스를 풀고 두 센서를 다시 초기화합니다 (자이로 보정값과 위치는 그대로 유지).
// 걸리는 시간 약 60ms. 센서가 빠져 있으면 '없음'으로 바꾸고, 다시 꽂히면 자동으로 찾습니다.
void sensorsRecover(const __FlashStringHelper *why) {
  if (millis() - lastRecover < 500) return;          // 너무 자주 하지 않기
  lastRecover = millis();
  uint8_t prevMpu = MPU, prevChip = bmeChip;
  bool busOk = i2cBusRecover();
  mpuInit();
  bmeInit();
  mpuFail = bmeFail = 0;
  i2cRecoverCount++;
  lastImu = micros();
  bt.print(F("N,I2C RECOVER #")); bt.print(i2cRecoverCount); bt.print(' '); bt.print(why);
  bt.print(busOk ? F(" bus=OK") : F(" bus=STUCK"));
  bt.print(F(" mpu=")); bt.print(MPU, HEX); bt.print(F(" bme=")); bt.println(bmeChip, HEX);
  DBG.print(F("I2C 자동 복구 #")); DBG.print(i2cRecoverCount); DBG.print(' '); DBG.print(why);
  DBG.println(busOk ? F("  버스 정상") : F("  버스가 계속 잡혀 있음 → 배선·센서 전원 확인"));
  if (MPU != prevMpu || bmeChip != prevChip) sendSensors();   // 센서 상태가 바뀌면 GCS 표시 갱신
}

// 1초마다: 시간초과 · 센서 리셋 · 다시 꽂힌 센서 확인
// ver4: 한 번의 읽기 실패(모터 잡음·명령 수신 중 지연)로는 복구하지 않고, 연속으로 실패할 때만 복구합니다.
//       복구는 약 60ms 동안 센서를 다시 찾는 일이라, 너무 자주 하면 오히려 IMU 가 끊깁니다.
uint8_t toStreak = 0, mpuChkFail = 0, bmeChkFail = 0;
bool bmeReadF4(uint8_t *v) {
  Wire.beginTransmission(bmeAddr); Wire.write(0xF4);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(bmeAddr, (uint8_t)1) != 1) return false;
  *v = Wire.read(); return true;
}
void sensorsHealth() {
#if defined(ARDUINO_ARCH_AVR)
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
    if (++toStreak >= 2) { toStreak = 0; sensorsRecover(F("timeout")); return; }   // 2초 연속일 때만
  } else toStreak = 0;
#endif
  if (mpuOk) {   // 전압이 순간 떨어져 MPU 가 리셋되면 잠자기(0x40)로 돌아가 값이 멈춤
    uint8_t pm;
    bool rd = mpuReadReg(0x6B, &pm);
    if (rd && (pm & 0x40)) { mpuChkFail = 0; sensorsRecover(F("mpu-reset")); return; }   // 확실한 리셋
    if (!rd) { if (++mpuChkFail >= 2) { mpuChkFail = 0; sensorsRecover(F("mpu-lost")); return; } }
    else mpuChkFail = 0;
  }
  if (bmeAddr) {   // BME 가 리셋되면 0xF4 가 0x00 으로 돌아감
    uint8_t f4;
    bool rd = bmeReadF4(&f4);
    if (rd && f4 != 0x27) { bmeChkFail = 0; sensorsRecover(F("bme-reset")); return; }
    if (!rd) { if (++bmeChkFail >= 3) { bmeChkFail = 0; sensorsRecover(F("bme-lost")); return; } }
    else bmeChkFail = 0;
  }
  if ((!mpuOk || !bmeAddr) && millis() - lastProbe > 3000) {    // 빠진 센서가 다시 꽂혔는지
    lastProbe = millis();
    if ((!mpuOk && (i2cHas(0x68) || i2cHas(0x69))) || (!bmeAddr && (i2cHas(0x76) || i2cHas(0x77))))
      sensorsRecover(F("hotplug"));
  }
}

// ---------------- 초음파(선택) ----------------
int sonarCm = -1;
#if USE_SONAR
int readSonar() {
  digitalWrite(PIN_TRIG, LOW); delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10); digitalWrite(PIN_TRIG, LOW);
  unsigned long d = pulseIn(PIN_ECHO, HIGH, 12000UL);   // 최대 약 2m
  return d ? (int)(d / 58) : -1;
}
#endif

// ---------------- HM-10 이름 ----------------
// HM-10 이름을 PUMPKIN-팀번호 로 설정 (연결 전 상태에서만 AT 명령이 먹힙니다)
// 정품 HM-10 은 줄바꿈 없이, 호환 모듈(BT05·CC41·JDY 등)은 \r\n 이 있어야 응답하므로 먼저 종류를 확인합니다.
// 이미 같은 이름이면 아무것도 바꾸지 않습니다.
uint8_t btResp(char *out, uint8_t len, uint16_t ms) {
  uint8_t n = 0; unsigned long t0 = millis();
  while (millis() - t0 < ms) { while (bt.available() && n < len - 1) out[n++] = bt.read(); }
  out[n] = 0; return n;
}
void hm10Cmd(const char *cmd, const char *arg, bool crlf) {
  bt.print(cmd); if (arg) bt.print(arg); if (crlf) bt.print(F("\r\n"));
}
void hm10SetName() {
  char name[12], r[40];
  snprintf(name, sizeof(name), "PUMPKIN-%02d", TEAM_ID);
  delay(600);
  while (bt.available()) bt.read();
  bool crlf = false;
  hm10Cmd("AT", NULL, false); btResp(r, sizeof(r), 400);
  if (!strstr(r, "OK")) {                       // 정품이 아니면 줄바꿈을 보내 호환 모듈인지 확인
    bt.print(F("\r\n")); btResp(r, sizeof(r), 400);
    if (!strstr(r, "OK")) { DBG.println(F("HM-10 AT 응답 없음 - 이름 변경 생략")); return; }
    crlf = true;
  }
  hm10Cmd("AT+NAME?", NULL, crlf); btResp(r, sizeof(r), 500);
  if (strstr(r, name)) { DBG.print(F("BLE 이름 확인: ")); DBG.println(name); return; }
  hm10Cmd("AT+NAME", name, crlf); btResp(r, sizeof(r), 500);
  hm10Cmd("AT+RESET", NULL, crlf); delay(1200);
  while (bt.available()) bt.read();
  DBG.print(F("BLE 이름 변경: ")); DBG.println(name);
}

// ---------------- 명령 처리 ----------------
char buf[48]; uint8_t bufLen = 0;

float argF(uint8_t idx) {   // buf 를 ',' 로 나눈 idx 번째 값
  char *p = buf; uint8_t n = 0;
  while (*p && n < idx) { if (*p == ',') n++; p++; }
  return (n == idx) ? atof(p) : 0;
}
char argC(uint8_t idx) {
  char *p = buf; uint8_t n = 0;
  while (*p && n < idx) { if (*p == ',') n++; p++; }
  return (n == idx) ? *p : 0;
}

void beginArc(float radiusCm, float deg, char cmd) {
  float vc = speedOf(cfg.basePwm);
  float B = bEffCm();
  if (radiusCm < 0.5) {   // 제자리 회전
    targetYaw = yaw + deg; targetVal = deg;
    startMode(TURN, cmd, 1000UL + (unsigned long)(fabs(deg) * 60));
    return;
  }
  float vIn = vc * (radiusCm - B / 2) / radiusCm;
  float vOut = vc * (radiusCm + B / 2) / radiusCm;
  float vMax = speedOf(cfg.maxPwm);
  if (fabs(vOut) > vMax) { float s = vMax / fabs(vOut); vIn *= s; vOut *= s; }
  if (deg >= 0) { basePl = pwmOf(vIn); basePr = pwmOf(vOut); }   // 왼쪽(반시계) 회전 → 오른쪽 바퀴가 바깥
  else          { basePl = pwmOf(vOut); basePr = pwmOf(vIn); }
  targetYaw = yaw + deg; targetVal = deg;
  float arcLen = radiusCm * fabs(deg) * DEG_TO_RAD;
  float vCenter = (vIn + vOut) / 2;
  unsigned long est = vCenter > 1 ? (unsigned long)(arcLen / vCenter * 1000) : 8000;
  startMode(ARC, cmd, est * 2 + 2000);
  drive(basePl, basePr);
}

// 받은 한 줄이 온전한지 검사 (ver4)
// SoftwareSerial 은 로버가 텔레메트리를 보내는 동안 들어온 글자를 잃어버릴 수 있습니다.
// 'M,180,180' 이 'M,18,180' 이나 'M,180,18M,180,180' 처럼 깨지면 엉뚱하게 움직이므로 버립니다.
//  ① *XX 체크섬이 있으면 XOR 값 확인 (GCS 3.2 가 붙여 보냄)  ② 쉼표 개수  ③ 숫자 이외 글자
bool lineValid() {
  char *star = strchr(buf, '*');
  if (star) {
    uint8_t x = 0; for (char *p = buf; p < star; p++) x ^= (uint8_t)*p;
    char *end; long v = strtol(star + 1, &end, 16);
    if (end != star + 3 || *end != 0 || v != x) return false;
    *star = 0; bufLen = star - buf;
  }
  if (bufLen == 0 || (buf[1] && buf[1] != ',')) return false;
  uint8_t commas = 0;
  for (uint8_t i = 1; buf[i]; i++) {
    char ch = buf[i];
    if (ch == ',') { commas++; continue; }
    if ((ch >= '0' && ch <= '9') || ch == '-' || ch == '+' || ch == '.') continue;
    if (buf[0] == 'T' && commas == 1 && strchr("FBLR", ch)) continue;   // T 의 방향 글자
    return false;
  }
  switch (buf[0]) {
    case 'M': case 'G': case 'R': case 'W': return commas == 2;
    case 'D': case 'A': case 'P': case 'J': case 'Y': return commas == 1;
    case 'V': return commas == 3;
    case 'T': return commas == 2 || commas == 3;
    case 'S': case 'H': case 'X': case 'Z': case 'C': case 'Q': case 'U': return commas == 0;
  }
  return false;
}

void handleLine() {
  if (bufLen == 0) return;
  if (!lineValid()) {
    // 수동주행 M 은 0.15초마다 다시 오므로 조용히 버림. 나머지는 GCS 로그에 알림 (GCS 가 다시 보냄)
    if (buf[0] != 'M' && buf[0] >= 'A' && buf[0] <= 'Z') { bt.print(F("N,REJ ")); bt.println(buf[0]); }
    return;
  }
  char c = buf[0];
  switch (c) {
    case 'M': {
      int l = (int)argF(1), r = (int)argF(2);
      if (mode != MANUAL && mode != IDLE) stopAll(true);
      mode = MANUAL; curCmd = 'M';
      drive(l, r); lastCmdMs = millis();
      break; }
    case 'S': stopAll(true); reply('K', 'S'); break;
    case 'H': bt.println('h'); break;
    case 'T': {   // T,dir,ms,pwm
      char d = argC(1); unsigned long ms = (unsigned long)argF(2); int p = (int)argF(3);
      if (p <= 0) p = cfg.basePwm;
      startMode(TIMED, 'T', ms);
      headingHold = (d == 'F' || d == 'B'); holdYaw = yaw;
      if (d == 'F') { basePl = p; basePr = p; }
      else if (d == 'B') { basePl = -p; basePr = -p; }
      else if (d == 'L') { basePl = -p; basePr = p; }
      else if (d == 'R') { basePl = p; basePr = -p; }
      else { basePl = basePr = 0; }
      drive(basePl, basePr);
      break; }
    case 'D': {   // D,cm
      float cm = argF(1);
      targetVal = fabs(cm);
      int p = cm >= 0 ? cfg.basePwm : -cfg.basePwm;
      basePl = basePr = p; headingHold = true; holdYaw = yaw;
      float v = fabs(speedOf(p));
      unsigned long est = v > 1 ? (unsigned long)(targetVal / v * 1000) : 5000;
      startMode(DIST, 'D', est * 2 + 2000);
      drive(basePl, basePr);
      break; }
    case 'A': {   // A,deg
      float deg = argF(1);
      targetYaw = yaw + deg; targetVal = deg;
      startMode(TURN, 'A', 1500UL + (unsigned long)(fabs(deg) * 60));
      break; }
    case 'R': beginArc(argF(1), argF(2), 'R'); break;
    case 'G': {
      int t = (int)argF(1), b = (int)argF(2);
      if (t >= 30 && t <= 1000 && b >= 0 && b <= 1000) {
        cfg.trackMm = t; cfg.baseMm = b;
        float r = (float)b / t; cfg.chi = 1.0 + r * r;   // 기하 기반 초기 추정
        cfgSave();
      }
      sendGeo(); break; }
    case 'X': {   // chi 자동 보정: 2초 제자리 왼쪽 회전
      startMode(CALIB, 'X', 2600);
      calMeasuring = false;
      drive(-cfg.basePwm, cfg.basePwm);
      break; }
    case 'V': {   // V,pwm,cm,ms
      int p = (int)argF(1); float cm = argF(2); float ms = argF(3);
      if (p > cfg.dead && cm > 0 && ms > 100) { cfg.pwmCal = p; cfg.vcal = cm / (ms / 1000.0); cfgSave(); }
      sendGeo(); break; }
    case 'P': { int p = (int)argF(1); if (p > cfg.dead && p <= 255) { cfg.basePwm = p; cfgSave(); } sendGeo(); break; }
    case 'W': {
      int d = (int)argF(1), mx = (int)argF(2);
      if (d >= 0 && d < 200) cfg.dead = d;
      if (mx > cfg.dead && mx <= 255) cfg.maxPwm = mx;
      cfgSave(); sendGeo(); break; }
    case 'Y': { int s = (int)argF(1); cfg.yawSign = (s < 0) ? -1 : 1; cfgSave(); sendGeo(); break; }
    case 'Z': posX = posY = 0; yaw = 0; reply('K', 'Z'); break;
    case 'C': stopAll(false); gyroCalibrate(); reply('K', 'C'); break;
    case 'J': bumpG = argF(1) / 100.0; reply('K', 'J'); break;
    case 'Q':
      sendGeo(); sendSensors();
      bt.print(F("N,I2C recover count ")); bt.println(i2cRecoverCount);
      break;
    case 'U': stopAll(false); sensorsInit(); sendSensors(); break;   // 센서 다시 찾기 (2초)
  }
}

void readBT() {
  while (bt.available()) {
    char ch = bt.read();
    if (ch == '\n' || ch == '\r') { buf[bufLen] = 0; handleLine(); bufLen = 0; }
    else if (bufLen < sizeof(buf) - 1) buf[bufLen++] = ch;
  }
}

// ---------------- 주기 작업 ----------------
// (주기 타이머 변수 lastImu 등은 파일 위쪽에 선언되어 있습니다)

bool imuLive = false;   // true = 이번 주기에 자이로로 방향을 계산함, false = 바퀴 속도로 추정

// 위치(오도메트리) — IMU 가 있든 없든 매 주기 실행 (ver3 은 IMU 실패 시 여기까지 오지 못해 궤적이 멈췄음)
void updateOdom(float dt, bool gyroOk) {
  float vl = speedOf(curL), vr = speedOf(curR);
  if (!gyroOk) {                                       // 자이로 대신 좌우 바퀴 속도 차로 회전량 추정
    yaw += (vr - vl) / bEffCm() * RAD_TO_DEG * dt;     // 오른쪽이 빠르면 왼쪽(+)으로 돎
  }
  float v = (vl + vr) / 2.0;
  float h = yaw * DEG_TO_RAD;
  posX += v * cos(h) * dt;
  posY += v * sin(h) * dt;
  travelCm += fabs(v) * dt;
}

void updateImu() {
  int16_t d[7];
  unsigned long now = micros();
  float dt = (now - lastImu) / 1e6; lastImu = now;
  if (dt <= 0 || dt > 0.1) dt = 0.01;
  if (!mpuOk) { imuLive = false; updateOdom(dt, false); return; }
  if (!mpuRead(d)) {                                   // 읽기 실패 0.2초(20회) 연속이면 복구
    imuLive = false;
    updateOdom(dt, false);                             // 실패한 주기도 바퀴 추정으로 위치는 계속
    if (++mpuFail >= 20) sensorsRecover(F("mpu-read"));
    return;
  }
  mpuFail = 0; imuLive = true;
  axG = d[0] / 16384.0; ayG = d[1] / 16384.0; azG = d[2] / 16384.0;
  float gx = (d[4] - gxBias) / 131.0, gy = (d[5] - gyBias) / 131.0;
  float gzRaw = d[6];
  gzDps = (gzRaw - gzBias) / 131.0 * cfg.yawSign;
  // 정지 상태에서 자이로 바이어스 천천히 추적 (드리프트 감소)
  if (curL == 0 && curR == 0 && fabs(gzDps) < 1.5) { gzBias += 0.002 * (gzRaw - gzBias); gzDps = 0; }
  float rollAcc = atan2(ayG, azG) * RAD_TO_DEG;
  float pitchAcc = atan2(-axG, sqrt(ayG * ayG + azG * azG)) * RAD_TO_DEG;
  roll = 0.98 * (roll + gx * dt) + 0.02 * rollAcc;
  pitch = 0.98 * (pitch + gy * dt) + 0.02 * pitchAcc;
  yaw += gzDps * dt;

  float mag = sqrt(axG * axG + ayG * ayG + azG * azG);
  vibSum += mag; vibSq += mag * mag; vibN++;
  float jerk = fabs(mag - lastAccMag); lastAccMag = mag;

  // 오도메트리: 바퀴 속도 모델 + 자이로 방향
  updateOdom(dt, true);

  // 충돌 감지: 전진/후진 중 가속도 급변
  if ((mode == DIST || mode == TIMED || mode == ARC) && millis() - modeStart > 400 && bumpG > 0 && jerk > bumpG) {
    bt.print(F("B,")); bt.print((long)(posX * 10)); bt.print(','); bt.println((long)(posY * 10));
    stopAll(true);
  }
}

void updateMotion() {
  unsigned long el = millis() - modeStart;
  switch (mode) {
    case MANUAL:
      if (millis() - lastCmdMs > 700) { drive(0, 0); mode = IDLE; }   // 통신 끊김 보호
      break;
    case TIMED:
    case DIST: {
      if ((mode == TIMED && el >= timeout) || (mode == DIST && (travelCm >= targetVal || el >= timeout))) { stopAll(true); break; }
#if USE_SONAR
      if (basePl > 0 && basePr > 0 && sonarCm > 0 && sonarCm < 15) {
        bt.print(F("B,")); bt.print((long)(posX * 10)); bt.print(','); bt.println((long)(posY * 10));
        stopAll(true); break;
      }
#endif
      if (headingHold) {
        float err = holdYaw - yaw;
        int corr = (int)(K_HEAD * err);
        corr = constrain(corr, -40, 40);
        drive(basePl - corr, basePr + corr);
      }
      break; }
    case TURN: {
      float rem = targetYaw - yaw;
      if (fabs(rem) <= 3.0 || el >= timeout) { stopAll(true); break; }
      int p = cfg.basePwm;
      if (fabs(rem) < 25) p = max(cfg.dead + 25, cfg.basePwm * 2 / 3);
      if (rem > 0) drive(-p, p); else drive(p, -p);
      break; }
    case ARC: {
      float rem = targetYaw - yaw;
      if ((targetVal >= 0 && rem <= 2.0) || (targetVal < 0 && rem >= -2.0) || el >= timeout) stopAll(true);
      break; }
    case CALIB: {
      if (!calMeasuring && el >= 500) { calYaw0 = yaw; calMeasuring = true; }
      if (el >= 2500) {
        float dYaw = (yaw - calYaw0) * DEG_TO_RAD;      // 2.0초 동안 회전량
        float w = fabs(dYaw) / 2.0;                     // rad/s
        float v = fabs(speedOf(cfg.basePwm));
        stopAll(true);
        if (w > 0.05 && v > 0.5) {
          float B = 2.0 * v / w;                        // ω = 2v / B
          float c = B / (cfg.trackMm / 10.0);
          if (c > 0.8 && c < 5.0) { cfg.chi = c; cfgSave(); }
        }
        sendGeo();
      }
      break; }
    default: break;
  }
}

void sendTelemetry() {
  bt.print(F("I,")); bt.print((int)(roll * 10)); bt.print(','); bt.print((int)(pitch * 10)); bt.print(',');
  bt.print((long)(yaw * 10)); bt.print(','); bt.print((long)(posX * 10)); bt.print(',');
  bt.print((long)(posY * 10)); bt.print(','); bt.print((int)mode); bt.print(','); bt.print(sonarCm); bt.print(',');
  bt.println(imuLive ? 1 : 0);
}

void sendEnv() {
  if (bmeAddr) {
    if (bmeReadAll()) bmeFail = 0;
    else if (++bmeFail >= 3) sensorsRecover(F("bme-read"));   // 3초 연속 실패하면 복구
  }
  if (!bmeAddr) { tempC = humP = pressHpa = altM = NAN; }     // 센서가 빠지면 '-' 로 표시
  float vib = 0;
  if (vibN > 1) { float m = vibSum / vibN; float var = vibSq / vibN - m * m; vib = var > 0 ? sqrt(var) : 0; }
  vibSum = vibSq = 0; vibN = 0;
  float vb = 0;
#if USE_BATT
  vb = analogRead(A0) * 5.0 / 1023.0 * BATT_RATIO;
#endif
  bt.print(F("E,"));
  bt.print(isnan(tempC) ? -9999L : (long)(tempC * 100)); bt.print(',');
  bt.print(isnan(humP) ? -1L : (long)(humP * 10)); bt.print(',');
  bt.print(isnan(pressHpa) ? -1L : (long)(pressHpa * 10)); bt.print(',');
  bt.print(isnan(altM) ? 0L : (long)(altM * 10)); bt.print(',');
  bt.print((long)(vib * 100)); bt.print(',');
  bt.println((long)(vb * 100));
}

void setup() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT); pinMode(PIN_LED, OUTPUT);
#if USE_SONAR
  pinMode(PIN_TRIG, OUTPUT); pinMode(PIN_ECHO, INPUT);
#endif
  drive(0, 0);
#if !BT_HW_SERIAL
  Serial.begin(115200);
#endif
  bt.begin(9600);
#if HM10_SET_NAME
  hm10SetName();
#endif
  cfgLoad();
  sensorsInit();            // 부팅 후 2초간 로버를 움직이지 마세요 (자이로 보정)
  bt.print(F("N,PUMPKIN-AA12V TEAM ")); bt.println(TEAM_ID);
  sendGeo();
  sendSensors();
}

void loop() {
  readBT();
  unsigned long ms = millis();
  if (micros() - lastImu >= 10000UL) { updateImu(); applyMotors(); }   // 100Hz
  updateMotion();
#if USE_SONAR
  if (ms - lastSonar >= 100) { lastSonar = ms; sonarCm = readSonar(); }
#endif
  if (ms - lastTel >= 200) { lastTel = ms; sendTelemetry(); }   // 5Hz
  if (ms - lastEnv >= 1000) { lastEnv = ms; sendEnv(); }        // 1Hz
  if (ms - lastHealth >= 1000) { lastHealth = ms; sensorsHealth(); }   // 1Hz I2C 점검
  digitalWrite(PIN_LED, mode != IDLE);
}
