// IG-42GM + Encoder 02TYPE (24V) 2륜 차동구동 베이스
// 시리얼 명령 "V <선속도 m/s> <각속도 rad/s>\n" 을 받아 바퀴 속도를 PI 제어한다.
// 응답 "O <왼쪽 누적카운트> <오른쪽 누적카운트>\n" 을 PRINT_MS 마다 보낸다.
// 고장 "E DIR L" / "E DIR R" (1 s 마다): 바퀴가 명령 반대로 폭주해서 모터를 멈췄다. 리셋(포트 다시 열기·전원) 전까지 정지 유지
// 보드: Arduino Uno (가정) / 드라이버: Cytron MDD10A x1 (PWM+DIR 방식, 확정)
// 문서: docs/02-firmware.md

// ===== 로봇에 맞게 수정 =====
const float GEAR_RATIO   = 24.0;    // 감속비 1/24
const float WHEEL_RADIUS = 0.075;   // 바퀴 반지름 [m] (지름 15cm)
const float TRACK_WIDTH  = 0.30;    // 좌우 바퀴 중심 거리 [m]  ← 실측해서 수정!
float KP = 0.05, KI = 0.3;          // 속도 PI 게인 (튜닝 필요)

// 모터를 마주보게 달면 같은 명령에 한쪽이 거꾸로 돈다. 바퀴를 띄우고 V 0.05 0 (웹: w 5번) 으로 확인 (docs/02 7절)
//  - 바퀴가 뒤로 천천히 돈다 (고장 없음)     → 그 쪽 MOTOR_INVERT 와 ENC_INVERT 를 **둘 다** 바꾼다
//  - 바퀴가 앞으로 빨리 돌다 "E DIR" 로 멈춤 → 그 쪽 ENC_INVERT 만 바꾼다
//  - 바퀴가 뒤로 빨리 돌다 "E DIR" 로 멈춤   → 그 쪽 MOTOR_INVERT 만 바꾼다
//  (하나만 바꾸면 모터와 엔코더 부호가 어긋나 PI 가 PWM 을 최대로 올린다 = 폭주. 아래 보호가 멈춘다)
const bool L_MOTOR_INVERT = false;
const bool R_MOTOR_INVERT = false;
const bool L_ENC_INVERT   = false;
const bool R_ENC_INVERT   = false;

// ===== IG-42GM 02TYPE 고정값 =====
const float ENC_CPR = 38.0;                      // 19펄스 x 2체배 (모터축 1회전)  [?] 펄스 수 미확인
const float MAX_CPS = 7000.0 / 60.0 * ENC_CPR;   // 무부하 최대 약 4433 count/s

const unsigned long CTRL_MS  = 50;   // 제어 주기 (20Hz)
const unsigned long PRINT_MS = 100;  // 카운트 송신 주기
const unsigned long CMD_TIMEOUT_MS = 500;

// 방향 불일치(폭주) 보호. 정상 최대 바퀴 속도 = 0.3 + 1.0 x 0.15 = 0.45 m/s (서버·웹 상한)
//  - 명령 반대 방향으로 FAULT_FAST_MPS 보다 빠르게 2 주기(0.1 s) → 정지
//  - 명령 반대 방향으로 FAULT_SLOW_MPS 보다 빠르고 PWM 이 거의 최대인 채로 20 주기(1 s) → 정지
//  (전진 중 후진 명령처럼 감속하며 잠깐 반대인 것은 이보다 느리고 짧아서 걸리지 않는다)
const float FAULT_FAST_MPS = 0.6;
const float FAULT_SLOW_MPS = 0.2;

// ===== 핀 =====
#define ENC_L_A 2    // 인터럽트
#define ENC_L_B 4
#define ENC_R_A 3    // 인터럽트
#define ENC_R_B 7
#define L_PWM 5      // MDD10A PWM1 (왼쪽 속도, analogWrite 가능 핀)
#define L_DIR 6      // MDD10A DIR1 (왼쪽 방향)
#define R_PWM 9      // MDD10A PWM2 (오른쪽 속도, analogWrite 가능 핀)
#define R_DIR 10     // MDD10A DIR2 (오른쪽 방향)

volatile long cntL = 0, cntR = 0;
void isrL() { if ((digitalRead(ENC_L_A) == digitalRead(ENC_L_B)) != L_ENC_INVERT) cntL++; else cntL--; }
void isrR() { if ((digitalRead(ENC_R_A) == digitalRead(ENC_R_B)) != R_ENC_INVERT) cntR++; else cntR--; }

float cmdV = 0, cmdW = 0;            // m/s, rad/s
unsigned long lastCmd = 0, lastCtrl = 0, lastPrint = 0;
long prevL = 0, prevR = 0;
float integL = 0, integR = 0;
char fault = 0;                      // 0 = 정상, 'L' / 'R' = 그 바퀴가 폭주해서 정지함
byte fastL = 0, fastR = 0, slowL = 0, slowR = 0;
unsigned long lastFaultPrint = 0;

// 시리얼 한 줄 버퍼 (블로킹 없이 '\n' 까지 모은다)
char lineBuf[40];
byte lineLen = 0;

// pwm: -255 ~ 255 (음수 = 역방향). MDD10A: PWM 핀 = 속도(크기), DIR 핀 = 방향(부호)
void drive(int pwmPin, int dirPin, bool invert, int pwm) {
  pwm = constrain(pwm, -255, 255);
  bool forward = (pwm >= 0) != invert;
  digitalWrite(dirPin, forward ? HIGH : LOW);   // HIGH 가 전진인지는 배선에 따라 다름 → *_MOTOR_INVERT
  analogWrite(pwmPin, abs(pwm));
}

// 피드포워드 + PI. target/meas 단위: 모터축 count/s
int speedPI(float target, float meas, float &integ, float dt) {
  if (target == 0) { integ = 0; return 0; }
  float err = target - meas;
  integ = constrain(integ + err * dt, -500, 500);
  return (int)(target / MAX_CPS * 255.0 + KP * err + KI * integ);
}

// 명령 반대 방향으로 계속 빠르게 돌면 true (k: m/s → count/s)
bool runaway(float target, float meas, int pwm, float k, byte &fastN, byte &slowN) {
  float wrong = target > 0 ? -meas : (target < 0 ? meas : 0);   // 명령 반대 방향 속도 [count/s]
  fastN = (wrong > FAULT_FAST_MPS * k) ? min(fastN + 1, 100) : 0;
  slowN = (wrong > FAULT_SLOW_MPS * k && abs(pwm) >= 250) ? min(slowN + 1, 100) : 0;
  return fastN >= 2 || slowN >= 20;
}

// 완성된 한 줄 처리: "V <v> <w>"
void handleLine(char *s) {
  while (*s == ' ' || *s == '\r') s++;
  if (s[0] != 'V') return;
  char *p = s + 1;
  char *end;
  float v = strtod(p, &end);
  if (end == p) return;            // 숫자 없음 → 무시
  p = end;
  float w = strtod(p, &end);
  if (end == p) return;
  cmdV = v;
  cmdW = w;
  lastCmd = millis();
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      lineBuf[lineLen] = '\0';
      handleLine(lineBuf);
      lineLen = 0;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;                 // 너무 긴 줄 → 버림
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  pinMode(L_PWM, OUTPUT); pinMode(L_DIR, OUTPUT);
  pinMode(R_PWM, OUTPUT); pinMode(R_DIR, OUTPUT);
  drive(L_PWM, L_DIR, L_MOTOR_INVERT, 0);
  drive(R_PWM, R_DIR, R_MOTOR_INVERT, 0);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrR, CHANGE);
}

void loop() {
  readSerial();
  // 일정 시간 명령이 없으면 정지 (통신 끊김 안전장치)
  if (millis() - lastCmd > CMD_TIMEOUT_MS) { cmdV = 0; cmdW = 0; }

  unsigned long now = millis();
  if (now - lastCtrl >= CTRL_MS) {
    float dt = (now - lastCtrl) / 1000.0;
    lastCtrl = now;

    noInterrupts();
    long l = cntL, r = cntR;
    interrupts();
    float measL = (l - prevL) / dt;   // count/s
    float measR = (r - prevR) / dt;
    prevL = l; prevR = r;

    // (v, w) -> 바퀴 선속도 -> 모터축 count/s
    float k = GEAR_RATIO * ENC_CPR / (2.0 * PI * WHEEL_RADIUS);
    float tgtL = (cmdV - cmdW * TRACK_WIDTH / 2.0) * k;
    float tgtR = (cmdV + cmdW * TRACK_WIDTH / 2.0) * k;

    int pwmL = speedPI(tgtL, measL, integL, dt);
    int pwmR = speedPI(tgtR, measR, integR, dt);
    if (!fault) {
      if (runaway(tgtL, measL, pwmL, k, fastL, slowL)) fault = 'L';
      else if (runaway(tgtR, measR, pwmR, k, fastR, slowR)) fault = 'R';
    }
    if (fault) { pwmL = pwmR = 0; integL = integR = 0; }
    drive(L_PWM, L_DIR, L_MOTOR_INVERT, pwmL);
    drive(R_PWM, R_DIR, R_MOTOR_INVERT, pwmR);

    if (now - lastPrint >= PRINT_MS) {   // 오도메트리용 누적 카운트: "O <left> <right>"
      lastPrint = now;
      Serial.print("O "); Serial.print(l); Serial.print(' '); Serial.println(r);
    }
    if (fault && now - lastFaultPrint >= 1000) {
      lastFaultPrint = now;
      Serial.print("E DIR "); Serial.println(fault);
    }
  }
}
