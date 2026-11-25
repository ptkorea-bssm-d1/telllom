// robot_base.ino 를 PC(g++)에서 그대로 돌리는 시뮬레이터. Arduino 함수와 모터·엔코더를 흉내 낸다.
//   g++ -std=c++14 -O1 -o /tmp/fwsim tests/firmware_sim.cpp && /tmp/fwsim nominal   (tests/test_server_firmware.py 가 자동으로 실행)
// 시나리오: nominal(정상 배선) / motor(오른쪽 모터선만 반대) / enc(오른쪽 엔코더만 반대)
//           mirrored(오른쪽 둘 다 반대) / reversal(전진 중 바로 후진, 관성 큼. 보호가 잘못 걸리면 안 됨)
// 가상 로봇 (macOS/Linux): /tmp/fwsim pty [--link /tmp/vrobot] [--wiring motor|enc|mirrored] [--tau 0.3]
//   실시간으로 돌며 가상 시리얼 포트를 연다 → python3 robot_server.py --port /tmp/vrobot --no-lidar
//   0.05 s 마다 상태 JSON 한 줄 출력 (명령, 바퀴 속도 m/s, PWM, 위치 x y [m] 방향 [deg], 고장)
// 모터 모델 (docs/01-hardware.md, 02-firmware.md 기준, 가정값):
//   PWM 255 무부하 = 7000 rpm 모터축 = 4433 count/s, 부하로 LOAD 배, 시정수 tau, 정지마찰 DEADBAND PWM
// 실기와 다른 점: 모터 모델이 단순함 (실제 부하·마찰·지연은 실측 필요), 포트를 열어도 리셋되지 않음
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <type_traits>
#include <fcntl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

// ---------- Arduino 흉내 ----------
typedef uint8_t byte;
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define CHANGE 1
#ifndef PI
#define PI 3.14159265358979323846
#endif
#define constrain(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))

static double g_t = 0.0;          // 초
static int pinVal[20];
static int pwmVal[20];
static void (*isrTable[2])() = {nullptr, nullptr};
unsigned long millis() { return (unsigned long)(g_t * 1000.0); }
void pinMode(int, int) {}
int digitalRead(int p) { return pinVal[p]; }
void digitalWrite(int p, int v) { pinVal[p] = v; }
void analogWrite(int p, int v) { pwmVal[p] = v; }
int digitalPinToInterrupt(int p) { return p == 2 ? 0 : (p == 3 ? 1 : -1); }
void attachInterrupt(int n, void (*f)(), int) { isrTable[n] = f; }
void noInterrupts() {}
void interrupts() {}
template <class A, class B> static typename std::common_type<A, B>::type min(A a, B b) { return a < b ? a : b; }  // Arduino.h 의 min

struct FakeSerial {
  std::deque<char> in;
  std::string out;
  void begin(long) {}
  int available() { return (int)in.size(); }
  int read() { char c = in.front(); in.pop_front(); return c; }
  void print(const char *s) { out += s; }
  void print(long v) { out += std::to_string(v); }
  void print(char c) { out += c; }
  void println(long v) { out += std::to_string(v) + "\r\n"; }
  void println(char c) { out += c; out += "\r\n"; }
  void println(const char *s) { out += s; out += "\r\n"; }
  void send(const char *s) { while (*s) in.push_back(*s++); }
} Serial;

#include "../robot_base/robot_base.ino"

// ---------- 모터 + 엔코더 ----------
static const double LOAD = 0.85;      // 부하 시 속도 비율 (가정)
static const double DEADBAND = 18.0;  // PWM, 정지마찰 (가정)
static double g_tau = 0.08;           // s, 속도 시정수 (가정. 15 kg 바닥 주행이면 더 큼)

struct Wheel {
  int pwmPin, dirPin, encA, encB, isrIdx;
  bool dirHighIsForward;              // 모터 배선. 모터선을 반대로 물리면 false
  bool encNormal;                     // 엔코더 배선. A/B 를 바꿔 물리면 false (바퀴 전진에 카운트 -)
  double vel, pos;                    // count/s, count (실제 바퀴 = 전진 +)
  long edges;
};

static void stepWheel(Wheel &w, double dt) {
  int dir = (pinVal[w.dirPin] == HIGH) == w.dirHighIsForward ? 1 : -1;
  double u = std::max(0.0, pwmVal[w.pwmPin] - DEADBAND) * dir;
  w.vel += (u / 255.0 * MAX_CPS * LOAD - w.vel) * dt / g_tau;
  w.pos += w.vel * dt;
  // 전진이면 A 변화 후 A==B 가 되도록 B 를 둔다 (isr 의 + 방향). 엔코더를 반대로 물렸으면 반대
  while (w.pos - w.edges >= 1) {
    w.edges++; pinVal[w.encA] ^= 1; pinVal[w.encB] = w.encNormal ? pinVal[w.encA] : !pinVal[w.encA]; isrTable[w.isrIdx]();
  }
  while (w.pos - w.edges <= -1) {
    w.edges--; pinVal[w.encA] ^= 1; pinVal[w.encB] = w.encNormal ? !pinVal[w.encA] : pinVal[w.encA]; isrTable[w.isrIdx]();
  }
}

static int failures = 0;
static void check(bool ok, const char *what, double got, double want) {
  printf("%s  %-48s got %9.2f  want %9.2f\n", ok ? "PASS" : "FAIL", what, got, want);
  if (!ok) failures++;
}
static bool near(double a, double b, double rel) { return std::fabs(a - b) <= std::fabs(b) * rel; }

static Wheel Lw{L_PWM, L_DIR, ENC_L_A, ENC_L_B, 0, true, true, 0, 0, 0};
static Wheel Rw{R_PWM, R_DIR, ENC_R_A, ENC_R_B, 1, true, true, 0, 0, 0};
static const double DT = 0.0002;
static const double K = GEAR_RATIO * ENC_CPR / (2.0 * PI * WHEEL_RADIUS);   // count/m (1935)

// t 초까지 cmd 를 20 Hz 로 보내며 진행 (cmd == nullptr 이면 안 보냄). each 는 매 스텝 호출
template <typename F>
static void runUntil(double tEnd, const char *cmd, F each) {
  static double nextCmd = 0;
  while (g_t < tEnd) {
    if (cmd && g_t >= nextCmd) { Serial.send(cmd); nextCmd = g_t + 0.05; }
    loop();
    stepWheel(Lw, DT);
    stepWheel(Rw, DT);
    each();
    g_t += DT;
  }
}
static void runUntil(double tEnd, const char *cmd) { runUntil(tEnd, cmd, [] {}); }

static int countLines(const char *prefix) {
  int n = 0;
  for (const char *p = Serial.out.c_str(); (p = strstr(p, prefix)) != nullptr; p += strlen(prefix)) n++;
  return n;
}

static void nominal() {
  double maxPwm = 0, firstMove01 = -1;
  auto trackPwm = [&] { maxPwm = std::max(maxPwm, (double)std::max(pwmVal[L_PWM], pwmVal[R_PWM])); };

  runUntil(0.45, nullptr, trackPwm);
  check(pwmVal[L_PWM] == 0 && pwmVal[R_PWM] == 0, "start: no command -> PWM 0", pwmVal[L_PWM], 0);
  runUntil(2.9, "V 0.300 0.000\n", trackPwm);
  check(near(Lw.vel, 0.3 * K, 0.05), "V 0.3 0: left count/s", Lw.vel, 0.3 * K);
  check(near(Rw.vel, 0.3 * K, 0.05), "V 0.3 0: right count/s", Rw.vel, 0.3 * K);
  check(pinVal[L_DIR] == HIGH && pinVal[R_DIR] == HIGH, "V 0.3 0: DIR both HIGH", pinVal[L_DIR] + pinVal[R_DIR], 2);
  printf("      PWM at 0.3 m/s: L %d R %d (feedforward %d)\n", pwmVal[L_PWM], pwmVal[R_PWM],
         (int)(0.3 * K / MAX_CPS * 255));
  runUntil(4.9, "V 0.000 1.000\n", trackPwm);
  check(near(Lw.vel, -0.15 * K, 0.05), "V 0 1.0: left count/s (reverse)", Lw.vel, -0.15 * K);
  check(near(Rw.vel, 0.15 * K, 0.05), "V 0 1.0: right count/s", Rw.vel, 0.15 * K);
  check(pinVal[L_DIR] == LOW && pinVal[R_DIR] == HIGH, "V 0 1.0: DIR L LOW, R HIGH", pinVal[L_DIR], 0);
  runUntil(5.6, nullptr, trackPwm);
  check(pwmVal[L_PWM] == 0 && pwmVal[R_PWM] == 0, "cmd lost 0.6 s -> PWM 0 (timeout 500 ms)",
        pwmVal[L_PWM] + pwmVal[R_PWM], 0);
  runUntil(6.0, nullptr, trackPwm);
  double t0 = g_t;
  runUntil(7.9, "V 0.100 0.000\n", [&] {
    trackPwm();
    if (firstMove01 < 0 && Lw.vel > 0.5 * 0.1 * K) firstMove01 = g_t - t0;
  });
  check(near(Lw.vel, 0.1 * K, 0.10), "V 0.1 0: left count/s (deadband 18)", Lw.vel, 0.1 * K);
  check(firstMove01 >= 0 && firstMove01 < 1.0, "V 0.1 0: time to reach half speed [s]", firstMove01, 1.0);
  runUntil(8.6, "V abc\nV 0.2\nXYZ 1 2\n", trackPwm);   // 잘못된 줄 → 무시되어 0.5 s 뒤 정지
  check(pwmVal[L_PWM] == 0 && pwmVal[R_PWM] == 0, "invalid lines ignored -> stopped",
        pwmVal[L_PWM] + pwmVal[R_PWM], 0);
  runUntil(9.5, nullptr, trackPwm);                     // 관성으로 도는 바퀴가 멈출 때까지
  check(maxPwm <= 255, "PWM never above 255", maxPwm, 255);
  check(countLines("E ") == 0, "no fault line in normal driving", countLines("E "), 0);

  // "O L R" 출력이 실제 엔코더 에지 수와 같은지
  long lastL = 0, lastR = 0;
  int nO = 0;
  for (const char *p = Serial.out.c_str(); (p = strstr(p, "O ")) != nullptr; p += 2)
    if (sscanf(p, "O %ld %ld", &lastL, &lastR) == 2) nO++;
  check(nO > 80, "'O L R' lines in 8.6 s (100 ms period)", nO, 86);
  check(std::labs(lastL - Lw.edges) <= 2 && std::labs(lastR - Rw.edges) <= 2, "last O == encoder edges (L)",
        lastL, Lw.edges);
}

// 배선 실수: 한 바퀴만 모터선 또는 엔코더가 반대 → 보호가 0.5 s 안에 멈춰야 한다 (보호 없으면 1.8 m/s 로 폭주)
//   motor: 바퀴가 뒤로 폭주 / enc: 바퀴가 앞으로 폭주 / mirrored(둘 다 반대): 폭주 없이 천천히 뒤로 (보호 대상 아님)
static void wiring(const char *what) {
  bool motor = !strcmp(what, "motor") || !strcmp(what, "mirrored"), encoder = !strcmp(what, "enc") || !strcmp(what, "mirrored");
  Rw.dirHighIsForward = !motor;
  Rw.encNormal = !encoder;
  double maxSpeed = 0, tStop = -1, tMove = -1;       // tMove: 바퀴가 0.1 m/s 넘게 돌기 시작한 때
  runUntil(3.0, "V 0.050 0.000\n", [&] {
    maxSpeed = std::max(maxSpeed, std::fabs(Rw.vel));
    if (tMove < 0 && std::fabs(Rw.vel) > 0.1 * K) tMove = g_t;
    if (tStop < 0 && fault) tStop = g_t;
  });
  printf("      %s: right wheel max %.2f m/s, final %.3f m/s, PWM %d, fault %c\n", what, maxSpeed / K, Rw.vel / K,
         pwmVal[R_PWM], fault ? fault : '-');
  if (!strcmp(what, "mirrored")) {
    check(!fault && countLines("E ") == 0, "mirrored: no fault (stable loop)", fault, 0);
    check(near(Rw.vel, -0.05 * K, 0.10), "mirrored: right wheel slowly BACKWARD", Rw.vel / K, -0.05);
    check(near(cntR, Lw.edges, 0.05), "mirrored: right count still + (looks forward)", cntR, Lw.edges);
    return;
  }
  check(fault == 'R', "fault on the right wheel", fault, 'R');
  check(tStop > 0 && tMove > 0 && tStop - tMove < 0.5, "stopped within 0.5 s of runaway start [s]", tStop - tMove, 0.5);
  check(pwmVal[R_PWM] == 0 && pwmVal[L_PWM] == 0, "both PWM 0 after fault", pwmVal[R_PWM] + pwmVal[L_PWM], 0);
  check(maxSpeed / K < 1.0, "peak wheel speed before stop [m/s]", maxSpeed / K, 1.0);
  check(countLines("E DIR R") >= 2, "'E DIR R' repeated every 1 s", countLines("E DIR R"), 2);
  runUntil(4.0, "V 0.300 0.000\n");                    // 고장 뒤 명령은 무시 (리셋까지)
  check(pwmVal[R_PWM] == 0 && pwmVal[L_PWM] == 0, "commands ignored while fault latched", pwmVal[R_PWM], 0);
}

static void reversal() {
  // 15 kg 로봇처럼 느린 시정수에서 전진 → 바로 후진 (w 누르다 x). 정상 동작이라 고장으로 잡으면 안 됨
  g_tau = 0.3;
  runUntil(3.0, "V 0.300 0.000\n");
  runUntil(6.0, "V -0.300 0.000\n");
  check(near(Lw.vel, -0.3 * K, 0.05), "reversal: left reaches -0.3 m/s", Lw.vel, -0.3 * K);
  // 가장 나쁜 경우: 오른쪽 바퀴 0.45 m/s (최대 선속도 + 최대 각속도) 에서 바로 -0.45 m/s
  runUntil(9.0, "V 0.300 1.000\n");
  runUntil(12.0, "V -0.300 -1.000\n");
  check(near(Rw.vel, -0.45 * K, 0.05), "reversal: right 0.45 -> -0.45 m/s", Rw.vel / K, -0.45);
  g_tau = 1.0;                                          // 더 무거운 경우 (시정수 1 s)
  runUntil(16.0, "V 0.300 1.000\n");
  runUntil(20.0, "V -0.300 -1.000\n");
  check(near(Rw.vel, -0.45 * K, 0.05), "reversal tau 1 s: right 0.45 -> -0.45 m/s", Rw.vel / K, -0.45);
  check(countLines("E ") == 0 && !fault, "reversal: no false fault", countLines("E "), 0);
}

// ---------- 가상 로봇: 실시간 + 가상 시리얼 포트 (서버·웹 페이지 끝-끝 시험용) ----------
static double wallClock() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static int ptyMode(int argc, char **argv) {
  const char *link = nullptr;
  for (int i = 2; i < argc; i++) {
    if (!strcmp(argv[i], "--link") && i + 1 < argc) link = argv[++i];
    else if (!strcmp(argv[i], "--wiring") && i + 1 < argc) {
      const char *wv = argv[++i];
      Rw.dirHighIsForward = !(!strcmp(wv, "motor") || !strcmp(wv, "mirrored"));
      Rw.encNormal = !(!strcmp(wv, "enc") || !strcmp(wv, "mirrored"));
    }
    else if (!strcmp(argv[i], "--tau") && i + 1 < argc) g_tau = atof(argv[++i]);
  }
  int m = posix_openpt(O_RDWR | O_NOCTTY);
  if (m < 0 || grantpt(m) || unlockpt(m)) { perror("pty"); return 2; }
  const char *sname = ptsname(m);
  int s = open(sname, O_RDWR | O_NOCTTY);   // 계속 열어 둔다: 서버가 포트를 닫았다 열어도 끊기지 않게 (읽지는 않음)
  termios t;
  tcgetattr(s, &t);
  cfmakeraw(&t);
  tcsetattr(s, TCSANOW, &t);
  fcntl(m, F_SETFL, O_NONBLOCK);
  if (link) { unlink(link); if (symlink(sname, link)) { perror("symlink"); return 2; } }
  printf("PTY %s %s\n", sname, link ? link : "");
  fflush(stdout);

  double x = 0, y = 0, th = 0, nextLog = 0, t0 = wallClock();
  std::string pending;
  for (;;) {
    char buf[512];
    ssize_t n;
    while ((n = read(m, buf, sizeof buf)) > 0) Serial.in.insert(Serial.in.end(), buf, buf + n);
    double until = wallClock() - t0;
    while (g_t < until) {
      loop();
      stepWheel(Lw, DT);
      stepWheel(Rw, DT);
      double v = (Lw.vel + Rw.vel) / 2 / K, w = (Rw.vel - Lw.vel) / K / TRACK_WIDTH;
      x += v * cos(th) * DT;
      y += v * sin(th) * DT;
      th += w * DT;
      g_t += DT;
    }
    pending += Serial.out;
    Serial.out.clear();
    if (!pending.empty()) {                 // 아무도 안 읽으면 버퍼가 차므로 못 쓴 것은 버린다 (실제 UART 도 같음)
      ssize_t w = write(m, pending.data(), pending.size());
      pending.erase(0, w > 0 ? (size_t)w : pending.size());
    }
    if (g_t >= nextLog) {
      nextLog = g_t + 0.05;
      int sL = (pinVal[L_DIR] == HIGH) != L_MOTOR_INVERT ? 1 : -1, sR = (pinVal[R_DIR] == HIGH) != R_MOTOR_INVERT ? 1 : -1;
      printf("{\"t\":%.2f,\"cmd\":[%.3f,%.3f],\"v\":[%.3f,%.3f],\"pwm\":[%d,%d],\"pose\":[%.3f,%.3f,%.1f],"
             "\"enc\":[%ld,%ld],\"fault\":\"%s\"}\n",
             g_t, cmdV, cmdW, Lw.vel / K, Rw.vel / K, sL * pwmVal[L_PWM], sR * pwmVal[R_PWM], x, y, th * 180 / PI,
             cntL, cntR, fault == 'L' ? "L" : fault == 'R' ? "R" : "");
      fflush(stdout);
    }
    usleep(1000);
  }
}

int main(int argc, char **argv) {
  const char *name = argc > 1 ? argv[1] : "nominal";
  setup();
  if (!strcmp(name, "pty")) return ptyMode(argc, argv);
  printf("== %s ==\n", name);
  if (!strcmp(name, "nominal")) nominal();
  else if (!strcmp(name, "miswired") || !strcmp(name, "motor")) wiring("motor");
  else if (!strcmp(name, "enc") || !strcmp(name, "mirrored")) wiring(name);
  else if (!strcmp(name, "reversal")) reversal();
  else { printf("unknown scenario\n"); return 2; }
  printf("%s (%d failures)\n", failures ? "FAILED" : "ALL PASSED", failures);
  return failures ? 1 : 0;
}
