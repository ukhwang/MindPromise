/*
 * 마음약속 MindPromise V1 — ESP32 8칸 약통 (최종본)
 *
 * 하는 일:
 *  - 정해진 날짜+시간이 되면 해당 칸으로 모터를 돌리고 스피커로 알려준다
 *  - 폰 웹앱(ESP32 내장 웹페이지)에서 약 등록(하루 1알 x 6일 / 하루 2알 x 3일),
 *    상태 확인, "먹었어요" 기록, 수동 돌리기, 소리 설정, 시간 맞추기를 한다
 *  - 와이파이가 없어도 된다: ESP32가 자기 와이파이(MindPromise)를 켠다
 *
 * 복용 방식 (8칸 = 8회분):
 *  - 칸 배치(회전 순서): 1번 빈칸 → 2·3·4번 약 → 5번 빈칸 → 6·7·8번 약. 빈칸 두 개가 마주 본다.
 *  - 약 6회분을 2,3,4,6,7,8번 칸에 날짜+시간으로 자동 배정한다.
 *  - "먹었어요"를 누르면 기록하고 그 자리에 머문다 (먹은 칸은 이제 빈 칸이라 약이 안 보인다).
 *    그래서 다음 약은 대부분 1칸(45도)만 돌면 된다.
 *  - 60분이 지나면 "놓침"으로 기록하고, 앞쪽의 가장 가까운 빈칸으로 돌려 약을 숨긴다.
 *  - 놓친 약은 시간표에서 직접 그 칸으로 돌려 "늦게 먹었어요"로 기록할 수 있다 (확인 창을 거친다).
 *
 * 부품 (2026-11-09 디바이스마트 구매 목록 기준, 2026-12-12 실제 배선 기준):
 *  - ESP32 WROOM-32E 보드 (USB로 전원)
 *  - NEMA17(17HS8401) 스텝모터 + A4988 드라이버 (MS1~3 비움 = 풀스텝)
 *  - Mini MP3 모듈(KE0092) + MicroSD 8GB + 40mm 스피커 3W
 *    → IO_2 버튼 입력으로 재생 (시리얼·BUSY 선 없음, 볼륨 조절·재생 확인 불가)
 *  - 12V 3A 아답터 → A4988 모터 전원(VMOT)에만
 *  - 원점 마이크로스위치·택트 스위치는 현재 배선에 없음
 *    (원점: 켜기 전에 손으로 1번 빈칸을 수령구에 맞춘다 / 버튼: 코드는 남겨둠, 4·5번에 달면 바로 동작)
 *  - 부저·LED 없음 (설계에서 뺌). 소리는 MP3 모듈 + 스피커가 유일한 수단.
 *  - RTC 모듈 없음! 시간은 폰(/api/time) 또는 와이파이 NTP로 받아오고 ESP32 안 시계로 유지
 *  - MAX98357A 없음! 소리는 MP3 모듈 + SD카드로 낸다
 *
 * 배선은 README.md의 표를 볼 것.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <AccelStepper.h>
#include <ArduinoJson.h>
#include <time.h>
#include <sys/time.h>

// ---------- 핀 ----------
// 2026-12-12 실제 배선 기준 (README 배선표와 같다)
#define PIN_STEP     18   // A4988 STEP
#define PIN_DIR      19   // A4988 DIR
#define PIN_ENABLE   23   // A4988 EN (LOW = 동작). ESP32의 "EN" 핀은 리셋용이라 다른 핀이다
// A4988 MS1/MS2/MS3은 비워 둔다 = 풀스텝. RST와 SLP는 서로 점퍼로 묶는다 (안 묶으면 모터가 안 돈다).
// 나중에 MS1~3을 3.3V에 묶으면 1/16 마이크로스텝: 그때 MICROSTEP을 16으로 바꾼다.
#define PIN_MP3_IO   21   // KE0092 11번 IO_2. 잠깐 GND로 당기면 "버튼 짧게 누름" = 다음 곡 재생.
                          // 평소에는 INPUT으로 놓아 모듈 쪽 전압을 건드리지 않는다.
                          // 연결 전에 IO_2 대기 전압이 약 3.3V인지 확인할 것 (5V면 직접 연결 금지)
#define PIN_BTN_OK    4   // 택트 스위치 1: 먹었어요 확인
#define PIN_BTN_SNOOZE 5  // 택트 스위치 2: 10분 뒤 다시 알림 (strapping pin: 부팅 중에는 누르지 말 것)

// ---------- 모터 ----------
#define MICROSTEP      1     // MS1~3 비움 = 풀스텝. 3.3V에 묶으면 16
#define STEPS_PER_REV  (200 * MICROSTEP)        // 풀스텝 200스텝 = 1바퀴
#define STEPS_PER_SLOT (STEPS_PER_REV / 8)      // 45도 = 25스텝 (1.8도 x 25)
#define MOTOR_MAX_SPEED (50.0f * MICROSTEP)     // 스텝/초. 1/16 기준 800과 같은 실제 속도
#define MOTOR_ACCEL     (25.0f * MICROSTEP)     // 스텝/초². 1/16 기준 400과 같은 실제 가속
#define SLOT_COUNT     8
#define DOSE_COUNT     6     // 약 6회분
#define EMPTY_A        0     // 1번 칸 = 빈칸 (전원 켜기 전에 이 칸을 수령구에 맞춘다)
#define EMPTY_B        4     // 5번 칸 = 빈칸 (1번과 마주 보는 자리)
// 약 1~6회분이 들어가는 칸 (index). 화면 번호로는 2,3,4,6,7,8번 칸.
const int DOSE_POS[DOSE_COUNT] = {1, 2, 3, 5, 6, 7};
// 칸 번호는 "모터가 앞으로 돌 때 수령구에 차례로 오는 순서"다.
// 실제로 반대 방향으로 돌면 DIR_INVERT를 true로 바꾼다 (한 줄).
#define DIR_INVERT     false

// ---------- 와이파이 ----------
#define AP_NAME "MindPromise"
#define AP_PASS "mindpromise"   // 8자 이상이어야 함

// ---------- 시간 ----------
#define KST_OFFSET (9 * 3600)   // 한국은 UTC+9
#define REMIND_EVERY_MIN 10     // 안 먹으면 10분마다 다시 알림
#define ALERT_WINDOW_MIN 60     // 정해진 시간부터 60분 안에만 알림
#define MAX_EVENTS 24           // 복용 기록 로그 최대 개수

AccelStepper stepper(AccelStepper::DRIVER, PIN_STEP, PIN_DIR);
WebServer server(80);
Preferences prefs;

// ---------- 약/복용 데이터 ----------
String medName = "";
String pattern = "1x6";        // "1x6" = 하루 1알 x 6일, "2x3" = 하루 2알 x 3일
String startDate = "";         // YYYY-MM-DD
int time1Min = 9 * 60;         // 하루 1알 패턴 시간 / 2알 패턴 아침 시간 (기본 09:00)
int time2Min = 19 * 60;        // 2알 패턴 저녁 시간 (기본 19:00)

struct Dose {
  String date;      // YYYY-MM-DD
  int minutes;      // 자정부터 지난 분 (-1 = 미설정)
  bool taken;
  int takenAt;      // 먹은 시각 (분, -1 = 없음)
  bool missedLogged;
};
Dose doses[SLOT_COUNT];        // 칸 index로 바로 찾는다. 빈칸(0, 4)은 항상 비어 있다

// 약이 들어가는 칸인가 (빈칸 1번·5번이 아니면 true)
bool isDosePos(int p) { return p >= 0 && p < SLOT_COUNT && p != EMPTY_A && p != EMPTY_B; }

struct Ev {
  String date;      // YYYY-MM-DD
  int slot;         // 1~8
  int minutes;
  char type;        // 'T' 먹었어요, 'M' 놓쳤어요
};
Ev events[MAX_EVENTS];
int eventCount = 0;

bool soundOn = true;
int volumeLevel = 20;          // MP3 볼륨 0~30 (IO_2 배선에서는 기기에 적용되지 않음. 저장만 한다)
int currentSlot = -1;          // 지금 약통이 가리키는 칸 (0~7, -1 = 모름/원점 실패)
int targetSlot = -1;           // 회전 중인 목표 칸 (-1 = 정지 상태)
int alertSlot = -1;            // 지금 알림 중인 칸 (dose index 0~5, -1 = 없음)
bool demoAlert = false;        // 시연 알림이면 checkAlerts가 끄지 않는다 (대신 loop()가 30초 뒤 안먹음 처리)
unsigned long demoAlertMs = 0; // 시연 알림 칸에 도착한 시각. 여기서 DEMO_MISS_SEC 지나면 안먹음
#define DEMO_MISS_SEC 30       // 시연에서 "먹었어요"를 안 누르고 넘어가면 이 시간 뒤 안먹음으로 기록
#define USE_HW_BUTTONS 0       // 택트 스위치(GPIO 4·5)를 읽을지. 지금 배선에는 없어서 0
bool demoSession = false;      // 시연 탭에서 "시연 시작"을 눌렀다. 이때는 시간이 돼도 자동 알림을 하지 않는다 (재부팅하면 꺼짐)
bool alertSnoozed = false;     // 10분 뒤 다시 알림 (그동안 화면 알림 숨김)
bool pendingHide = false;      // 회전 중이라 빈칸으로 못 숨겼으면, 끝나고 다시 시도
bool demoClock = false;        // 시연용 시간 조절 중. 이때는 폰이 보내는 시간으로 덮어쓰지 않는다 (재부팅하면 꺼짐)
bool pendingSound = false;     // 알림 칸으로 회전 중. 칸에 도착한 뒤 loop()에서 소리를 낸다
// 한 칸씩 끊어 돌리기 (2026-12-12): 여러 칸을 갈 때도 "한 칸 이동 → 잠깐 멈춤 → 한 칸 이동"
int stepsRev = 32;             // 한 바퀴 걸음 수 (실험 탭에서 보정하고 기기에 저장). 32 + 4초 쉬기에서 칸이 정확했다 (2026-12-12 눈으로 확인)
float motorSpeed = MOTOR_MAX_SPEED;  // 최고 속도 (걸음/초). 실험 탭에서 바꾸고 기기에 저장
float motorAccel = MOTOR_ACCEL;      // 가속 (걸음/초²). 작을수록 천천히 출발하고 천천히 선다
int slotsToGo = 0;             // 앞으로 더 가야 할 칸 수 (지금 도는 한 칸은 빼고)
int moveFromSlot = 0;          // 지금 도는 한 칸이 출발한 칸 (0~7). 칸별 걸음 나누기 계산용
bool slotMoving = false;       // 한 칸 이동 중
bool trackSlot = true;         // 한 칸 이동이 끝날 때 currentSlot을 갱신할지 (위치를 모르면 false)
unsigned long slotMoveEndMs = 0;
#define SLOT_PAUSE_MS 3000     // 칸과 칸 사이에 쉬는 시간 (쉬는 동안 드라이버는 끔). 4초에서 칸이 정확했다 (2026-12-12 눈으로 확인). 2026-12-13 사용자 요청으로 3초
unsigned long lastRemindMs = 0;
bool homingFailed = false;
bool mp3Checked = false;       // 재생 확인 가능 여부. IO_2 배선은 BUSY 선이 없어 확인할 수 없으므로 항상 false
bool mp3Error = false;         // 재생 실패 감지 (BUSY 선이 없어 항상 false)
bool timeValid = false;        // ESP32 시간이 맞는지 (폰/NTP로 받았는지)

// ---------- 시간 ----------
// getLocalTime()은 두 번째 인자(타임아웃)를 생략하면 시간이 안 맞을 때 최대 5초간 멈춘다.
// 그 동안 웹 UI와 모터가 멈춰서 탈조한다. 그래서 타임아웃 0ms로 부른다.
bool getTm(struct tm &t) {
  return getLocalTime(&t, 0);
}

bool timeOK() {
  struct tm t;
  if (!getTm(t)) return false;
  return (t.tm_year + 1900) >= 2024;
}

String todayStr() {
  struct tm t;
  if (!getTm(t)) return "";
  char buf[16];
  strftime(buf, sizeof(buf), "%Y-%m-%d", &t);
  return String(buf);
}

String nowStr() {
  struct tm t;
  if (!getTm(t)) return "--:--";
  char buf[8];
  strftime(buf, sizeof(buf), "%H:%M", &t);
  return String(buf);
}

int nowMinutes() {
  struct tm t;
  if (!getTm(t)) return -1;
  return t.tm_hour * 60 + t.tm_min;
}

String minutesToStr(int m) {
  if (m < 0) return "";
  char buf[16];
  snprintf(buf, sizeof(buf), "%02d:%02d", m / 60, m % 60);
  return String(buf);
}

// "09:00"만 받는다. 이상하면 -1.
int strToMinutes(const String &s) {
  if (s.length() != 5 || s.charAt(2) != ':') return -1;
  for (int i = 0; i < 5; i++) {
    if (i == 2) continue;
    if (!isDigit(s.charAt(i))) return -1;
  }
  int h = s.substring(0, 2).toInt();
  int m = s.substring(3, 5).toInt();
  if (h < 0 || h > 23 || m < 0 || m > 59) return -1;
  return h * 60 + m;
}

bool validDateStr(const String &s) {
  if (s.length() != 10 || s.charAt(4) != '-' || s.charAt(7) != '-') return false;
  for (int i = 0; i < 10; i++) {
    if (i == 4 || i == 7) continue;
    if (!isDigit(s.charAt(i))) return false;
  }
  int m = s.substring(5, 7).toInt();
  int d = s.substring(8, 10).toInt();
  return m >= 1 && m <= 12 && d >= 1 && d <= 31;
}

String mmdd(const String &ymd) {
  if (!validDateStr(ymd)) return "";
  return ymd.substring(5, 7) + "/" + ymd.substring(8, 10);
}

String dateAdd(const String &ymd, int days) {
  if (!validDateStr(ymd)) return "";
  struct tm t = {0};
  t.tm_year = ymd.substring(0, 4).toInt() - 1900;
  t.tm_mon = ymd.substring(5, 7).toInt() - 1;
  t.tm_mday = ymd.substring(8, 10).toInt() + days;
  t.tm_hour = 12;
  mktime(&t);
  char buf[16];
  strftime(buf, sizeof(buf), "%Y-%m-%d", &t);
  return String(buf);
}

// "2026-12-10" -> "12/10 (목)"
String dateShort(const String &ymd) {
  if (!validDateStr(ymd)) return ymd;
  struct tm t = {0};
  t.tm_year = ymd.substring(0, 4).toInt() - 1900;
  t.tm_mon = ymd.substring(5, 7).toInt() - 1;
  t.tm_mday = ymd.substring(8, 10).toInt();
  t.tm_hour = 12;
  mktime(&t);
  static const char *wd[] = {"일", "월", "화", "수", "목", "금", "토"};
  char buf[24];
  snprintf(buf, sizeof(buf), "%02d/%02d (%s)", t.tm_mon + 1, t.tm_mday, wd[t.tm_wday]);
  return String(buf);
}

// "2026-12-10" -> "2026년 12월 10일 목요일"
String dateLong(const String &ymd) {
  if (!validDateStr(ymd)) return ymd;
  struct tm t = {0};
  t.tm_year = ymd.substring(0, 4).toInt() - 1900;
  t.tm_mon = ymd.substring(5, 7).toInt() - 1;
  t.tm_mday = ymd.substring(8, 10).toInt();
  t.tm_hour = 12;
  mktime(&t);
  static const char *wd[] = {"일", "월", "화", "수", "목", "금", "토"};
  char buf[40];
  snprintf(buf, sizeof(buf), "%d년 %02d월 %02d일 %s요일",
           t.tm_year + 1900, t.tm_mon + 1, t.tm_mday, wd[t.tm_wday]);
  return String(buf);
}

// 복용 시각을 epoch(초)로. 날짜가 없으면 -1.
time_t doseEpoch(int i) {
  if (!isDosePos(i)) return -1;
  if (!validDateStr(doses[i].date) || doses[i].minutes < 0) return -1;
  struct tm t = {0};
  t.tm_year = doses[i].date.substring(0, 4).toInt() - 1900;
  t.tm_mon = doses[i].date.substring(5, 7).toInt() - 1;
  t.tm_mday = doses[i].date.substring(8, 10).toInt();
  t.tm_hour = doses[i].minutes / 60;
  t.tm_min = doses[i].minutes % 60;
  return mktime(&t);
}

// ---------- 저장/불러오기 ----------
String encodeEvents() {
  String s;
  for (int i = 0; i < eventCount; i++) {
    if (i > 0) s += ";";
    s += events[i].date + "," + String(events[i].slot) + "," +
         String(events[i].minutes) + "," + String(events[i].type);
  }
  return s;
}

void decodeEvents(const String &s) {
  eventCount = 0;
  int start = 0;
  while (start < s.length() && eventCount < MAX_EVENTS) {
    int end = s.indexOf(';', start);
    if (end < 0) end = s.length();
    String item = s.substring(start, end);
    int c1 = item.indexOf(',');
    int c2 = item.indexOf(',', c1 + 1);
    int c3 = item.indexOf(',', c2 + 1);
    if (c1 > 0 && c2 > 0 && c3 > 0) {
      events[eventCount].date = item.substring(0, c1);
      events[eventCount].slot = item.substring(c1 + 1, c2).toInt();
      events[eventCount].minutes = item.substring(c2 + 1, c3).toInt();
      events[eventCount].type = item.charAt(c3 + 1);
      eventCount++;
    }
    start = end + 1;
  }
}

void saveSettings() {
  prefs.begin("mindpromise", false);
  prefs.putString("medName", medName);
  prefs.putString("pattern", pattern);
  prefs.putString("startDate", startDate);
  prefs.putInt("time1", time1Min);
  prefs.putInt("time2", time2Min);
  for (int i = 0; i < SLOT_COUNT; i++) {
    String k = String(i);
    prefs.putString(("dDate" + k).c_str(), doses[i].date);
    prefs.putInt(("dMin" + k).c_str(), doses[i].minutes);
    prefs.putBool(("dTaken" + k).c_str(), doses[i].taken);
    prefs.putInt(("dTakenAt" + k).c_str(), doses[i].takenAt);
    prefs.putBool(("dMissed" + k).c_str(), doses[i].missedLogged);
  }
  prefs.putInt("layout", 2);  // 2 = 빈칸 1·5번 배치
  prefs.putBool("soundOn", soundOn);
  prefs.putBool("demoSess", demoSession);  // 시연 모드도 저장 (껐다 켜도 자동 알림이 안 울리게)
  prefs.putInt("volume", volumeLevel);
  prefs.putInt("stepsRev", stepsRev);
  prefs.putFloat("mSpeed", motorSpeed);
  prefs.putFloat("mAccel", motorAccel);
  prefs.putString("events", encodeEvents());
  prefs.end();
}

void loadSettings() {
  prefs.begin("mindpromise", true);
  medName = prefs.getString("medName", "");
  pattern = prefs.getString("pattern", "1x6");
  if (pattern != "1x6" && pattern != "2x3") pattern = "1x6";
  startDate = prefs.getString("startDate", "");
  time1Min = prefs.getInt("time1", 9 * 60);
  time2Min = prefs.getInt("time2", 19 * 60);
  for (int i = 0; i < SLOT_COUNT; i++) {
    String k = String(i);
    doses[i].date = prefs.getString(("dDate" + k).c_str(), "");
    doses[i].minutes = prefs.getInt(("dMin" + k).c_str(), -1);
    doses[i].taken = prefs.getBool(("dTaken" + k).c_str(), false);
    doses[i].takenAt = prefs.getInt(("dTakenAt" + k).c_str(), -1);
    doses[i].missedLogged = prefs.getBool(("dMissed" + k).c_str(), false);
  }
  // 예전 배치(1~6번 약, 7·8번 쉬는 칸)로 저장된 약 등록은 칸이 안 맞으니 지운다. 다시 등록해야 한다.
  if (prefs.getInt("layout", 1) != 2) {
    for (int i = 0; i < SLOT_COUNT; i++) {
      doses[i].date = ""; doses[i].minutes = -1;
      doses[i].taken = false; doses[i].takenAt = -1; doses[i].missedLogged = false;
    }
    startDate = "";
  }
  for (int i = 0; i < SLOT_COUNT; i++) {  // 빈칸에는 약이 없다
    if (!isDosePos(i)) { doses[i].date = ""; doses[i].minutes = -1; }
  }
  soundOn = prefs.getBool("soundOn", true);
  demoSession = prefs.getBool("demoSess", false);
  volumeLevel = prefs.getInt("volume", 20);
  stepsRev = prefs.getInt("stepsRev", 32);
  if (stepsRev < 8 || stepsRev > 2000) stepsRev = 32;
  motorSpeed = prefs.getFloat("mSpeed", MOTOR_MAX_SPEED);
  if (motorSpeed < 1 || motorSpeed > 1000) motorSpeed = MOTOR_MAX_SPEED;
  motorAccel = prefs.getFloat("mAccel", MOTOR_ACCEL);
  if (motorAccel < 1 || motorAccel > 5000) motorAccel = MOTOR_ACCEL;
  decodeEvents(prefs.getString("events", ""));
  prefs.end();
}

// ---------- 복용 기록 로그 (최신 기록이 앞에, 최대 24개) ----------
void logEvent(const String &date, int slot, int minutes, char type) {
  if (eventCount >= MAX_EVENTS) {
    for (int i = MAX_EVENTS - 1; i > 0; i--) events[i] = events[i - 1];
  } else {
    for (int i = eventCount; i > 0; i--) events[i] = events[i - 1];
    eventCount++;
  }
  events[0].date = date;
  events[0].slot = slot;
  events[0].minutes = minutes;
  events[0].type = type;
  saveSettings();
}

// ---------- 약 등록: 패턴대로 6칸에 날짜+시간 채우기 ----------
// 1x6: 6일간 매일 time1. 2x3: 3일간 time1/time2 (아침/저녁).
void applyCourse() {
  for (int i = 0; i < SLOT_COUNT; i++) {  // 빈칸 포함 전부 비우고
    doses[i].date = "";
    doses[i].minutes = -1;
    doses[i].taken = false;
    doses[i].takenAt = -1;
    doses[i].missedLogged = false;
  }
  for (int k = 0; k < DOSE_COUNT; k++) {  // k번째 회분 → DOSE_POS[k] 칸
    int day, mins;
    if (pattern == "2x3") { day = k / 2; mins = (k % 2 == 0) ? time1Min : time2Min; }
    else { day = k; mins = time1Min; }
    int p = DOSE_POS[k];
    doses[p].date = dateAdd(startDate, day);
    doses[p].minutes = mins;
  }
  alertSlot = -1;
  demoAlert = false;
  alertSnoozed = false;
}

// ---------- 칸 상태 ----------
// taken / missed / next / planned / rest
String slotState(int i, time_t nowEpoch, int nextIdx) {
  if (!isDosePos(i)) return "rest";
  if (doses[i].date == "" || doses[i].minutes < 0) return "planned";
  if (doses[i].taken) return "taken";
  if (doses[i].missedLogged) return "missed";  // 시연에서 안먹음 처리한 칸 (시간 전이어도 놓침)
  time_t ep = doseEpoch(i);
  if (!demoSession && ep > 0 && nowEpoch > 0 && nowEpoch > ep + (long)ALERT_WINDOW_MIN * 60) return "missed";
  if (i == nextIdx) return "next";
  return "planned";
}

// 아직 안 먹고, 알림 창(60분)을 넘기지 않은 가장 이른 복용. 없으면 -1.
int nextDoseIndex(time_t nowEpoch) {
  int best = -1;
  time_t bestEp = 0;
  for (int i = 0; i < SLOT_COUNT; i++) {
    if (!isDosePos(i)) continue;
    if (doses[i].taken) continue;
    if (doses[i].missedLogged) continue;  // 안먹음으로 기록된 칸
    time_t ep = doseEpoch(i);
    if (ep <= 0) continue;
    if (!demoSession && nowEpoch > 0 && nowEpoch > ep + (long)ALERT_WINDOW_MIN * 60) continue;  // 이미 놓침 (시연 중에는 시간 무시)
    if (best < 0 || ep < bestEp) { best = i; bestEp = ep; }
  }
  return best;
}

// ---------- 소리 (MP3 모듈 + 스피커만. 부저 없음) ----------
// KE0092 IO_2를 150ms 동안 GND로 당겨 "버튼 짧게 누름"을 흉내 낸다 (= 다음 곡 재생).
// 길게(약 1초 이상) 누르면 볼륨이 바뀌므로 짧게만 누른다.
// 재생됐는지 확인할 선(BUSY)이 없어서 "신호를 보냈다"까지만 안다. 소리는 귀로 확인해야 한다.
// 반환값: 재생 신호를 보냈으면 true, 소리가 꺼져 있으면 false.
bool playReminder() {
  if (!soundOn) return false;
  pinMode(PIN_MP3_IO, OUTPUT);
  digitalWrite(PIN_MP3_IO, LOW);
  unsigned long t0 = millis();
  while (millis() - t0 < 150) {
    stepper.run();  // 누르는 동안에도 모터는 계속 돌린다
    yield();
  }
  pinMode(PIN_MP3_IO, INPUT);  // 손을 뗀다 (모듈 쪽 풀업이 다시 올린다)
  mp3Checked = false;  // 확인 수단이 없다
  mp3Error = false;
  return true;
}

// ---------- 모터 ----------
// 칸 fromSlot에서 다음 칸으로 갈 때의 걸음 수.
// 한 바퀴(stepsRev)를 8칸에 고르게 나눠서, 8칸을 다 돌면 정확히 stepsRev 걸음이 되게 한다.
// 예: stepsRev 51 → 6,7,6,7,6,6,7,6 (합 51). 칸이 쌓여도 위치가 밀리지 않는다.
long slotSteps(int fromSlot) {
  long a = lround((double)fromSlot * stepsRev / SLOT_COUNT);
  long b = lround((double)(fromSlot + 1) * stepsRev / SLOT_COUNT);
  return b - a;
}

// 모터가 도는 중이거나, 한 칸씩 가는 중간(쉬는 시간 포함)이면 true
bool motorBusy() {
  return stepper.isRunning() || slotMoving || slotsToGo > 0;
}

// 한 칸 이동 시작 (moveFromSlot → 다음 칸). 끝나면 loop()가 다음 한 칸을 이어서 시작한다.
void startOneSlot() {
  digitalWrite(PIN_ENABLE, LOW);  // 드라이버 켜기
  stepper.move(slotSteps(moveFromSlot));
  slotMoving = true;
  slotsToGo--;
}

// 목표 칸까지 앞으로만, 한 칸씩 끊어서 간다.
bool rotateToSlot(int slot) {
  if (slot < 0 || slot >= SLOT_COUNT) return false;
  if (motorBusy()) return false;  // 회전 중에는 새 명령 무시
  if (currentSlot < 0) {          // 실험으로 위치를 모르게 됐으면 칸 이동을 하지 않는다
    Serial.println("rotate refused: slot unknown (align slot 1 and press set-home)");
    return false;
  }
  int k = (slot - currentSlot + SLOT_COUNT) % SLOT_COUNT;  // 앞으로 몇 칸
  Serial.printf("Rotate: slot %d -> %d (%d slots)\n", currentSlot + 1, slot + 1, k);
  moveFromSlot = currentSlot;
  trackSlot = true;
  slotsToGo = k;
  targetSlot = slot;  // 다 도착하면 loop()에서 도착 처리 (같은 칸이면 바로 도착)
  if (k > 0) startOneSlot();
  return true;
}

// 멈춰 설 칸인가: 빈칸(1번, 5번)만. (2026-12-13 변경: 먹은 칸에는 머무르지 않는다)
bool isSafeStop(int p) {
  return p == EMPTY_A || p == EMPTY_B;
}

// 빈칸으로 간다: 지금 칸이 빈칸이 아니면 앞쪽의 가장 가까운 빈칸(1번 또는 5번)으로 간다.
// 빈칸 두 개가 마주 보고 있어서 최대 4칸이면 닿는다. 회전 중이면 끝난 뒤 다시 시도한다.
// 먹었어요 / 안먹음 / 약 등록 뒤에 부른다.
void goHide() {
  if (motorBusy()) { pendingHide = true; return; }
  if (currentSlot < 0) return;  // 위치를 모르면 돌리지 않는다 (실험 탭에서 1번 빈칸 맞춤 필요)
  if (isSafeStop(currentSlot)) return;  // 이미 빈칸
  for (int k = 1; k < SLOT_COUNT; k++) {
    int p = (currentSlot + k) % SLOT_COUNT;
    if (isSafeStop(p)) { rotateToSlot(p); return; }
  }
}

// 알림 중인 칸을 안먹음으로 기록하고 빈칸으로 간다 (실제 알림 60분 경과, 시연 30초 경과 공통)
void markMissedAndHide() {
  if (alertSlot < 0) return;
  if (!doses[alertSlot].missedLogged && !doses[alertSlot].taken) {
    doses[alertSlot].missedLogged = true;
    logEvent(doses[alertSlot].date, alertSlot + 1, doses[alertSlot].minutes, 'M');
    saveSettings();
  }
  Serial.printf("Missed: slot %d -> go to empty slot\n", alertSlot + 1);
  alertSlot = -1;
  demoAlert = false;
  alertSnoozed = false;
  pendingSound = false;
  goHide();
}

// 원점 스위치가 없는 배선이다. 전원을 켜기 전에 사람이 약통의 1번 빈칸을 수령구에 손으로 맞춰 두고,
// 켜질 때 "지금 1번 칸"이라고 정한다. 모터가 스텝을 놓치면 기기는 알 수 없다 (오픈루프).
// 칸이 어긋나 보이면 전원을 끄고 손으로 1번 빈칸에 다시 맞춘 뒤 켠다.
void assumeRestPosition() {
  digitalWrite(PIN_ENABLE, HIGH);  // 쉬는 동안은 드라이버 끔 (돌릴 때만 켠다)
  homingFailed = false;
  stepper.setCurrentPosition(0);
  currentSlot = EMPTY_A;
  targetSlot = -1;
  Serial.println("Position set: slot 1 (empty). Align by hand before power on.");
}

// ---------- 먹었어요 ----------
void markTaken(int slot) {
  // slot: 칸 index 0~7. 약이 있는 칸이면 기록을 남긴다.
  // 놓친 뒤 늦게 먹은 경우는 'L'(늦게 먹음)으로 따로 기록한다.
  int now = nowMinutes();
  if (isDosePos(slot) && doses[slot].date != "" && !doses[slot].taken) {
    doses[slot].taken = true;
    doses[slot].takenAt = now;
    logEvent(doses[slot].date, slot + 1, now, doses[slot].missedLogged ? 'L' : 'T');
  }
  if (alertSlot == slot) {
    alertSlot = -1; demoAlert = false; alertSnoozed = false; pendingSound = false;
  }
  saveSettings();
  // 먹고 나면 앞쪽의 가장 가까운 빈칸(1번 또는 5번)으로 간다 (2026-12-13 변경)
  goHide();
}

// ---------- 알림 확인 (5초마다) ----------
void checkAlerts() {
  if (demoSession) return;  // 시연 중에는 시간으로 움직이는 동작이 하나도 없다 (버튼으로만 진행)
  if (!timeOK()) return;  // 시간을 아직 모르면 알림 안 함
  time_t nowEp = time(nullptr);

  // 알림 중이면: 60분 지났는지 / 10분마다 다시 알림
  if (alertSlot >= 0) {
    if (!demoAlert) {
      time_t ep = doseEpoch(alertSlot);
      if (ep > 0 && nowEp > ep + (long)ALERT_WINDOW_MIN * 60) {
        // 60분 지남: 안먹음으로 기록하고 가장 가까운 빈칸으로 간다
        markMissedAndHide();
        return;
      }
    }
    // 10분마다 다시 알림 (스누즈 중이면 10분이 지나야 다시 울린다)
    if (millis() - lastRemindMs > (unsigned long)REMIND_EVERY_MIN * 60 * 1000) {
      playReminder();
      lastRemindMs = millis();
      alertSnoozed = false;  // 다시 알림: 화면에도 다시 보여준다
    }
    return;
  }

  // 시연 중에는 시간이 돼도 자동으로 알리거나 놓침 처리하지 않는다 (시연 탭 버튼으로만 진행)
  if (demoSession) return;

  // 새로 알릴 시간이 됐는지 확인
  for (int i = 0; i < SLOT_COUNT; i++) {
    if (!isDosePos(i)) continue;
    if (doses[i].taken || doses[i].missedLogged) continue;
    time_t ep = doseEpoch(i);
    if (ep <= 0) continue;
    if (nowEp >= ep && nowEp < ep + (long)ALERT_WINDOW_MIN * 60) {
      // 모터가 아직 돌고 있으면 5초 뒤 다음 확인으로 미룬다. 알림 창(60분) 안이라 놓침 처리는 안 된다.
      if (motorBusy()) break;
      alertSlot = i;
      demoAlert = false;
      alertSnoozed = false;
      rotateToSlot(i);
      pendingSound = true;  // 칸에 도착한 뒤 loop()에서 소리를 낸다
      lastRemindMs = millis();
      return;
    }
  }

  // 놓친 약 기록 (알림 창을 넘겼는데 아직 기록 안 된 것 — 전원이 꺼져 있었던 경우 등)
  for (int i = 0; i < SLOT_COUNT; i++) {
    if (!isDosePos(i)) continue;
    if (doses[i].taken || doses[i].missedLogged) continue;
    time_t ep = doseEpoch(i);
    if (ep > 0 && nowEp > ep + (long)ALERT_WINDOW_MIN * 60) {
      doses[i].missedLogged = true;
      logEvent(doses[i].date, i + 1, doses[i].minutes, 'M');
      saveSettings();
      if (currentSlot == i) goHide();
    }
  }
}

// ---------- 웹앱 HTML ----------
// ESP32 안에 들어가는 페이지. 미리보기와 같은 파일이다 (mock 부분은 뺐다).
// 글자 크고 버튼 크게 만들었다. 외부 CDN·폰트·라이브러리 없음.
const char PAGE_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>마음약속</title>
<!--
  마음약속 웹앱 (ESP32 내장 페이지, main.cpp의 PAGE_HTML)
  - 파일 1개. 외부 CDN·폰트·라이브러리 없음.
  - 상태는 /api/status에서 받아온다. 원본은 ESP32(NVS).
  - 페이지가 열리면 폰 시간(Date.now())을 /api/time으로 보내 시간을 맞춘다 (RTC 없음).
  - 부저·LED 없음. 소리는 MP3 모듈 + 스피커만.
-->
<style>
  * { box-sizing: border-box; }
  :root {
    --accent: #2563eb; --accent-dark: #1d4ed8;
    --green: #15803d; --amber: #b45309; --red: #dc2626;
    --bg: #f6f6f4; --card: #ffffff; --text: #1a1a1a; --muted: #6b7280;
    --border: #e5e7eb; --soft: #f0f0ee;
  }
  html { -webkit-text-size-adjust: 100%; }
  body {
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "Noto Sans KR", sans-serif;
    margin: 0; padding: 0; background: var(--bg); color: var(--text);
    font-size: 18px; line-height: 1.55;
  }
  .wrap { max-width: 480px; margin: 0 auto; padding: 20px 18px 110px; }
  header { padding: 8px 4px 4px; }
  header h1 { font-size: 30px; margin: 0; letter-spacing: -0.5px; }
  header .sub { color: var(--muted); font-size: 16px; margin-top: 2px; }
  .card {
    background: var(--card); border: 1px solid var(--border); border-radius: 18px;
    padding: 20px; margin-top: 16px;
  }
  .card h2 { font-size: 20px; margin: 0 0 6px; }
  .card .hint { color: var(--muted); font-size: 15px; margin: 0 0 10px; }
  .big { font-size: 24px; font-weight: 700; line-height: 1.35; }
  .huge { font-size: 44px; font-weight: 800; line-height: 1.1; letter-spacing: -1px; }
  .muted { color: var(--muted); }
  .accent { color: var(--accent); }
  .row { display: flex; align-items: center; gap: 10px; }
  .row.between { justify-content: space-between; }
  .btn {
    display: inline-block; width: 100%; min-height: 56px; border: none; border-radius: 14px;
    background: var(--accent); color: #fff; font-size: 19px; font-weight: 700;
    padding: 14px 18px; cursor: pointer; text-align: center; margin-top: 10px;
  }
  .btn:active { background: var(--accent-dark); }
  .btn.green { background: var(--green); }
  .btn.gray { background: #e5e7eb; color: var(--text); }
  .btn.small { width: auto; min-height: 48px; font-size: 17px; padding: 10px 16px; margin-top: 0; }
  .btn:disabled { opacity: .45; }
  .chip {
    display: inline-block; font-size: 15px; font-weight: 700; padding: 4px 12px;
    border-radius: 999px; white-space: nowrap;
  }
  .chip.taken { background: #dcfce7; color: var(--green); }
  .chip.next { background: #dbeafe; color: var(--accent); }
  .chip.plan { background: var(--soft); color: var(--muted); }
  .chip.missed { background: #fee2e2; color: var(--red); }
  .chip.rest { background: var(--soft); color: var(--muted); border: 1px dashed #c4c4c0; }
  .alert {
    background: #fff7ed; border: 2px solid #fdba74; border-radius: 18px;
    padding: 20px; margin-top: 16px;
  }
  .alert h2 { font-size: 22px; margin: 0 0 4px; color: #9a3412; }
  .dial { position: relative; width: 220px; height: 220px; margin: 14px auto 4px; }
  .dial .dot {
    position: absolute; width: 52px; height: 52px; margin: -26px 0 0 -26px;
    border-radius: 50%; background: #fff; border: 2px solid #d4d4d0;
    display: flex; align-items: center; justify-content: center;
    font-size: 20px; font-weight: 700;
  }
  .dial .dot.cur { background: var(--accent); border-color: var(--accent); color: #fff; }
  .dial .dot.taken { background: #dcfce7; border-color: var(--green); color: var(--green); }
  .dial .dot.rest { border-style: dashed; color: var(--muted); background: var(--soft); }
  .dial .dot.next { border-color: var(--accent); color: var(--accent); box-shadow: 0 0 0 3px #dbeafe; }
  .dial .dot.cur { color: #fff; }
  .dial .center {
    position: absolute; left: 50%; top: 50%; transform: translate(-50%, -50%);
    text-align: center; font-size: 15px; color: var(--muted); line-height: 1.4;
  }
  .dial .center b { display: block; font-size: 19px; color: var(--text); }
  .legend { display: flex; flex-wrap: wrap; gap: 6px 14px; justify-content: center; font-size: 15px; color: var(--muted); margin-top: 6px; }
  .legend i { display: inline-block; width: 12px; height: 12px; border-radius: 50%; margin-right: 4px; vertical-align: -1px; }
  .slotrow { display: flex; flex-wrap: wrap; align-items: center; gap: 12px; padding: 16px 0; border-top: 1px solid var(--border); }
  .slotrow:first-of-type { border-top: none; }
  .num {
    width: 52px; height: 52px; flex: 0 0 52px; border-radius: 50%;
    background: var(--soft); display: flex; align-items: center; justify-content: center;
    font-size: 20px; font-weight: 800;
  }
  .num.cur { background: var(--accent); color: #fff; }
  .num.rest { border: 2px dashed #c4c4c0; color: var(--muted); background: #fff; }
  .slotrow .info { flex: 1; min-width: 0; }
  .slotrow .info .t { font-size: 18px; font-weight: 700; }
  .slotrow .info .s { font-size: 15px; color: var(--muted); }
  .pattern {
    display: block; width: 100%; text-align: left; background: #fff;
    border: 2px solid var(--border); border-radius: 16px; padding: 16px 18px;
    margin-top: 10px; cursor: pointer; font-size: 18px; color: var(--text);
  }
  .pattern.sel { border-color: var(--accent); background: #eff6ff; }
  .pattern b { font-size: 20px; display: block; }
  .pattern span { color: var(--muted); font-size: 15px; }
  label.f { display: block; font-size: 16px; font-weight: 700; margin: 16px 0 6px; }
  input[type=text], input[type=date], input[type=time], input[type=password] {
    width: 100%; font-size: 19px; padding: 13px 14px; border: 1.5px solid var(--border);
    border-radius: 12px; background: #fff; color: var(--text);
  }
  input[type=range] { width: 100%; height: 32px; accent-color: var(--accent); }
  .tpl { display: inline-block; border: 1.5px solid var(--border); background: #fff; border-radius: 999px;
    padding: 8px 16px; font-size: 16px; margin: 4px 6px 0 0; cursor: pointer; }
  .tpl.sel { border-color: var(--accent); color: var(--accent); font-weight: 700; }
  .switch { display: flex; align-items: center; justify-content: space-between; padding: 6px 0; font-size: 19px; font-weight: 700; }
  .switch input { width: 28px; height: 28px; accent-color: var(--accent); }
  .notice { background: #fffbeb; border: 1px solid #fde68a; border-radius: 14px; padding: 14px 16px; font-size: 15px; line-height: 1.5; margin-top: 16px; }
  .msgs { margin-top: 14px; display: flex; flex-direction: column; gap: 10px; }
  .msg { max-width: 86%; padding: 13px 16px; border-radius: 18px; font-size: 17px; line-height: 1.5; }
  .msg.ai { background: #fff; border: 1px solid var(--border); border-bottom-left-radius: 6px; align-self: flex-start; }
  .msg.me { background: var(--accent); color: #fff; border-bottom-right-radius: 6px; align-self: flex-end; }
  .msg .ts { display: block; font-size: 12px; opacity: .65; margin-top: 6px; }
  .quick { display: flex; flex-wrap: wrap; gap: 8px; margin-top: 12px; }
  .quick button { border: 1.5px solid var(--border); background: #fff; border-radius: 999px;
    padding: 9px 15px; font-size: 16px; cursor: pointer; color: var(--text); }
  .chatbar { display: flex; gap: 8px; margin-top: 14px; }
  .chatbar input { flex: 1; margin: 0; }
  .chatbar button { width: 64px; min-height: 56px; margin-top: 0; padding: 0; }
  .toast.long { white-space: normal; width: calc(100vw - 32px); border-radius: 18px; text-align: center; }
  .toast {
    position: fixed; left: 50%; bottom: 92px; transform: translateX(-50%);
    background: #111827; color: #fff; padding: 12px 20px; border-radius: 999px;
    font-size: 17px; display: none; z-index: 50; white-space: nowrap;
  }
  nav {
    position: fixed; left: 0; right: 0; bottom: 0; background: #fff;
    border-top: 1px solid var(--border); display: flex; z-index: 40;
  }
  nav button {
    flex: 1; border: none; background: none; padding: 12px 0 14px;
    font-size: 15px; font-weight: 700; color: var(--muted); cursor: pointer;
  }
  nav button.on { color: var(--accent); }
  nav button .ic { display: block; font-size: 22px; line-height: 1.2; }
  .tab { display: none; }
  .tab.on { display: block; }
  .kv { display: flex; justify-content: space-between; padding: 10px 0; border-top: 1px solid var(--border); font-size: 17px; }
  .kv:first-of-type { border-top: none; }
  .kv b { font-weight: 700; }
</style>
</head>
<body>
<div class="wrap">
  <header>
    <h1>마음약속</h1>
    <div class="sub" id="todayLine">시간을 확인하는 중...</div>
  </header>

  <!-- ============ 1. 상태 ============ -->
  <section class="tab on" id="tab-status">
    <div class="notice" id="homeWarn" style="display:none;background:#fef2f2;border-color:#fecaca">
      <b>원점을 못 찾았어요.</b><br>칸 번호가 틀어질 수 있어요. 전원을 껐다 켜보세요. 그래도 안 되면 마이크로스위치 배선을 확인해 주세요.
    </div>
    <div class="notice" id="mp3Warn" style="display:none;background:#fef2f2;border-color:#fecaca">
      <b>소리가 안 나요.</b><br>MP3 모듈·SD카드·스피커를 확인해 주세요. SD카드에 0001.mp3가 있어야 해요.
    </div>
    <div class="notice" id="mp3Unknown" style="display:none">
      <b>소리는 귀로 확인해야 해요.</b><br>이 약통은 재생 확인 선이 없어요. 실험 탭에서 "소리 테스트"를 눌러 직접 들어 주세요.
    </div>
    <div class="alert" id="alertBox" style="display:none">
      <h2 id="alertTitle">3번 칸 약 먹을 시간이에요</h2>
      <p style="margin:0 0 6px">스피커로 소리가 나요. 먹고 나서 아래 버튼을 눌러 주세요.</p>
      <p id="demoLeftText" style="margin:0 0 6px;font-weight:bold;display:none"></p>
      <button class="btn green" id="btnTakenAlert">먹었어요</button>
      <button class="btn gray" id="btnSnooze">10분 뒤에 다시 알리기</button>
    </div>
    <div class="alert" id="lateBox" style="display:none">
      <h2 id="lateTitle">놓친 약 칸이 열려 있어요</h2>
      <p style="margin:0 0 6px">늦게 먹었다면 아래 버튼으로 기록해 주세요. 안 먹을 거면 다시 숨겨 주세요.</p>
      <button class="btn green" id="btnLateTaken">늦게 먹었어요</button>
      <button class="btn gray" id="btnHideNow">다시 숨기기</button>
    </div>

    <div class="card">
      <h2>지금 약통</h2>
      <div class="huge"><span id="curSlot">1</span>번 칸</div>
      <div class="big" id="curSlotDesc" style="font-size:20px">빈칸에 있어요</div>
      <p class="hint">약을 먹으면 그 칸은 빈 칸이 돼서 그 자리에 그대로 있어요. 그래서 다음 약은 대부분 한 칸만 돌아요. 놓친 약은 가장 가까운 빈칸(1번·5번)으로 돌려서 숨겨요.</p>
      <div class="dial" id="dial"><div class="center"><b id="dialCenter">1번</b><span id="dialCenterSub">빈칸</span></div></div>
      <div class="legend">
        <span><i style="background:#2563eb"></i>지금 여기</span>
        <span><i style="background:#15803d"></i>먹었어요</span>
        <span><i style="background:#fff;border:2px solid #2563eb"></i>다음 약</span>
        <span><i style="background:#f0f0ee;border:1px dashed #c4c4c0"></i>빈칸</span>
      </div>
      <p class="hint" style="text-align:center;margin-top:10px">칸 번호는 약통이 도는 순서예요. 1번·5번은 빈칸, 나머지 6칸에 약이 들어가요.</p>
    </div>

    <div class="card">
      <h2>다음 약</h2>
      <div class="big" id="nextDose">확인 중...</div>
      <p class="hint" id="nextMed"></p>
      <div class="kv"><span>오늘 먹었는지</span><b id="todayTaken">확인 중...</b></div>
      <div class="kv"><span>이번 약통</span><b id="courseLine">확인 중...</b></div>
      <div class="kv"><span>남은 약</span><b id="remainLine">확인 중...</b></div>
    </div>

    <div class="card">
      <h2>바로 하기</h2>
      <button class="btn green" id="btnDemo">시연하기 (다음 칸으로 돌리고 소리 내기)</button>
      <button class="btn gray" id="btnRotateRest">빈칸으로 숨기기</button>
      <p class="hint">놓친 약은 시간표 탭에서 꺼낼 수 있어요. 약을 채울 때는 실험 탭에서 칸을 돌려 주세요.</p>
    </div>
  </section>

  <!-- ============ 2. 약 등록 ============ -->
  <section class="tab" id="tab-register">
    <div class="card">
      <h2>약 등록하기</h2>
      <p class="hint">한 번 등록하면 정해진 날짜·시간에 알아서 알려줘요. 같은 약을 오래 먹는 경우에 맞게 만들었어요.</p>
      <label class="f">약 이름</label>
      <input type="text" id="medName" value="비타민D" placeholder="예: 비타민D">
      <div style="margin-top:6px">
        <span class="tpl sel" data-med="비타민D">비타민D</span>
        <span class="tpl" data-med="오메가3">오메가3</span>
        <span class="tpl" data-med="유산균">유산균</span>
        <span class="tpl" data-med="혈압약">혈압약</span>
      </div>
      <label class="f">얼마나 먹을까요?</label>
      <button class="pattern sel" id="pat1" type="button"><b>하루 1알 × 6일</b><span>2·3·4·6·7·8번 칸에 넣고, 1·5번은 빈칸으로 비워둬요</span></button>
      <button class="pattern" id="pat2" type="button"><b>하루 2알 × 3일</b><span>2·3·4·6·7·8번 칸에 넣고, 1·5번은 빈칸으로 비워둬요</span></button>
      <label class="f">첫날</label>
      <input type="date" id="startDate" value="2026-12-10">
      <label class="f">먹는 시간</label>
      <div class="row">
        <input type="time" id="time1" value="09:00" style="flex:1">
        <input type="time" id="time2" value="19:00" style="flex:1;display:none">
      </div>
      <p class="hint" id="time2Hint" style="display:none">하루 2알이면 아침·저녁 시간을 정해 주세요.</p>
    </div>

    <div class="card">
      <h2>이렇게 채워져요</h2>
      <div id="previewList"></div>
      <p class="hint">1번·5번 칸은 비워둬요. 약을 놓치면 가장 가까운 빈칸으로 돌려서 숨겨요.</p>
      <button class="btn" id="btnSaveMed">저장하기</button>
    </div>
  </section>

  <!-- ============ 3. 시간표 ============ -->
  <section class="tab" id="tab-schedule">
    <div class="card">
      <h2>8칸 시간표</h2>
      <p class="hint" id="scheduleSub">비타민D · 하루 1알 × 6일 (12/09 ~ 12/14)</p>
      <div id="scheduleList"></div>
    </div>
    <div class="card">
      <h2>지난 기록</h2>
      <div id="pastLog"></div>
      <p class="hint">기록은 약통 안에 저장돼요. 전원을 껐다 켜도 남아 있어요.</p>
    </div>
  </section>

  <!-- ============ 4. AI 채팅 ============ -->
  <section class="tab" id="tab-chat">
    <div class="notice">
      <b>AI는 기록에 있는 내용으로만 대답해요.</b><br>
      약을 먹어도 되는지, 끊어도 되는지, 두 배로 먹어도 되는지는 말하지 않아요. 그런 건 약사나 의사에게 물어보세요.<br>
      실험 탭에서 Gemini API 키를 넣으면 AI가 복용 기록 기준으로 답해요. 키가 없으면 기록 규칙으로만 답해요.<br>
      채팅은 폰 인터넷이 될 때만 돼요.
    </div>
    <div class="msgs" id="msgs"></div>
    <div class="quick" id="quick"></div>
    <div class="chatbar">
      <input type="text" id="chatInput" placeholder="예: 오늘 약 먹었어?" autocomplete="off">
      <button class="btn" id="btnSend" type="button">보내기</button>
    </div>
    <p class="hint" style="text-align:center">나중에 마이크가 붙으면 말로 물어볼 수 있어요.</p>
  </section>


  <section class="tab" id="tab-demo">
    <div class="card">
      <h2>시연</h2>
      <p class="hint">빈칸(1번)을 수령구에 맞춘 상태에서 시작해요. 시작을 누르면 오늘 날짜로 약 6번이 등록만 되고 약통은 움직이지 않아요. 그다음은 버튼을 누를 때만 움직여요. 시연 중에는 시간이 돼도 자동 알림이 울리지 않아요.</p>
      <div class="kv"><span>지금</span><b id="dmState">확인 중...</b></div>
      <button class="btn green" id="btnDmStart">시연 시작 (오늘로 약 자동 등록)</button>
      <div class="row">
        <button class="btn green" id="btnDmTaken" type="button" style="flex:1">먹었어요</button>
        <button class="btn gray" id="btnDmMiss" type="button" style="flex:1">안 먹고 넘기기</button>
      </div>
      <p class="hint">먹었어요 → 먹음 기록, 안 먹고 넘기기 → 안먹음 기록. 둘 다 가장 가까운 빈칸(1번·5번)으로 가서 멈춰요.</p>
      <button class="btn" id="btnDmTime">시간이 됨 (다음 약 칸으로 이동 + 알림)</button>
      <p class="hint">약통은 한 칸 움직이고 3초 쉬고, 또 한 칸 움직여요.</p>
    </div>
    <div class="card">
      <h2>결과 보기</h2>
      <div class="row">
        <button class="btn gray" id="btnDmStatus" type="button" style="flex:1">상태</button>
        <button class="btn gray" id="btnDmSched" type="button" style="flex:1">시간표</button>
        <button class="btn gray" id="btnDmChat" type="button" style="flex:1">채팅</button>
      </div>
      <p class="hint">채팅에서 "오늘 약 먹었어?"라고 물어보면 방금 기록으로 답해요.</p>
      <button class="btn gray" id="btnDmEnd">시연 끝내기 (시간 되면 자동 알림 다시 켜기)</button>
    </div>
  </section>

  <section class="tab" id="tab-exp">
    <div class="card">
      <h2>시연용 시간 조절</h2>
      <p class="hint">실제로 몇 시간씩 기다릴 수 없으니 약통 시계를 앞으로 돌려요. 약통을 껐다 켜면 시연 시계는 꺼져요.</p>
      <div class="kv"><span>약통 시각</span><b id="demoNow">확인 중...</b></div>
      <div class="kv"><span>시계</span><b id="demoMode">실제 시간</b></div>
      <button class="btn green" id="btnWarpReset">시연 처음부터 (오늘로 다시 등록, 첫 약 1분 전)</button>
      <button class="btn" id="btnWarpNext">다음 약 시간으로 이동</button>
      <div class="row">
        <button class="btn gray" id="btnWarp10" type="button" style="flex:1">+10분 (다시 알림)</button>
        <button class="btn gray" id="btnWarp60" type="button" style="flex:1">+1시간 (놓침)</button>
      </div>
      <button class="btn gray" id="btnWarpReal">실제 시간으로 돌아가기</button>
      <p class="hint" id="warpMsg"></p>
    </div>

    <div class="card">
      <h2>칸 직접 돌리기 (약 채우기·점검용)</h2>
      <p class="hint">아직 먹을 시간이 아닌 칸도 돌릴 수 있어요. 어르신이 쓸 때는 쓰지 마세요.</p>
      <div id="forceGrid" style="display:grid;grid-template-columns:repeat(4,1fr);gap:8px"></div>
    </div>
    <div class="card">
      <h2>모터 상태</h2>
      <p class="hint">이 탭을 보는 동안 1초마다 새로 읽어요. 모터가 도는데 "걸음 위치"가 그대로면, ESP32가 아니라 배선 쪽(잡음)에서 도는 거예요.</p>
      <div class="kv"><span>걸음 위치</span><b id="expPos">-</b></div>
      <div class="kv"><span>남은 걸음</span><b id="expToGo">-</b></div>
      <div class="kv"><span>돌고 있나요</span><b id="expRun">-</b></div>
      <div class="kv"><span>지금 칸</span><b id="expSlot">-</b></div>
      <div class="kv"><span>남은 칸</span><b id="expLeft">-</b></div>
      <div class="kv"><span>한 바퀴 걸음 수</span><b id="expRev">-</b></div>
      <div class="kv"><span>켜진 뒤 시간</span><b id="expUp">-</b></div>
    </div>

    <div class="card">
      <h2>모터 돌리기</h2>
      <p class="hint">"멈추기"를 누를 때까지 계속 돌아요. 돌린 뒤에는 칸 위치가 틀어지니, 끝나면 손으로 1번 빈칸에 맞추고 아래 "지금 1번 빈칸에 맞췄어요"를 눌러 주세요.</p>
      <div class="row">
        <button class="btn" id="btnExpFwd" type="button">계속 돌리기 (앞)</button>
        <button class="btn gray" id="btnExpRev" type="button">계속 돌리기 (뒤)</button>
      </div>
      <button class="btn" id="btnExpStop" type="button" style="background:var(--red)">모터 멈추기</button>
    </div>

    <div class="card">
      <h2>한 칸 보정</h2>
      <p class="hint">① 손으로 약통을 1번 빈칸에 맞추고 "지금 1번 빈칸에 맞췄어요"를 눌러요. ② "한 칸씩 8번"을 눌러 한 바퀴 돌려 봐요. ③ 처음 자리에 딱 돌아오면 그 숫자가 맞아요. 모자라면 숫자를 올리고, 넘치면 내린 뒤 저장해요.</p>
      <label class="f">한 바퀴 걸음 수</label>
      <div class="row">
        <input type="number" id="expRevIn" value="32" min="8" max="2000" step="1" style="flex:1">
        <button class="btn small" id="btnExpRevSave" type="button">저장</button>
      </div>
      <button class="btn gray" id="btnExpSetRest" type="button">지금 1번 빈칸에 맞췄어요</button>
      <div class="row">
        <button class="btn" id="btnExpOne" type="button">한 칸만</button>
        <button class="btn" id="btnExpEight" type="button">한 칸씩 8번</button>
      </div>
    </div>

    <div class="card">
      <h2>회전 속도</h2>
      <p class="hint">숫자가 작을수록 천천히 돌아요. 원판이 너무 세게 돌아서 더 가 버리면 둘 다 낮춰 보세요. 처음 값: 속도 50, 가속 25. (너무 낮추면 모터가 켜져 있는 시간이 길어져요)</p>
      <label class="f">최고 속도 (걸음/초, 1~1000)</label>
      <input type="number" id="expSpeedIn" value="50" min="1" max="1000" step="1">
      <label class="f">가속 (걸음/초², 1~5000) — 작을수록 살살 출발하고 살살 멈춰요</label>
      <input type="number" id="expAccelIn" value="25" min="1" max="5000" step="1">
      <button class="btn" id="btnExpSpeedSave" type="button">속도 저장</button>
    </div>

    <div class="card">
      <h2>N걸음 돌리기</h2>
      <p class="hint">-2000 ~ 2000걸음. 걸음 하나에 얼마나 도는지 볼 때 써요.</p>
      <div class="row">
        <input type="number" id="expSteps" value="6" min="-2000" max="2000" step="1" style="flex:1">
        <button class="btn small" id="btnExpSteps" type="button">돌리기</button>
      </div>
    </div>

    <div class="card">
      <h2>몇 도 돌리기</h2>
      <p class="hint">-720 ~ 720도. 위의 "한 바퀴 걸음 수"로 걸음을 계산해요 (한 칸 = 45도).</p>
      <div class="row">
        <input type="number" id="expDeg" value="45" min="-720" max="720" step="1" style="flex:1">
        <button class="btn small" id="btnExpDeg" type="button">돌리기</button>
      </div>
      <div class="row" style="flex-wrap:wrap;margin-top:10px">
        <button class="btn small gray expPreset" data-deg="45" type="button">45도</button>
        <button class="btn small gray expPreset" data-deg="90" type="button">90도</button>
        <button class="btn small gray expPreset" data-deg="180" type="button">180도</button>
        <button class="btn small gray expPreset" data-deg="360" type="button">360도</button>
        <button class="btn small gray expPreset" data-deg="-45" type="button">-45도</button>
      </div>
    </div>

    <div class="card">
      <h2>음성 내기</h2>
      <p class="hint">MP3 모듈 IO_2에 "짧게 누름" 신호를 한 번 보내요. 재생됐는지는 귀로 확인해 주세요. (설정의 소리 켜기와 상관없이 보내요)</p>
      <button class="btn green" id="btnExpSound" type="button">음성 내기</button>
    </div>

    <!-- 아래는 예전 설정 탭 내용 -->
    <div class="card">
      <h2>소리</h2>
      <p class="hint">소리는 스피커로 나요. (MP3 모듈 + 스피커) 소리 크기는 MP3 모듈에서 정해져서 여기서 바꿀 수 없어요.</p>
      <div class="switch"><span>소리 켜기</span><input type="checkbox" id="soundOn" checked></div>
      <label class="f" style="display:none">소리 크기 <span id="volVal">20</span> / 30</label>
      <input type="range" id="vol" min="0" max="30" value="20" style="display:none">
      <button class="btn" id="btnSaveSound">소리 저장</button>
      <button class="btn gray" id="btnTestSound">소리 테스트</button>
    </div>

    <div class="card">
      <h2>시간 맞추기</h2>
      <p class="hint">시간이 틀리면 알림도 틀리게 울려요.</p>
      <button class="btn" id="btnSync">와이파이로 시간 받아오기</button>
      <label class="f">직접 시간 맞추기</label>
      <div class="row">
        <input type="time" id="manualTime" style="flex:1">
        <button class="btn small" id="btnManual" type="button">맞추기</button>
      </div>
      <p class="hint" id="timeMsg"></p>
    </div>

    <div class="card">
      <h2>와이파이 설정</h2>
      <p class="hint">집 와이파이를 저장하면 시간도 자동으로 맞아요. 안 되면 마음약속 와이파이가 그대로 켜져 있어요.</p>
      <label class="f">와이파이 이름</label>
      <input type="text" id="ssid" placeholder="예: 우리집 와이파이">
      <label class="f">와이파이 비밀번호</label>
      <input type="password" id="wpass" placeholder="비밀번호">
      <button class="btn" id="btnSaveWifi">와이파이 저장하고 다시 시작</button>
      <button class="btn gray" id="btnClearWifi">저장된 와이파이 지우기 (AP만 쓰기)</button>
    </div>

    <div class="card">
      <h2>AI 채팅 (Gemini)</h2>
      <p class="hint">키를 넣으면 채팅에서 AI가 복용 기록 기준으로 답해요. 키는 이 폰에만 저장되고 약통으로 보내지 않아요. 폰 인터넷이 될 때만 돼요.</p>
      <label class="f">Gemini API 키</label>
      <input type="password" id="geminiKey" placeholder="AIza..." autocomplete="off">
      <label class="f">모델 이름</label>
      <input type="text" id="geminiModel" placeholder="gemini-4-hydrogen" autocomplete="off">
      <button class="btn" id="btnSaveAi">AI 설정 저장</button>
      <p class="hint" id="aiMsg"></p>
    </div>

    <div class="card">
      <h2>기기 정보</h2>
      <div class="kv"><span>기기</span><b>ESP32 약통</b></div>
      <div class="kv"><span>와이파이 이름</span><b>MindPromise</b></div>
      <div class="kv"><span>주소</span><b>192.168.4.1</b></div>
      <div class="kv"><span>소리</span><b>MP3 + 스피커</b></div>
    </div>
  </section>
</div>

<nav>
  <button data-tab="register"><span class="ic">＋</span>약 등록</button>
  <button data-tab="status" class="on"><span class="ic">●</span>상태</button>
  <button data-tab="schedule"><span class="ic">▦</span>시간표</button>
  <button data-tab="chat"><span class="ic">◯</span>채팅</button>
  <button data-tab="demo"><span class="ic">▶</span>시연</button>
  <button data-tab="exp"><span class="ic">◆</span>실험</button>
</nav>
<div class="toast" id="toast"></div>
<script>
// ---------- 진짜 DB: /api/status에서 받아온다. 원본은 ESP32(NVS) ----------
// DB 모양: { medName, pattern, startDate, currentSlot(1~8, 0=모름), soundOn, volume,
//   alertSlot(1~8, 0=없음), homingFailed, mp3Checked, mp3Error,
//   now, today, todayLine, nextText, nextMed, todayTakenText, courseText, remainText,
//   time1, time2, slots: [{n, date, time, state, takenAt}], events: [{date, time, slot, text}] }
let DB = {
  medName: "", pattern: "1x6", startDate: "", currentSlot: 1, demoClock: false,
  soundOn: true, volume: 20, alertSlot: 0, homingFailed: false,
  mp3Checked: false, mp3Error: false, now: "--:--", today: "",
  todayLine: "", nextText: "없음", nextMed: "", todayTakenText: "",
  courseText: "", remainText: "", time1: "09:00", time2: "19:00",
  slots: [
    { n: 1, date: "", time: "", state: "rest", takenAt: "" },
    { n: 2, date: "", time: "", state: "planned", takenAt: "" },
    { n: 3, date: "", time: "", state: "planned", takenAt: "" },
    { n: 4, date: "", time: "", state: "planned", takenAt: "" },
    { n: 5, date: "", time: "", state: "rest", takenAt: "" },
    { n: 6, date: "", time: "", state: "planned", takenAt: "" },
    { n: 7, date: "", time: "", state: "planned", takenAt: "" },
    { n: 8, date: "", time: "", state: "planned", takenAt: "" }
  ],
  events: []
};
const WEEKDAY = ["일", "월", "화", "수", "목", "금", "토"];
function fmtDate(d) {
  return (d.getMonth() + 1) + "/" + String(d.getDate()).padStart(2, "0") + " (" + WEEKDAY[d.getDay()] + ")";
}
function chipFor(s) {
  if (s.state === "taken") return '<span class="chip taken">먹었어요</span>';
  if (s.state === "next") return '<span class="chip next">다음 약</span>';
  if (s.state === "missed") return '<span class="chip missed">놓쳤어요</span>';
  if (s.state === "rest") return '<span class="chip rest">빈칸</span>';
  return '<span class="chip plan">예정</span>';
}

// ---------- 서버에서 상태 받아오기 ----------
function refreshStatus() {
  // 입력 중이면 건너뛴다 (입력값이 날아가는 걸 막기 위해)
  if (document.activeElement && document.activeElement.tagName === "INPUT") return;
  fetch("/api/status").then(function (r) { return r.json(); }).then(function (d) {
    DB = d;
    document.getElementById("todayLine").textContent = d.todayLine || "";
    document.getElementById("nextDose").textContent = d.nextText || "없음";
    document.getElementById("nextMed").textContent = d.nextMed || "";
    document.getElementById("todayTaken").textContent = d.todayTakenText || "";
    document.getElementById("courseLine").textContent = d.courseText || "";
    document.getElementById("remainLine").textContent = d.remainText || "";
    document.getElementById("soundOn").checked = !!d.soundOn;
    document.getElementById("vol").value = d.volume;
    document.getElementById("volVal").textContent = d.volume;
    document.getElementById("homeWarn").style.display = d.homingFailed ? "block" : "none";
    document.getElementById("mp3Warn").style.display = (d.mp3Checked && d.mp3Error) ? "block" : "none";
    document.getElementById("mp3Unknown").style.display = (!d.mp3Checked) ? "block" : "none";
    // 약 등록 탭 입력값 채우기 (서버에 저장된 값)
    document.getElementById("medName").value = d.medName || "";
    document.getElementById("startDate").value = d.startDate || "";
    document.getElementById("time1").value = d.time1 || "09:00";
    document.getElementById("time2").value = d.time2 || "19:00";
    setPattern(d.pattern === "2x3" ? "2x3" : "1x6");
    document.getElementById("demoNow").textContent = d.todayLine || "";
    document.getElementById("demoMode").textContent = d.demoClock ? "시연 시계 사용 중" : "실제 시간";
    document.getElementById("demoMode").style.color = d.demoClock ? "var(--red)" : "";
    renderDial(); renderSchedule(); renderPastLog(); renderForceGrid(); renderDemo();
  }).catch(function () { /* 서버 응답 없으면 그대로 둔다 */ });
}
function renderPastLog() {
  const el = document.getElementById("pastLog");
  el.innerHTML = "";
  if (!DB.events || DB.events.length === 0) {
    el.innerHTML = '<p class="hint">아직 기록이 없어요.</p>';
    return;
  }
  DB.events.forEach(function (e) {
    const kv = document.createElement("div");
    kv.className = "kv";
    const a = document.createElement("span");
    a.textContent = e.date + " " + e.time + " · " + e.slot + "번 칸";
    const b = document.createElement("b");
    b.textContent = e.text;
    b.style.color = e.text === "놓쳤어요" ? "var(--red)" : "var(--green)";
    kv.appendChild(a); kv.appendChild(b);
    el.appendChild(kv);
  });
}
function post(path, body) {
  return fetch(path, { method: "POST", headers: { "Content-Type": "application/x-www-form-urlencoded" }, body: body });
}
function toast(msg) {
  const t = document.getElementById("toast");
  t.textContent = msg; t.style.display = "block";
  clearTimeout(t._h);
  t._h = setTimeout(function () { t.style.display = "none"; }, 2200);
}

// ---------- 탭 ----------
function showTab(name) {
  document.querySelectorAll(".tab").forEach(function (s) { s.classList.toggle("on", s.id === "tab-" + name); });
  document.querySelectorAll("nav button").forEach(function (b) { b.classList.toggle("on", b.dataset.tab === name); });
  window.scrollTo(0, 0);
}
document.querySelectorAll("nav button").forEach(function (b) {
  b.addEventListener("click", function () { showTab(b.dataset.tab); });
});

// ---------- 8칸 원형 그림: 1번이 위쪽 입구, 시계방향으로 8번 ----------
function renderDial() {
  const dial = document.getElementById("dial");
  dial.querySelectorAll(".dot").forEach(function (d) { d.remove(); });
  DB.slots.forEach(function (s) {
    const a = (-90 + (s.n - 1) * 45) * Math.PI / 180;
    const x = 110 + 84 * Math.cos(a), y = 110 + 84 * Math.sin(a);
    const d = document.createElement("div");
    d.className = "dot" + (s.n === DB.currentSlot ? " cur" : "") +
      (s.state === "taken" ? " taken" : "") + (s.state === "next" ? " next" : "") +
      (s.state === "rest" ? " rest" : "");
    d.style.left = x + "px"; d.style.top = y + "px";
    d.textContent = s.n;
    dial.appendChild(d);
  });
  const cs = DB.currentSlot;
  document.getElementById("curSlot").textContent = cs >= 1 ? cs : "?";
  const cur = cs >= 1 ? DB.slots[cs - 1] : null;
  document.getElementById("curSlotDesc").textContent = !cur ? "위치를 몰라요. 전원을 껐다 켜보세요."
    : (cur.state === "rest" ? "빈칸에 있어요" : (cur.state === "taken" ? "먹은 칸(빈 칸)에 있어요" : (cur.n + "번 칸에 있어요")));
  document.getElementById("dialCenter").textContent = cs >= 1 ? cs + "번" : "?";
  document.getElementById("dialCenterSub").textContent = !cur ? "원점 실패"
    : (({ rest: "빈칸", taken: "먹었어요", next: "다음 약", missed: "놓쳤어요", planned: "예정" })[cur.state] || "");
  const box = document.getElementById("alertBox");
  if (DB.alertSlot) {
    document.getElementById("alertTitle").textContent = DB.alertSlot + "번 칸 약 먹을 시간이에요";
    box.style.display = "block";
    // 시연이면: 안 누르면 몇 초 뒤 안먹음으로 기록되는지 보여준다
    const dl = document.getElementById("demoLeftText");
    if (DB.demoLeft === -1) {
      dl.textContent = "약 칸으로 가는 중이에요";
      dl.style.display = "block";
    } else if (DB.demoLeft > 0) {
      dl.textContent = "시연: " + DB.demoLeft + "초 안에 안 누르면 안 드신 걸로 기록돼요";
      dl.style.display = "block";
    } else {
      dl.style.display = "none";
    }
  } else {
    box.style.display = "none";
  }
  // 놓친 약 칸이 수령구에 와 있으면: 늦게 먹었어요 / 다시 숨기기
  const late = document.getElementById("lateBox");
  if (!DB.alertSlot && cur && cur.state === "missed") {
    document.getElementById("lateTitle").textContent = cur.n + "번 칸 놓친 약이 열려 있어요";
    late.style.display = "block";
  } else {
    late.style.display = "none";
  }
}

// ---------- 시간표 ----------
function renderSchedule() {
  const el = document.getElementById("scheduleList");
  el.innerHTML = "";
  DB.slots.forEach(function (s) {
    const row = document.createElement("div");
    row.className = "slotrow";
    const num = document.createElement("div");
    num.className = "num" + (s.n === DB.currentSlot ? " cur" : "") + (s.state === "rest" ? " rest" : "");
    num.textContent = s.n;
    const info = document.createElement("div");
    info.className = "info";
    const t = document.createElement("div");
    t.className = "t";
    t.textContent = s.state === "rest" ? "빈칸" : (DB.medName + " 1알");
    const sub = document.createElement("div");
    sub.className = "s";
    sub.textContent = s.state === "rest" ? "비워둠 · 놓친 약을 숨길 때 여기로 와요"
      : (s.date + " " + s.time + (s.state === "taken" && s.takenAt ? " · " + s.takenAt + "에 먹었어요" : ""));
    info.appendChild(t); info.appendChild(sub);
    row.appendChild(num); row.appendChild(info);
    const chip = document.createElement("span");
    chip.innerHTML = chipFor(s);
    row.appendChild(chip);
    // 돌릴 수 있는 칸: 놓친 칸(확인 창), 먹은 칸, 빈칸. 아직 시간이 안 된 칸은 실험 탭에서만.
    if (s.state === "missed" || s.state === "taken" || s.state === "rest") {
      const act = document.createElement("div");
      act.style.cssText = "flex-basis:100%;display:flex;gap:8px";
      const b = document.createElement("button");
      b.className = "btn small gray"; b.style.flex = "1";
      b.textContent = s.state === "missed" ? "놓친 약 꺼내기" : "이 칸으로 돌리기";
      b.addEventListener("click", function () {
        if (s.state === "missed") {
          const ok = confirm(s.n + "번 칸은 놓친 약이에요 (" + s.date + " " + s.time + ").\n" +
            "다음 약: " + (DB.nextText || "없음") + "\n" +
            "늦게 먹어도 되는지 모르면 약사나 의사에게 먼저 물어보세요.\n이 칸으로 돌릴까요?");
          if (!ok) return;
        }
        post("/api/rotate", "slot=" + (s.n - 1)).then(function (r) { return r.text(); }).then(function (t) {
          refreshStatus();
          if (t === "busy") toast("모터가 움직이는 중이에요. 잠시 뒤 다시 눌러 주세요");
          else if (t !== "ok") toast(t);
          else { toast(s.n + "번 칸으로 돌리는 중이에요"); showTab("status"); }
        });
      });
      act.appendChild(b); row.appendChild(act);
    }
    el.appendChild(row);
  });
  if (DB.startDate) {
    const st = new Date(DB.startDate + "T00:00:00");
    const en = new Date(st); en.setDate(en.getDate() + (DB.pattern === "1x6" ? 5 : 2));
    const mmdd = function (d) { return (d.getMonth() + 1) + "/" + String(d.getDate()).padStart(2, "0"); };
    document.getElementById("scheduleSub").textContent =
      DB.medName + " · " + (DB.pattern === "1x6" ? "하루 1알 × 6일" : "하루 2알 × 3일") +
      " (" + mmdd(st) + " ~ " + mmdd(en) + ")";
  } else {
    document.getElementById("scheduleSub").textContent = "약을 아직 등록 안 했어요";
  }
}

// ---------- 약 등록 미리보기 ----------
function dosePlan() {
  const sv = document.getElementById("startDate").value;
  if (!sv) return [];
  const start = new Date(sv + "T00:00:00");
  const t1 = document.getElementById("time1").value || "09:00";
  const t2 = document.getElementById("time2").value || "19:00";
  const plan = [];
  const DOSE_N = [2, 3, 4, 6, 7, 8];  // 약이 들어가는 칸 번호 (펌웨어 DOSE_POS + 1)
  if (DB.pattern === "1x6") {
    for (let i = 0; i < 6; i++) {
      const d = new Date(start); d.setDate(d.getDate() + i);
      plan.push({ n: DOSE_N[i], date: fmtDate(d), time: t1 });
    }
  } else {
    for (let i = 0; i < 3; i++) {
      const d = new Date(start); d.setDate(d.getDate() + i);
      plan.push({ n: DOSE_N[i * 2], date: fmtDate(d), time: t1 });
      plan.push({ n: DOSE_N[i * 2 + 1], date: fmtDate(d), time: t2 });
    }
  }
  return plan;
}
function renderPreview() {
  const el = document.getElementById("previewList");
  el.innerHTML = "";
  dosePlan().forEach(function (p) {
    const kv = document.createElement("div");
    kv.className = "kv";
    const a = document.createElement("span"); a.textContent = p.n + "번 칸";
    const b = document.createElement("b"); b.textContent = p.date + " " + p.time;
    kv.appendChild(a); kv.appendChild(b);
    el.appendChild(kv);
  });
  const rest = document.createElement("div");
  rest.className = "kv";
  const a = document.createElement("span"); a.textContent = "1·5번 칸";
  const b = document.createElement("b"); b.textContent = "빈칸 (비워둠)";
  rest.appendChild(a); rest.appendChild(b);
  el.appendChild(rest);
}
function setPattern(p) {
  DB.pattern = p;
  document.getElementById("pat1").classList.toggle("sel", p === "1x6");
  document.getElementById("pat2").classList.toggle("sel", p === "2x3");
  document.getElementById("time2").style.display = p === "2x3" ? "block" : "none";
  document.getElementById("time2Hint").style.display = p === "2x3" ? "block" : "none";
  renderPreview();
}
document.getElementById("pat1").addEventListener("click", function () { setPattern("1x6"); });
document.getElementById("pat2").addEventListener("click", function () { setPattern("2x3"); });
document.querySelectorAll(".tpl").forEach(function (t) {
  t.addEventListener("click", function () {
    document.querySelectorAll(".tpl").forEach(function (x) { x.classList.remove("sel"); });
    t.classList.add("sel");
    document.getElementById("medName").value = t.dataset.med;
  });
});
["startDate", "time1", "time2"].forEach(function (id) {
  document.getElementById(id).addEventListener("change", renderPreview);
});
document.getElementById("btnSaveMed").addEventListener("click", function () {
  const name = document.getElementById("medName").value.trim();
  const sd = document.getElementById("startDate").value;
  if (!name) { toast("약 이름을 먼저 입력해 주세요"); return; }
  if (!sd) { toast("첫날을 먼저 골라 주세요"); return; }
  const body = "medName=" + encodeURIComponent(name)
    + "&pattern=" + encodeURIComponent(DB.pattern)
    + "&startDate=" + encodeURIComponent(sd)
    + "&time1=" + encodeURIComponent(document.getElementById("time1").value || "09:00")
    + "&time2=" + encodeURIComponent(document.getElementById("time2").value || "19:00");
  post("/api/register", body).then(function (r) { return r.text(); }).then(function (t) {
    if (t !== "ok") { toast(t || "저장 실패"); return; }
    toast("저장했어요");
    refreshStatus();
    showTab("schedule");
  });
});

// ---------- 시연 탭 ----------
function renderDemo() {
  const el = document.getElementById("dmState");
  if (!el) return;
  let txt;
  if (DB.alertSlot) {
    txt = DB.alertSlot + "번 칸 알림 중";
    if (DB.demoLeft === -1) txt += " (칸으로 가는 중)";
    else if (DB.demoLeft > 0) txt += " · " + DB.demoLeft + "초 남음";
  } else if (!DB.demoSession) {
    txt = "시연 시작 전";
  } else if (DB.nextText) {
    txt = "멈춤 · 시간이 됨을 누르면 다음 약(" + DB.nextText + ")으로 가요";
  } else {
    txt = "남은 약이 없어요 (시연 시작을 다시 누르면 처음부터)";
  }
  el.textContent = txt;
  // 시연 중이면 시작 버튼 색과 글자를 바꾼다
  const sb = document.getElementById("btnDmStart");
  if (DB.demoSession) {
    sb.textContent = "시연 진행 중... (다시 누르면 처음부터)";
    sb.style.background = "#f59e0b";
  } else {
    sb.textContent = "시연 시작 (오늘로 약 자동 등록)";
    sb.style.background = "";
  }
}
function demoPost(path, okMsg) {
  return post(path, "").then(function (r) { return r.text(); }).then(function (t) {
    refreshStatus();
    if (t === "ok") toast(okMsg);
    else if (t === "busy") toast("모터가 움직이는 중이에요. 잠시 뒤 다시 눌러 주세요");
    else if (t === "no dose") toast("남은 약이 없어요. 시연 시작을 다시 눌러 주세요");
    else if (t === "slot unknown") toast("칸 위치를 몰라요. 실험 탭에서 1번 빈칸을 맞춰 주세요");
    else if (t === "already alerting") toast("이미 약 칸에 와 있어요. 먹었어요나 안 먹고 넘기기를 눌러 주세요");
    else toast(t);
  });
}
document.getElementById("btnDmStart").addEventListener("click", function () {
  if (DB.demoSession && !confirm("시연을 처음부터 다시 할까요? 지금까지 기록이 지워져요.")) return;
  demoPost("/api/demo/start", "시연을 시작했어요. 시간이 됨을 누르면 첫 약 칸으로 가요");
});
document.getElementById("btnDmTime").addEventListener("click", function () {
  if (!DB.demoSession) { toast("먼저 시연 시작을 눌러 주세요"); return; }
  demoPost("/api/demo", "다음 약 칸으로 한 칸씩 가요. 도착하면 소리가 나요");
});
document.getElementById("btnDmTaken").addEventListener("click", function () {
  const n = DB.alertSlot;
  if (!n) { toast("먼저 시간이 됨을 눌러 주세요"); return; }
  post("/api/taken", "slot=" + (n - 1)).then(function (r) { return r.text(); }).then(function (t) {
    refreshStatus();
    toast(t === "ok" ? "먹음으로 기록했어요. 가장 가까운 빈칸으로 가요" : t);
  });
});
document.getElementById("btnDmMiss").addEventListener("click", function () {
  demoPost("/api/demo/miss", "안먹음으로 기록했어요. 가장 가까운 빈칸으로 가요");
});
document.getElementById("btnDmEnd").addEventListener("click", function () {
  demoPost("/api/demo/end", "시연을 끝냈어요. 이제 시간이 되면 자동으로 알려요");
});
document.getElementById("btnDmStatus").addEventListener("click", function () { showTab("status"); });
document.getElementById("btnDmSched").addEventListener("click", function () { showTab("schedule"); });
document.getElementById("btnDmChat").addEventListener("click", function () { showTab("chat"); });

// ---------- 상태 탭 동작 ----------
document.getElementById("btnDemo").addEventListener("click", function () {
  post("/api/demo", "").then(function (r) { return r.text(); }).then(function (t) {
    refreshStatus();
    if (t === "busy") toast("모터가 움직이는 중이에요. 잠시 뒤 다시 눌러 주세요");
    else if (t === "no dose") toast("약을 먼저 등록해 주세요 (남은 약이 없어요)");
    else if (t === "slot unknown") toast("칸 위치를 몰라요. 실험 탭에서 1번 빈칸을 맞춰 주세요");
    else if (t === "already alerting") toast("이미 알림 중이에요");
    else toast("약 칸으로 돌린 뒤 소리를 내요. " + "30초 안에 먹었어요를 눌러 보세요");
  });
});
document.getElementById("btnTakenAlert").addEventListener("click", function () {
  const n = DB.alertSlot;
  if (!n) return;
  post("/api/taken", "slot=" + (n - 1)).then(function () {
    refreshStatus();
    toast("먹었다고 기록했어요. 가장 가까운 빈칸으로 돌아가요");
  });
});
document.getElementById("btnSnooze").addEventListener("click", function () {
  post("/api/snooze", "").then(function () {
    refreshStatus();
    toast("10분 뒤에 다시 알려드릴게요");
  });
});
function hideNow() {
  post("/api/hide", "").then(function () {
    refreshStatus();
    toast("약이 보이면 가장 가까운 빈칸으로 숨겨요");
  });
}
document.getElementById("btnRotateRest").addEventListener("click", hideNow);
document.getElementById("btnHideNow").addEventListener("click", hideNow);
document.getElementById("btnLateTaken").addEventListener("click", function () {
  const n = DB.currentSlot;
  if (!n) return;
  post("/api/taken", "slot=" + (n - 1)).then(function (r) { return r.text(); }).then(function (t) {
    refreshStatus();
    toast(t === "ok" ? "늦게 먹었다고 기록했어요" : t);
  });
});

// ---------- 실험 탭: 시연용 시간 조절 ----------
function warp(body) {
  post("/api/warp", body).then(function (r) { return r.text(); }).then(function (t) {
    document.getElementById("warpMsg").textContent = t;
    toast(t);
    refreshStatus();
  });
}
document.getElementById("btnWarpReset").addEventListener("click", function () {
  if (!confirm("약 등록을 오늘 날짜로 다시 하고, 기록을 지워요. 진행할까요?")) return;
  warp("mode=reset");
});
document.getElementById("btnWarpNext").addEventListener("click", function () { warp("mode=next"); });
document.getElementById("btnWarp10").addEventListener("click", function () { warp("mode=add&min=10"); });
document.getElementById("btnWarp60").addEventListener("click", function () { warp("mode=add&min=60"); });
document.getElementById("btnWarpReal").addEventListener("click", function () {
  post("/api/warp", "mode=real").then(function () { return sendPhoneTime(); }).then(function () {
    document.getElementById("warpMsg").textContent = "실제 시간으로 돌아갔어요";
    refreshStatus();
  });
});
// 칸 직접 돌리기 (force=1): 약 채우기·점검용
function renderForceGrid() {
  const g = document.getElementById("forceGrid");
  g.innerHTML = "";
  DB.slots.forEach(function (s) {
    const b = document.createElement("button");
    b.className = "btn small" + (s.n === DB.currentSlot ? "" : " gray");
    b.type = "button";
    b.textContent = s.n + "번" + (s.state === "rest" ? " 빈칸" : "");
    b.addEventListener("click", function () {
      post("/api/rotate", "slot=" + (s.n - 1) + "&force=1").then(function (r) { return r.text(); }).then(function (t) {
        refreshStatus();
        toast(t === "busy" ? "모터가 움직이는 중이에요" : (t === "ok" ? s.n + "번 칸으로 돌려요" : t));
      });
    });
    g.appendChild(b);
  });
}

// ---------- 설정 탭 ----------
document.getElementById("vol").addEventListener("input", function (e) {
  document.getElementById("volVal").textContent = e.target.value;
});
document.getElementById("btnSaveSound").addEventListener("click", function () {
  const on = document.getElementById("soundOn").checked ? 1 : 0;
  const v = document.getElementById("vol").value;
  post("/api/sound", "on=" + on + "&volume=" + v).then(function () { toast("소리를 저장했어요"); });
});
document.getElementById("btnTestSound").addEventListener("click", function () {
  post("/api/test-sound", "").then(function (r) { return r.text(); }).then(function (t) {
    toast(t);
    refreshStatus();
  });
});
document.getElementById("btnSync").addEventListener("click", function () {
  post("/api/sync", "").then(function (r) { return r.text(); }).then(function (t) {
    document.getElementById("timeMsg").textContent = t;
    refreshStatus();
    toast("시간을 맞췄어요");
  });
});
document.getElementById("btnManual").addEventListener("click", function () {
  const t = document.getElementById("manualTime").value;
  if (!t) { document.getElementById("timeMsg").textContent = "시간을 먼저 골라 주세요."; return; }
  post("/api/manual-time", "time=" + encodeURIComponent(t)).then(function (r) { return r.text(); }).then(function (m) {
    document.getElementById("timeMsg").textContent = m;
    refreshStatus();
    toast("시간을 맞췄어요");
  });
});
document.getElementById("btnClearWifi").addEventListener("click", function () {
  post("/api/wifi", "ssid=&pass=").then(function () { toast("지웠어요. 약통이 다시 시작해요 (AP만 사용)"); });
});
document.getElementById("btnSaveWifi").addEventListener("click", function () {
  const s = document.getElementById("ssid").value.trim();
  if (!s) { toast("와이파이 이름을 먼저 입력해 주세요"); return; }
  post("/api/wifi", "ssid=" + encodeURIComponent(s) + "&pass=" + encodeURIComponent(document.getElementById("wpass").value))
    .then(function () { toast("저장했어요. 약통이 다시 시작해요"); });
});

// ---------- AI 채팅: DB 기록으로만 답한다 ----------
// 설정에 Gemini API 키가 있으면 폰이 직접 Gemini를 부른다 (키는 폰 localStorage에만, ESP32로 안 감).
// 키가 없거나 인터넷이 안 되면 아래 규칙 기반 답변으로 떨어진다.
// 의료 조언 질문(두 배, 효능 등)은 AI에 보내지 않고 고정 답변으로 막는다.
function replyFor(q) {
  const base = " (" + (DB.today ? DB.today + " " : "") + (DB.now || "") + " 기준)";
  if (/두 배|두배|두 번|두번/.test(q)) return "두 배로 먹지 마세요. 의사나 약사에게 물어보세요.";
  if (/먹어도 돼|끊어|끊어도|효능|효과|부작용|괜찮아/.test(q)) return "그건 기록으로 답할 수 없어요. 약사나 의사에게 물어보세요.";
  const takenToday = DB.slots.filter(function (s) { return s.state === "taken" && s.date === DB.today; });
  const next = DB.slots.find(function (s) { return s.state === "next"; });
  const missed = DB.slots.filter(function (s) { return s.state === "missed"; });
  if (/오늘/.test(q) && /먹었/.test(q)) {
    if (takenToday.length > 0) {
      const s = takenToday[0];
      return "기록에 따르면 오늘(" + DB.today + ") " + s.n + "번 칸 약은 " + (s.takenAt || s.time) + "에 먹었다고 기록됐어요." + base;
    }
    return "기록에 따르면 오늘(" + DB.today + ") 먹었다고 기록된 약이 없어요." + base;
  }
  if (/다음/.test(q)) {
    if (next) return "기록에 따르면 다음 약은 " + next.date + " " + next.time + ", " + next.n + "번 칸 " + DB.medName + " 1알이에요." + base;
    return "기록에 따르면 남은 약이 없어요. 다시 채워 주세요." + base;
  }
  if (/놓쳤|놓친/.test(q)) {
    if (missed.length === 0) return "기록에 따르면 놓친 약이 없어요." + base;
    return "기록에 따르면 " + missed.map(function (s) { return s.date + " " + s.time + " " + s.n + "번 칸"; }).join(", ") + " 약을 놓쳤어요." + base;
  }
  if (/이번|기록|요약/.test(q)) {
    const taken = DB.slots.filter(function (s) { return s.state === "taken"; }).length;
    const total = DB.slots.filter(function (s) { return s.state !== "rest"; }).length;
    return "기록에 따르면 이번 약통은 " + total + "번 중 " + taken + "번 먹었고, " + missed.length + "번 놓쳤어요." + (next ? " 다음은 " + next.date + " " + next.time + ", " + next.n + "번 칸이에요." : "") + base;
  }
  const m = q.match(/(\d)번/);
  if (/돌려/.test(q) && m) {
    const n = parseInt(m[1], 10);
    post("/api/rotate", "slot=" + (n - 1)).then(function () { refreshStatus(); });
    return n + "번 칸으로 돌려 볼게요. 아직 먹을 시간이 아닌 약 칸은 돌리지 않아요.";
  }
  return "기록에 있는 것만 답할 수 있어요. '오늘 약 먹었어?'나 '다음 약 언제야?'처럼 물어봐 주세요.";
}
function addMsg(who, text) {
  const el = document.createElement("div");
  el.className = "msg " + who;
  el.textContent = text; // textContent만 쓴다 (XSS 방지)
  if (who === "ai") {
    const d = new Date();
    const ts = document.createElement("span");
    ts.className = "ts";
    ts.textContent = (d.getMonth() + 1) + "/" + d.getDate() + " " +
      String(d.getHours()).padStart(2, "0") + ":" + String(d.getMinutes()).padStart(2, "0") + " 기준";
    el.appendChild(ts);
  }
  document.getElementById("msgs").appendChild(el);
  el.scrollIntoView({ block: "nearest" });
  return el;
}
// 복용 기록 DB를 AI에게 줄 텍스트로 바꾼다. 이 내용 밖의 답은 금지한다.
function dbContextText() {
  const stateKo = { taken: "먹음", missed: "놓침", next: "다음 약", planned: "예정", rest: "빈칸" };
  const lines = [];
  lines.push("기준 시각: " + (DB.today || "날짜 모름") + " " + (DB.now || ""));
  lines.push("약 이름: " + (DB.medName || "등록 안 됨"));
  lines.push("복용 방식: " + (DB.pattern === "2x3" ? "하루 2알 × 3일" : "하루 1알 × 6일"));
  lines.push("지금 칸: " + (DB.currentSlot || "모름") + "번");
  (DB.slots || []).forEach(function (s) {
    if (s.state === "rest") { lines.push(s.n + "번 칸: 빈칸 (약 없음)"); return; }
    lines.push(s.n + "번 칸: " + (s.date || "날짜 없음") + " " + (s.time || "") +
      ", 상태 " + (stateKo[s.state] || s.state) +
      (s.takenAt ? ", 먹은 시각 " + s.takenAt : ""));
  });
  if (DB.events && DB.events.length) {
    lines.push("최근 기록:");
    DB.events.slice(-10).forEach(function (e) { lines.push("- " + JSON.stringify(e)); });
  }
  return lines.join("\n");
}
let chatHistory = [];
function askGemini(q) {
  const key = localStorage.getItem("geminiKey") || "";
  const model = localStorage.getItem("geminiModel") || "gemini-4-hydrogen";
  const sys = "너는 마음약속 약통의 복용 기록 안내 AI다. 아래 [복용 기록 DB]에 있는 내용으로만 답한다.\n" +
    "규칙:\n" +
    "1. DB에 없는 내용은 모른다고 말한다. 지어내지 않는다.\n" +
    "2. 약 효능, 먹어도 되는지, 용량 변경, 부작용 같은 의료 조언은 절대 하지 않는다. 약사나 의사에게 물어보라고 안내한다.\n" +
    "3. 날짜, 시간, 칸 번호를 DB 그대로 정확히 말한다.\n" +
    "4. 짧고 쉬운 한국어로 답한다.\n" +
    "5. 답 끝에 기준 시각을 말한다.\n\n[복용 기록 DB]\n" + dbContextText();
  const contents = chatHistory.slice(-6).concat([{ role: "user", parts: [{ text: q }] }]);
  // 8초 안에 답이 없으면 끊고 규칙 기반 답변으로 넘어간다 (폰이 데이터로 못 넘어가 멈추는 경우 대비)
  const ctrl = new AbortController();
  const timer = setTimeout(function () { ctrl.abort(); }, 8000);
  return fetch("https://generativelanguage.googleapis.com/v1beta/models/" +
      encodeURIComponent(model) + ":generateContent", {
    method: "POST",
    signal: ctrl.signal,
    headers: { "Content-Type": "application/json", "x-goog-api-key": key },
    body: JSON.stringify({
      systemInstruction: { parts: [{ text: sys }] },
      contents: contents,
      generationConfig: { temperature: 0.2, maxOutputTokens: 500 }
    })
  }).then(function (r) {
    clearTimeout(timer);
    if (!r.ok) throw new Error("gemini " + r.status);
    return r.json();
  }).then(function (d) {
    const parts = d && d.candidates && d.candidates[0] && d.candidates[0].content &&
      d.candidates[0].content.parts;
    const text = parts ? parts.map(function (p) { return p.text || ""; }).join("").trim() : "";
    if (!text) throw new Error("empty");
    return text;
  });
}
// 채팅 직전에 약통에서 최신 기록만 다시 받는다. 5초 자동 갱신은 입력창에 커서가 있으면 건너뛰기 때문에,
// 질문을 쓰는 동안(또는 물리 버튼으로 먹은 직후)에는 DB가 낡을 수 있다. 1.5초 안에 못 받으면 있던 걸로 답한다.
function reloadDB() {
  const load = fetch("/api/status").then(function (r) { return r.json(); }).then(function (d) { DB = d; });
  const limit = new Promise(function (resolve) { setTimeout(resolve, 1500); });
  return Promise.race([load, limit]).catch(function () {});
}
function ask(q) {
  if (!q.trim()) return;
  addMsg("me", q);
  document.getElementById("chatInput").value = "";
  // 의료 조언 질문은 AI에 보내지 않고 고정 답변으로 막는다
  if (/두 배|두배|두 번|두번|먹어도 돼|끊어|끊어도|효능|효과|부작용|괜찮아/.test(q)) {
    setTimeout(function () { addMsg("ai", replyFor(q)); }, 300);
    return;
  }
  reloadDB().then(function () {
    const key = localStorage.getItem("geminiKey") || "";
    if (!key) {
      setTimeout(function () { addMsg("ai", replyFor(q)); }, 300);
      return;
    }
    const pending = addMsg("ai", "기록 확인 중이에요...");
    askGemini(q).then(function (text) {
      pending.firstChild.textContent = text;
      chatHistory.push({ role: "user", parts: [{ text: q }] });
      chatHistory.push({ role: "model", parts: [{ text: text }] });
    }).catch(function () {
      pending.firstChild.textContent = replyFor(q) +
        " (AI 연결이 안 돼서 기록으로만 답했어요. 폰 인터넷과 설정의 API 키를 확인해 주세요.)";
    });
  });
}
// 설정 탭 AI 키: 폰 localStorage에만 저장한다 (ESP32로 보내지 않음)
(function initAiSettings() {
  const k = localStorage.getItem("geminiKey") || "";
  const m = localStorage.getItem("geminiModel") || "gemini-4-hydrogen";
  document.getElementById("geminiKey").value = k;
  document.getElementById("geminiModel").value = m;
  document.getElementById("aiMsg").textContent = k ?
    "키가 저장돼 있어요. 채팅에서 AI가 답해요." :
    "키가 없으면 기록 규칙으로만 답해요.";
})();
document.getElementById("btnSaveAi").addEventListener("click", function () {
  const k = document.getElementById("geminiKey").value.trim();
  const m = document.getElementById("geminiModel").value.trim() || "gemini-4-hydrogen";
  if (k) localStorage.setItem("geminiKey", k); else localStorage.removeItem("geminiKey");
  localStorage.setItem("geminiModel", m);
  document.getElementById("aiMsg").textContent = k ?
    "저장했어요. 채팅에서 AI가 답해요." :
    "키를 지웠어요. 기록 규칙으로만 답해요.";
  toast("AI 설정을 저장했어요");
});
document.getElementById("btnSend").addEventListener("click", function () {
  ask(document.getElementById("chatInput").value);
});
document.getElementById("chatInput").addEventListener("keydown", function (e) {
  if (e.key === "Enter") ask(e.target.value);
});
["오늘 약 먹었어?", "다음 약 언제야?", "놓친 약 있어?", "이 약 두 배로 먹어도 돼?"].forEach(function (q) {
  const b = document.createElement("button");
  b.type = "button"; b.textContent = q;
  b.addEventListener("click", function () { ask(q); });
  document.getElementById("quick").appendChild(b);
});
addMsg("ai", "안녕하세요. 기록에 있는 내용으로만 대답해요. 오늘 약 먹었는지, 다음 약이 언제인지 물어봐 주세요.");

// ---------- 시작 ----------
// 페이지가 열리면 폰 시간을 ESP32에 보내서 시간을 맞춘다 (RTC가 없어서 필요).
// 시연 시계를 쓰는 중이면 약통이 이 값을 무시한다.
function sendPhoneTime() {
  return fetch("/api/time", {
    method: "POST",
    headers: { "Content-Type": "application/x-www-form-urlencoded" },
    body: "epoch=" + Math.floor(Date.now() / 1000)
  }).catch(function () {});
}
sendPhoneTime();
renderDial();
renderSchedule();
renderPreview();
renderForceGrid();
refreshStatus();
setInterval(refreshStatus, 5000);
// 약을 아직 등록 안 했으면 약 등록 탭부터 연다
fetch("/api/status").then(function (r) { return r.json(); }).then(function (d) {
  if (!d.startDate && !new URLSearchParams(location.search).get("shot")) showTab("register");
}).catch(function () {});

// ---------- 실험 탭 ----------
function expRefresh() {
  fetch("/api/exp/status").then(function (r) { return r.json(); }).then(function (d) {
    document.getElementById("expPos").textContent = d.pos + " 걸음";
    document.getElementById("expToGo").textContent = d.running ? (Math.abs(d.toGo) > 100000 ? "계속" : d.toGo + " 걸음") : "0 걸음";
    document.getElementById("expRun").textContent = d.running ? "돌고 있어요" : "멈춤";
    document.getElementById("expSlot").textContent = d.slot > 0 ? d.slot + "번 칸" : "모름 (1번 빈칸에 맞추고 버튼을 눌러 주세요)";
    document.getElementById("expLeft").textContent = d.slotsLeft + "칸";
    document.getElementById("expRev").textContent = d.stepsRev + " 걸음";
    if (!expRevLoaded) {
      document.getElementById("expRevIn").value = d.stepsRev;
      document.getElementById("expSpeedIn").value = Math.round(d.mSpeed);
      document.getElementById("expAccelIn").value = Math.round(d.mAccel);
      expRevLoaded = true;
    }
    document.getElementById("expUp").textContent = d.uptime + "초";
  }).catch(function () {});
}
let expRevLoaded = false;
function expSend(path, body) {
  post(path, body).then(function (r) { return r.text(); }).then(function (t) {
    document.getElementById("toast").classList.toggle("long", t.length > 16);
    toast(t);
    expRefresh();
  }).catch(function () { toast("약통과 연결이 안 돼요"); });
}
document.getElementById("btnExpFwd").addEventListener("click", function () { expSend("/api/exp/run", "dir=1"); });
document.getElementById("btnExpRev").addEventListener("click", function () { expSend("/api/exp/run", "dir=-1"); });
document.getElementById("btnExpStop").addEventListener("click", function () { expSend("/api/exp/stop", ""); });
document.getElementById("btnExpDeg").addEventListener("click", function () {
  expSend("/api/exp/deg", "deg=" + encodeURIComponent(document.getElementById("expDeg").value));
});
document.querySelectorAll(".expPreset").forEach(function (b) {
  b.addEventListener("click", function () { expSend("/api/exp/deg", "deg=" + b.dataset.deg); });
});
document.getElementById("btnExpSound").addEventListener("click", function () { expSend("/api/exp/sound", ""); });
document.getElementById("btnExpRevSave").addEventListener("click", function () {
  expSend("/api/exp/rev", "rev=" + encodeURIComponent(document.getElementById("expRevIn").value));
});
document.getElementById("btnExpSetRest").addEventListener("click", function () { expSend("/api/exp/setrest", ""); });
document.getElementById("btnExpSpeedSave").addEventListener("click", function () {
  expSend("/api/exp/speed", "speed=" + encodeURIComponent(document.getElementById("expSpeedIn").value) +
    "&accel=" + encodeURIComponent(document.getElementById("expAccelIn").value));
});
document.getElementById("btnExpOne").addEventListener("click", function () { expSend("/api/exp/slots", "n=1"); });
document.getElementById("btnExpEight").addEventListener("click", function () { expSend("/api/exp/slots", "n=8"); });
document.getElementById("btnExpSteps").addEventListener("click", function () {
  expSend("/api/exp/steps", "n=" + encodeURIComponent(document.getElementById("expSteps").value));
});
setInterval(function () {
  if (document.getElementById("tab-exp").classList.contains("on")) expRefresh();
}, 1000);
// 스크린샷용: ?shot=status|alert|register|schedule|chat|settings
const shot = new URLSearchParams(location.search).get("shot");
if (shot === "alert") {
  showTab("status");
  post("/api/demo", "").then(function () { refreshStatus(); });
} else if (shot) {
  showTab(shot);
}
</script>
</body>
</html>
)HTML";


// ---------- 웹 API ----------
// 상태 JSON은 문자열 이어붙이기가 아니라 ArduinoJson으로 만든다
// (약 이름에 "가 들어가도 JSON이 안 깨진다).
String statusJson() {
  JsonDocument doc;
  doc["schemaVersion"] = 1;
  doc["now"] = nowStr();
  String today = todayStr();
  doc["today"] = today != "" ? dateShort(today) : "";
  doc["todayLine"] = today != "" ? (dateLong(today) + " · 지금 " + nowStr())
                                 : "시간을 확인하는 중...";
  doc["timeValid"] = timeOK();
  doc["demoClock"] = demoClock;
  doc["demoSession"] = demoSession;
  doc["medName"] = medName;
  doc["pattern"] = pattern;
  doc["startDate"] = startDate;
  doc["time1"] = minutesToStr(time1Min);
  doc["time2"] = minutesToStr(time2Min);
  doc["currentSlot"] = currentSlot + 1;   // 1~8, 모르면 0
  doc["soundOn"] = soundOn;
  doc["volume"] = volumeLevel;
  doc["alertSlot"] = (alertSlot >= 0 && !alertSnoozed) ? (alertSlot + 1) : 0;
  // 시연 알림이면 안먹음 처리까지 남은 초 (칸으로 가는 중이면 -1, 시연이 아니면 0)
  if (demoAlert && alertSlot >= 0) {
    if (motorBusy() || currentSlot != alertSlot) doc["demoLeft"] = -1;
    else doc["demoLeft"] = 0;  // 시연은 자동으로 넘어가지 않는다 (버튼으로만)
  } else {
    doc["demoLeft"] = 0;
  }
  doc["homingFailed"] = homingFailed;
  doc["mp3Checked"] = mp3Checked;
  doc["mp3Error"] = mp3Error;

  time_t nowEp = timeOK() ? time(nullptr) : 0;
  int nextIdx = nextDoseIndex(nowEp);
  if (nextIdx >= 0) {
    doc["nextText"] = String(nextIdx + 1) + "번 칸 · " +
                      dateShort(doses[nextIdx].date) + " " + minutesToStr(doses[nextIdx].minutes);
    doc["nextMed"] = medName + " 1알";
  } else {
    doc["nextText"] = "없음";
    doc["nextMed"] = medName;
  }

  // 오늘 먹었는지
  String takenTxt = "아직 안 먹었어요";
  for (int i = 0; i < SLOT_COUNT; i++) {
    if (!isDosePos(i)) continue;
    if (doses[i].taken && doses[i].date == today) {
      takenTxt = "먹었어요 (" + String(i + 1) + "번 칸, " +
                 minutesToStr(doses[i].takenAt) + ")";
      break;
    }
  }
  doc["todayTakenText"] = takenTxt;

  // 이번 약통
  if (startDate != "") {
    String en = dateAdd(startDate, pattern == "2x3" ? 2 : 5);
    doc["courseText"] = String(pattern == "2x3" ? "하루 2알 × 3일" : "하루 1알 × 6일") +
                        " (" + mmdd(startDate) + " ~ " + mmdd(en) + ")";
  } else {
    doc["courseText"] = "약을 아직 등록 안 했어요";
  }
  int remain = 0;
  for (int i = 0; i < SLOT_COUNT; i++) {
    if (!isDosePos(i)) continue;
    if (!doses[i].taken && doses[i].date != "") remain++;
  }
  doc["remainText"] = String(remain) + "번 남았어요";

  JsonArray slots = doc["slots"].to<JsonArray>();
  for (int i = 0; i < SLOT_COUNT; i++) {
    JsonObject s = slots.add<JsonObject>();
    s["n"] = i + 1;
    if (isDosePos(i)) {
      s["date"] = doses[i].date != "" ? dateShort(doses[i].date) : "";
      s["time"] = minutesToStr(doses[i].minutes);
      s["state"] = slotState(i, nowEp, nextIdx);
      s["takenAt"] = doses[i].takenAt >= 0 ? minutesToStr(doses[i].takenAt) : "";
    } else {
      s["date"] = "";
      s["time"] = "";
      s["state"] = "rest";
      s["takenAt"] = "";
    }
  }

  JsonArray evs = doc["events"].to<JsonArray>();
  for (int i = 0; i < eventCount && i < 6; i++) {
    JsonObject e = evs.add<JsonObject>();
    e["date"] = dateShort(events[i].date);
    e["time"] = minutesToStr(events[i].minutes);
    e["slot"] = events[i].slot;
    e["text"] = events[i].type == 'T' ? "먹었어요" : (events[i].type == 'L' ? "늦게 먹었어요" : "놓쳤어요");
  }

  String out;
  serializeJson(doc, out);
  return out;
}

void handleRoot() {
  // send()는 페이지 전체(약 66KB)를 메모리에 한 번 더 복사한다. 메모리가 모자라면 빈 화면이 된다.
  // send_P()는 복사 없이 플래시에서 바로 보낸다.
  server.send_P(200, "text/html; charset=utf-8", PAGE_HTML);
}

void handleStatus() {
  server.send(200, "application/json", statusJson());
}

void handleRegister() {
  String name = server.arg("medName");
  String pat = server.arg("pattern");
  String sd = server.arg("startDate");
  int t1 = strToMinutes(server.arg("time1"));
  int t2 = strToMinutes(server.arg("time2"));
  if (name.length() == 0 || name.length() > 40) {
    server.send(400, "text/plain", "약 이름을 입력해 주세요");
    return;
  }
  if (pat != "1x6" && pat != "2x3") {
    server.send(400, "text/plain", "패턴이 이상해요");
    return;
  }
  if (!validDateStr(sd)) {
    server.send(400, "text/plain", "첫날이 이상해요");
    return;
  }
  if (t1 < 0) {
    server.send(400, "text/plain", "먹는 시간이 이상해요");
    return;
  }
  if (pat == "2x3") {
    if (t2 < 0) {
      server.send(400, "text/plain", "저녁 시간이 이상해요");
      return;
    }
    if (t1 == t2) {
      server.send(400, "text/plain", "아침·저녁 시간이 같아요");
      return;
    }
  }
  medName = name;
  pattern = pat;
  startDate = sd;
  time1Min = t1;
  time2Min = t2 < 0 ? 19 * 60 : t2;
  applyCourse();
  demoSession = false;  // 실제로 등록하면 시연 모드는 끈다
  saveSettings();
  goHide();  // 지금 칸에 새 약이 채워졌으면 가장 가까운 빈칸으로 숨긴다
  server.send(200, "text/plain", "ok");
}

void handleTaken() {
  int slot = server.arg("slot").toInt();
  if (slot < 0 || slot >= SLOT_COUNT) { server.send(400, "text/plain", "bad slot"); return; }
  // 알림 중인 칸이거나, 놓친 약 칸으로 직접 돌려서 수령구에 와 있을 때만 기록한다
  bool lateOk = isDosePos(slot) && doses[slot].missedLogged && !doses[slot].taken &&
                currentSlot == slot && !motorBusy();
  if (slot != alertSlot && !lateOk) {
    server.send(400, "text/plain", "지금 수령구에 와 있는 칸이 아니에요");
    return;
  }
  if (demoSession && (motorBusy() || currentSlot != slot)) {  // 시연: 약 칸에 도착한 뒤에만
    server.send(200, "text/plain", "약 칸으로 가는 중이에요. 도착하면 눌러 주세요");
    return;
  }
  markTaken(slot);
  server.send(200, "text/plain", "ok");
}

void handleRotate() {
  int slot = server.arg("slot").toInt();
  if (slot < 0 || slot >= SLOT_COUNT) { server.send(400, "text/plain", "bad slot"); return; }
  // 아직 먹을 시간이 안 된 약 칸은 미리 먹는 걸 막기 위해 돌리지 않는다.
  // 약을 채우거나 점검할 때는 실험 탭에서 force=1로 돌린다.
  bool force = server.arg("force") == "1";
  if (!force && isDosePos(slot) && doses[slot].date != "" &&
      !doses[slot].taken && !doses[slot].missedLogged) {
    server.send(403, "text/plain", "아직 먹을 시간이 아닌 칸이에요. 실험 탭에서만 돌릴 수 있어요.");
    return;
  }
  if (currentSlot < 0) { server.send(200, "text/plain", "칸 위치를 몰라요. 1번 빈칸에 맞추고 실험 탭에서 버튼을 눌러 주세요"); return; }
  if (!rotateToSlot(slot)) { server.send(200, "text/plain", "busy"); return; }
  server.send(200, "text/plain", "ok");
}

// 지금 칸에 약이 보이면 가장 가까운 빈칸으로 숨긴다
void handleHide() {
  goHide();
  server.send(200, "text/plain", "ok");
}

// ---------- 시연용 시간 조절 ----------
// 실제로 몇 시간씩 기다릴 수 없으니 ESP32 안 시계를 앞으로 돌린다.
// mode=next: 다음 약 시간으로 / mode=add&min=N: N분 뒤로 / mode=reset: 오늘 날짜로 다시 등록하고 첫 약 1분 전으로
// mode=real: 시연 시계를 끈다 (화면이 폰의 실제 시간을 다시 보낸다)
void setClock(time_t t) {
  struct timeval tv = { .tv_sec = t, .tv_usec = 0 };
  settimeofday(&tv, nullptr);
  timeValid = true;
}

void handleWarp() {
  String mode = server.arg("mode");
  if (mode == "real") {
    demoClock = false;
    server.send(200, "text/plain", "실제 시간으로 돌아가요");
    return;
  }
  if (!timeOK()) { server.send(400, "text/plain", "시간을 먼저 맞춰 주세요"); return; }
  time_t nowEp = time(nullptr);
  if (mode == "add") {
    int m = server.arg("min").toInt();
    if (m < 1 || m > 24 * 60) { server.send(400, "text/plain", "분이 이상해요"); return; }
    setClock(nowEp + (time_t)m * 60);
    demoClock = true;
    // 알림 중이면 10분마다 다시 알림도 바로 보여준다
    if (alertSlot >= 0 && m >= REMIND_EVERY_MIN) {
      lastRemindMs = millis() - (unsigned long)REMIND_EVERY_MIN * 60 * 1000 - 1;
    }
    checkAlerts();
    server.send(200, "text/plain", String(m) + "분 뒤로 옮겼어요: " + nowStr());
    return;
  }
  if (mode == "next") {
    if (alertSlot >= 0) { server.send(200, "text/plain", "지금 알림 중이에요"); return; }
    int next = nextDoseIndex(nowEp);
    if (next < 0) { server.send(200, "text/plain", "남은 약이 없어요"); return; }
    time_t ep = doseEpoch(next);
    if (ep > nowEp) setClock(ep);
    demoClock = true;
    checkAlerts();
    server.send(200, "text/plain", String(next + 1) + "번 칸 약 시간으로 옮겼어요: " + nowStr());
    return;
  }
  if (mode == "reset") {
    if (medName == "") { server.send(400, "text/plain", "약을 먼저 등록해 주세요"); return; }
    String today = todayStr();
    startDate = today;
    applyCourse();
    demoSession = false;  // 시간 조절 시연은 자동 알림을 쓴다
    eventCount = 0;
    // 오늘 첫 약 1분 전으로 시계를 맞춘다
    struct tm t = {0};
    t.tm_year = today.substring(0, 4).toInt() - 1900;
    t.tm_mon = today.substring(5, 7).toInt() - 1;
    t.tm_mday = today.substring(8, 10).toInt();
    t.tm_hour = time1Min / 60;
    t.tm_min = time1Min % 60;
    t.tm_sec = 0;
    t.tm_isdst = -1;
    setClock(mktime(&t) - 60);
    demoClock = true;
    saveSettings();
    goHide();
    server.send(200, "text/plain", "오늘로 다시 등록했어요. 첫 약 1분 전이에요: " + nowStr());
    return;
  }
  server.send(400, "text/plain", "모르는 명령이에요");
}

// ---------- 실험 탭 (모터·소리 시험용) ----------
// 걸음을 직접 보내는 실험(계속 돌리기, 몇 도, N걸음)을 하면 칸 위치를 모르게 된다 (currentSlot = -1).
// 손으로 1번 빈칸에 맞춘 뒤 "지금 1번 빈칸에 맞췄어요"를 누르면 다시 칸 위치를 안다.
void expClearQueue() {
  slotsToGo = 0;
  slotMoving = false;
  targetSlot = -1;
  pendingHide = false;
}

// 걸음을 직접 보낸다 (칸 계산 없음). 칸 위치는 모름으로 바뀐다.
void expMoveRaw(long steps) {
  expClearQueue();
  currentSlot = -1;
  digitalWrite(PIN_ENABLE, LOW);
  stepper.move(steps);
}

// 계속 돌리기: dir=1 앞으로, dir=-1 뒤로. "멈추기"를 누를 때까지 돈다.
void handleExpRun() {
  int dir = server.arg("dir").toInt() < 0 ? -1 : 1;
  expMoveRaw(dir * 1000000L);
  Serial.printf("[EXP] run dir=%d pos=%ld\n", dir, stepper.currentPosition());
  server.send(200, "text/plain", dir > 0 ? "앞으로 계속 돌려요" : "뒤로 계속 돌려요");
}

// 멈추기: 남은 걸음과 남은 칸을 바로 지운다 (감속 없이 즉시 정지). 칸 위치는 모름이 된다.
void handleExpStop() {
  stepper.setCurrentPosition(stepper.currentPosition());
  expClearQueue();
  currentSlot = -1;
  Serial.printf("[EXP] stop pos=%ld\n", stepper.currentPosition());
  server.send(200, "text/plain", "멈췄어요. 손으로 1번 빈칸에 맞추고 '지금 1번 빈칸에 맞췄어요'를 눌러 주세요");
}

// 몇 도 돌리기: deg는 -720 ~ 720. "한 바퀴 걸음 수" 기준으로 걸음을 계산한다.
void handleExpDeg() {
  if (motorBusy()) { server.send(200, "text/plain", "모터가 도는 중이에요. 먼저 멈춰 주세요"); return; }
  int deg = server.arg("deg").toInt();
  if (deg < -720 || deg > 720) { server.send(400, "text/plain", "-720 ~ 720도만 돼요"); return; }
  long steps = lround((double)deg * stepsRev / 360.0);
  if (steps == 0) { server.send(200, "text/plain", "0걸음이라 안 돌아요"); return; }
  expMoveRaw(steps);
  Serial.printf("[EXP] deg=%d steps=%ld pos=%ld\n", deg, steps, stepper.currentPosition());
  String msg = String(deg) + "도 = " + String(steps) + "걸음 돌려요 (한 바퀴 " + String(stepsRev) + "걸음 기준)";
  server.send(200, "text/plain", msg);
}

// N걸음 돌리기: n은 -2000 ~ 2000
void handleExpSteps() {
  if (motorBusy()) { server.send(200, "text/plain", "모터가 도는 중이에요. 먼저 멈춰 주세요"); return; }
  long n = server.arg("n").toInt();
  if (n < -2000 || n > 2000) { server.send(400, "text/plain", "-2000 ~ 2000걸음만 돼요"); return; }
  if (n == 0) { server.send(200, "text/plain", "0걸음이라 안 돌아요"); return; }
  expMoveRaw(n);
  Serial.printf("[EXP] steps=%ld pos=%ld\n", n, stepper.currentPosition());
  server.send(200, "text/plain", String(n) + "걸음 돌려요");
}

// 한 칸씩 n번 돌리기 (n = 1~8). 보정할 때 8번 = 한 바퀴.
// 칸 위치를 알면 칸 번호도 같이 올라가고, 모르면 1번 칸에서 출발한 셈 치고 걸음만 나눠 간다.
void handleExpSlots() {
  if (motorBusy()) { server.send(200, "text/plain", "모터가 도는 중이에요. 먼저 멈춰 주세요"); return; }
  int n = server.arg("n").toInt();
  if (n < 1 || n > SLOT_COUNT) { server.send(400, "text/plain", "1 ~ 8칸만 돼요"); return; }
  expClearQueue();
  trackSlot = currentSlot >= 0;
  moveFromSlot = trackSlot ? currentSlot : 0;
  targetSlot = trackSlot ? (currentSlot + n) % SLOT_COUNT : -1;
  slotsToGo = n;
  startOneSlot();
  Serial.printf("[EXP] slots=%d stepsRev=%d from=%d\n", n, stepsRev, moveFromSlot + 1);
  server.send(200, "text/plain", "한 칸씩 " + String(n) + "번 돌려요 (한 바퀴 " + String(stepsRev) + "걸음 기준)");
}

// 한 바퀴 걸음 수 저장 (8 ~ 2000). 기기에 저장돼서 다시 켜도 유지된다.
void handleExpRev() {
  if (motorBusy()) { server.send(200, "text/plain", "모터가 도는 중이에요. 먼저 멈춰 주세요"); return; }
  int r = server.arg("rev").toInt();
  if (r < 8 || r > 2000) { server.send(400, "text/plain", "8 ~ 2000 사이로 넣어 주세요"); return; }
  stepsRev = r;
  saveSettings();
  String parts;
  for (int i = 0; i < SLOT_COUNT; i++) {
    if (i) parts += ",";
    parts += String(slotSteps(i));
  }
  Serial.printf("[EXP] stepsRev=%d (%s)\n", stepsRev, parts.c_str());
  server.send(200, "text/plain", "저장했어요: 한 바퀴 " + String(stepsRev) + "걸음 (칸별 " + parts + ")");
}

// 회전 속도 저장: speed(걸음/초) 1~1000, accel(걸음/초²) 1~5000. 기기에 저장돼서 다시 켜도 유지된다.
void handleExpSpeed() {
  if (motorBusy()) { server.send(200, "text/plain", "모터가 도는 중이에요. 먼저 멈춰 주세요"); return; }
  float sp = server.arg("speed").toFloat();
  float ac = server.arg("accel").toFloat();
  if (sp < 1 || sp > 1000) { server.send(400, "text/plain", "속도는 1 ~ 1000 사이로 넣어 주세요"); return; }
  if (ac < 1 || ac > 5000) { server.send(400, "text/plain", "가속은 1 ~ 5000 사이로 넣어 주세요"); return; }
  motorSpeed = sp;
  motorAccel = ac;
  stepper.setMaxSpeed(motorSpeed);
  stepper.setAcceleration(motorAccel);
  saveSettings();
  Serial.printf("[EXP] speed=%.1f accel=%.1f\n", motorSpeed, motorAccel);
  server.send(200, "text/plain", "저장했어요: 속도 " + String(motorSpeed, 0) + ", 가속 " + String(motorAccel, 0));
}

// 손으로 1번 빈칸에 맞춘 뒤 누른다: 지금 위치를 1번 칸으로 정한다
void handleExpSetRest() {
  if (motorBusy()) { server.send(200, "text/plain", "모터가 도는 중이에요. 먼저 멈춰 주세요"); return; }
  expClearQueue();
  currentSlot = EMPTY_A;
  Serial.println("[EXP] set home: slot 1");
  server.send(200, "text/plain", "지금 위치를 1번 빈칸으로 정했어요");
}

// 음성 내기: 설정의 "소리 켜기"와 상관없이 IO_2 신호를 한 번 보낸다
void handleExpSound() {
  bool was = soundOn;
  soundOn = true;
  playReminder();
  soundOn = was;
  Serial.println("[EXP] sound pulse");
  server.send(200, "text/plain", "재생 신호를 보냈어요. 소리가 났는지 들어 주세요");
}

// 실험 탭 상태: ESP32가 지금까지 보낸 걸음 위치 등
void handleExpStatus() {
  JsonDocument doc;
  doc["pos"] = stepper.currentPosition();
  doc["target"] = stepper.targetPosition();
  doc["toGo"] = stepper.distanceToGo();
  doc["running"] = motorBusy();
  doc["speed"] = stepper.speed();
  doc["slot"] = currentSlot + 1;  // 0 = 모름
  doc["stepsRev"] = stepsRev;
  doc["mSpeed"] = motorSpeed;
  doc["mAccel"] = motorAccel;
  doc["slotsLeft"] = slotsToGo + (slotMoving ? 1 : 0);
  doc["uptime"] = millis() / 1000;
  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleSnooze() {
  if (alertSlot >= 0) {
    alertSnoozed = true;
    lastRemindMs = millis();  // 지금부터 10분 뒤에 다시 알림
  }
  server.send(200, "text/plain", "ok");
}

void handleSound() {
  soundOn = server.arg("on") == "1";
  volumeLevel = server.arg("volume").toInt();
  if (volumeLevel < 0) volumeLevel = 0;
  if (volumeLevel > 30) volumeLevel = 30;
  saveSettings();
  server.send(200, "text/plain", "ok");
}

void handleTestSound() {
  bool ok = playReminder();
  server.send(200, "text/plain",
              ok ? "재생 신호를 보냈어요. 소리가 났는지 직접 들어 주세요."
                 : "소리가 꺼져 있어요. 소리 켜기를 먼저 켜 주세요.");
}

void handleSync() {
  configTime(KST_OFFSET, 0, "pool.ntp.org", "time.google.com");
  struct tm t;
  bool ok = false;
  unsigned long start = millis();
  while (millis() - start < 5000) {  // NTP 응답은 2~5초 걸릴 수 있다
    stepper.run();  // 기다리는 동안 모터도 돌린다
    if (getLocalTime(&t, 0)) { ok = true; break; }
    delay(100);
  }
  if (ok) {
    timeValid = true;
    server.send(200, "text/plain", "시간을 맞췄어요: " + nowStr());
  } else {
    server.send(200, "text/plain", "시간을 못 받았어요. 와이파이를 확인해 주세요.");
  }
}

void handleManualTime() {
  String t = server.arg("time");
  int m = strToMinutes(t);
  if (m < 0) { server.send(400, "text/plain", "시간 형식이 이상해요"); return; }
  struct tm tmv = {0};
  if (!getLocalTime(&tmv, 0)) {
    // 시간을 아직 한 번도 못 받았으면 날짜를 모른다. 등록된 약 첫날을 날짜로 쓴다.
    String d = startDate != "" ? startDate : "2026-12-10";
    tmv.tm_year = d.substring(0, 4).toInt() - 1900;
    tmv.tm_mon = d.substring(5, 7).toInt() - 1;
    tmv.tm_mday = d.substring(8, 10).toInt();
  }
  tmv.tm_hour = m / 60;
  tmv.tm_min = m % 60;
  tmv.tm_sec = 0;
  time_t tt = mktime(&tmv);
  struct timeval tv = { .tv_sec = tt, .tv_usec = 0 };
  settimeofday(&tv, nullptr);
  timeValid = true;
  server.send(200, "text/plain", "시간을 " + t + "(으)로 맞췄어요");
}

void handleTime() {
  // 폰이 페이지 열 때 Date.now()/1000(epoch 초)를 보낸다.
  // RTC가 없어서 이게 주 시간 맞춤 수단이다.
  long epoch = server.arg("epoch").toInt();
  if (epoch < 1700000000L || epoch > 2000000000L) {
    server.send(400, "text/plain", "epoch 이상함");
    return;
  }
  if (demoClock) {  // 시연 시계를 쓰는 중이면 폰 시간으로 덮어쓰지 않는다
    server.send(200, "text/plain", "demo");
    return;
  }
  struct timeval tv = { .tv_sec = (time_t)epoch, .tv_usec = 0 };
  settimeofday(&tv, nullptr);
  timeValid = true;
  server.send(200, "text/plain", "ok");
}

void handleWifi() {
  String ssid = server.arg("ssid");
  String pass = server.arg("pass");
  prefs.begin("mindpromise", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();
  server.send(200, "text/plain", "ok");
  delay(500);
  ESP.restart();
}

// 시연 알림 시작: 다음 약 칸으로 돌리고, 도착하면 소리. 결과 코드를 돌려준다.
String startDemoAlert() {
  if (alertSlot >= 0) return "already alerting";
  // 모터가 도는 중에 시작하면 회전 명령이 무시돼 소리만 나므로, 끝난 뒤 다시 하게 한다
  if (motorBusy()) return "busy";
  if (currentSlot < 0) return "slot unknown";
  time_t nowEp = timeOK() ? time(nullptr) : 0;
  int next = nextDoseIndex(nowEp);
  if (next < 0) return "no dose";  // 기록(먹음/안먹음)을 남기려면 등록된 약이 있어야 한다
  rotateToSlot(next);
  alertSlot = next;
  demoAlert = true;  // checkAlerts가 이 알림을 끄지 않는다
  demoAlertMs = millis();
  alertSnoozed = false;
  lastRemindMs = millis();
  pendingSound = true;  // 칸에 도착한 뒤 loop()에서 소리를 낸다
  Serial.printf("Demo alert: slot %d\n", next + 1);
  return "ok";
}

void handleDemo() {
  server.send(200, "text/plain", startDemoAlert());
}

// ---------- 시연 탭 ----------
// 시연 시작: 오늘 날짜로 약 6회를 자동 등록만 한다 (지금 시각 1분 뒤부터 10분 간격). 모터는 안 움직인다.
// 시연은 사람이 버튼을 누를 때만 진행한다 (자동으로 다음 칸으로 넘어가지 않는다):
//   시간이 됨 → 다음 약 칸으로 (한 칸씩) + 소리
//   먹었어요 / 안 먹고 넘기기 → 기록하고 가장 가까운 빈칸으로 (한 칸씩) 가서 멈춘다
// 시연 중에는 시간이 돼도 자동 알림을 하지 않는다.
void handleDemoStart() {
  if (!timeOK()) { server.send(400, "text/plain", "시간을 몰라요. 페이지를 새로고침해 주세요"); return; }
  if (medName == "") medName = "시연용 약";
  String today = todayStr();
  startDate = today;
  applyCourse();  // 기록·알림 초기화
  eventCount = 0;
  int base = nowMinutes() + 1;
  if (base + 10 * (DOSE_COUNT - 1) > 23 * 60 + 59) base = 23 * 60 + 59 - 10 * (DOSE_COUNT - 1);
  for (int k = 0; k < DOSE_COUNT; k++) {
    int p = DOSE_POS[k];
    doses[p].date = today;
    doses[p].minutes = base + 10 * k;
  }
  demoSession = true;
  demoClock = false;
  saveSettings();
  Serial.println("Demo start: 6 doses registered for today (no move)");
  server.send(200, "text/plain", "ok");
}

// 시연: 알림 중인 칸을 안먹음으로 기록하고 가장 가까운 빈칸으로 가서 멈춘다
void handleDemoMiss() {
  if (alertSlot < 0) { server.send(200, "text/plain", "먼저 시간이 됨을 눌러 주세요"); return; }
  if (motorBusy() || currentSlot != alertSlot) { server.send(200, "text/plain", "busy"); return; }
  markMissedAndHide();
  server.send(200, "text/plain", "ok");
}

// 시연 끝내기: 시간이 되면 자동으로 알리는 원래 동작으로 돌아간다
void handleDemoEnd() {
  demoSession = false;
  demoClock = false;
  saveSettings();
  server.send(200, "text/plain", "ok");
}

// ---------- 시작 ----------
void setup() {
  Serial.begin(115200);
  Serial.println("MindPromise start");

  // 시간대만 먼저 설정한다 (NTP는 와이파이가 붙으면 백그라운드로 받는다)
  configTime(KST_OFFSET, 0, "pool.ntp.org", "time.google.com");

  pinMode(PIN_ENABLE, OUTPUT);
  // 2026-12-12 변경: 쉬는 동안에는 드라이버를 끈다 (EN HIGH). 켜 두면 STEP/DIR 선 잡음으로
  // 모터가 혼자 도는 현상이 있었다. 돌릴 때만 LOW로 켠다. 대신 멈춰 있을 때 손으로 밀면 돌아간다.
  digitalWrite(PIN_ENABLE, HIGH);
  pinMode(PIN_MP3_IO, INPUT);  // 평소엔 손 뗀 상태
  pinMode(PIN_BTN_OK, INPUT_PULLUP);
  pinMode(PIN_BTN_SNOOZE, INPUT_PULLUP);

  stepper.setPinsInverted(DIR_INVERT, false, false);  // 회전 방향이 반대면 DIR_INVERT만 바꾼다
  stepper.setCurrentPosition(0);

  // MP3 모듈은 IO_2 버튼 방식이라 초기화할 것이 없다 (시리얼 통신 안 씀)
  loadSettings();
  // 회전 속도·가속은 실험 탭에서 바꿔 저장한 값을 쓴다 (없으면 MOTOR_MAX_SPEED / MOTOR_ACCEL)
  stepper.setMaxSpeed(motorSpeed);
  stepper.setAcceleration(motorAccel);

  // 와이파이: AP는 항상 켠다. 저장된 집 와이파이가 있으면 5초까지만 붙어본다.
  // 안 되면 STA를 끊어서 AP가 흔들리지 않게 한다. 전시장 기본은 AP만.
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_NAME, AP_PASS);
  prefs.begin("mindpromise", true);
  String ssid = prefs.getString("ssid", "");
  String pass = prefs.getString("pass", "");
  prefs.end();
  if (ssid.length() > 0) {
    WiFi.begin(ssid.c_str(), pass.c_str());
    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 5000) delay(200);
    if (WiFi.status() == WL_CONNECTED) {
      Serial.print("WiFi connected: ");
      Serial.println(WiFi.localIP());
      struct tm nt;
      unsigned long nt0 = millis();
      while (millis() - nt0 < 3000) {
        if (getLocalTime(&nt, 0)) { timeValid = true; break; }
        delay(100);
      }
    } else {
      WiFi.disconnect();  // STA 시도 중단 — AP 채널이 흔들리지 않게
      Serial.println("WiFi connect failed, AP only");
    }
  }
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  // 웹 서버
  server.on("/", handleRoot);
  server.on("/api/status", handleStatus);
  server.on("/api/register", HTTP_POST, handleRegister);
  server.on("/api/taken", HTTP_POST, handleTaken);
  server.on("/api/rotate", HTTP_POST, handleRotate);
  server.on("/api/snooze", HTTP_POST, handleSnooze);
  server.on("/api/sound", HTTP_POST, handleSound);
  server.on("/api/test-sound", HTTP_POST, handleTestSound);
  server.on("/api/sync", HTTP_POST, handleSync);
  server.on("/api/manual-time", HTTP_POST, handleManualTime);
  server.on("/api/time", HTTP_POST, handleTime);
  server.on("/api/wifi", HTTP_POST, handleWifi);
  server.on("/api/demo", HTTP_POST, handleDemo);
  server.on("/api/demo/start", HTTP_POST, handleDemoStart);
  server.on("/api/demo/miss", HTTP_POST, handleDemoMiss);
  server.on("/api/demo/end", HTTP_POST, handleDemoEnd);
  server.on("/api/hide", HTTP_POST, handleHide);
  server.on("/api/warp", HTTP_POST, handleWarp);
  server.on("/api/exp/run", HTTP_POST, handleExpRun);
  server.on("/api/exp/stop", HTTP_POST, handleExpStop);
  server.on("/api/exp/deg", HTTP_POST, handleExpDeg);
  server.on("/api/exp/sound", HTTP_POST, handleExpSound);
  server.on("/api/exp/steps", HTTP_POST, handleExpSteps);
  server.on("/api/exp/slots", HTTP_POST, handleExpSlots);
  server.on("/api/exp/rev", HTTP_POST, handleExpRev);
  server.on("/api/exp/setrest", HTTP_POST, handleExpSetRest);
  server.on("/api/exp/speed", HTTP_POST, handleExpSpeed);
  server.on("/api/exp/status", handleExpStatus);
  server.begin();
  Serial.println("Web server started");

  // 원점 스위치 없음: 손으로 1번 빈칸을 수령구에 맞춰 놓고 켰다고 가정한다
  assumeRestPosition();
  // ENABLE은 돌릴 때만 LOW. 멈춰 있으면 loop()에서 HIGH(끔)로 돌린다.
  Serial.println("Ready");
}

// ---------- 반복 ----------
void loop() {
  server.handleClient();
  stepper.run();

  // 한 칸 이동이 끝났으면 칸 번호를 하나 올리고, 더 갈 칸이 있으면 잠깐 쉬었다가 다음 한 칸
  if (slotMoving && !stepper.isRunning()) {
    slotMoving = false;
    moveFromSlot = (moveFromSlot + 1) % SLOT_COUNT;
    if (trackSlot) currentSlot = moveFromSlot;
    slotMoveEndMs = millis();
  }
  if (!slotMoving && slotsToGo > 0 && millis() - slotMoveEndMs >= SLOT_PAUSE_MS) {
    startOneSlot();
  }

  // 걸음을 보내고 있지 않으면 A4988을 끈다 (EN HIGH). 잡음이 들어와도 모터가 혼자 돌지 않게.
  // 칸 사이 쉬는 시간에도 끈다 (손으로 한 칸씩 4초 간격으로 눌렀을 때 정확했던 방식과 같게).
  // 회전 명령은 EN을 LOW로 켠 뒤 걸음을 예약하므로, 실제로 도는 동안에만 켜져 있다.
  if (!stepper.isRunning()) digitalWrite(PIN_ENABLE, HIGH);

  // 목표 칸까지 다 왔으면 도착 처리
  if (!motorBusy() && targetSlot >= 0) {
    currentSlot = targetSlot;
    targetSlot = -1;
    // 알림 칸에 도착했으면 이제 소리를 낸다 (모터가 완전히 선 뒤에 소리: 전원 부담 분산)
    if (pendingSound) {
      pendingSound = false;
      if (alertSlot >= 0 && currentSlot == alertSlot) {
        playReminder();
        lastRemindMs = millis();
        if (demoAlert) demoAlertMs = millis();  // 시연 30초는 칸에 도착한 뒤부터 센다
      }
    }
    // 회전 중이라 빈칸으로 못 숨겼으면 지금 숨긴다
    if (pendingHide) {
      pendingHide = false;
      goHide();
    }
  }

  // 5초마다 알림/놓침 확인
  static unsigned long lastCheck = 0;
  if (millis() - lastCheck > 5000) {
    lastCheck = millis();
    checkAlerts();
  }

  // 물리 버튼: 먹었어요 확인 (알림 중인 칸) — delay 없이 millis 디바운스
  // 2026-12-13: 택트 스위치가 연결돼 있지 않아서 읽지 않는다 (USE_HW_BUTTONS 0). 연결하면 1로.
  static unsigned long lastOkMs = 0;
  if (USE_HW_BUTTONS && digitalRead(PIN_BTN_OK) == LOW && millis() - lastOkMs > 300) {
    lastOkMs = millis();
    if (alertSlot >= 0) markTaken(alertSlot);
  }

  // 물리 버튼: 10분 뒤 다시 알림
  static unsigned long lastSnzMs = 0;
  if (USE_HW_BUTTONS && digitalRead(PIN_BTN_SNOOZE) == LOW && millis() - lastSnzMs > 300) {
    lastSnzMs = millis();
    if (alertSlot >= 0) {
      alertSnoozed = true;
      lastRemindMs = millis();
    }
  }
}
