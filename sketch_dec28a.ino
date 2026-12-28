#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <LiquidCrystal_I2C.h>  // [LCD 추가]

Adafruit_VL53L0X lox = Adafruit_VL53L0X();
LiquidCrystal_I2C lcd(0x27, 16, 2);  // [LCD 추가] 주소가 0x3F면 수정

int Linesensor = A1;
int A_IA = 5;
int A_IB = 6;
int led = 10;

// ================== 거리 기준 (시리얼 모니터로 직접 재서 넣으세요) ==================
const int BELT_MM        = 80;   // 빈 벨트까지 거리
const int NORMAL_MM      = 40;   // 정상 상자 윗면까지 거리 (정상 상자를 센서 밑에 두고 잰 값)
const int TOL_MM         = 5;    // 허용 오차: NORMAL_MM ± 5mm 안이면 정상
const int PRESENT_MARGIN = 15;   // 빈 벨트보다 15mm 이상 가까우면 '상자 있음'

const unsigned long CENTER_MS           = 400;  // 상자 앞부분 감지 후, 상자 가운데가 센서 밑에 올 때까지 더 가는 시간
const unsigned long LOW_OBJ_PAUSE_MS    = 5000; // 눌린 상자 감지 시 5초 정지
const unsigned long LED_BLINK_MS        = 250;  // LED 깜빡임 간격
const unsigned long REVERSE_DURATION_MS = 6000; // 라인트레이서 검은색 아닐 때 역회전 (5초 → 6초)

bool boxChecked = false;   // 지금 센서 밑에 있는 상자를 이미 검사했는지
int  seenCnt = 0;          // '상자 있음' 연속 횟수
int  goneCnt = 0;          // '상자 없음' 연속 횟수
unsigned long lastPrint = 0;

// ================== LCD 표시 기능만 추가 (기존 동작에는 영향 없음) ==================
enum LcdScreen : uint8_t {
  LCD_BOOT, LCD_READY, LCD_SENSOR_ERROR, LCD_INSPECT,
  LCD_DENT, LCD_REMOVED, LCD_HIGH, LCD_PASS,
  LCD_LINE_BLACK, LCD_LINE_OTHER
};
uint8_t shownLcdScreen = 255;
unsigned long lcdScreenShownAt = 0;

void showLcd(LcdScreen screen) {
  // 검사 결과(PASS, HIGH, REMOVED)를 최소 1.5초 표시.
  // LCD 화면만 유지하며 모터 동작, 센서 판정, 기존 delay는 변경하지 않음.
  if ((screen == LCD_LINE_BLACK || screen == LCD_LINE_OTHER) &&
      (shownLcdScreen == LCD_PASS || shownLcdScreen == LCD_HIGH ||
       shownLcdScreen == LCD_REMOVED) &&
      millis() - lcdScreenShownAt < 1500UL) return;

  if (shownLcdScreen == screen) return; // 같은 화면 반복 초기화 방지
  shownLcdScreen = screen;
  lcdScreenShownAt = millis();
  lcd.clear();
  switch (screen) {
    case LCD_BOOT:
      lcd.print(F("SMART CONVEYOR"));
      lcd.setCursor(0, 1); lcd.print(F("INITIALIZING"));
      break;
    case LCD_READY:
      lcd.print(F("SYSTEM READY"));
      lcd.setCursor(0, 1); lcd.print(F("LINE + LASER"));
      break;
    case LCD_SENSOR_ERROR:
      lcd.print(F("LASER ERROR"));
      lcd.setCursor(0, 1); lcd.print(F("CHECK SENSOR"));
      break;
    case LCD_INSPECT:
      lcd.print(F("BOX DETECTED"));
      lcd.setCursor(0, 1); lcd.print(F("INSPECTING..."));
      break;
    case LCD_DENT:
      lcd.print(F("DENT SUSPECTED"));
      lcd.setCursor(0, 1); lcd.print(F("REMOVE THE BOX"));
      break;
    case LCD_REMOVED:
      lcd.print(F("BOX REMOVED"));
      lcd.setCursor(0, 1); lcd.print(F("MOVING FORWARD"));
      break;
    case LCD_HIGH:
      lcd.print(F("HEIGHT ABOVE REF"));
      lcd.setCursor(0, 1); lcd.print(F("PASS / FORWARD"));
      break;
    case LCD_PASS:
      lcd.print(F("QUALITY PASS"));
      lcd.setCursor(0, 1); lcd.print(F("MOVING FORWARD"));
      break;
    case LCD_LINE_BLACK:
      lcd.print(F("LINE: BLACK"));
      lcd.setCursor(0, 1); lcd.print(F("FORWARD"));
      break;
    case LCD_LINE_OTHER:
      lcd.print(F("LINE: NON-BLACK"));
      lcd.setCursor(0, 1); lcd.print(F("REVERSE 6 SEC"));
      break;
  }
}
// ======================================================================

void motorForward() {
  digitalWrite(A_IB, LOW);
  analogWrite(A_IA, 220);
}

void motorReverse() {
  digitalWrite(A_IA, LOW);
  analogWrite(A_IB, 220);
}

void motorStop() {
  digitalWrite(A_IA, LOW);
  digitalWrite(A_IB, LOW);
}

int readDistanceMm() {
  VL53L0X_RangingMeasurementData_t measure;
  lox.rangingTest(&measure, false);
  if (measure.RangeStatus == 4) return 9999;
  return measure.RangeMilliMeter;
}

// 7번 재서 중앙값 (튀는 값 무시)
int medianDistanceMm() {
  int v[7];
  for (int i = 0; i < 7; i++) v[i] = readDistanceMm();
  for (int i = 1; i < 7; i++) { int k = v[i]; int j = i - 1; while (j >= 0 && v[j] > k) { v[j + 1] = v[j]; j--; } v[j + 1] = k; }
  return v[3];
}

bool boxPresent(int d) {
  return d < BELT_MM - PRESENT_MARGIN;
}

// 눌린 상자: 5초 정지 + LED 깜빡임, 그 뒤에도 상자가 있으면 치울 때까지 계속 정지
void handleLowObjectPause() {
  motorStop();
  showLcd(LCD_DENT);  // [LCD 추가] 눌림 의심 / 회수 안내
  unsigned long startTime = millis();
  unsigned long lastBlink = millis();
  bool ledState = false;

  while (true) {
    if (millis() - lastBlink >= LED_BLINK_MS) {
      lastBlink = millis();
      ledState = !ledState;
      digitalWrite(led, ledState ? HIGH : LOW);
    }
    if (millis() - startTime >= LOW_OBJ_PAUSE_MS) {
      if (!boxPresent(readDistanceMm())) break;   // 상자를 치웠으면 재가동
      if (millis() - startTime < LOW_OBJ_PAUSE_MS + 100)
        Serial.println(F("5초 지남: 눌린 상자가 아직 있어서 계속 멈춤 (치우면 다시 작동)"));
    }
    delay(10);
  }
  digitalWrite(led, LOW);
  Serial.println(F("상자가 치워져서 다시 작동"));
  showLcd(LCD_REMOVED);  // [LCD 추가]
  boxChecked = false;
  seenCnt = goneCnt = 0;
  motorForward();
}

// 상자가 센서 밑에 들어오면: 가운데까지 더 가서 멈추고 → 7번 재서 → 판정
void inspectBox() {
  showLcd(LCD_INSPECT);  // [LCD 추가]
  motorForward();
  delay(CENTER_MS);
  motorStop();
  delay(200);                       // 흔들림 가라앉기

  int d = medianDistanceMm();
  Serial.print(F("[검사] 상자 윗면 거리(중앙값): "));
  Serial.print(d);
  Serial.print(F("mm / 정상 범위 "));
  Serial.print(NORMAL_MM - TOL_MM);
  Serial.print(F("~"));
  Serial.print(NORMAL_MM + TOL_MM);
  Serial.println(F("mm"));

  if (d > NORMAL_MM + TOL_MM) {     // 윗면이 정상보다 멀다 = 눌림
    Serial.println(F("→ 눌린 상자! 5초 정지 + LED 깜빡임"));
    handleLowObjectPause();
  } else if (d < NORMAL_MM - TOL_MM) {
    Serial.println(F("→ 정상보다 높은 물체 (통과)"));
    showLcd(LCD_HIGH);  // [LCD 추가]
    motorForward();
  } else {
    Serial.println(F("→ 정상 상자 (통과)"));
    showLcd(LCD_PASS);  // [LCD 추가]
    motorForward();
  }
}

void setup() {
  Serial.begin(9600);
  pinMode(A_IA, OUTPUT);
  pinMode(A_IB, OUTPUT);
  pinMode(led, OUTPUT);
  digitalWrite(led, LOW);
  motorStop();
  Wire.begin();
  lcd.init();       // [LCD 추가]
  lcd.backlight();  // [LCD 추가]
  showLcd(LCD_BOOT);

  if (!lox.begin()) {
    Serial.println(F("VL53L0X 초기화 실패: SDA(A4), SCL(A5) 연결을 확인하세요."));
    showLcd(LCD_SENSOR_ERROR);  // [LCD 추가]
    while (1) {
      digitalWrite(led, !digitalRead(led));
      delay(300);
    }
  }
  Serial.println(F("시작! 처음엔 아래 숫자를 보고 BELT_MM, NORMAL_MM을 맞추세요."));
  showLcd(LCD_READY);  // [LCD 추가]
}

void loop() {
  int value = analogRead(Linesensor);
  int distance = readDistanceMm();

  // 0.5초마다만 출력 (매번 출력하면 루프가 느려져서 상자를 놓쳐요)
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.print(F("라인센서값:"));
    Serial.print(value);
    Serial.print(F(", 거리(mm):"));
    Serial.println(distance);
  }

  // 1. 레이저 센서: 상자가 들어오면 한 번만 검사
  if (boxPresent(distance)) {
    goneCnt = 0;
    if (!boxChecked && ++seenCnt >= 2) {   // 2번 연속 보여야 진짜 상자
      seenCnt = 0;
      boxChecked = true;
      inspectBox();
      return;
    }
  } else {
    seenCnt = 0;
    if (++goneCnt >= 3) boxChecked = false; // 3번 연속 안 보이면 상자가 지나간 것 → 다음 상자 검사 준비
  }

  // 2. 라인트레이서 동작 (검은색 아닐 때 6초 역회전)
  if (value > 200) {
    motorForward();
    showLcd(LCD_LINE_BLACK);  // [LCD 추가]
  } else {
    motorReverse();
    showLcd(LCD_LINE_OTHER);  // [LCD 추가]
    delay(REVERSE_DURATION_MS);
    motorForward();
  }

  digitalWrite(led, LOW);
}
