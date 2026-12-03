/*
 * ==============================================================================
 * المشروع: إنفرتر ثلاثي الأوجه صناعي (3-Phase VFD Inverter - 1500W / 4.5KW Max)
 * تصميم وتنفيذ: م. Controlmechanics
 * المتحكم: Arduino Mega 2560
 * قناة اليوتيوب: http://youtube.com
 * رابط الشرح العملي: https://youtu.be
 * ==============================================================================
 */

#include <avr/io.h>
#include <avr/interrupt.h>
#include <math.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 20, 4);

const uint8_t PIN_POT      = A0; // مقاومة متغيرة للتحكم في السرعة (5Hz - 50Hz)
const uint8_t PIN_BRAKE    = 30; // مخرج الفرامل (HIGH = مقفولة)
const uint8_t PIN_BTN_FWD  = 31; // زرار تشغيل للأمام (FWD)
const uint8_t PIN_BTN_REV  = 32; // زرار تشغيل للخلف (REV)
const uint8_t PIN_BTN_STOP = 33; // زرار إيقاف (STOP)

const uint16_t SINE_SAMPLES = 256;
int16_t thiWaveTable[SINE_SAMPLES];

// تردد تقطيع 2000Hz (مناسب للـ PC817 في التجارب ويعطي Dead-Time = 20us)
// لرفعه إلى 8000Hz مع PC925 أو 6N137: اجعل CARRIER_FREQ=8000.0 و CARRIER_TICKS=50 و OCR1A=39 والعداد=20000
const uint16_t CARRIER_TICKS = 25;
const float CARRIER_FREQ = 2000.0;

volatile uint32_t phaseAcc = 0;
volatile uint32_t phaseStep = 0;
volatile int16_t amplitude = 0;
volatile bool enabled = false;
volatile bool reverseDir = false;

volatile uint16_t uH_cmp = 0, uL_cmp = 25;
volatile uint16_t vH_cmp = 0, vL_cmp = 25;
volatile uint16_t wH_cmp = 0, wL_cmp = 25;

volatile uint16_t tick50msCounter = 0;
volatile bool flag50ms = false;

bool runLatch = false;
bool targetReverse = false;
float currentMotorFreq = 5.0;

void setup() {
  pinMode(PIN_BRAKE, OUTPUT);
  digitalWrite(PIN_BRAKE, HIGH); // قفل الفرامل

  PORTA = 0x00; // إغلاق جميع البوابات والريلاي في البداية
  DDRA  = 0xFF; // تفعيل PORTA (البنات 22 إلى 29) كمخارج

  pinMode(PIN_BTN_FWD, INPUT_PULLUP);
  pinMode(PIN_BTN_REV, INPUT_PULLUP);
  pinMode(PIN_BTN_STOP, INPUT_PULLUP);

  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("====================");
  lcd.setCursor(0, 1); lcd.print("  Controlmechanics  ");
  lcd.setCursor(0, 2); lcd.print(" 1500W FULL TORQUE  ");
  lcd.setCursor(0, 3); lcd.print("====================");
  delay(2000);

  // مرحلة الشحن المبدئي للمكثفات عبر مقاومة NTC 80 لمدة 4 ثواني
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("  Controlmechanics  ");
  lcd.setCursor(0, 1); lcd.print("CHARGING DC BUS...  ");
  lcd.setCursor(0, 2); lcd.print("SOFT-START (4s)     ");
  lcd.setCursor(0, 3); lcd.print("PLEASE WAIT...      ");
  delay(4000);

  PORTA = 0x80; // قدح الثايرستور / لقط ريلاي الشحن المبدئي على Pin 29

  // بناء جدول الموجة بحقن التوافقية الثالثة (THI) لإعطاء 220V كاملة وعزم 100%
  for (uint16_t i = 0; i < SINE_SAMPLES; i++) {
    float angle = (2.0 * PI * i) / SINE_SAMPLES;
    float thiVal = 1.1547 * (sin(angle) + (sin(3.0 * angle) / 6.0));
    thiWaveTable[i] = (int16_t)(thiVal * 127.0);
  }

  // إعداد Timer1 للمقاطعة كل 20 ميكروثانية (50kHz)
  cli();
  TCCR1A = 0; TCCR1B = 0; TCNT1 = 0;
  OCR1A  = 319;
  TCCR1B |= (1 << WGM12) | (1 << CS10);
  TIMSK1 |= (1 << OCIE1A);
  sei();

  lcd.clear();
}

ISR(TIMER1_COMPA_vect) {
  static uint16_t carrierTick = 0;

  if (!enabled) {
    PORTA = 0x80;
    return;
  }

  uint8_t outPort = 0x80;
  if (carrierTick < uH_cmp)  outPort |= (1 << 0); // Pin 22 (U-High)
  if (carrierTick >= uL_cmp) outPort |= (1 << 1); // Pin 23 (U-Low)
  if (carrierTick < vH_cmp)  outPort |= (1 << 2); // Pin 24 (V-High)
  if (carrierTick >= vL_cmp) outPort |= (1 << 3); // Pin 25 (V-Low)
  if (carrierTick < wH_cmp)  outPort |= (1 << 4); // Pin 26 (W-High)
  if (carrierTick >= wL_cmp) outPort |= (1 << 5); // Pin 27 (W-Low)
  PORTA = outPort;

  carrierTick++;
  if (carrierTick >= CARRIER_TICKS) {
    carrierTick = 0;
    phaseAcc += phaseStep;

    uint8_t idxU = (phaseAcc >> 24) & 0xFF;
    uint8_t idxV = (uint8_t)(idxU + (reverseDir ? 171 : 85));
    uint8_t idxW = (uint8_t)(idxU + (reverseDir ? 85 : 171));

    int16_t valU = ((int32_t)thiWaveTable[idxU] * amplitude) >> 8;
    int16_t valV = ((int32_t)thiWaveTable[idxV] * amplitude) >> 8;
    int16_t valW = ((int32_t)thiWaveTable[idxW] * amplitude) >> 8;

    // تقييد عرض النبضة لحماية شحن مكثفات البوت ستراب (Bootstrap)
    uint8_t dutyU = constrain(valU + 12, 1, CARRIER_TICKS - 2);
    uint8_t dutyV = constrain(valV + 12, 1, CARRIER_TICKS - 2);
    uint8_t dutyW = constrain(valW + 12, 1, CARRIER_TICKS - 2);

    // إضافة الوقت الميت (Dead-Time = 20us)
    uH_cmp = dutyU; uL_cmp = dutyU + 1;
    vH_cmp = dutyV; vL_cmp = dutyV + 1;
    wH_cmp = dutyW; wL_cmp = dutyW + 1;
  }

  tick50msCounter++;
  if (tick50msCounter >= 2500) {
    tick50msCounter = 0;
    flag50ms = true;
  }
}

void loop() {
  if (flag50ms) {
    flag50ms = false;

    if (digitalRead(PIN_BTN_STOP) == LOW) {
      runLatch = false;
    } else if (digitalRead(PIN_BTN_FWD) == LOW) {
      runLatch = true;
      targetReverse = false;
    } else if (digitalRead(PIN_BTN_REV) == LOW) {
      runLatch = true;
      targetReverse = true;
    }

    int potVal = analogRead(PIN_POT);
    float targetFreq = map(potVal, 0, 1023, 50, 500) / 10.0;

    if (!runLatch) {
      if (currentMotorFreq > 5.0) {
        currentMotorFreq -= 0.5;
      } else {
        enabled = false;
        digitalWrite(PIN_BRAKE, HIGH);
      }
    } else {
      digitalWrite(PIN_BRAKE, LOW);
      if (reverseDir != targetReverse) {
        if (currentMotorFreq > 5.5) currentMotorFreq -= 0.5;
        else reverseDir = targetReverse;
      } else {
        if (currentMotorFreq < targetFreq) currentMotorFreq += 0.3;
        else if (currentMotorFreq > targetFreq) currentMotorFreq -= 0.3;
      }
      enabled = true;
    }

    phaseStep = (uint32_t)((currentMotorFreq * 4294967296.0) / CARRIER_FREQ);
    int16_t calcAmp = (int16_t)((currentMotorFreq / 50.0) * 240.0) + 25;
    amplitude = constrain(calcAmp, 30, 255);

    lcd.setCursor(0, 0);
    lcd.print("STATE : ");
    lcd.print(enabled ? (reverseDir ? "RUN REV  " : "RUN FWD  ") : "STOPPED  ");
    lcd.setCursor(0, 1);
    lcd.print("FREQ  : "); lcd.print(currentMotorFreq, 1); lcd.print(" Hz    ");
    lcd.setCursor(0, 2);
    lcd.print("TORQUE: 100% (THI)  ");
    lcd.setCursor(0, 3);
    lcd.print("BUS   : 310V READY  ");
  }
}
