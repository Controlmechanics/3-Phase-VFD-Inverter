/*
 * ==============================================================================
 * المشروع: إنفرتر ثلاثي الأوجه صناعي (3-Phase VFD Inverter - 1500W / 4.5KW Max)
 * نسخة متحكم: ATmega16 / ATmega32 (كريستال خارجي 16MHz + تعطيل JTAG)
 * تصميم وتنفيذ: م. Controlmechanics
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

#define PIN_BRAKE_BIT  PD0  // Pin 14
#define PIN_FWD_BIT    PD1  // Pin 15
#define PIN_REV_BIT    PD2  // Pin 16
#define PIN_STOP_BIT   PD3  // Pin 17

const uint16_t SINE_SAMPLES = 256;
int16_t thiWaveTable[SINE_SAMPLES];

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

void adc_init() {
  ADMUX  = (1 << REFS0);
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
}

uint16_t adc_read() {
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC));
  return ADC;
}

void setup() {
  PORTB = 0x00; // إغلاق البوابات (PB0-PB5) والريلاي (PB7)
  DDRB  = 0xFF;

  DDRD  |= (1 << PIN_BRAKE_BIT);
  DDRD  &= ~((1 << PIN_FWD_BIT) | (1 << PIN_REV_BIT) | (1 << PIN_STOP_BIT));
  PORTD |= (1 << PIN_BRAKE_BIT) | (1 << PIN_FWD_BIT) | (1 << PIN_REV_BIT) | (1 << PIN_STOP_BIT);

  DDRA &= ~(1 << PA0);
  adc_init();

  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("====================");
  lcd.setCursor(0, 1); lcd.print("  Controlmechanics  ");
  lcd.setCursor(0, 2); lcd.print(" 1500W ATmega16 VFD ");
  lcd.setCursor(0, 3); lcd.print("====================");
  delay(2000);

  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("  Controlmechanics  ");
  lcd.setCursor(0, 1); lcd.print("CHARGING DC BUS...  ");
  lcd.setCursor(0, 2); lcd.print("SOFT-START (4s)     ");
  lcd.setCursor(0, 3); lcd.print("PLEASE WAIT...      ");
  delay(4000);

  PORTB = 0x80; // قدح الثايرستور / لقط ريلاي الشحن المبدئي على PB7 (Pin 8)

  for (uint16_t i = 0; i < SINE_SAMPLES; i++) {
    float angle = (2.0 * PI * i) / SINE_SAMPLES;
    float thiVal = 1.1547 * (sin(angle) + (sin(3.0 * angle) / 6.0));
    thiWaveTable[i] = (int16_t)(thiVal * 127.0);
  }

  cli();
  TCCR1A = 0; TCCR1B = 0; TCNT1 = 0;
  OCR1A  = 319;
  TCCR1B |= (1 << WGM12) | (1 << CS10);
  TIMSK  |= (1 << OCIE1A);
  sei();

  lcd.clear();
}

ISR(TIMER1_COMPA_vect) {
  static uint16_t carrierTick = 0;

  if (!enabled) {
    PORTB = 0x80;
    return;
  }

  uint8_t outPort = 0x80;
  if (carrierTick < uH_cmp)  outPort |= (1 << 0); // PB0 (Pin 1)
  if (carrierTick >= uL_cmp) outPort |= (1 << 1); // PB1 (Pin 2)
  if (carrierTick < vH_cmp)  outPort |= (1 << 2); // PB2 (Pin 3)
  if (carrierTick >= vL_cmp) outPort |= (1 << 3); // PB3 (Pin 4)
  if (carrierTick < wH_cmp)  outPort |= (1 << 4); // PB4 (Pin 5)
  if (carrierTick >= wL_cmp) outPort |= (1 << 5); // PB5 (Pin 6)
  PORTB = outPort;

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

    uint8_t dutyU = constrain(valU + 12, 1, CARRIER_TICKS - 2);
    uint8_t dutyV = constrain(valV + 12, 1, CARRIER_TICKS - 2);
    uint8_t dutyW = constrain(valW + 12, 1, CARRIER_TICKS - 2);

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

    if (!(PIND & (1 << PIN_STOP_BIT))) {
      runLatch = false;
    } else if (!(PIND & (1 << PIN_FWD_BIT))) {
      runLatch = true;
      targetReverse = false;
    } else if (!(PIND & (1 << PIN_REV_BIT))) {
      runLatch = true;
      targetReverse = true;
    }

    uint16_t potVal = adc_read();
    float targetFreq = map(potVal, 0, 1023, 50, 500) / 10.0;

    if (!runLatch) {
      if (currentMotorFreq > 5.0) {
        currentMotorFreq -= 0.5;
      } else {
        enabled = false;
        PORTD |= (1 << PIN_BRAKE_BIT);
      }
    } else {
      PORTD &= ~(1 << PIN_BRAKE_BIT);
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
    lcd.print("MCU   : ATmega16    ");
  }
}
