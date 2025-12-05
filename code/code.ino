/*========================================================
   ĐO AC Vrms / Irms / P / PF + LCD 16x2 4-bit (NO LIB)
   LCD pins: RS=12, E=11, D4..D7 = 10,9,8,7
   Không dùng LiquidCrystal.h
========================================================*/
#include <Arduino.h>
#include <math.h>
#include <avr/interrupt.h>
#include <stdio.h>
#include <avr/io.h>


/*================ LCD 16x2 (4-bit, no lib) ================*/
#define LCD_RS 12
#define LCD_E  11
#define LCD_D4 10
#define LCD_D5  9
#define LCD_D6  8
#define LCD_D7  7

static inline void lcd_delay_us(unsigned int us) { delayMicroseconds(us); }

static inline void lcd_pin_setup() {
  pinMode(LCD_RS, OUTPUT);
  pinMode(LCD_E,  OUTPUT);
  pinMode(LCD_D4, OUTPUT);
  pinMode(LCD_D5, OUTPUT);
  pinMode(LCD_D6, OUTPUT);
  pinMode(LCD_D7, OUTPUT);
  digitalWrite(LCD_RS, LOW);
  digitalWrite(LCD_E,  LOW);
}

static inline void lcd_write4(uint8_t x) {
  digitalWrite(LCD_D4, (x >> 0) & 1);
  digitalWrite(LCD_D5, (x >> 1) & 1);
  digitalWrite(LCD_D6, (x >> 2) & 1);
  digitalWrite(LCD_D7, (x >> 3) & 1);
  // Enable pulse
  digitalWrite(LCD_E, HIGH);  lcd_delay_us(1);
  digitalWrite(LCD_E, LOW);   lcd_delay_us(40);  // >37us
}

static inline void lcd_send(uint8_t val, bool rs) {
  digitalWrite(LCD_RS, rs ? HIGH : LOW);
  lcd_write4(val >> 4);
  lcd_write4(val & 0x0F);
}

static inline void lcd_cmd(uint8_t c) {
  lcd_send(c, false);
  // Lệnh dài (clear/home) cần chờ lâu hơn
  if (c == 0x01 || c == 0x02) delayMicroseconds(1600);
}

static inline void lcd_data(uint8_t d) {
  lcd_send(d, true);
}

static void lcd_begin_4bit() {
  lcd_pin_setup();
  delay(50); // chờ LCD lên nguồn

  // Init 4-bit theo datasheet
  digitalWrite(LCD_RS, LOW);
  lcd_write4(0x03); delay(5);
  lcd_write4(0x03); delayMicroseconds(150);
  lcd_write4(0x03); delayMicroseconds(150);
  lcd_write4(0x02); // vào 4-bit

  // Function set: 4-bit, 2 dòng, 5x8
  lcd_cmd(0x28);
  // Display on, cursor off, blink off
  lcd_cmd(0x0C);
  // Entry mode: tăng địa chỉ, không shift
  lcd_cmd(0x06);
  // Không clear để tránh nháy; ta sẽ luôn ghi đè đủ 16 ký tự
}

static void lcd_setCursor(uint8_t col, uint8_t row) {
  static const uint8_t row_offsets[2] = {0x00, 0x40}; // 16x2
  if (row > 1) row = 1;
  lcd_cmd(0x80 | (row_offsets[row] + col));
}

static void lcd_print(const char* s) {
  while (*s) lcd_data((uint8_t)*s++);
}

/*================ Cấu hình chân đo ===================*/
const uint8_t DoV     = A0;
const uint8_t DoI     = A1;
const uint8_t Do_xung = 3;

/*================ Tham số đo ======================*/
const float Vref = 5.00f;
const float scaleFactor_V = 147.0f;
const float scaleFactor_I = 5.0f;
const unsigned long UPDATE_MS = 1000;

/* Ngưỡng chốt 0 (anti-noise floor) */
const float V_MIN_DISPLAY = 10.0f;   // V
const float I_MIN_DISPLAY = 0.09f;   // A

/*================ Biến toàn cục ===================*/
float maxVrms = 0, maxIrms = 0;
unsigned long lastUpdateTime = 0;

// Blink LED
unsigned long lastBlinkMs = 0;
bool ledState = false;

/*===== Lọc xung XOR (giữ như bản bạn đang OK) =====*/
const unsigned long MIN_WIDTH_US = 300;
const unsigned long MAX_WIDTH_US = 12000;
const unsigned long MIN_GAP_US   = 700;

volatile unsigned long rise_us = 0;
volatile unsigned long last_width_us = 0;
volatile bool width_ready = false;
volatile unsigned long last_edge_us = 0;
volatile bool in_high = false;
volatile unsigned long measured_T_us = 0;

/*===== Offset COUNTS =====*/
int16_t offsetCntV = 0, offsetCntI = 0;

/*===== Tích lũy RMS (ADC Free-Running) =====*/
volatile uint8_t  adc_chan = 0;
volatile bool     warmup   = true;
volatile uint32_t accV = 0, accI = 0;
volatile uint16_t cntV = 0, cntI = 0;

/*================ ISR INT1: XOR CHANGE =================*/
void ISR_XOR_CHANGE() {
  unsigned long now = micros();
  if ((now - last_edge_us) < MIN_GAP_US) { last_edge_us = now; return; }
  last_edge_us = now;

  if (digitalRead(Do_xung) == HIGH) {
    static unsigned long prev_rise = 0;
    if (prev_rise != 0) {
      unsigned long dt = now - prev_rise;
      if (dt >= 12000 && dt <= 25000) measured_T_us = dt;
    }
    prev_rise = now;
    rise_us = now;
    in_high = true;
  } else {
    if (in_high) {
      unsigned long w = now - rise_us;
      in_high = false;
      if (w >= MIN_WIDTH_US && w <= MAX_WIDTH_US) {
        last_width_us = w;
        width_ready = true;
      }
    }
  }
}

/*================ ISR ADC Free-Running =================*/
ISR(ADC_vect) {
  uint16_t raw = ADC;

  if (adc_chan == 0) {
    if (warmup) {
      warmup = false;
    } else {
      int16_t v = (int16_t)raw - offsetCntV;
      accV += (uint32_t)((int32_t)v * v);
      if (cntV != 0xFFFF) cntV++;
      adc_chan = 1;
      ADMUX = (ADMUX & 0xF0) | 0x01; // chuyển sang ADC1
      warmup = true;
    }
  } else {
    if (warmup) {
      warmup = false;
    } else {
      int16_t i = (int16_t)raw - offsetCntI;
      accI += (uint32_t)((int32_t)i * i);
      if (cntI != 0xFFFF) cntI++;
      adc_chan = 0;
      ADMUX = (ADMUX & 0xF0) | 0x00; // quay lại ADC0
      warmup = true;
    }
  }
}

/*========== Tiện ích ==========*/
unsigned long getPulseWidth_us(unsigned long timeout_us) {
  unsigned long t0 = micros();
  noInterrupts(); width_ready = false; interrupts();

  while ((micros() - t0) < timeout_us) {
    noInterrupts();
    if (width_ready) {
      width_ready = false;
      unsigned long w = last_width_us;
      interrupts();
      return w;
    }
    interrupts();
    delayMicroseconds(40);
  }
  return 0;
}

static uint16_t adc_read_single(uint8_t mux_low4) {
  ADMUX  = (1 << REFS0) | (0 << ADLAR) | (mux_low4 & 0x0F);
  ADCSRB = 0;
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);

  ADCSRA |= (1 << ADSC); while (ADCSRA & (1 << ADSC)) {} (void)ADC; // throw away
  ADCSRA |= (1 << ADSC); while (ADCSRA & (1 << ADSC)) {}
  return ADC;
}

static int16_t calibrate_offset_counts(uint8_t mux_low4, uint16_t samples) {
  uint32_t sum = 0;
  for (uint16_t k = 0; k < samples; k++) sum += adc_read_single(mux_low4);
  return (int16_t)(sum / samples);
}

/*========== Median-of-3 helper (lọc outlier) ==========*/
static inline unsigned long median3(unsigned long a, unsigned long b, unsigned long c){
  if (a>b) { unsigned long t=a;a=b;b=t; }
  if (b>c) { unsigned long t=b;b=c;c=t; }
  if (a>b) { unsigned long t=a;a=b;b=t; }
  return b;
}

/*===== Formatter 16 ký tự / dòng (không clear) =====*/
static void print_line1_exact(float Vrms_disp, float Irms_disp) {
  int v10  = (int)roundf(Vrms_disp * 10.0f);  if (v10  < 0) v10  = 0; if (v10  > 9999) v10  = 9999;
  int i100 = (int)roundf(Irms_disp * 100.0f); if (i100 < 0) i100 = 0; if (i100 >  999) i100 =  999;
  char buf[17];
  snprintf(buf, sizeof(buf), "V:%03d.%1dV I:%1d.%02dA",
           v10/10, v10%10, i100/100, i100%100);
  lcd_setCursor(0,0); lcd_print(buf);
}

static void print_line2_exact(int P, float PF) {
  if (P < 0) P = 0; if (P > 9999) P = 9999;
  if (PF < 0) PF = 0; if (PF > 1) PF = 1;
  int pf100 = (int)roundf(PF * 100.0f); if (pf100 < 0) pf100 = 0; if (pf100 > 100) pf100 = 100;
  char buf[17];
  snprintf(buf, sizeof(buf), "P:%04dW PF:%1d.%02d ", P, pf100/100, pf100%100); // đúng 16 ký tự
  lcd_setCursor(0,1); lcd_print(buf);
}

/*================ SETUP ================*/
void setup() {
  // LCD init (NO CLEAR để tránh nháy)
  lcd_begin_4bit();
  lcd_setCursor(0,0); lcd_print("V:000.0V I:0.00A");
  lcd_setCursor(0,1); lcd_print("P:0000W PF:1.00 ");

  // LED & INT
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(Do_xung, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(Do_xung), ISR_XOR_CHANGE, CHANGE);

  // Hiệu chuẩn offset ADC
  offsetCntV = calibrate_offset_counts(0x00, 256);
  offsetCntI = calibrate_offset_counts(0x01, 256);

  // ADC Free-Running: kênh ADC0/ADC1
  ADMUX  = (1 << REFS0) | (0 << ADLAR) | 0x00;
  ADCSRB = 0;
  ADCSRA = (1 << ADEN) | (1 << ADATE) | (1 << ADIE)
         | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
  DIDR0  = (1 << ADC0D) | (1 << ADC1D);

  adc_chan = 0;
  warmup   = true;
  ADCSRA  |= (1 << ADSC);

  interrupts();
}

/*================ LOOP ================*/
void loop() {
  // LED alive
  if (millis() - lastBlinkMs >= 500) {
    ledState = !ledState;
    digitalWrite(LED_BUILTIN, ledState);
    lastBlinkMs = millis();
  }

  /*---- Thu thập xung: buffer 3 mẫu để median ----*/
  static unsigned long wbuf[3] = {0,0,0};
  static uint8_t widx = 0;

  unsigned long pw = getPulseWidth_us(20000);
  if (pw > 0) wbuf[widx++ % 3] = pw;

  /*---- Tích lũy average (giữ nguyên như bạn) ----*/
  static unsigned long sumPulse = 0;
  static unsigned int  countPulse = 0;
  if (pw > 0) { sumPulse += pw; countPulse++; }

  // Mỗi 1s cập nhật
  if (millis() - lastUpdateTime >= UPDATE_MS) {
    lastUpdateTime = millis();

    unsigned long avgPulseWidth = (countPulse > 0) ? (sumPulse / countPulse) : 0;
    unsigned long width_used = 0;
    if (wbuf[0] && wbuf[1] && wbuf[2]) width_used = median3(wbuf[0], wbuf[1], wbuf[2]);
    else width_used = avgPulseWidth;
    sumPulse = 0; countPulse = 0;

    // Bản sao an toàn ADC
    uint32_t accV_copy, accI_copy; uint16_t cntV_copy, cntI_copy;
    noInterrupts();
    accV_copy = accV; accV = 0;
    accI_copy = accI; accI = 0;
    cntV_copy = cntV; cntV = 0;
    cntI_copy = cntI; cntI = 0;
    unsigned long T_us = measured_T_us;
    interrupts();

    float v_adc_rms = (cntV_copy > 0) ? sqrtf((float)accV_copy / cntV_copy) * (Vref/1023.0f) : 0;
    float i_adc_rms = (cntI_copy > 0) ? sqrtf((float)accI_copy / cntI_copy) * (Vref/1023.0f) : 0;
    float Vrms = v_adc_rms * scaleFactor_V;
    float Irms = i_adc_rms * scaleFactor_I;

    if (Vrms > maxVrms) maxVrms = Vrms;
    if (Irms > maxIrms) maxIrms = Irms;

    // Ngưỡng chốt 0 hiển thị & tính toán
    float Vrms_used = maxVrms;
    float Irms_used = maxIrms;

    bool v_is_zero = (Vrms_used < V_MIN_DISPLAY);
    bool i_is_zero = (Irms_used < I_MIN_DISPLAY);

    if (v_is_zero) Vrms_used = 0.0f;
    if (i_is_zero) Irms_used = 0.0f;

    // ====== PF: giữ ổn & phản ứng nhanh ======
    static uint8_t miss_cnt = 0;
    static float PF_hold = 1.00f;
    static float PF_disp = 1.00f;
    static uint8_t lowPFcnt = 0;

    if (width_used == 0) miss_cnt++; else miss_cnt = 0;

    float PF_inst = PF_hold;
    if (!i_is_zero && width_used > 0) {
      float Tuse = (T_us != 0) ? (float)T_us : (1000000.0f/50.0f);
      float phase_rad = (2.0f * PI * (float)width_used) / Tuse;
      if (phase_rad > PI) phase_rad = PI;
      if (phase_rad >= (PI/2.0f)) phase_rad = PI - phase_rad;
      PF_inst = cosf(phase_rad);
      if (PF_inst < 0) PF_inst = 0; if (PF_inst > 1) PF_inst = 1;
      PF_hold = PF_inst;
    }

    float PF_use = (i_is_zero || miss_cnt >= 3) ? 1.00f : PF_inst;

    float delta = PF_use - PF_disp;
    float ad    = fabsf(delta);

    if (ad >= 0.30f) {
      PF_disp = PF_use;
    } else {
      float alpha =
          (ad < 0.05f) ? 0.25f :
          (ad < 0.15f) ? 0.45f :
                         0.70f;
      if (delta < 0) alpha *= 1.8f;
      if (alpha > 0.9f) alpha = 0.9f;

      lowPFcnt = (PF_use < 0.55f) ? (uint8_t)min(255, lowPFcnt + 1) : 0;
      if (lowPFcnt >= 1) PF_disp = PF_use;
      else               PF_disp += alpha * delta;
    }
    if (PF_disp < 0) PF_disp = 0;
    if (PF_disp > 1) PF_disp = 1;

    // Công suất
    float Pfloat = Vrms_used * Irms_used * PF_disp;
    if (v_is_zero || i_is_zero) Pfloat = 0.0f;
    int   Pdisp  = (int)roundf(Pfloat); if (Pdisp > 9999) Pdisp = 9999;

    // In KHÔNG nháy: luôn ghi đè đủ 16 ký tự / dòng
    float Vrms_show = v_is_zero ? 0.0f : Vrms_used;
    float Irms_show = i_is_zero ? 0.0f : Irms_used;

    print_line1_exact(Vrms_show, Irms_show);
    print_line2_exact(Pdisp, i_is_zero ? 1.00f : PF_disp);

    // reset cho chu kỳ sau
    maxVrms = 0; maxIrms = 0;
  }
}
