/*
  TRẠM QUAN TRẮC AQI — ESP32 (Rev 3.2) · code chính
  Đọc DHT22, MQ-135, GP2Y1014 → in ra Serial Monitor (115200) + hiển thị lên TFT 1.8" ST7735.
  3 LED trạng thái sáng theo mức bụi PM2.5 (xanh lá = an toàn, vàng = có nguy cơ, xanh dương = nguy hiểm).
  LED đỏ = báo nguồn, nối cứng 5V → 1kΩ → LED → GND (không qua ESP32).

  Thư viện cần cài (Arduino IDE → Library Manager):
    - Adafruit ST7735 and ST7789 Library   (tự kéo theo Adafruit GFX Library)
    (DHT22 đọc bằng hàm tự viết bên dưới — KHÔNG cần thư viện DHT; thư viện DHT 1.4.7 bị crash trên core ESP32 3.x)
  Board: "ESP32 Dev Module".

  Sơ đồ chân:
    TFT  : SCL→18, SDA→23, CS→5, DC→16, RST→17, VCC→3V3, BLK→3V3
    DHT22: out→14 (VCC 3V3)
    MQ-135: AO → cầu chia → 34 (VCC 5V)
    GP2Y : ③ LED→4, ⑤ Vo → cầu chia 22k/22k → 32
    LED  : xanh lá→25 (220Ω), vàng→26 (220Ω), xanh dương→27 (100Ω)
*/
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include "driver/gpio.h"

// ---------------- chân
#define TFT_CS     5
#define TFT_DC     16
#define TFT_RST    17
#define DHT_PIN    14
#define MQ_PIN     34
#define PM_VO_PIN  32
#define PM_LED_PIN 4
#define LED_G      25          // xanh lá  = an toàn
#define LED_Y      26          // vàng     = có nguy cơ
#define LED_B      27          // xanh dương = nguy hiểm

// ---------------- hệ số cầu chia áp = (R_trên + R_dưới) / R_dưới
const float PM_DIV = 2.0;            // GP2Y: 22k + 22k
const float MQ_DIV = 2.0;            // MQ-135: 22k + 22k  (10k+22k → 32.0/22.0 ; 10k+20k → 1.5)

// ---------------- GP2Y: Vo khi không khí sạch và độ nhạy (0.5 V / 100 µg/m³)
float PM_VOC = 0.60;                 // đo thực tế ở chỗ sạch rồi sửa số này
const float PM_K = 0.5;

// ---------------- ngưỡng PM2.5 cho LED (µg/m³)
const float PM_GOOD = 35, PM_MOD = 75;

Adafruit_ST7735 tft(TFT_CS, TFT_DC, TFT_RST);

float tC = NAN, rh = NAN, pmV = 0, pm = 0, mqV = 0;
int mqRaw = 0, pmRaw = 0;
int dhtErr = 0;   // 0=OK 1=không phản hồi 2=không lên HIGH 3=không xuống LOW 4=lỗi khi đọc bit 5=sai checksum
unsigned long lastRead = 0, startMs = 0;
int dhtFail = 0;          // số lần đọc DHT22 lỗi liên tiếp

// ================================================================ đọc cảm biến
// --- DHT22: tự đọc giao thức 1-dây (không tắt ngắt, có timeout, kiểm tra checksum)
static int32_t dhtWait(int level, uint32_t timeoutUs) {     // chờ chân về mức 'level', trả số µs đã chờ
  uint32_t t0 = micros();
  while (gpio_get_level((gpio_num_t)DHT_PIN) != level)
    if (micros() - t0 > timeoutUs) return -1;
  return micros() - t0;
}

bool readDHT22(float &t, float &h) {
  uint8_t d[5] = {0, 0, 0, 0, 0};
  pinMode(DHT_PIN, OUTPUT);
  digitalWrite(DHT_PIN, LOW);
  delay(5);                                   // tín hiệu bắt đầu: 5 ms (2 ms quá ngắn với một số DHT22)
  pinMode(DHT_PIN, INPUT_PULLUP);
  dhtErr = 1; if (dhtWait(0, 300) < 0) return false;      // cảm biến kéo xuống LOW
  dhtErr = 2; if (dhtWait(1, 300) < 0) return false;      // LOW ~80 µs → HIGH
  dhtErr = 3; if (dhtWait(0, 300) < 0) return false;      // HIGH ~80 µs → bắt đầu dữ liệu
  dhtErr = 4;
  for (int i = 0; i < 40; i++) {
    if (dhtWait(1, 200) < 0) return false;    // hết LOW ~50 µs
    int32_t hi = dhtWait(0, 200);             // đo độ dài HIGH: ~27 µs = bit 0, ~70 µs = bit 1
    if (hi < 0) return false;
    d[i / 8] <<= 1;
    if (hi > 45) d[i / 8] |= 1;
  }
  if (((d[0] + d[1] + d[2] + d[3]) & 0xFF) != d[4]) { dhtErr = 5; return false; }   // sai checksum
  dhtErr = 0;
  h = ((d[0] << 8) | d[1]) * 0.1f;
  t = (((d[2] & 0x7F) << 8) | d[3]) * 0.1f;
  if (d[2] & 0x80) t = -t;
  return true;
}

// Đổi ADC → vôn. Dùng analogRead() thường (analogReadMilliVolts() bị lỗi chia 0 ở một số bản core ESP32).
float adcToVolt(float raw) { return raw * 3.3f / 4095.0f; }

float readPmVolt() {                 // 10 xung, mỗi xung 10 ms, lấy mẫu ở 0.28 ms
  uint32_t sum = 0;
  for (int i = 0; i < 10; i++) {
    digitalWrite(PM_LED_PIN, LOW);   // LOW = bật LED hồng ngoại
    delayMicroseconds(280);
    sum += analogRead(PM_VO_PIN);
    delayMicroseconds(40);
    digitalWrite(PM_LED_PIN, HIGH);
    delayMicroseconds(9680);
  }
  pmRaw = sum / 10;
  return adcToVolt(sum / 10.0f) * PM_DIV;
}

float readMqVolt() {
  uint32_t raw = 0;
  for (int i = 0; i < 20; i++) { raw += analogRead(MQ_PIN); delay(1); }
  mqRaw = raw / 20;
  return adcToVolt(raw / 20.0f) * MQ_DIV;
}

// ================================================================ màn hình (160 x 128, nằm ngang)
const int ROW_Y[4] = {24, 50, 76, 102};

void drawStatic() {
  tft.fillScreen(ST77XX_BLACK);
  tft.fillRect(0, 0, 160, 16, ST77XX_BLUE);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(4, 4);
  tft.print("AQI STATION - TEST");
  const char* lbl[4] = {"PM2.5", "Gas MQ", "Temp", "Humid"};
  const char* unit[4] = {"ug/m3", "V", "C", "%RH"};
  for (int i = 0; i < 4; i++) {
    tft.setTextColor(ST77XX_CYAN);
    tft.setCursor(4, ROW_Y[i]);      tft.print(lbl[i]);
    tft.setTextColor(0x8410);        // xám
    tft.setCursor(4, ROW_Y[i] + 10); tft.print(unit[i]);
    tft.drawFastHLine(0, ROW_Y[i] + 21, 160, 0x2104);
  }
}

void drawValue(int row, const String& s, uint16_t color) {
  char buf[9];
  snprintf(buf, sizeof(buf), "%7s", s.c_str());   // căn phải, ghi đè chữ cũ
  tft.setTextSize(2);
  tft.setTextColor(color, ST77XX_BLACK);
  tft.setCursor(66, ROW_Y[row] + 2);
  tft.print(buf);
}

void drawStatus(const char* txt, uint16_t color) {
  tft.fillRect(0, 120, 160, 8, color);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_BLACK);
  tft.setCursor(4, 120);
  tft.print(txt);
}

// ================================================================ LED theo mức bụi
const char* updateLeds() {
  bool g = pm <= PM_GOOD, y = pm > PM_GOOD && pm <= PM_MOD, r = pm > PM_MOD;
  digitalWrite(LED_G, g); digitalWrite(LED_Y, y); digitalWrite(LED_B, r);
  return g ? "GOOD" : y ? "MODERATE" : "UNHEALTHY";
}

// ================================================================
void setup() {
  Serial.begin(115200);
  pinMode(PM_LED_PIN, OUTPUT); digitalWrite(PM_LED_PIN, HIGH);
  pinMode(LED_G, OUTPUT); pinMode(LED_Y, OUTPUT); pinMode(LED_B, OUTPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(MQ_PIN, ADC_11db);
  analogSetPinAttenuation(PM_VO_PIN, ADC_11db);

  // thử LED: xanh lá → vàng → xanh dương
  for (int p : {LED_G, LED_Y, LED_B}) { digitalWrite(p, HIGH); delay(300); digitalWrite(p, LOW); }

  Serial.println(F("[TFT] khoi tao..."));
  tft.initR(INITR_BLACKTAB);         // nếu màn trắng/sai màu: thử INITR_GREENTAB hoặc INITR_REDTAB
  tft.setRotation(1);                // nằm ngang 160 x 128
  // thử màn: đỏ → xanh lá → xanh dương, mỗi màu 0.4 s
  tft.fillScreen(ST77XX_RED);   delay(400);
  tft.fillScreen(ST77XX_GREEN); delay(400);
  tft.fillScreen(ST77XX_BLUE);  delay(400);
  drawStatic();
  Serial.println(F("[TFT] xong"));
  drawStatus("Dang khoi dong...", ST77XX_WHITE);

  pinMode(DHT_PIN, INPUT_PULLUP);
  delay(10);
  Serial.printf("[DHT22] chan GPIO%d, muc luc nghi = %d (phai = 1; neu = 0 la day out bi cham GND)\n", DHT_PIN, digitalRead(DHT_PIN));
  startMs = millis();
  Serial.println(F("\n=== TEST CAM BIEN: DHT22 + MQ-135 + GP2Y1014 ==="));
  Serial.println(F("MQ-135 can say nong 1-2 phut (lan dau: 24 h) de so do on dinh."));
}

void loop() {
  if (millis() - lastRead < 2500) return;      // DHT22 cần ≥ 2 s giữa 2 lần đọc
  lastRead = millis();

  // --- đọc (in từng bước để dò chỗ lỗi nếu còn crash; chạy ổn rồi thì đặt DEBUG_STEP = false)
  const bool DEBUG_STEP = true;
  if (DEBUG_STEP) Serial.print("[DHT] ");
  float t = NAN, h = NAN;
  bool dhtOk = readDHT22(t, h);
  // KHÔNG đọc lại ngay khi lỗi: DHT22 chưa sẵn sàng sau 50 ms → lần sau cũng lỗi theo, lỗi mãi không thoát.
  if (dhtOk) { tC = t; rh = h; dhtFail = 0; } else dhtFail++;
  bool dhtShow = dhtFail < 3 && !isnan(tC);    // lỗi lẻ tẻ: vẫn giữ số đo cũ
  if (DEBUG_STEP) Serial.print("[GP2Y] ");
  pmV = readPmVolt();
  pm = max(0.0f, (pmV - PM_VOC) / PM_K * 100.0f);
  if (DEBUG_STEP) Serial.print("[MQ] ");
  mqV = readMqVolt();
  if (DEBUG_STEP) Serial.println("[OK]");
  const char* level = updateLeds();
  bool warming = millis() - startMs < 60000;

  // --- Serial
  Serial.printf("T=%5.1f C  RH=%5.1f %%  |  PM2.5=%6.1f ug/m3 (Vo=%.3f V, ADC %4d)  |  MQ135=%.3f V (ADC %4d)  |  %s%s\n",
                tC, rh, pm, pmV, pmRaw, mqV, mqRaw, level, warming ? "  [MQ dang say]" : "");
  if (!dhtOk) Serial.printf("  ! DHT22 loi ma %d (1=khong phan hoi: sai day/chan; 2-4=tin hieu chap chon; 5=sai checksum), muc chan GPIO%d luc nghi = %d (phai = 1)\n",
                            dhtErr, DHT_PIN, digitalRead(DHT_PIN));

  // --- TFT
  uint16_t pmCol = pm <= PM_GOOD ? ST77XX_GREEN : pm <= PM_MOD ? ST77XX_YELLOW : ST77XX_RED;
  drawValue(0, String(pm, 1), pmCol);
  drawValue(1, String(mqV, 2), warming ? 0x8410 : ST77XX_WHITE);
  drawValue(2, dhtShow ? String(tC, 1) : String("--"), ST77XX_WHITE);
  drawValue(3, dhtShow ? String(rh, 1) : String("--"), ST77XX_WHITE);
  char st[32];
  snprintf(st, sizeof(st), "Muc bui: %s%s", level, warming ? " (say MQ)" : "");
  drawStatus(st, pmCol);
}
