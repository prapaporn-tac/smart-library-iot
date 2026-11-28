#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

const char* ssid = "Wokwi-GUEST";
const char* password = "";

// ---------- ตั้งค่า Supabase ----------
// หาได้จาก Supabase Dashboard -> Project Settings -> API
// Project URL เช่น "https://xxxxxxxxxxxx.supabase.co" (ไม่ต้องมี / ปิดท้าย)
// anon public key เป็นสตริงยาวๆ ขึ้นต้นด้วย "eyJ..."
const char* supabaseUrl     = "https://YOUR_PROJECT_REF.supabase.co";
const char* supabaseAnonKey = "YOUR_SUPABASE_ANON_KEY";
const char* supabaseTable   = "sensor_readings"; // ต้องตรงกับชื่อตารางที่สร้างไว้

#define PIN_PIR 13
#define PIN_LDR 34
#define PIN_BTN 14

// PZEM-004T v3.0 ต่อผ่าน UART2: ขา TX ของ PZEM เข้า RX ของ ESP32 และสลับกัน
#define PZEM_RX_PIN  16   // ESP32 รับ  <- pzem TX
#define PZEM_TX_PIN  17   // ESP32ส่ง  -> pzem RX
#define PZEM_ADDRESS 0xF8 // general address ของ PZEM (ค่า default จากโรงงาน)

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

HardwareSerial pzemSerial(2);

unsigned long lastSendTime = 0;
const unsigned long sendInterval = 3000; // ส่งข้อมูลเข้า Supabase ทุกๆ 3 วินาที

// ปุ่มเป็นการกดสั้นๆ ถ้าอ่านค่าเฉพาะตอนจะส่ง (ทุก 3 วิ) จะพลาดการกดเกือบทุกครั้ง
// จึงต้อง latch ไว้ก่อน แล้วค่อยเคลียร์หลังส่งข้อมูลออกไปสำเร็จแล้ว
bool buttonLatched = false;
int btnStable = HIGH;
int btnLastRead = HIGH;
unsigned long btnLastChange = 0;
const unsigned long btnDebounce = 50; // กันปุ่มเด้ง

unsigned long lastWifiRetry = 0;
const unsigned long wifiRetryInterval = 10000; // ถ้า WiFi หลุด ลองต่อใหม่ทุก 10 วินาที

// ค่าที่อ่านได้ล่าสุดจาก PZEM (PZEM อัปเดตค่าประมาณวินาทีละครั้ง)
struct PzemData {
  float voltage;   // V
  float current;   // A
  float power;     // W
  float energy;    // Wh
  float frequency; // Hz
  float pf;        // power factor
  bool  alarm;
};

PzemData pzem = {0, 0, 0, 0, 0, 0, false};
bool pzemOk = false;
unsigned long lastPzemRead = 0;
const unsigned long pzemInterval = 1000;

// ---------- Modbus RTU master (คุยกับ PZEM-004T โดยตรง ไม่ต้องพึ่ง library) ----------

uint16_t modbusCRC(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++) {
      crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
    }
  }
  return crc;
}

// อ่าน input register 0x0000-0x0009 ทั้ง 10 ตัวในคำสั่งเดียว (function 0x04)
bool pzemRead(PzemData& out) {
  uint8_t req[8] = { PZEM_ADDRESS, 0x04, 0x00, 0x00, 0x00, 0x0A, 0x00, 0x00 };
  uint16_t crc = modbusCRC(req, 6);
  req[6] = crc & 0xFF;        // Modbus ส่ง CRC ไบต์ต่ำก่อน
  req[7] = (crc >> 8) & 0xFF;

  while (pzemSerial.available()) pzemSerial.read(); // ทิ้งขยะที่ค้างในบัฟเฟอร์
  pzemSerial.write(req, sizeof(req));
  pzemSerial.flush();

  // response = addr(1) + func(1) + byteCount(1) + data(20) + crc(2) = 25 ไบต์
  const size_t expected = 25;
  uint8_t resp[expected];
  size_t got = 0;
  unsigned long start = millis();
  while (got < expected && millis() - start < 200) {
    if (pzemSerial.available()) {
      resp[got++] = pzemSerial.read();
    }
  }

  if (got < expected) {
    Serial.printf("PZEM: timeout (got %u/%u bytes)\n", (unsigned)got, (unsigned)expected);
    return false;
  }
  if (resp[1] != 0x04 || resp[2] != 20) {
    Serial.printf("PZEM: bad response func=0x%02X len=%u\n", resp[1], resp[2]);
    return false;
  }

  uint16_t crcCalc = modbusCRC(resp, expected - 2);
  uint16_t crcRecv = resp[expected - 2] | ((uint16_t)resp[expected - 1] << 8);
  if (crcCalc != crcRecv) {
    Serial.println("PZEM: CRC mismatch");
    return false;
  }

  // ข้อมูลอยู่ตั้งแต่ไบต์ที่ 3 เป็นต้นไป เรียงแบบ big-endian ทีละ 2 ไบต์
  uint16_t reg[10];
  for (int i = 0; i < 10; i++) {
    reg[i] = ((uint16_t)resp[3 + i * 2] << 8) | resp[4 + i * 2];
  }

  out.voltage   = reg[0] / 10.0f;
  out.current   = (reg[1] | ((uint32_t)reg[2] << 16)) / 1000.0f;
  out.power     = (reg[3] | ((uint32_t)reg[4] << 16)) / 10.0f;
  out.energy    = (float)(reg[5] | ((uint32_t)reg[6] << 16)); // Wh
  out.frequency = reg[7] / 10.0f;
  out.pf        = reg[8] / 100.0f;
  out.alarm     = (reg[9] == 0xFFFF);
  return true;
}

// ---------- ปุ่ม ----------

void updateButton() {
  int reading = digitalRead(PIN_BTN);

  if (reading != btnLastRead) {
    btnLastRead = reading;
    btnLastChange = millis();
    return;
  }

  if (millis() - btnLastChange < btnDebounce) return;

  if (reading != btnStable) {
    btnStable = reading;
    if (btnStable == LOW) { // ขอบขาลง = เพิ่งถูกกด (ปุ่มต่อลง GND + INPUT_PULLUP)
      buttonLatched = true;
      Serial.println("Button pressed");
    }
  }
}

bool pirLastState = false; // ใช้ตรวจการเปลี่ยนสถานะ เพื่อ log เฉพาะตอนเปลี่ยนจริง

void setup() {
  Serial.begin(115200);

  // ใช้ INPUT_PULLDOWN แทน INPUT เฉยๆ กันขา PIR ลอย (floating) เวลาไม่มีสัญญาณ
  // ถ้าใช้ INPUT เฉยๆ แล้วขาลอย อาจอ่านค่าสุ่ม/ค้างเป็น HIGH ทำให้ดูเหมือน "ตรวจจับไม่ได้" หรือขึ้นๆ ลงๆ เอง
  pinMode(PIN_PIR, INPUT_PULLDOWN);
  pinMode(PIN_LDR, INPUT);
  pinMode(PIN_BTN, INPUT_PULLUP);

  pzemSerial.begin(9600, SERIAL_8N1, PZEM_RX_PIN, PZEM_TX_PIN);

  // เผื่อจอไม่เจอ ให้ยังพิมพ์ error ออก Serial แทนที่จะค้างเงียบๆ
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("SSD1306 allocation failed! ตรวจสาย SDA/SCL และ address 0x3C");
    for (;;) {
      delay(1000);
    }
  }

  // เชื่อมต่อ WiFi พร้อม timeout กันค้าง
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  unsigned long wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
    if (millis() - wifiStart > 15000) { // รอสูงสุด 15 วินาที
      Serial.println("\nWiFi connect timeout! กำลัง restart...");
      ESP.restart();
    }
  }
  Serial.println("\nWiFi Connected!");
  Serial.println(WiFi.localIP());

  // หมายเหตุ: PIR sensor ใน Wokwi เป็นอุปกรณ์จำลองที่ต้อง "คลิกที่ตัวเซนเซอร์"
  // บนหน้าจอ simulator ตอนรันอยู่ ถึงจะจำลองการมีคนเดินผ่าน (มันไม่ทริกเกอร์เองอัตโนมัติ)
  Serial.println("Tip: PIR ใน Wokwi ต้องคลิกที่ตัวเซนเซอร์ตอนรัน simulation ถึงจะจำลองว่ามีคนได้");
}

void loop() {
  // 1. อ่านค่าอุปกรณ์ฮาร์ดแวร์
  int pirSignal = digitalRead(PIN_PIR);
  int ldrValue = analogRead(PIN_LDR);
  updateButton(); // อ่านปุ่มทุกรอบ ไม่ใช่เฉพาะตอนส่ง

  bool isOccupied = (pirSignal == HIGH);

  // Log เฉพาะตอนสถานะ "มีคน/ไม่มีคน" เปลี่ยนจริงๆ ใช้เช็คใน Serial Monitor
  // ว่าโค้ดอ่านขา PIR ได้ถูกต้องหรือเปล่า แยกปัญหาจากเรื่องคลิกจำลองใน Wokwi
  if (isOccupied != pirLastState) {
    pirLastState = isOccupied;
    Serial.println(isOccupied ? "PIR: motion detected (มีคน)" : "PIR: no motion (ไม่มีคน)");
  }

  // 2. อ่านค่าไฟฟ้าจริงจาก PZEM-004T ผ่าน Modbus RTU (วินาทีละครั้ง เท่าที่เซนเซอร์อัปเดต)
  if (millis() - lastPzemRead >= pzemInterval) {
    lastPzemRead = millis();
    pzemOk = pzemRead(pzem); // อ่านไม่ผ่านก็เก็บค่าเก่าไว้ แล้วโชว์สถานะ error

    if (pzemOk) {
      Serial.printf("PZEM: V=%.1fV I=%.3fA P=%.1fW E=%.0fWh F=%.1fHz PF=%.2f%s\n",
                    pzem.voltage, pzem.current, pzem.power, pzem.energy,
                    pzem.frequency, pzem.pf, pzem.alarm ? " ALARM!" : "");
    }
  }

  // 3. แสดงผลบนหน้าจอ OLED
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);

  display.setCursor(0, 0);
  display.println("SMART DESK TEST");

  display.setCursor(0, 16);
  display.print("Status : ");
  display.println(isOccupied ? "Me Khon Nang" : "Mai Me Khon");

  display.setCursor(0, 28);
  display.print("Light  : "); display.println(ldrValue);

  if (pzemOk) {
    display.setCursor(0, 40);
    display.print("V "); display.print(pzem.voltage, 1);
    display.print("  I "); display.println(pzem.current, 2);

    display.setCursor(0, 52);
    display.print("P "); display.print(pzem.power, 1);
    display.print("W E "); display.print((int)pzem.energy); display.println("Wh");
  } else {
    display.setCursor(0, 40);
    display.println("PZEM: NO DATA");
    display.setCursor(0, 52);
    display.println("check UART 16/17");
  }

  display.display();

  // 4. ส่งข้อมูลเข้า Supabase (ส่งทุก 3 วินาที)
  if (millis() - lastSendTime >= sendInterval) {
    lastSendTime = millis();

    if (WiFi.status() == WL_CONNECTED) {
      WiFiClientSecure secureClient;
      // ข้ามการตรวจ certificate เพื่อความง่ายตอนทดลอง/จำลองใน Wokwi
      // ก่อนใช้งานจริงควรฝัง root CA ของ Supabase (DigiCert/Let's Encrypt) แทนการ setInsecure()
      secureClient.setInsecure();

      HTTPClient http;
      http.setConnectTimeout(5000); // กันค้างตอนเน็ตมีปัญหา
      http.setTimeout(5000);

      // Supabase REST endpoint: <project_url>/rest/v1/<table_name>
      String endpoint = String(supabaseUrl) + "/rest/v1/" + supabaseTable;
      http.begin(secureClient, endpoint);

      // Header ที่ Supabase ต้องการสำหรับ REST API (PostgREST)
      http.addHeader("Content-Type", "application/json");
      http.addHeader("apikey", supabaseAnonKey);
      http.addHeader("Authorization", "Bearer " + String(supabaseAnonKey));
      // return=minimal ให้ Supabase ไม่ต้องส่ง row ที่เพิ่งสร้างกลับมา ประหยัด bandwidth/เวลา
      http.addHeader("Prefer", "return=minimal");

      bool buttonPressed = buttonLatched;

      // ชื่อ field เป็น snake_case ให้ตรงกับชื่อคอลัมน์ที่จะสร้างในตาราง Supabase
      String jsonPayload = "{";
      jsonPayload += "\"is_occupied\":" + String(isOccupied ? "true" : "false") + ",";
      jsonPayload += "\"light_value\":" + String(ldrValue) + ",";
      jsonPayload += "\"button_pressed\":" + String(buttonPressed ? "true" : "false") + ",";
      jsonPayload += "\"pzem_ok\":" + String(pzemOk ? "true" : "false") + ",";
      jsonPayload += "\"voltage\":" + String(pzem.voltage, 1) + ",";
      jsonPayload += "\"current_amp\":" + String(pzem.current, 3) + ",";
      jsonPayload += "\"power_watt\":" + String(pzem.power, 1) + ",";
      jsonPayload += "\"energy_wh\":" + String(pzem.energy, 0) + ",";
      jsonPayload += "\"frequency_hz\":" + String(pzem.frequency, 1) + ",";
      jsonPayload += "\"power_factor\":" + String(pzem.pf, 2);
      jsonPayload += "}";

      int httpCode = http.POST(jsonPayload);
      Serial.print("Supabase POST Code: ");
      Serial.println(httpCode);

      // Supabase/PostgREST ตอบ 201 (Created) ตอน insert สำเร็จ
      // เช็คช่วง 2xx แทนแค่ "httpCode > 0" เพราะ 4xx/5xx ก็เป็นค่ามากกว่า 0 เหมือนกัน
      // แต่หมายถึง insert ไม่สำเร็จ (เช่น RLS policy ไม่อนุญาต, apikey ผิด, ชื่อคอลัมน์ไม่ตรง)
      if (httpCode >= 200 && httpCode < 300) {
        buttonLatched = false; // เคลียร์เฉพาะตอนส่งออกไปสำเร็จจริง จะได้ไม่ทำการกดหาย
      } else {
        Serial.print("POST failed. Response body: ");
        Serial.println(http.getString()); // ดู error message จาก Supabase ตรงนี้ได้เลย
      }

      http.end();
    } else {
      // WiFi หลุดกลางทาง: ลอง reconnect แทนที่จะเงียบไปเฉยๆ
      Serial.println("WiFi disconnected, retrying...");
      if (millis() - lastWifiRetry >= wifiRetryInterval) {
        lastWifiRetry = millis();
        WiFi.disconnect();
        WiFi.begin(ssid, password);
      }
    }
  }

  delay(100);
}