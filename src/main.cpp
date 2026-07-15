#include <Arduino.h>
#include <WiFi.h>
#include <array>
#include <math.h>

#include <ArduinoJson.h>
#include <Arduino_MQTT_Client.h>
#include <Server_Side_RPC.h>
#include <Attribute_Request.h>
#include <Shared_Attribute_Update.h>
#include <ThingsBoard.h>

#include <Adafruit_BME280.h>
#include <LiquidCrystal_I2C.h>

// ================================================================
// 1. Cấu hình WiFi, ThingsBoard, cảm biến và chu kỳ hoạt động
// ================================================================
constexpr char WIFI_SSID[]        = "nguyenvu";
constexpr char WIFI_PASSWORD[]    = "12345678";
constexpr char TOKEN[]            = "xHkTFIPlWg9IRdN9tGIK";
constexpr char THINGSBOARD_SERVER[] = "thingsboard.cloud";
constexpr uint16_t THINGSBOARD_PORT = 1883U;

constexpr uint32_t SERIAL_DEBUG_BAUD = 115200U;
constexpr uint32_t MAX_MESSAGE_SIZE  = 1024U;

constexpr uint8_t BME280_ADDR_1 = 0x76;
constexpr uint8_t BME280_ADDR_2 = 0x77;

// Chu kỳ mặc định
uint32_t sendInterval        = 5000U;   // telemetry mỗi 5 giây
constexpr uint32_t lcdInterval       = 1000U;   // LCD cập nhật mỗi 1 giây
constexpr uint32_t attributeInterval = 15000U;  // gửi attributes mỗi 15 giây

// Cấu hình có thể điều khiển từ ThingsBoard
float tempThreshold = 35.0F;
bool lcdBacklightOn = true;

// Dùng cho request attributes
constexpr size_t MAX_ATTRIBUTES = 3U;
constexpr uint64_t REQUEST_TIMEOUT_MICROSECONDS = 5000000ULL;

// Tên key trên ThingsBoard
constexpr char SEND_INTERVAL_ATTR[]  = "sendInterval";
constexpr char TEMP_THRESHOLD_ATTR[] = "tempThreshold";
constexpr char LCD_BACKLIGHT_ATTR[]  = "lcdBacklight";

// ================================================================
// 2. Khởi tạo các đối tượng chính
// ================================================================
WiFiClient wifiClient;
Arduino_MQTT_Client mqttClient(wifiClient);

// Khai báo các API module của ThingsBoard
Server_Side_RPC<2U, 5U> rpc;
Attribute_Request<2U, MAX_ATTRIBUTES> attr_request;
Shared_Attribute_Update<1U, MAX_ATTRIBUTES> shared_update;

const std::array<IAPI_Implementation*, 3U> apis = {
  &rpc,
  &attr_request,
  &shared_update
};

ThingsBoard tb(mqttClient, MAX_MESSAGE_SIZE, Default_Max_Stack_Size, apis);

Adafruit_BME280 bme;
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ================================================================
// 3. Biến trạng thái hệ thống
// ================================================================
uint32_t lastTelemetrySend = 0U;
uint32_t lastAttributeSend = 0U;
uint32_t lastLcdUpdate     = 0U;

bool forceTelemetrySend = true;
bool configChanged      = true;

// ================================================================
// 4. Danh sách shared attributes cần lắng nghe
// ================================================================
constexpr std::array<const char*, 3U> SHARED_ATTRIBUTES_LIST = {
  SEND_INTERVAL_ATTR,
  TEMP_THRESHOLD_ATTR,
  LCD_BACKLIGHT_ATTR
};

// ================================================================
// 5. Khai báo trước hàm
// ================================================================
void showLcdMessage(const char* line1, const char* line2 = "");
void applyLcdBacklight();
void initWiFi();
bool reconnectWiFi();
bool initBME280();
void updateLCD(float temp, float hum, float press, bool tempAlarm);
void sendTelemetry(float temp, float hum, float press, bool tempAlarm);
void sendAttributes();
void processSharedAttributes(const JsonObjectConst &data);
void requestTimedOut();

void processSetLcdBacklight(const JsonVariantConst &data, JsonDocument &response);
void processForceReadNow(const JsonVariantConst &data, JsonDocument &response);

// ================================================================
// 6. Callback cho shared attributes và RPC
// ================================================================
const Shared_Attribute_Callback<MAX_ATTRIBUTES> attributes_callback(
  &processSharedAttributes,
  SHARED_ATTRIBUTES_LIST.cbegin(),
  SHARED_ATTRIBUTES_LIST.cend()
);

const Attribute_Request_Callback<MAX_ATTRIBUTES> attribute_shared_request_callback(
  &processSharedAttributes,
  REQUEST_TIMEOUT_MICROSECONDS,
  &requestTimedOut,
  SHARED_ATTRIBUTES_LIST
);

const std::array<RPC_Callback, 2U> callbacks = {
  RPC_Callback{ "setLcdBacklight", processSetLcdBacklight },
  RPC_Callback{ "forceReadNow", processForceReadNow }
};

// ================================================================
// 7. Các hàm hỗ trợ
// ================================================================
void showLcdMessage(const char* line1, const char* line2) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(line1);
  lcd.setCursor(0, 1);
  lcd.print(line2);
}

void applyLcdBacklight() {
  if (lcdBacklightOn) {
    lcd.backlight();
  } else {
    lcd.noBacklight();
  }
}

void initWiFi() {
  showLcdMessage("Connecting WiFi", "Please wait...");
  Serial.print("Connecting to WiFi: ");
  Serial.println(WIFI_SSID);

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println();
  Serial.println("WiFi connected");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());

  showLcdMessage("WiFi Connected", WiFi.localIP().toString().c_str());
  delay(1500);
}

bool reconnectWiFi() {
  if (WiFi.status() == WL_CONNECTED) {
    return true;
  }

  Serial.println("WiFi disconnected, reconnecting...");
  showLcdMessage("WiFi Lost", "Reconnecting...");

  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  uint8_t retry = 0;
  while (WiFi.status() != WL_CONNECTED && retry < 20) {
    delay(500);
    Serial.print(".");
    retry++;
  }

  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("WiFi reconnected");
    showLcdMessage("WiFi Reconnected", WiFi.localIP().toString().c_str());
    delay(1000);
    return true;
  }

  Serial.println("WiFi reconnect failed");
  return false;
}

bool initBME280() {
  if (bme.begin(BME280_ADDR_1)) {
    Serial.println("BME280 found at 0x76");
    return true;
  }

  if (bme.begin(BME280_ADDR_2)) {
    Serial.println("BME280 found at 0x77");
    return true;
  }

  Serial.println("BME280 not found");
  return false;
}

void updateLCD(float temp, float hum, float press, bool tempAlarm) {
  applyLcdBacklight();

  char line1[17];
  char line2[17];

  snprintf(line1, sizeof(line1), "T:%4.1fC H:%2.0f%%", temp, hum);
  snprintf(line2, sizeof(line2), "P:%5.1f %s", press, tempAlarm ? "ALM" : "OK");

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(line1);
  lcd.setCursor(0, 1);
  lcd.print(line2);
}

void sendTelemetry(float temp, float hum, float press, bool tempAlarm) {
  tb.sendTelemetryData("temperature", temp);
  tb.sendTelemetryData("humidity", hum);
  tb.sendTelemetryData("pressure", press);
  tb.sendTelemetryData("tempAlarm", tempAlarm);
  tb.sendTelemetryData("uptimeSec", static_cast<uint32_t>(millis() / 1000U));

  Serial.println("Telemetry sent to ThingsBoard");
}

void sendAttributes() {
  String ssid = WiFi.SSID();
  String ip   = WiFi.localIP().toString();
  String bssid = WiFi.BSSIDstr();
  String mac   = WiFi.macAddress();

  tb.sendAttributeData("wifiSsid", ssid.c_str());
  tb.sendAttributeData("localIp", ip.c_str());
  tb.sendAttributeData("bssid", bssid.c_str());
  tb.sendAttributeData("macAddress", mac.c_str());
  tb.sendAttributeData("rssi", WiFi.RSSI());
  tb.sendAttributeData("channel", WiFi.channel());

  tb.sendAttributeData(SEND_INTERVAL_ATTR, static_cast<uint32_t>(sendInterval));
  tb.sendAttributeData(TEMP_THRESHOLD_ATTR, tempThreshold);
  tb.sendAttributeData(LCD_BACKLIGHT_ATTR, lcdBacklightOn);

  Serial.println("Attributes sent to ThingsBoard");
}

void processSharedAttributes(const JsonObjectConst &data) {
  for (auto it = data.begin(); it != data.end(); ++it) {
    const char* key = it->key().c_str();

    if (strcmp(key, SEND_INTERVAL_ATTR) == 0) {
      uint32_t newInterval = it->value().as<uint32_t>();
      if (newInterval >= 1000U && newInterval <= 60000U) {
        sendInterval = newInterval;
        Serial.print("Updated sendInterval: ");
        Serial.println(sendInterval);
      }
    } 
    else if (strcmp(key, TEMP_THRESHOLD_ATTR) == 0) {
      float newThreshold = it->value().as<float>();
      if (newThreshold >= -40.0F && newThreshold <= 100.0F) {
        tempThreshold = newThreshold;
        Serial.print("Updated tempThreshold: ");
        Serial.println(tempThreshold);
      }
    } 
    else if (strcmp(key, LCD_BACKLIGHT_ATTR) == 0) {
      lcdBacklightOn = it->value().as<bool>();
      applyLcdBacklight();
      Serial.print("Updated lcdBacklight: ");
      Serial.println(lcdBacklightOn ? "true" : "false");
    }
  }

  configChanged = true;
}

void requestTimedOut() {
  Serial.printf(
    "Shared attribute request timed out after %llu microseconds\n",
    REQUEST_TIMEOUT_MICROSECONDS
  );
}

void processSetLcdBacklight(const JsonVariantConst &data, JsonDocument &response) {
  bool newState = lcdBacklightOn;

  if (data.is<bool>()) {
    newState = data.as<bool>();
  } else if (data["state"].is<bool>()) {
    newState = data["state"].as<bool>();
  }

  lcdBacklightOn = newState;
  applyLcdBacklight();
  configChanged = true;

  StaticJsonDocument<64> responseDoc;
  responseDoc["lcdBacklight"] = lcdBacklightOn;
  responseDoc["status"] = "ok";
  response.set(responseDoc);

  Serial.print("RPC setLcdBacklight -> ");
  Serial.println(lcdBacklightOn ? "true" : "false");
}

void processForceReadNow(const JsonVariantConst &data, JsonDocument &response) {
  (void)data;

  forceTelemetrySend = true;

  StaticJsonDocument<64> responseDoc;
  responseDoc["status"] = "queued";
  responseDoc["message"] = "Telemetry will be sent immediately";
  response.set(responseDoc);

  Serial.println("RPC forceReadNow received");
}

// ================================================================
// 8. setup()
// ================================================================
void setup() {
  Serial.begin(SERIAL_DEBUG_BAUD);
  delay(1000);

  lcd.init();
  lcd.backlight();
  showLcdMessage("Booting System", "ESP32 + BME280");

  initWiFi();

  if (!initBME280()) {
    showLcdMessage("BME280 Error", "Check wiring");
    while (true) {
      delay(100);
    }
  }

  showLcdMessage("System Ready", "Waiting Cloud");
  delay(1500);
}

// ================================================================
// 9. loop()
// ================================================================
void loop() {
  delay(10);

  if (!reconnectWiFi()) {
    return;
  }

  if (!tb.connected()) {
    Serial.print("Connecting to ThingsBoard: ");
    Serial.println(THINGSBOARD_SERVER);

    if (!tb.connect(THINGSBOARD_SERVER, TOKEN, THINGSBOARD_PORT)) {
      Serial.println("Failed to connect to ThingsBoard");
      showLcdMessage("TB Connect Fail", "Retrying...");
      return;
    }

    Serial.println("Connected to ThingsBoard");
    showLcdMessage("TB Connected", "Cloud Ready");

    if (!rpc.RPC_Subscribe(callbacks.cbegin(), callbacks.cend())) {
      Serial.println("Failed to subscribe RPC");
      return;
    }

    if (!shared_update.Shared_Attributes_Subscribe(attributes_callback)) {
      Serial.println("Failed to subscribe shared attributes");
      return;
    }

    if (!attr_request.Shared_Attributes_Request(attribute_shared_request_callback)) {
      Serial.println("Failed to request shared attributes");
      return;
    }

    sendAttributes();
    forceTelemetrySend = true;
    configChanged = true;
  }

  float temp  = bme.readTemperature();
  float hum   = bme.readHumidity();
  float press = bme.readPressure() / 100.0F;

  if (isnan(temp) || isnan(hum) || isnan(press)) {
    Serial.println("Sensor read failed");
    showLcdMessage("Sensor Error", "Read failed");
    tb.loop();
    return;
  }

  bool tempAlarm = temp >= tempThreshold;

  Serial.print("Temp: ");
  Serial.print(temp);
  Serial.print(" C, Hum: ");
  Serial.print(hum);
  Serial.print(" %, Press: ");
  Serial.print(press);
  Serial.println(" hPa");

  if (millis() - lastLcdUpdate >= lcdInterval) {
    lastLcdUpdate = millis();
    updateLCD(temp, hum, press, tempAlarm);
  }

  if ((millis() - lastTelemetrySend >= sendInterval) || forceTelemetrySend) {
    lastTelemetrySend = millis();
    forceTelemetrySend = false;
    sendTelemetry(temp, hum, press, tempAlarm);
  }

  if ((millis() - lastAttributeSend >= attributeInterval) || configChanged) {
    lastAttributeSend = millis();
    configChanged = false;
    sendAttributes();
  }

  tb.loop();
}