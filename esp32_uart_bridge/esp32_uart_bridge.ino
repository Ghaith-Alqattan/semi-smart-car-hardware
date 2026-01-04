#include <Arduino.h>
#include <WiFi.h>

// ===== WiFi creds =====
const char* SSID = "Moza";
const char* PASS = "moza1123";

// ===== TCP server =====
const uint16_t TCP_PORT = 3333;

// ===== UART2 pins (ESP32 <-> Arduino Mega Serial1) =====
static const int UART_RX = 16;
static const int UART_TX = 17;

WiFiServer server(TCP_PORT);
WiFiClient client;

static unsigned long lastWiFiPrint = 0;

void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(SSID, PASS);

  Serial.print("Connecting to WiFi: ");
  Serial.println(SSID);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");
    if (millis() - start > 15000) {
      Serial.println("\nWiFi connect timeout. Retrying...");
      WiFi.disconnect(true);
      delay(300);
      WiFi.begin(SSID, PASS);
      start = millis();
    }
  }

  Serial.println("\n✅ WiFi connected!");
  Serial.print("ESP32 IP: ");
  Serial.println(WiFi.localIP());
  Serial.print("Gateway: ");
  Serial.println(WiFi.gatewayIP());
  Serial.print("RSSI: ");
  Serial.println(WiFi.RSSI());

  server.begin();
  server.setNoDelay(true);
  Serial.print("✅ TCP server started on port ");
  Serial.println(TCP_PORT);
}

void setup() {
  Serial.begin(115200);
  delay(200);

  Serial2.begin(115200, SERIAL_8N1, UART_RX, UART_TX);
  Serial.println("UART2 started at 115200 (RX=16, TX=17)");

  connectWiFi();
}

void handleClientBridge() {
  // TCP -> UART
  while (client.available()) {
    int b = client.read();
    if (b >= 0) Serial2.write((uint8_t)b);
  }

  // UART -> TCP
  while (Serial2.available()) {
    int b = Serial2.read();
    if (b >= 0) client.write((uint8_t)b);
  }
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - lastWiFiPrint > 1000) {
      lastWiFiPrint = millis();
      Serial.println("⚠️ WiFi lost. Reconnecting...");
    }
    WiFi.disconnect();
    delay(200);
    connectWiFi();
  }

  if (!client || !client.connected()) {
    WiFiClient newClient = server.available();
    if (newClient) {
      if (client) client.stop();
      client = newClient;
      client.setNoDelay(true);

      Serial.println("✅ Laptop connected to TCP bridge.");
      Serial.print("Client IP: ");
      Serial.println(client.remoteIP());
    }
    delay(2);
    return;
  }

  handleClientBridge();
  delay(1);

  if (!client.connected()) {
    Serial.println("❌ Laptop disconnected.");
    client.stop();
  }
}
