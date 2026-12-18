/*
  Flash this on EACH of your 6 ESP32 boards, ONE AT A TIME,
  before flashing the real firmware. Open Serial Monitor
  (115200 baud) and note down the MAC address it prints.
  Write it on a sticker on the board — you'll need it to
  configure the PREVIOUS node's nextHopMac[].

  FIXED VERSION: reads the MAC directly from the chip's
  factory-programmed efuse instead of via WiFi.macAddress(),
  which can read all-zeros if called before the WiFi radio
  has finished powering up.
*/
#include <WiFi.h>
#include "esp_mac.h"

void setup() {
  Serial.begin(115200);
  delay(2000);   // give the Serial Monitor time to connect and catch this output

  WiFi.mode(WIFI_STA);
  delay(100);

  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);

  Serial.println();
  Serial.println("========================================");
  Serial.printf("This board's MAC address: %02X:%02X:%02X:%02X:%02X:%02X\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  Serial.println("========================================");
}

void loop() {
  // Reprint every 3 seconds in case you opened Serial Monitor late
  static uint8_t mac[6];
  static bool first = true;
  if (first) {
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    first = false;
  }
  delay(3000);
  Serial.printf("MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}
