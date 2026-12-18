/*
  ============================================================
  BIO MESH — Soldier / Relay Node Firmware  (for Nodes 1, 2, 4, 5)
  ============================================================
  ONE sketch is used on your ESP32 boards for Nodes 1, 2, 4, 5.
  What a board does is controlled ONLY by the CONFIG block
  below — change those lines per board, nothing else in the
  file needs to change.

  Node 3 is the ESP8266 board and uses a DIFFERENT sketch:
  BioMesh_Node3_ESP8266.ino  (same idea, different WiFi library)

  Node 6 (the dashboard) uses a DIFFERENT sketch:
  BioMesh_Node6_Dashboard.ino

  HOW DATA MOVES (bucket-brigade, not flood-mesh anymore):
    Node 1 (real sensors)
      -> Node 2 (dummy sensors)
        -> Node 3 (dummy sensors)
          -> Node 4 (relay only)
            -> Node 5 (relay only)
              -> Node 6 (dashboard)

  Every node passes forward whatever it receives from the node
  before it, and — if it has a soldier attached — ALSO sends
  its own soldier's reading. Like a bucket brigade: everyone
  passes the bucket along, and can add their own water to it.

  WHY ESP-NOW INSTEAD OF nRF24:
  ESP-NOW is a feature already built into every ESP32's WiFi
  chip. It lets two boards talk directly to each other over
  radio, with no WiFi router and no internet — like a
  walkie-talkie. It's the direct WiFi-only replacement for
  what nRF24 was doing before.
  ============================================================
*/

#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>

// ============================================================
// CONFIG — CHANGE ONLY THIS BLOCK FOR EACH BOARD, THEN FLASH
// ============================================================
#define NODE_ID        5        // 1, 2, 3, 4, or 5 — this board's number
#define HAS_SENSOR     0        // 1 = a soldier is attached here, 0 = pure relay (Nodes 4 & 5)
#define SENSOR_REAL    0        // 1 = real working MAX30102+MPU6050 (ONLY Node 1 should set this to 1)
                                 // 0 = dummy/simulated soldier data (Nodes 2 & 3)

// Next-hop MAC address = the MAC of the board THIS node sends to.
//   Node 1 -> Node 2's MAC        Node 2 -> Node 3's MAC
//   Node 3 -> Node 4's MAC        Node 4 -> Node 5's MAC
//   Node 5 -> Node 6's MAC
// Find each board's MAC by flashing it once with a sketch that
// prints WiFi.macAddress() in setup() — see the setup guide.
uint8_t nextHopMac[6] = {0x28, 0x56, 0x2F, 0x72, 0xF4, 0xAC}; // <-- REPLACE with the real MAC
// ============================================================

#if HAS_SENSOR && SENSOR_REAL
  #include <MAX30105.h>       // SparkFun MAX3010x Pulse and Proximity Sensor Library
  #include "heartRate.h"      // comes bundled with the library above
  #include <Adafruit_MPU6050.h>
  #include <Adafruit_Sensor.h>
  MAX30105 particleSensor;
  Adafruit_MPU6050 mpu;
#endif

// Packet structure — MUST be byte-for-byte identical on every
// board, including Node 6's sketch.
typedef struct SoldierPacket {
  uint8_t  soldierId;      // which soldier this reading belongs to (1, 2, or 3)
  float    heartRate;      // beats per minute
  float    spo2;           // % (approximate)
  float    motionMag;      // how much the soldier is moving (0 = perfectly still)
  bool     isDanger;       // true only if BOTH heart rate AND motion look wrong
  uint32_t seq;            // increasing packet number (lets the dashboard spot drops)
  uint32_t originMillis;   // when this reading was taken, at the source node
} SoldierPacket;

SoldierPacket myPacket;      // this node's own soldier reading (only used if HAS_SENSOR)
uint32_t packetCounter = 0;

// ================= REAL SENSOR FUSION (Node 1 only) =================
#if HAS_SENSOR && SENSOR_REAL
const byte RATE_SIZE = 4;
byte rates[RATE_SIZE];
byte rateSpot = 0;
long lastBeat = 0;
float beatsPerMinute;
int beatAvg = 0;

unsigned long stillSince = 0;
const float STILL_THRESHOLD       = 0.15;    // accel deviation below this = "still"
const float FALL_THRESHOLD        = 2.2;     // accel spike above this = "fall impact"
const unsigned long STILL_TIME_MS = 15000;   // 15s motionless = suspicious
const int HR_LOW  = 40;
const int HR_HIGH = 150;
unsigned long hrAbnormalSince = 0;
const unsigned long HR_CONFIRM_MS = 5000;    // HR must stay abnormal 5s to count

void setupSensors() {
  Wire.begin();

  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("MAX30102 not found — check wiring");
  } else {
    particleSensor.setup();
    particleSensor.setPulseAmplitudeRed(0x0A);
    particleSensor.setPulseAmplitudeGreen(0);
  }

  if (!mpu.begin()) {
    Serial.println("MPU6050 not found — check wiring");
  } else {
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }
}

void readRealSensors() {
  // --- Heart rate: beat detection on the IR channel ---
  long irValue = particleSensor.getIR();
  if (checkForBeat(irValue)) {
    long delta = millis() - lastBeat;
    lastBeat = millis();
    beatsPerMinute = 60 / (delta / 1000.0);
    if (beatsPerMinute > 20 && beatsPerMinute < 255) {
      rates[rateSpot++] = (byte)beatsPerMinute;
      rateSpot %= RATE_SIZE;
      beatAvg = 0;
      for (byte x = 0; x < RATE_SIZE; x++) beatAvg += rates[x];
      beatAvg /= RATE_SIZE;
    }
  }
  bool fingerPresent = irValue > 50000;

  // --- Motion: accel magnitude vs. gravity (1g = standing still) ---
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  float mag = sqrt(a.acceleration.x * a.acceleration.x +
                    a.acceleration.y * a.acceleration.y +
                    a.acceleration.z * a.acceleration.z) / 9.81; // convert to g
  float deviation = fabs(mag - 1.0);

  bool fallDetected = deviation > FALL_THRESHOLD;
  bool isStillNow = deviation < STILL_THRESHOLD;
  if (isStillNow) {
    if (stillSince == 0) stillSince = millis();
  } else {
    stillSince = 0;
  }
  bool prolongedStill = (stillSince != 0) && (millis() - stillSince > STILL_TIME_MS);
  bool motionSuspicious = fallDetected || prolongedStill;

  // --- HR abnormal, sustained (avoids single noisy readings triggering alerts) ---
  int hr = fingerPresent ? beatAvg : 0;
  bool hrAbnormalNow = fingerPresent && hr > 0 && (hr < HR_LOW || hr > HR_HIGH);
  if (hrAbnormalNow) {
    if (hrAbnormalSince == 0) hrAbnormalSince = millis();
  } else {
    hrAbnormalSince = 0;
  }
  bool hrConfirmedAbnormal = (hrAbnormalSince != 0) && (millis() - hrAbnormalSince > HR_CONFIRM_MS);

  // --- Fusion rule: only alert if BOTH motion AND heart rate say something's wrong ---
  bool danger = motionSuspicious && hrConfirmedAbnormal;

  myPacket.soldierId    = NODE_ID;
  myPacket.heartRate    = fingerPresent ? hr : 0;
  myPacket.spo2         = fingerPresent ? 97.0 : 0;   // placeholder — add real SpO2 math later if needed
  myPacket.motionMag    = deviation;
  myPacket.isDanger     = danger;
  myPacket.seq          = ++packetCounter;
  myPacket.originMillis = millis();
}
#endif

// ================= DUMMY SENSOR SIMULATION (Nodes 2 & 3) =================
#if HAS_SENSOR && !SENSOR_REAL
void readDummySensors() {
  // Healthy baseline with small random wobble so the dashboard doesn't look frozen.
  float simulatedHR = 72 + random(-4, 5);
  float simulatedMotion = 0.05 + (random(0, 10) / 100.0);
  bool danger = false;

  // DEMO TRIGGER: hold this board's BOOT button (GPIO0) LOW to fake a danger
  // alert live in front of the judges, without needing working sensors.
  pinMode(0, INPUT_PULLUP);
  if (digitalRead(0) == LOW) {
    simulatedHR = 165;
    simulatedMotion = 0.02; // motionless
    danger = true;
  }

  myPacket.soldierId    = NODE_ID;
  myPacket.heartRate    = simulatedHR;
  myPacket.spo2         = 97;
  myPacket.motionMag    = simulatedMotion;
  myPacket.isDanger     = danger;
  myPacket.seq          = ++packetCounter;
  myPacket.originMillis = millis();
}
#endif

// ================= ESP-NOW send / receive =================
// NOTE: these callback signatures match ESP32 Arduino core v3.x (IDF5).
// If you're on an older core (v2.x), see the commented alternative below.
void onDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  // Optional debug: Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Sent OK" : "Send FAIL");
}

void onDataRecv(const esp_now_recv_info *info, const uint8_t *incomingData, int len) {
  if (len != sizeof(SoldierPacket)) return;
  SoldierPacket received;
  memcpy(&received, incomingData, sizeof(received));

  // Relay it straight to the next hop, unchanged.
  esp_now_send(nextHopMac, (uint8_t *)&received, sizeof(received));
  Serial.printf("Relayed soldier %d (danger=%d) onward\n", received.soldierId, received.isDanger);
}

void setup() {
  Serial.begin(115200);
  randomSeed(analogRead(0));

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }
  esp_now_register_send_cb(onDataSent);
  esp_now_register_recv_cb(onDataRecv);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, nextHopMac, 6);
  peerInfo.channel = 1;       // must match the channel used on every board
  peerInfo.encrypt = false;
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Failed to add peer — check nextHopMac");
  }

#if HAS_SENSOR && SENSOR_REAL
  setupSensors();
#endif

  Serial.printf("Node %d ready. HAS_SENSOR=%d SENSOR_REAL=%d\n", NODE_ID, HAS_SENSOR, SENSOR_REAL);
}

void loop() {
#if HAS_SENSOR
  static unsigned long lastSend = 0;
  if (millis() - lastSend > 1000) {   // send this node's own soldier reading once a second
    lastSend = millis();
    #if SENSOR_REAL
      readRealSensors();
    #else
      readDummySensors();
    #endif
    esp_now_send(nextHopMac, (uint8_t *)&myPacket, sizeof(myPacket));
  }
#endif
  // Pure relay nodes (4 & 5) don't need anything here —
  // all their work happens automatically inside onDataRecv().
}
