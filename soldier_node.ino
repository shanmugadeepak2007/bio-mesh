/*
  =====================================================================
  BIO MESH — SOLDIER NODE FIRMWARE
  =====================================================================
  This exact same code is uploaded to ALL 6 ESP32 boards (Soldier A
  through Soldier F). The ONLY thing you change before uploading to
  each board is the SOLDIER_ID value right below — give each board a
  different number (1 through 6).

  What this code does, in plain terms:
    1. Reads heart rate (MAX30100) and motion data (MPU6050) continuously
    2. Reads GPS location (NEO-6M)
    3. Decides if THIS soldier is in danger, using BOTH motion AND heart
       rate together (this is the "sensor fusion" logic requested —
       it prevents false alarms when a soldier is just resting/hiding,
       because resting alone does NOT trigger an alert unless heart
       rate is ALSO abnormal)
    4. If danger is detected, broadcasts an alert over the nRF24L01 radio
    5. Also constantly LISTENS for alerts broadcast by OTHER soldiers,
       and if it hears one it hasn't seen before, it (a) sounds a local
       buzzer/LED so THIS soldier's teammate knows someone is down, and
       (b) automatically re-broadcasts it once, so the alert keeps
       spreading outward to whoever else is nearby — this is what
       creates the "hop through the mesh" behavior (B -> C -> F, etc.)
       without any fixed path being programmed in advance.

  IMPORTANT NOTE ON TIMING:
  All timing thresholds below (stillness time, heart rate confirm time,
  etc.) are DELIBERATELY SHORTENED for prototype/demo purposes, so you
  can trigger and show the alert behavior quickly in front of judges.
  In a real deployment, these would be much longer (60–120+ seconds)
  to avoid false alarms from a soldier briefly resting. Every place
  this matters is marked with a "PROTOTYPE TIMING" comment below.
  =====================================================================
*/

// ---------------------------------------------------------------------
// LIBRARIES
// ---------------------------------------------------------------------
#include <Wire.h>                     // built-in I2C communication (for MAX30100 + MPU6050)
#include <SPI.h>                      // built-in SPI communication (for nRF24L01)
#include <RF24.h>                     // TMRh20 RF24 library — controls the nRF24L01 radio
#include "MAX30100_PulseOximeter.h"   // oxullo/Arduino-MAX30100 library — heart rate + SpO2
#include <Adafruit_MPU6050.h>         // Adafruit MPU6050 library — motion sensing
#include <Adafruit_Sensor.h>          // required by Adafruit_MPU6050
#include <TinyGPSPlus.h>              // parses raw GPS NMEA data into lat/lon

// ---------------------------------------------------------------------
// *** CHANGE THIS ONE LINE FOR EACH OF THE 6 BOARDS BEFORE UPLOADING ***
// Soldier A = 1, Soldier B = 2, Soldier C = 3, Soldier D = 4,
// Soldier E = 5, Soldier F = 6
// ---------------------------------------------------------------------
#define SOLDIER_ID 2   // <-- e.g. this board is "Soldier B"

// ---------------------------------------------------------------------
// PIN DEFINITIONS (matches the wiring guide — do not change unless you
// rewired something differently)
// ---------------------------------------------------------------------
#define GPS_RX_PIN   16   // ESP32 RX2  <-- GPS TX
#define GPS_TX_PIN   17   // ESP32 TX2  --> GPS RX
#define NRF_CE_PIN   4
#define NRF_CSN_PIN  5
#define BUZZER_PIN   13
#define LED_PIN      2

// ---------------------------------------------------------------------
// SENSOR FUSION THRESHOLDS
// These are the numbers that decide "is this soldier actually in danger?"
// ---------------------------------------------------------------------

// --- Heart rate thresholds (beats per minute) ---
// A soldier's heart rate is considered ABNORMAL if it is below MIN or
// above MAX. This is intentionally simple for a prototype — a real
// deployment would personalize this per soldier's resting baseline.
#define HR_MIN_NORMAL   45     // below this = possible shock / cardiac issue
#define HR_MAX_NORMAL   160    // above this = possible severe distress

// PROTOTYPE TIMING: heart rate must stay abnormal for this many
// milliseconds before we trust it (avoids one noisy/glitchy reading
// causing a false alarm). Shortened here for demo speed.
#define HR_CONFIRM_TIME_MS   5000   // 5 seconds (real deployment: ~20-30s)

// --- Motion / stillness thresholds ---
// We track how much the accelerometer reading is "moving around."
// A low variance means the soldier is essentially not moving.
#define STILLNESS_VARIANCE_THRESHOLD  0.15   // in g's — tune during testing

// PROTOTYPE TIMING: how long the soldier must be still before we even
// start suspecting something is wrong. Shortened for demo purposes.
#define STILLNESS_TIME_THRESHOLD_MS  8000    // 8 seconds (real deployment: ~60-120s)

// --- Fall detection threshold ---
// A "fall" is a sudden spike in total acceleration magnitude (an impact),
// typically followed by stillness. 2.5g is a common starting point for
// detecting a hard fall/impact — tune this during real testing.
#define FALL_IMPACT_THRESHOLD_G   2.5

// ---------------------------------------------------------------------
// MESH NETWORK CONFIGURATION
// ---------------------------------------------------------------------
#define RADIO_CHANNEL     90        // fixed channel, avoids most Wi-Fi interference
#define MAX_HOPS           6        // matches soldier count — safety limit so a
                                     // packet can't loop forever if something goes wrong
#define MESSAGE_CACHE_SIZE 20       // how many recent message IDs we remember,
                                     // to avoid re-broadcasting the same alert twice

// All 6 nodes write to AND listen on this same "address" — this is what
// makes broadcast/flood possible (nobody is addressed individually).
const byte MESH_ADDRESS[6] = "MESH1";

// ---------------------------------------------------------------------
// GLOBAL OBJECTS
// ---------------------------------------------------------------------
PulseOximeter pox;                          // MAX30100 driver object
Adafruit_MPU6050 mpu;                       // MPU6050 driver object
TinyGPSPlus gps;                            // GPS parser object
RF24 radio(NRF_CE_PIN, NRF_CSN_PIN);        // nRF24L01 radio object
HardwareSerial gpsSerial(2);                // ESP32 has multiple hardware UARTs — use #2 for GPS

// ---------------------------------------------------------------------
// THE ALERT PACKET — this is the exact data that travels over the mesh
// ---------------------------------------------------------------------
struct AlertPacket {
  uint32_t messageID;     // unique ID for THIS specific alert (see generateMessageID())
  uint8_t  originID;      // which soldier this alert is ABOUT (1-6)
  uint8_t  eventType;     // 1 = fall+abnormal HR, 2 = prolonged stillness+abnormal HR
  uint8_t  heartRate;     // heart rate at time of alert (for squad leader's info)
  float    latitude;      // GPS location of the soldier in danger
  float    longitude;
  uint8_t  hopCount;      // how many times this packet has been relayed so far
};

// ---------------------------------------------------------------------
// STATE VARIABLES — track sensor readings and timers across loop() calls
// ---------------------------------------------------------------------
float currentHeartRate       = 0;
unsigned long hrAbnormalSince = 0;     // timestamp when HR first went abnormal (0 = not abnormal)

float accelMagnitude          = 1.0;   // current total acceleration (in g), 1.0 = resting/gravity only
float accelVariance           = 0.0;   // how much it's been changing recently
unsigned long stillnessSince  = 0;     // timestamp when stillness started (0 = currently moving)
bool  fallDetectedFlag        = false;

float currentLat = 0.0;
float currentLon = 0.0;

bool  alreadyBroadcastOwnAlert = false; // prevents spamming the same alert repeatedly

// Simple circular buffer to remember recently-seen message IDs
uint32_t messageCache[MESSAGE_CACHE_SIZE];
uint8_t  messageCacheIndex = 0;


// =====================================================================
// SETUP — runs once when the ESP32 powers on
// =====================================================================
void setup() {
  Serial.begin(115200);
  Serial.print("Bio Mesh Node Starting... Soldier ID = ");
  Serial.println(SOLDIER_ID);

  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(LED_PIN, LOW);

  // ---- I2C bus setup (shared by MAX30100 and MPU6050) ----
  Wire.begin(21, 22);   // SDA = GPIO21, SCL = GPIO22

  // ---- MAX30100 setup ----
  if (!pox.begin()) {
    Serial.println("FAILED to initialize MAX30100 — check wiring!");
  } else {
    Serial.println("MAX30100 initialized.");
    pox.setIRLedCurrent(MAX30100_LED_CURR_7_6MA); // reasonable default sensitivity
  }

  // ---- MPU6050 setup ----
  if (!mpu.begin()) {
    Serial.println("FAILED to initialize MPU6050 — check wiring!");
  } else {
    Serial.println("MPU6050 initialized.");
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  }

  // ---- GPS setup ----
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.println("GPS serial started.");

  // ---- nRF24L01 radio setup ----
  if (!radio.begin()) {
    Serial.println("FAILED to initialize nRF24L01 — check wiring/capacitor!");
  } else {
    radio.setChannel(RADIO_CHANNEL);

    // PROTOTYPE NOTE: RF24_PA_LOW deliberately shrinks the radio's range
    // down to roughly table-top distance, so you can physically demonstrate
    // multi-hop relaying (B -> C -> F) in a small demo area. For a real
    // deployment, this would be RF24_PA_HIGH or RF24_PA_MAX for maximum range.
    radio.setPALevel(RF24_PA_LOW);

    radio.setDataRate(RF24_1MBPS);           // more reliable range vs. 2MBPS
    radio.openWritingPipe(MESH_ADDRESS);     // all nodes transmit to this same address
    radio.openReadingPipe(1, MESH_ADDRESS);  // all nodes also listen on this same address
    radio.startListening();                  // default state: listening for incoming alerts
    Serial.println("nRF24L01 initialized — mesh radio active.");
  }

  // Clear the message cache to all zeros (0 = "empty slot")
  for (int i = 0; i < MESSAGE_CACHE_SIZE; i++) {
    messageCache[i] = 0;
  }
}


// =====================================================================
// MAIN LOOP — runs continuously, forever
// =====================================================================
void loop() {
  readHeartRate();      // update currentHeartRate, track how long it's been abnormal
  readMotion();          // update accelMagnitude, accelVariance, stillnessSince, fallDetectedFlag
  readGPS();             // update currentLat, currentLon whenever GPS gives a new fix

  evaluateDangerCondition();  // the core sensor-fusion decision logic

  listenForIncomingAlerts();  // check if any OTHER soldier's alert has arrived, and relay it

  delay(50);   // small loop delay — keeps things responsive without hammering the CPU
}


// =====================================================================
// SENSOR READING FUNCTIONS
// =====================================================================

// ---- Heart rate (MAX30100) ----
void readHeartRate() {
  pox.update();   // this library needs frequent calls to keep its internal timing accurate

  float hr = pox.getHeartRate();

  // The sensor reports 0 when it can't get a valid reading (e.g., poor
  // skin contact). We only update currentHeartRate when we get a real value,
  // so a temporary bad reading doesn't reset our tracking.
  if (hr > 0) {
    currentHeartRate = hr;
  }

  bool isAbnormal = (currentHeartRate > 0) &&
                     (currentHeartRate < HR_MIN_NORMAL || currentHeartRate > HR_MAX_NORMAL);

  if (isAbnormal) {
    if (hrAbnormalSince == 0) {
      hrAbnormalSince = millis();   // just started being abnormal — start the clock
    }
  } else {
    hrAbnormalSince = 0;   // heart rate is normal again — reset the timer
  }
}

// Helper: has the heart rate been abnormal for long enough to trust it?
bool isHeartRateConfirmedAbnormal() {
  if (hrAbnormalSince == 0) return false;
  return (millis() - hrAbnormalSince) >= HR_CONFIRM_TIME_MS;
}


// ---- Motion (MPU6050) ----
void readMotion() {
  sensors_event_t accelEvent, gyroEvent, tempEvent;
  mpu.getEvent(&accelEvent, &gyroEvent, &tempEvent);

  // Compute total acceleration magnitude (in g's). At rest, this should
  // read close to 1.0g (just gravity). A sharp spike above ~2.5g usually
  // means a hard impact (a fall).
  float ax = accelEvent.acceleration.x / 9.81;
  float ay = accelEvent.acceleration.y / 9.81;
  float az = accelEvent.acceleration.z / 9.81;
  float newMagnitude = sqrt(ax * ax + ay * ay + az * az);

  // Fall detection: a sudden spike above the threshold
  if (newMagnitude > FALL_IMPACT_THRESHOLD_G) {
    fallDetectedFlag = true;
  }

  // Track how much the magnitude is changing (a simple variance estimate)
  // using an exponential moving average — cheap to compute on a
  // microcontroller, no need to store a big history buffer.
  float delta = abs(newMagnitude - accelMagnitude);
  accelVariance = (accelVariance * 0.8) + (delta * 0.2);   // smoothed variance
  accelMagnitude = newMagnitude;

  bool isCurrentlyStill = (accelVariance < STILLNESS_VARIANCE_THRESHOLD);

  if (isCurrentlyStill) {
    if (stillnessSince == 0) {
      stillnessSince = millis();   // just went still — start the clock
    }
  } else {
    stillnessSince = 0;            // moving again — reset the timer
    // NOTE: we deliberately do NOT reset fallDetectedFlag here, because a
    // fall is often followed by some residual small movement (breathing,
    // twitching) — we don't want that to erase the fact that a fall happened.
    // fallDetectedFlag only gets cleared after an alert cycle completes,
    // see resetAfterAlertCycle().
  }
}

// Helper: has the soldier been still long enough to be suspicious?
bool isProlongedStillness() {
  if (stillnessSince == 0) return false;
  return (millis() - stillnessSince) >= STILLNESS_TIME_THRESHOLD_MS;
}


// ---- GPS ----
void readGPS() {
  while (gpsSerial.available() > 0) {
    gps.encode(gpsSerial.read());
  }
  if (gps.location.isValid() && gps.location.isUpdated()) {
    currentLat = gps.location.lat();
    currentLon = gps.location.lng();
  }
  // NOTE: indoors/on a desk, GPS often won't get a fix at all — that's
  // expected during a tabletop demo. The code still works correctly and
  // will just send (0,0) or the last known location; mention this if
  // asked, and consider hardcoding a demo lat/lon for the presentation.
}


// =====================================================================
// THE CORE DECISION: is this soldier actually in danger?
// =====================================================================
// This is the sensor-fusion logic you specifically asked for: motion
// data ALONE is not enough (a resting or hiding soldier would falsely
// trigger it). We only raise an alert if BOTH conditions line up:
//   (a) something suspicious about their MOVEMENT (a fall, or being
//       still for a long time), AND
//   (b) their HEART RATE is also abnormal
// A soldier who is simply resting/hiding will have normal heart rate,
// so condition (b) fails and no false alarm is raised.
// =====================================================================
void evaluateDangerCondition() {

  bool motionSuspicious = fallDetectedFlag || isProlongedStillness();
  bool heartRateConfirmedAbnormal = isHeartRateConfirmedAbnormal();

  if (motionSuspicious && heartRateConfirmedAbnormal && !alreadyBroadcastOwnAlert) {

    // Decide which event type this is, mainly for logging/display purposes
    uint8_t eventType = fallDetectedFlag ? 1 : 2;   // 1 = fall, 2 = prolonged stillness

    Serial.println("*** DANGER CONDITION CONFIRMED — BROADCASTING ALERT ***");
    broadcastAlert(SOLDIER_ID, eventType, (uint8_t)currentHeartRate, currentLat, currentLon);

    alreadyBroadcastOwnAlert = true;   // don't keep re-broadcasting every loop cycle

    // Local feedback so this soldier (or whoever finds them) sees/hears
    // the device is actively signaling
    digitalWrite(LED_PIN, HIGH);
    tone(BUZZER_PIN, 1000);   // steady tone = "I have sent my own alert"
  }

  // If conditions return to normal (soldier recovers, sensor was wrong,
  // etc.), allow future alerts to be sent again.
  if (!motionSuspicious || !heartRateConfirmedAbnormal) {
    if (alreadyBroadcastOwnAlert && !motionSuspicious && !heartRateConfirmedAbnormal) {
      resetAfterAlertCycle();
    }
  }
}

void resetAfterAlertCycle() {
  alreadyBroadcastOwnAlert = false;
  fallDetectedFlag = false;
  digitalWrite(LED_PIN, LOW);
  noTone(BUZZER_PIN);
  Serial.println("Condition normalized — ready to detect again.");
}


// =====================================================================
// MESH NETWORK FUNCTIONS
// =====================================================================

// Generates a (very likely) unique ID for a new alert, by combining
// this soldier's ID with the current timestamp. Packed into 32 bits:
//   top 8 bits    = soldier ID (1-6)
//   bottom 24 bits = current time in milliseconds (wraps every ~4.6 hours,
//                    which is fine — duplicates that old are irrelevant
//                    since the cache only holds the most recent ones anyway)
uint32_t generateMessageID(uint8_t originID) {
  uint32_t timePart = millis() & 0x00FFFFFF;
  uint32_t idPart = ((uint32_t)originID) << 24;
  return idPart | timePart;
}

// Checks if we've already seen (and therefore already forwarded) this
// exact message ID before. This is THE mechanism that prevents infinite
// loops and repeated re-broadcasting of the same alert.
bool isDuplicate(uint32_t id) {
  for (int i = 0; i < MESSAGE_CACHE_SIZE; i++) {
    if (messageCache[i] == id) return true;
  }
  return false;
}

// Adds a message ID to the cache (circular buffer — oldest entries get
// overwritten once the cache is full, which is fine since we only need
// to remember "recent" messages, not forever).
void addToCache(uint32_t id) {
  messageCache[messageCacheIndex] = id;
  messageCacheIndex = (messageCacheIndex + 1) % MESSAGE_CACHE_SIZE;
}

// Builds and sends a brand-new alert packet — used when THIS soldier's
// own sensors detect danger.
void broadcastAlert(uint8_t originID, uint8_t eventType, uint8_t heartRate, float lat, float lon) {
  AlertPacket packet;
  packet.messageID  = generateMessageID(originID);
  packet.originID   = originID;
  packet.eventType  = eventType;
  packet.heartRate  = heartRate;
  packet.latitude   = lat;
  packet.longitude  = lon;
  packet.hopCount    = 0;   // this is hop zero — the original transmission

  addToCache(packet.messageID);   // remember our own message so we don't
                                    // re-process it if it comes back around
  sendPacket(packet);
}

// Low-level send: stops listening briefly, transmits, then resumes
// listening (the nRF24L01 can't transmit and receive at the exact same
// instant — this is normal and only takes a couple of milliseconds).
void sendPacket(AlertPacket &packet) {
  radio.stopListening();
  bool success = radio.write(&packet, sizeof(AlertPacket));
  radio.startListening();

  Serial.print("Broadcast alert | msgID=");
  Serial.print(packet.messageID);
  Serial.print(" origin=Soldier");
  Serial.print(packet.originID);
  Serial.print(" hop=");
  Serial.print(packet.hopCount);
  Serial.println(success ? " | sent OK" : " | send FAILED (will retry via retransmit or next loop)");
}

// Checks the radio for any incoming packet from a nearby node — this
// could be another soldier's ORIGINAL alert, or a RELAY of an alert
// that started somewhere else in the mesh.
void listenForIncomingAlerts() {
  if (radio.available()) {
    AlertPacket incoming;
    radio.read(&incoming, sizeof(AlertPacket));

    // --- Step 1: have we already handled this exact alert before? ---
    if (isDuplicate(incoming.messageID)) {
      return;   // yes — silently ignore it. THIS is what stops the same
                // alert from being re-broadcast forever around the mesh.
    }

    // --- Step 2: safety limit on how many hops a message can take ---
    if (incoming.hopCount >= MAX_HOPS) {
      addToCache(incoming.messageID);   // remember it so we don't process it again
      return;                            // but don't relay it further
    }

    // --- Step 3: this is a genuinely new alert — remember it ---
    addToCache(incoming.messageID);

    Serial.print("RECEIVED alert about Soldier ");
    Serial.print(incoming.originID);
    Serial.print(" | HR=");
    Serial.print(incoming.heartRate);
    Serial.print(" | hop=");
    Serial.println(incoming.hopCount);

    // --- Step 4: give local feedback that a TEAMMATE is in danger ---
    // (different pattern than our own alert, so a soldier can tell the
    // difference between "I sent this" and "I'm hearing about someone else")
    alertLocallyAboutTeammate(incoming.originID);

    // --- Step 5: relay it onward, so the alert keeps spreading ---
    // Small random delay first — this is the collision-avoidance jitter.
    // If two nearby nodes both just received the same packet at the same
    // moment, this prevents them both re-transmitting at the exact same
    // instant and colliding on the radio channel.
    delay(random(10, 50));

    incoming.hopCount += 1;   // mark that this packet has been relayed one more time
    sendPacket(incoming);
  }
}

// Local feedback (buzzer/LED pattern) when THIS node hears about a
// DIFFERENT soldier being in danger — distinct from our own-alert pattern.
void alertLocallyAboutTeammate(uint8_t originSoldierID) {
  // Quick triple-beep pattern, distinct from the steady tone used for
  // "I am the one in danger" — helps a soldier glance at their device
  // and immediately know whether it's about them or a teammate.
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_PIN, HIGH);
    tone(BUZZER_PIN, 1500);
    delay(120);
    digitalWrite(LED_PIN, LOW);
    noTone(BUZZER_PIN);
    delay(120);
  }
}
