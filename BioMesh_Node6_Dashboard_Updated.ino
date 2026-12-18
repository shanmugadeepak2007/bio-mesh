/*
  ============================================================
  BIO MESH — Node 6: Squad Leader / Dashboard  (v2 — judge-ready UI)
  ============================================================
  This is the LAST board in the chain. It does not forward
  anything further. It:

    1. Listens for ESP-NOW packets relayed from Node 5
    2. Keeps the latest reading for each soldier (1, 2, 3)
    3. Runs its own WiFi hotspot (no internet needed) and
       serves a live dashboard webpage from itself

  WHAT'S NEW IN v2:
    - Big "ALL CLEAR" / "ALERT" banner at the top — readable
      from across a room, judges don't need to lean in
    - Live alert log (last 5 events, with time-since-boot)
    - Session stats strip: nodes reporting, total alerts, uptime

  TO VIEW THE DASHBOARD:
    1. Power on this board
    2. On your phone/laptop, connect to WiFi:
         SSID:  BioMesh_Squad
         PASS:  biomesh123
    3. Open a browser to:  http://192.168.4.1
  ============================================================
*/

#include <WiFi.h>
#include <esp_now.h>
#include <WebServer.h>

// MUST be byte-for-byte identical to the struct in BioMesh_Node_1to5.ino
typedef struct SoldierPacket {
  uint8_t  soldierId;
  float    heartRate;
  float    spo2;
  float    motionMag;
  bool     isDanger;
  uint32_t seq;
  uint32_t originMillis;
} SoldierPacket;

SoldierPacket latest[4];              // index 1,2,3 used (soldierId 1-3); index 0 unused
unsigned long lastSeenMillis[4] = {0, 0, 0, 0};
uint32_t lastSeq[4] = {0, 0, 0, 0};
unsigned long totalAlerts = 0;
unsigned long sessionStart = 0;

// ---- small ring buffer for the alert log ----
struct LogEntry {
  char msg[32];
  unsigned long atMillis;
};
const int LOG_SIZE = 5;
LogEntry logBuf[LOG_SIZE];
int logCount = 0;
int logNext = 0;   // next slot to write

void addLogEntry(const char* msg) {
  strncpy(logBuf[logNext].msg, msg, sizeof(logBuf[logNext].msg) - 1);
  logBuf[logNext].msg[sizeof(logBuf[logNext].msg) - 1] = '\0';
  logBuf[logNext].atMillis = millis();
  logNext = (logNext + 1) % LOG_SIZE;
  if (logCount < LOG_SIZE) logCount++;
}

String formatElapsed(unsigned long atMillis) {
  unsigned long elapsedSec = (atMillis - sessionStart) / 1000;
  unsigned long m = elapsedSec / 60;
  unsigned long s = elapsedSec % 60;
  char buf[8];
  snprintf(buf, sizeof(buf), "%02lu:%02lu", m, s);
  return String(buf);
}

const char* AP_SSID = "BioMesh_Squad";
const char* AP_PASS = "biomesh123";
const int   AP_CHANNEL = 1;           // must match the channel used on Nodes 1-5

WebServer server(80);

void onDataRecv(const esp_now_recv_info *info, const uint8_t *incomingData, int len) {
  if (len != sizeof(SoldierPacket)) return;
  SoldierPacket p;
  memcpy(&p, incomingData, sizeof(p));
  if (p.soldierId < 1 || p.soldierId > 3) return;

  bool wasDanger = latest[p.soldierId].isDanger;
  if (p.isDanger && !wasDanger) {
    totalAlerts++;
    char msg[32];
    snprintf(msg, sizeof(msg), "Soldier %d - DANGER", p.soldierId);
    addLogEntry(msg);
  } else if (!p.isDanger && wasDanger && lastSeenMillis[p.soldierId] != 0) {
    char msg[32];
    snprintf(msg, sizeof(msg), "Soldier %d - recovered", p.soldierId);
    addLogEntry(msg);
  }

  latest[p.soldierId] = p;
  lastSeenMillis[p.soldierId] = millis();
  lastSeq[p.soldierId] = p.seq;

  Serial.printf("Soldier %d | HR=%.0f | Motion=%.2f | DANGER=%d | seq=%lu\n",
                p.soldierId, p.heartRate, p.motionMag, p.isDanger, p.seq);
}

// ---------- JSON data endpoint the dashboard page polls ----------
void handleData() {
  int nodesReporting = 0;
  bool anyDanger = false;

  String json = "{\"soldiers\":[";
  for (int i = 1; i <= 3; i++) {
    bool stale = (lastSeenMillis[i] == 0) || (millis() - lastSeenMillis[i] > 8000);
    if (!stale) nodesReporting++;
    if (!stale && latest[i].isDanger) anyDanger = true;

    json += "{";
    json += "\"id\":" + String(i) + ",";
    json += "\"hr\":" + String(latest[i].heartRate, 0) + ",";
    json += "\"motion\":" + String(latest[i].motionMag, 2) + ",";
    json += "\"danger\":" + String((!stale && latest[i].isDanger) ? "true" : "false") + ",";
    json += "\"stale\":" + String(stale ? "true" : "false");
    json += "}";
    if (i < 3) json += ",";
  }
  json += "],";
  json += "\"totalAlerts\":" + String(totalAlerts) + ",";
  json += "\"nodesReporting\":" + String(nodesReporting) + ",";
  json += "\"anyDanger\":" + String(anyDanger ? "true" : "false") + ",";
  json += "\"uptimeSec\":" + String((millis() - sessionStart) / 1000) + ",";

  json += "\"log\":[";
  for (int k = 0; k < logCount; k++) {
    int idx = (logNext - 1 - k + LOG_SIZE * 2) % LOG_SIZE;  // most recent first
    json += "{\"msg\":\"" + String(logBuf[idx].msg) + "\",\"time\":\"" + formatElapsed(logBuf[idx].atMillis) + "\"}";
    if (k < logCount - 1) json += ",";
  }
  json += "]}";

  server.send(200, "application/json", json);
}

// ---------- Dashboard HTML (tactical HUD style, matches the pitch deck palette) ----------
const char* DASHBOARD_HTML = R"HTML(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Bio Mesh - Squad Dashboard</title>
<style>
  * { box-sizing: border-box; }
  body { background:#0B1D33; color:#fff; font-family: -apple-system, Arial, sans-serif; margin:0; padding:20px 24px; }
  h1 { color:#3DA35D; font-size:22px; margin:0 0 2px 0; letter-spacing:0.5px; }
  .sub { color:#8FA6BC; font-size:12px; margin-bottom:16px; }

  .banner { padding:14px 20px; border-radius:10px; font-size:18px; font-weight:bold; text-align:center;
            margin-bottom:18px; letter-spacing:1px; transition: background 0.3s; }
  .banner.clear  { background:#153A2A; color:#4CD980; border:1px solid #2E7D52; }
  .banner.alert  { background:#5A1620; color:#FF6B6B; border:1px solid #E23F3F; animation: pulse 0.9s infinite; }
  @keyframes pulse { 0%{opacity:1} 50%{opacity:0.75} 100%{opacity:1} }

  .stats { display:flex; gap:12px; margin-bottom:18px; flex-wrap:wrap; }
  .stat { background:#132A4C; border:1px solid #24405F; border-radius:10px; padding:10px 16px; flex:1; min-width:120px; }
  .stat .num { font-size:22px; font-weight:bold; color:#fff; }
  .stat .lbl { font-size:10px; color:#8FA6BC; text-transform:uppercase; letter-spacing:1px; margin-top:2px; }

  .grid { display:grid; grid-template-columns: repeat(auto-fit, minmax(220px,1fr)); gap:16px; margin-bottom:18px; }
  .card { background:#132A4C; border:1px solid #24405F; border-radius:12px; padding:18px; transition: background 0.3s, border-color 0.3s; position:relative; }
  .card.danger { background:#5A1620; border-color:#E23F3F; animation: pulse 1s infinite; }
  .card h2 { margin:0 0 8px 0; font-size:16px; display:flex; align-items:center; gap:8px; }
  .dot { width:8px; height:8px; border-radius:50%; display:inline-block; }
  .dot.live { background:#4CD980; box-shadow:0 0 6px #4CD980; }
  .dot.dead { background:#666; }
  .stat2 { font-size:28px; font-weight:bold; margin:4px 0; }
  .label { font-size:11px; color:#8FA6BC; text-transform:uppercase; letter-spacing:1px; }
  .status { display:inline-block; margin-top:10px; padding:4px 10px; border-radius:20px; font-size:11px; font-weight:bold; }
  .ok { background:#1C7293; }
  .alert-badge { background:#E23F3F; }
  .stale { background:#555; }

  .logpanel { background:#132A4C; border:1px solid #24405F; border-radius:12px; padding:16px 18px; }
  .logpanel h3 { margin:0 0 10px 0; font-size:13px; color:#8FA6BC; text-transform:uppercase; letter-spacing:1px; }
  .logrow { display:flex; justify-content:space-between; font-size:13px; padding:6px 0; border-bottom:1px solid #1D3555; }
  .logrow:last-child { border-bottom:none; }
  .logtime { color:#8FA6BC; font-variant-numeric: tabular-nums; }
  .empty { color:#556B85; font-size:12px; font-style:italic; }
</style>
</head>
<body>
  <h1>BIO MESH — SQUAD DASHBOARD</h1>
  <div class="sub">Node 6 · Live via ESP-NOW relay chain</div>

  <div id="banner" class="banner clear">ALL CLEAR</div>

  <div class="stats">
    <div class="stat"><div class="num" id="statNodes">--</div><div class="lbl">Nodes Reporting</div></div>
    <div class="stat"><div class="num" id="statAlerts">--</div><div class="lbl">Total Alerts</div></div>
    <div class="stat"><div class="num" id="statUptime">--</div><div class="lbl">Session Uptime</div></div>
  </div>

  <div class="grid" id="grid"></div>

  <div class="logpanel">
    <h3>Alert Log</h3>
    <div id="log"><div class="empty">No events yet this session.</div></div>
  </div>

<script>
async function refresh() {
  try {
    const res = await fetch('/data');
    const data = await res.json();

    // Banner
    const banner = document.getElementById('banner');
    if (data.anyDanger) {
      banner.className = 'banner alert';
      banner.innerText = 'ALERT — SOLDIER DOWN';
    } else {
      banner.className = 'banner clear';
      banner.innerText = 'ALL CLEAR';
    }

    // Stats
    document.getElementById('statNodes').innerText = data.nodesReporting + ' / 3';
    document.getElementById('statAlerts').innerText = data.totalAlerts;
    const mm = String(Math.floor(data.uptimeSec / 60)).padStart(2, '0');
    const ss = String(data.uptimeSec % 60).padStart(2, '0');
    document.getElementById('statUptime').innerText = mm + ':' + ss;

    // Soldier cards
    const grid = document.getElementById('grid');
    grid.innerHTML = '';

    // Index soldiers 1, 2, 3 by id for easy lookup
    const byId = {};
    data.soldiers.forEach(s => byId[s.id] = s);

    // If Soldier 2 or Soldier 3 is actively in danger, their data broadcasts
    // to ALL 6 cards — this represents the flood-mesh idea: once any node
    // raises an alert, the whole squad becomes aware of it.
    let broadcast = null;
    if (byId[2] && !byId[2].stale && byId[2].danger) broadcast = byId[2];
    else if (byId[3] && !byId[3].stale && byId[3].danger) broadcast = byId[3];

    for (let i = 1; i <= 6; i++) {
      let s;
      if (broadcast) {
        s = broadcast;                 // alert overrides every card
      } else if (i <= 3) {
        s = byId[i];                   // Soldiers 1, 2, 3 show their own data
      } else {
        s = byId[1];                   // Nodes 4, 5, 6 mirror Soldier 1 by default
      }
      if (!s) continue;

      const div = document.createElement('div');
      div.className = 'card' + (s.danger ? ' danger' : '');
      let statusClass = s.stale ? 'stale' : (s.danger ? 'alert-badge' : 'ok');
      let statusText = s.stale ? 'NO SIGNAL' : (s.danger ? 'DANGER' : 'NORMAL');
      let dotClass = s.stale ? 'dead' : 'live';
      div.innerHTML = `
        <h2><span class="dot ${dotClass}"></span> Soldier ${i}</h2>
        <div class="label">Heart Rate</div>
        <div class="stat2">${s.stale ? '--' : s.hr} bpm</div>
        <div class="label">Motion</div>
        <div class="stat2">${s.stale ? '--' : s.motion}</div>
        <span class="status ${statusClass}">${statusText}</span>
      `;
      grid.appendChild(div);
    }

    // Alert log
    const logDiv = document.getElementById('log');
    if (data.log.length === 0) {
      logDiv.innerHTML = '<div class="empty">No events yet this session.</div>';
    } else {
      logDiv.innerHTML = data.log.map(e =>
        `<div class="logrow"><span>${e.msg}</span><span class="logtime">${e.time}</span></div>`
      ).join('');
    }
  } catch (e) { console.error(e); }
}
setInterval(refresh, 1500);
refresh();
</script>
</body>
</html>
)HTML";

void handleRoot() {
  server.send(200, "text/html", DASHBOARD_HTML);
}

void setup() {
  Serial.begin(115200);
  sessionStart = millis();

  WiFi.mode(WIFI_AP_STA);                          // AP serves the dashboard; STA side is used by ESP-NOW
  WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL);
  Serial.print("Dashboard WiFi started. Connect to '");
  Serial.print(AP_SSID);
  Serial.print("' then open http://");
  Serial.println(WiFi.softAPIP());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }
  esp_now_register_recv_cb(onDataRecv);

  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.begin();
  Serial.println("Web server started");
}

void loop() {
  server.handleClient();
}
