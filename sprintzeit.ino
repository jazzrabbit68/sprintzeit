/*
  Sprintzeitmessung mit zwei ESP32  -  Version 0.1

  Ein Sketch fuer beide Tore. Unten bei EINSTELLUNGEN festlegen:
    IST_ZIEL = false  -> Start-Tor (Tor A)
    IST_ZIEL = true   -> Ziel-Tor  (Tor B, WLAN-Access-Point + Webseite)
  und jeweils auf einen ESP32 hochladen.

  Prinzip:
  - Jedes Tor stempelt den Moment der Lichtschranke selbst (Interrupt, Mikrosekunden).
  - Das Start-Tor gleicht seine Uhr per ESP-NOW (NTP-Verfahren) mit der Uhr des Ziel-Tors ab
    und rechnet seinen Startzeitpunkt in die Zeit des Ziel-Tors um.
  - Das Ziel-Tor bildet die Differenz und zeigt sie auf einer Webseite an.
  - Handy: WLAN "Sprintzeit" verbinden, im Browser http://192.168.4.1 oeffnen.

  Benoetigt: ESP32-Arduino-Core 3.x (Espressif), Board "ESP32 Dev Module".
  Keine zusaetzlichen Bibliotheken noetig.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_timer.h>

// ============================================================
//  EINSTELLUNGEN
// ============================================================
const bool IST_ZIEL = false;              // false = Start-Tor, true = Ziel-Tor

const int PIN_LICHTSCHRANKE = 4;          // Sensor-Ausgang (ueber 1k, mit 10k Pullup nach 3,3 V)
                                          // GPIO 4 funktioniert auf ESP32 und ESP32-S3
const int PIN_TEST_TASTER   = 0;          // BOOT-Taste: loest wie eine Lichtschranke aus (zum Testen)
#define AUSLOESE_FLANKE FALLING           // FALLING: Sensor-Ausgang geht bei Unterbrechung nach LOW
                                          // (bei umgekehrter Sensor-Einstellung: RISING)

const int   WLAN_KANAL   = 1;             // muss auf beiden Toren gleich sein
const char* AP_SSID      = "Sprintzeit";
const char* AP_PASSWORT  = "sprint1234";  // mindestens 8 Zeichen

const int64_t  TOTZEIT_US    = 1500000LL;   // nach einer Ausloesung 1,5 s ignorieren (Arme/Beine)
const int64_t  MIN_ZEIT_US   = 200000LL;    // kuerzere Zeiten gelten als Fehlausloesung
const int64_t  MAX_ZEIT_US   = 30000000LL;  // laengere Zeiten: Start verfaellt

const uint32_t SYNC_INTERVAL_MS      = 2000;  // alle 2 s Uhrenabgleich (Start-Tor)
const int      SYNC_BURST_N          = 10;    // Anfragen pro Abgleich
const uint32_t SYNC_GUELTIG_MS       = 8000;  // so lange gilt ein Abgleich
const uint32_t VERBINDUNG_TIMEOUT_MS = 6000;  // Ziel-Tor: Start-Tor gilt danach als getrennt

// ============================================================
//  Gemeinsames
// ============================================================
#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

const uint8_t MAGIC = 0xA5;
enum : uint8_t { MSG_SYNC_REQ = 1, MSG_SYNC_RESP = 2, MSG_START = 3 };

struct Msg {
  uint8_t  magic;
  uint8_t  type;
  uint16_t seq;
  int64_t  t1;
  int64_t  t2;
  int64_t  t3;
};

const uint8_t BROADCAST_ADDR[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// Ausloesung (Interrupt)
volatile int64_t trigUs    = 0;
volatile bool    trigFlag  = false;
volatile int64_t lastIsrUs = -100000000LL;

void IRAM_ATTR isrAusloesung() {
  int64_t now = esp_timer_get_time();
  portENTER_CRITICAL_ISR(&mux);
  if (now - lastIsrUs > TOTZEIT_US) {
    lastIsrUs = now;
    trigUs    = now;
    trigFlag  = true;
  }
  portEXIT_CRITICAL_ISR(&mux);
}

void sendeMsg(const Msg &m) {
  esp_now_send(BROADCAST_ADDR, (const uint8_t *)&m, sizeof(Msg));
}

void ledSet(bool an) { digitalWrite(LED_BUILTIN, an ? HIGH : LOW); }

// ============================================================
//  Start-Tor: Zustand
// ============================================================
volatile int64_t  offsetUs        = 0;      // Zeit Ziel-Tor = lokale Zeit + offsetUs
volatile bool     offsetValid     = false;
volatile uint32_t offsetUpdateMs  = 0;
volatile int64_t  burstBestDelay  = INT64_MAX;
volatile int64_t  burstBestOffset = 0;
volatile bool     burstGotResp    = false;
bool     burstActive = false;
int      burstSent   = 0;
uint32_t lastBurstMs = 0;
uint32_t lastReqMs   = 0;
uint16_t syncSeq     = 0;
uint16_t startSeq    = 0;

bool syncGueltig() {
  return offsetValid && (millis() - offsetUpdateMs) < SYNC_GUELTIG_MS;
}

// ============================================================
//  Ziel-Tor: Zustand
// ============================================================
struct SyncAnfrage { uint16_t seq; int64_t t1; int64_t t2; };
SyncAnfrage anfrRing[8];
volatile uint8_t anfrHead = 0;
volatile uint8_t anfrTail = 0;

volatile bool     startGueltig  = false;
volatile int64_t  startMasterUs = 0;
volatile uint32_t startWallMs   = 0;
volatile int32_t  lastStartSeq  = -1;
volatile uint32_t lastSyncReqMs = 0;

uint32_t hist[10];
int      histN     = 0;
uint16_t resultSeq = 0;

WebServer server(80);

// ============================================================
//  ESP-NOW Empfang (beide Rollen)
// ============================================================
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  int64_t tRx = esp_timer_get_time();
  if (len != (int)sizeof(Msg)) return;
  Msg m;
  memcpy(&m, data, sizeof(Msg));
  if (m.magic != MAGIC) return;

  if (IST_ZIEL) {
    if (m.type == MSG_SYNC_REQ) {
      lastSyncReqMs = millis();
      portENTER_CRITICAL(&mux);
      uint8_t next = (anfrHead + 1) & 7;
      if (next != anfrTail) {
        anfrRing[anfrHead] = { m.seq, m.t1, tRx };
        anfrHead = next;
      }
      portEXIT_CRITICAL(&mux);
    } else if (m.type == MSG_START) {
      if ((int32_t)m.seq != lastStartSeq) {        // Wiederholungen derselben Ausloesung ignorieren
        portENTER_CRITICAL(&mux);
        lastStartSeq  = m.seq;
        startMasterUs = m.t1;                      // Startzeit bereits in Zeit des Ziel-Tors
        startWallMs   = millis();
        startGueltig  = true;
        portEXIT_CRITICAL(&mux);
      }
    }
  } else {
    if (m.type == MSG_SYNC_RESP) {
      int64_t t1 = m.t1, t2 = m.t2, t3 = m.t3, t4 = tRx;
      int64_t delay = (t4 - t1) - (t3 - t2);
      int64_t off   = ((t2 - t1) + (t3 - t4)) / 2;
      portENTER_CRITICAL(&mux);
      if (delay >= 0 && delay < burstBestDelay) {
        burstBestDelay  = delay;
        burstBestOffset = off;
      }
      burstGotResp = true;
      portEXIT_CRITICAL(&mux);
    }
  }
}

// ============================================================
//  Webseite (Ziel-Tor)
// ============================================================
const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="de"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Sprintzeit</title>
<style>
body{margin:0;font-family:system-ui,sans-serif;background:#fff;color:#000;text-align:center}
#status{padding:12px;font-size:clamp(18px,5vw,36px);font-weight:bold;color:#fff;background:#c00}
#zeit{font-size:clamp(60px,26vw,240px);font-weight:bold;line-height:1.1;margin:14px 0 0}
#speed{font-size:clamp(20px,6vw,40px);margin:4px 0 16px}
.row{font-size:clamp(16px,4vw,26px);margin:10px}
input{font-size:inherit;width:4em;text-align:center}
button{font-size:clamp(16px,4vw,26px);padding:10px 22px;margin:8px}
#hist{font-size:clamp(16px,4.5vw,28px);list-style:none;padding:0;margin:10px 0}
#hist li{padding:4px 0;border-top:1px solid #ccc}
small{color:#555}
</style></head><body>
<div id="status">Verbinde ...</div>
<div id="zeit">-,--</div>
<div id="speed">&nbsp;</div>
<div class="row">Strecke: <input id="dist" value="10" inputmode="decimal"> m</div>
<ul id="hist"></ul>
<button onclick="fetch('/reset',{method:'POST'})">Zur&uuml;cksetzen</button>
<div><small>Aufl&ouml;sung 0,01 s</small></div>
<script>
const S={0:['Kein Start-Tor verbunden','#c00'],1:['Bereit','#080'],2:['L\u00e4uft ...','#e80']};
let data=null;
const f2=x=>x.toFixed(2).replace('.',',');
const f1=x=>x.toFixed(1).replace('.',',');
function dist(){const v=parseFloat(document.getElementById('dist').value.replace(',','.'));return v>0?v:10;}
function render(){
  if(!data)return;
  const s=S[data.st],el=document.getElementById('status');
  el.textContent=s[0];el.style.background=s[1];
  const h=data.h,d=dist();
  if(h.length){
    const t=h[0]/1e6;
    document.getElementById('zeit').textContent=f2(t)+' s';
    document.getElementById('speed').textContent=f1(d/t)+' m/s  |  '+f1(d/t*3.6)+' km/h';
  }else{
    document.getElementById('zeit').textContent='-,--';
    document.getElementById('speed').innerHTML='&nbsp;';
  }
  let html='';
  for(let i=0;i<h.length;i++){
    const t=h[i]/1e6;
    html+='<li>'+(data.n-i)+':&nbsp; '+f2(t)+' s &nbsp;('+f1(d/t*3.6)+' km/h)</li>';
  }
  document.getElementById('hist').innerHTML=html;
}
async function poll(){
  try{
    const r=await fetch('/status',{cache:'no-store'});
    data=await r.json();render();
  }catch(e){
    const el=document.getElementById('status');
    el.textContent='Keine Verbindung zum Ziel-Tor';el.style.background='#c00';
  }
}
try{const v=localStorage.getItem('dist');if(v)document.getElementById('dist').value=v;}catch(e){}
document.getElementById('dist').addEventListener('input',()=>{
  try{localStorage.setItem('dist',document.getElementById('dist').value);}catch(e){}
  render();
});
setInterval(poll,250);poll();
</script></body></html>
)rawliteral";

void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", PAGE);
}

void handleStatus() {
  bool verbunden = (lastSyncReqMs != 0) && ((millis() - lastSyncReqMs) < VERBINDUNG_TIMEOUT_MS);
  int st = !verbunden ? 0 : (startGueltig ? 2 : 1);
  String s;
  s.reserve(220);
  s += "{\"st\":";
  s += st;
  s += ",\"n\":";
  s += resultSeq;
  s += ",\"h\":[";
  for (int i = 0; i < histN; i++) {
    s += hist[i];
    if (i < histN - 1) s += ",";
  }
  s += "]}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", s);
}

void handleReset() {
  portENTER_CRITICAL(&mux);
  startGueltig = false;
  portEXIT_CRITICAL(&mux);
  histN = 0;
  resultSeq = 0;
  server.send(200, "text/plain", "ok");
}

// ============================================================
//  Start-Tor: Hauptschleife
// ============================================================
void loopStart() {
  uint32_t nowMs = millis();

  // --- Uhrenabgleich mit dem Ziel-Tor ---
  if (!burstActive && (nowMs - lastBurstMs) >= SYNC_INTERVAL_MS) {
    portENTER_CRITICAL(&mux);
    burstBestDelay = INT64_MAX;
    burstGotResp   = false;
    portEXIT_CRITICAL(&mux);
    burstActive = true;
    burstSent   = 0;
    lastReqMs   = nowMs - 100;
  }
  if (burstActive) {
    if (burstSent < SYNC_BURST_N) {
      if (nowMs - lastReqMs >= 15) {
        Msg q = {};
        q.magic = MAGIC;
        q.type  = MSG_SYNC_REQ;
        q.seq   = ++syncSeq;
        q.t1    = esp_timer_get_time();
        sendeMsg(q);
        burstSent++;
        lastReqMs = nowMs;
      }
    } else if (nowMs - lastReqMs >= 40) {
      portENTER_CRITICAL(&mux);
      if (burstGotResp) {
        offsetUs       = burstBestOffset;
        offsetUpdateMs = nowMs;
        offsetValid    = true;
      }
      int64_t d = burstBestDelay;
      bool ok = burstGotResp;
      portEXIT_CRITICAL(&mux);
      if (ok) {
        Serial.printf("Sync ok: Laufzeit(min) %.3f ms\n", (double)d / 1000.0);
      } else {
        Serial.println("Sync: keine Antwort vom Ziel-Tor");
      }
      burstActive = false;
      lastBurstMs = nowMs;
    }
  }

  bool bereit = syncGueltig();
  ledSet(bereit);

  // --- Ausloesung ---
  if (trigFlag) {
    int64_t t;
    portENTER_CRITICAL(&mux);
    t = trigUs;
    trigFlag = false;
    int64_t off = offsetUs;
    portEXIT_CRITICAL(&mux);

    if (bereit) {
      Msg m = {};
      m.magic = MAGIC;
      m.type  = MSG_START;
      m.seq   = ++startSeq;
      m.t1    = t + off;                 // Startzeit in der Zeit des Ziel-Tors
      for (int i = 0; i < 3; i++) {      // 3 Wiederholungen (Broadcast hat kein ACK)
        sendeMsg(m);
        delay(4);
      }
      Serial.println("START gesendet");
      ledSet(false); delay(80); ledSet(true);
    } else {
      Serial.println("Ausgeloest, aber kein gueltiger Uhrenabgleich -> nicht gesendet");
      for (int i = 0; i < 4; i++) { ledSet(true); delay(60); ledSet(false); delay(60); }
    }
  }
}

// ============================================================
//  Ziel-Tor: Hauptschleife
// ============================================================
void loopZiel() {
  server.handleClient();

  // --- Sync-Anfragen beantworten ---
  while (true) {
    SyncAnfrage a;
    bool have = false;
    portENTER_CRITICAL(&mux);
    if (anfrTail != anfrHead) {
      a = anfrRing[anfrTail];
      anfrTail = (anfrTail + 1) & 7;
      have = true;
    }
    portEXIT_CRITICAL(&mux);
    if (!have) break;
    Msg r = {};
    r.magic = MAGIC;
    r.type  = MSG_SYNC_RESP;
    r.seq   = a.seq;
    r.t1    = a.t1;
    r.t2    = a.t2;
    r.t3    = esp_timer_get_time();   // unmittelbar vor dem Senden
    sendeMsg(r);
  }

  // --- Start verfaellt nach Timeout ---
  if (startGueltig && (millis() - startWallMs) > (uint32_t)(MAX_ZEIT_US / 1000)) {
    startGueltig = false;
  }

  // --- Ausloesung am Ziel ---
  if (trigFlag) {
    int64_t tB;
    portENTER_CRITICAL(&mux);
    tB = trigUs;
    trigFlag = false;
    bool gv = startGueltig;
    int64_t st = startMasterUs;
    portEXIT_CRITICAL(&mux);

    if (!gv) {
      Serial.println("Ziel ausgeloest, aber kein Start -> ignoriert");
    } else {
      int64_t dt = tB - st;
      if (dt < MIN_ZEIT_US) {
        Serial.printf("Zeit zu kurz (%.3f s) -> ignoriert\n", (double)dt / 1e6);
      } else if (dt > MAX_ZEIT_US) {
        portENTER_CRITICAL(&mux);
        startGueltig = false;
        portEXIT_CRITICAL(&mux);
        Serial.println("Zeit zu lang -> Start verworfen");
      } else {
        portENTER_CRITICAL(&mux);
        startGueltig = false;
        portEXIT_CRITICAL(&mux);
        memmove(&hist[1], &hist[0], 9 * sizeof(uint32_t));
        hist[0] = (uint32_t)dt;
        if (histN < 10) histN++;
        resultSeq++;
        Serial.printf("ZEIT: %.3f s\n", (double)dt / 1e6);
        ledSet(false); delay(80); ledSet(true);
      }
    }
  }

  bool verbunden = (lastSyncReqMs != 0) && ((millis() - lastSyncReqMs) < VERBINDUNG_TIMEOUT_MS);
  ledSet(verbunden);
}

// ============================================================
//  setup / loop
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(PIN_LICHTSCHRANKE, INPUT_PULLUP);   // zusaetzlich zum externen 10k-Pullup nach 3,3 V
  pinMode(PIN_TEST_TASTER, INPUT_PULLUP);

  if (IST_ZIEL) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASSWORT, WLAN_KANAL);
  } else {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
  }
  WiFi.setSleep(false);                          // kein Modem-Sleep: geringe Latenz
  esp_wifi_set_channel(WLAN_KANAL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW Initialisierung fehlgeschlagen");
    while (true) { ledSet(true); delay(100); ledSet(false); delay(100); }
  }
  esp_now_register_recv_cb(onReceive);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST_ADDR, 6);
  peer.channel = 0;
  peer.encrypt = false;
  peer.ifidx   = IST_ZIEL ? WIFI_IF_AP : WIFI_IF_STA;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("Peer konnte nicht hinzugefuegt werden");
  }

  attachInterrupt(digitalPinToInterrupt(PIN_LICHTSCHRANKE), isrAusloesung, AUSLOESE_FLANKE);
  attachInterrupt(digitalPinToInterrupt(PIN_TEST_TASTER), isrAusloesung, FALLING);

  if (IST_ZIEL) {
    server.on("/", handleRoot);
    server.on("/status", handleStatus);
    server.on("/reset", handleReset);
    server.begin();
    Serial.println("ZIEL-TOR bereit. WLAN: Sprintzeit, Seite: http://192.168.4.1");
  } else {
    lastBurstMs = millis() - SYNC_INTERVAL_MS;   // sofort abgleichen
    Serial.println("START-TOR bereit.");
  }
}

void loop() {
  if (IST_ZIEL) loopZiel(); else loopStart();
  delay(1);
}
