/*
  Sprintzeitmessung mit ESP32  -  Version 0.3.2
  (neu in 0.3.2: Stoerimpuls-Filter gegen Fehlstarts ohne Lichtschranken-Betaetigung:
     eine Ausloesung zaehlt nur, wenn der Eingang im Fenster von FENSTER_US mindestens
     MIN_AKTIV_US lang aktiv war. Zaehler "Ausl." und "Stoer." je Board auf der Webseite.
     BOOT-Taste als Test-Ausloeser ist jetzt aus (TEST_TASTER_AKTIV). Auffaelligerer Ring.
   aus 0.3.1: Statusanzeige auf der Webseite, ein Punkt je Board:
     gruen = verbunden, rot = keine Verbindung,
     oranger Ring = Eingang des Boards gerade aktiv (Strahl unterbrochen / Kontakt zu),
     Haekchen = Ausloesung ist am Ziel angekommen,
     "n x neu" = Board hat neu gestartet (Hinweis auf Wackelkontakt in der Stromversorgung).
   aus 0.3: Betriebsart "2 Bahnen" mit Umschalter auf der Webseite;
   Mindest-Offenzeit am Start-Taster, siehe MIN_OFFEN_US)

  Betriebsart "2 Bahnen" (auf der Webseite umschalten):
    Zwei Laeufer starten gleichzeitig mit dem Klappensignal (Knoten 1).
    Bahn 1 = Lichtschranke am Ziel-Board (Knoten 0), Bahn 2 = Lichtschranke
    an Knoten 2, die dazu im Ziel neben Bahn 2 steht. Beide Zeiten ab Klappe.

  Ein Sketch fuer alle Tore. Rolle unten bei EINSTELLUNGEN ueber KNOTEN festlegen:
    KNOTEN = 0  -> Ziel-Tor (WLAN-Access-Point + Webseite, sammelt alle Zeiten)
    KNOTEN = 1  -> Start (Startklappe oder Lichtschranke am Start)
    KNOTEN = 2  -> Zwischentor 1
    KNOTEN = 3  -> Zwischentor 2 (optional)

  Betriebsarten (automatisch, je nachdem welche Tore verbunden sind):
    Ziel + ein Tor           -> "fliegender Sprint": das Tor startet, das Ziel stoppt;
                                Zeit und Geschwindigkeit ueber eine einstellbare Strecke (Standard 10 m)
    Ziel + Start + Tor 1     -> Startklappe/Start, Zwischentor, Ziel:
                                Zeit bis Tor 1 und Endzeit (Positionen nur als Beschriftung)

  Prinzip:
  - Jedes Tor stempelt seine Ausloesung selbst (Interrupt, Mikrosekunden).
  - Jedes Aussen-Tor gleicht seine Uhr per ESP-NOW mit dem Ziel-Tor ab und meldet
    seine Ausloesezeit in der Zeit des Ziel-Tors.
  - Handy: WLAN "Sprintzeit" verbinden, Browser: http://192.168.4.1

  Benoetigt: ESP32-Arduino-Core 3.x (Espressif). Keine zusaetzlichen Bibliotheken.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_timer.h>

// ============================================================
//  EINSTELLUNGEN
// ============================================================
const uint8_t KNOTEN = 1;                 // 0 = Ziel, 1 = Start, 2 = Zwischentor 1, 3 = Zwischentor 2

const bool LED_AKTIV = false;             // true: Onboard-LED zeigt "bereit" / Ausloesung an

const int PIN_LICHTSCHRANKE = 4;          // Sensor bzw. Klappen-Taster (Taster: Schliesser nach GND)
const int PIN_TEST_TASTER   = 0;          // BOOT-Taste: loest wie ein Tor aus (zum Testen)
const int PEGEL_AUSGELOEST = LOW;         // LOW: Taster/Relais schliesst gegen GND = Ausloesung (HIGH: umgekehrt)
const int64_t MIN_OFFEN_US = (KNOTEN == 1) ? 2000000LL : 0LL;
                                          // Start-Taster muss vor einem Schlag mind. so lange offen gewesen sein
                                          // (verhindert Ausloesen durch Prellen beim Oeffnen). 0 = aus

const bool TEST_TASTER_AKTIV = false;     // true: BOOT-Taste (GPIO0) loest wie ein Tor aus (nur zum Testen)
const int64_t FENSTER_US   = 10000LL;     // Entprell-/Filterfenster nach der ersten Flanke (10 ms)
const int64_t MIN_AKTIV_US = 3000LL;      // so lange muss der Eingang im Fenster aktiv gewesen sein (3 ms)
                                          // kuerzere Impulse = Stoerimpuls, wird nicht gewertet, nur gezaehlt

const int   WLAN_KANAL   = 1;             // muss auf allen Toren gleich sein
const char* AP_SSID      = "Sprintzeit";
const char* AP_PASSWORT  = "sprint1234";  // mindestens 8 Zeichen

const int64_t  TOTZEIT_US    = 1500000LL;   // nach einer Ausloesung 1,5 s ignorieren
const int64_t  MIN_ZEIT_US   = 200000LL;    // kuerzere Gesamtzeiten gelten als Fehlausloesung
const int64_t  MAX_ZEIT_US   = 30000000LL;  // laengere Laeufe: Start verfaellt

const uint32_t SYNC_INTERVAL_MS      = 2000;
const int      SYNC_BURST_N          = 10;
const uint32_t SYNC_GUELTIG_MS       = 8000;
const uint32_t VERBINDUNG_TIMEOUT_MS = 6000;

// ============================================================
//  Gemeinsames
// ============================================================
#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

const bool IST_ZIEL = (KNOTEN == 0);
const int  N_KNOTEN = 4;                    // Knoten 0..3

const uint8_t MAGIC = 0xA5;
enum : uint8_t { MSG_SYNC_REQ = 1, MSG_SYNC_RESP = 2, MSG_EVENT = 3, MSG_LEVEL = 4 };

struct Msg {
  uint8_t  magic;
  uint8_t  type;
  uint8_t  node;
  uint8_t  pegel;       // 1 = Eingang des Boards gerade ausgeloest (nur Statusanzeige)
  uint16_t seq;
  uint8_t  ausl;        // Diagnose: gewertete Ausloesungen dieses Boards seit Start
  uint8_t  stoer;       // Diagnose: verworfene Stoerimpulse dieses Boards seit Start
  int64_t  t1;
  int64_t  t2;
  int64_t  t3;
};

const uint8_t BROADCAST_ADDR[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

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

// Sensor / Klappen-Taster: reagiert auf beide Flanken.
// Ausloesung zaehlt nur, wenn der Eingang vorher mindestens MIN_OFFEN_US im Ruhezustand war.
volatile int64_t lastOpenEdgeUs = 0;

// Ausloesung wird erst nach dem Filterfenster bestaetigt (pruefeAusloesung):
volatile bool    pend        = false;   // Kandidat wartet auf Bestaetigung
volatile int64_t pendUs      = 0;       // Zeitpunkt der ersten Flanke (wird als Ausloesezeit verwendet)
volatile int64_t pendAkkUs   = 0;       // bisher im Fenster aktive Zeit
volatile int64_t pendKanteUs = 0;       // Zeitpunkt der letzten Flanke
volatile bool    pendAktiv   = false;   // Eingang aktuell aktiv
volatile uint8_t auslZaehler  = 0;
volatile uint8_t stoerZaehler = 0;
volatile bool    stoerMeldung = false; // fuer Ausgabe im Seriellen Monitor

void IRAM_ATTR isrSensor() {
  int64_t now = esp_timer_get_time();
  int level = digitalRead(PIN_LICHTSCHRANKE);
  bool aktiv = (level == PEGEL_AUSGELOEST);
  portENTER_CRITICAL_ISR(&mux);
  if (!aktiv) lastOpenEdgeUs = now;                    // Ruhezustand (auch Prellen beim Oeffnen)
  if (pend) {
    if (pendAktiv) {                                   // beendetes aktives Stueck im Fenster mitzaehlen
      int64_t bis = now < pendUs + FENSTER_US ? now : pendUs + FENSTER_US;
      if (bis > pendKanteUs) pendAkkUs += bis - pendKanteUs;
    }
    pendAktiv   = aktiv;
    pendKanteUs = now;
  } else if (aktiv && (now - lastOpenEdgeUs) > MIN_OFFEN_US && (now - lastIsrUs) > TOTZEIT_US) {
    pend        = true;                                // Kandidat: erst nach FENSTER_US entscheiden
    pendUs      = now;
    pendAkkUs   = 0;
    pendAktiv   = true;
    pendKanteUs = now;
  }
  portEXIT_CRITICAL_ISR(&mux);
}

// In jedem Schleifendurchlauf aufrufen: bestaetigt oder verwirft den Kandidaten.
void pruefeAusloesung() {
  if (!pend) return;
  int64_t now = esp_timer_get_time();
  portENTER_CRITICAL(&mux);
  if (pend && (now - pendUs) >= FENSTER_US) {
    int64_t akk = pendAkkUs;
    if (pendAktiv) {                                   // noch aktiv: Rest bis Fensterende dazu
      int64_t rest = pendUs + FENSTER_US - pendKanteUs;
      if (rest > 0) akk += rest;
    }
    if (akk >= MIN_AKTIV_US) {
      lastIsrUs = pendUs;
      trigUs    = pendUs;
      trigFlag  = true;
      auslZaehler++;
    } else {
      stoerZaehler++;
      stoerMeldung = true;
    }
    pend = false;
  }
  portEXIT_CRITICAL(&mux);
  if (stoerMeldung) {
    stoerMeldung = false;
    Serial.printf("Stoerimpuls verworfen (Summe %d)\n", (int)stoerZaehler);
  }
}

void sendeMsg(const Msg &m) {
  esp_now_send(BROADCAST_ADDR, (const uint8_t *)&m, sizeof(Msg));
}

void ledSet(bool an) {
  if (LED_AKTIV) digitalWrite(LED_BUILTIN, an ? HIGH : LOW);
}

// ============================================================
//  Aussen-Tore (Knoten 1..3): Zustand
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
uint16_t eventSeq    = 0;

bool syncGueltig() {
  return offsetValid && (millis() - offsetUpdateMs) < SYNC_GUELTIG_MS;
}

// ============================================================
//  Ziel-Tor (Knoten 0): Zustand
// ============================================================
struct SyncAnfrage { uint8_t node; uint16_t seq; int64_t t1; int64_t t2; };
SyncAnfrage anfrRing[8];
volatile uint8_t anfrHead = 0;
volatile uint8_t anfrTail = 0;

volatile uint32_t lastSeenMs[N_KNOTEN]  = {0, 0, 0, 0};
volatile int32_t  lastEvtSeq[N_KNOTEN]  = {-1, -1, -1, -1};
volatile bool     evtValid[N_KNOTEN]    = {false, false, false, false};
volatile int64_t  evtUs[N_KNOTEN]       = {0, 0, 0, 0};

// Statusanzeige der Webseite
volatile uint32_t lastPegelMs[N_KNOTEN] = {0, 0, 0, 0};   // zuletzt "Eingang aktiv" gemeldet
volatile uint32_t lastEvtMs[N_KNOTEN]   = {0, 0, 0, 0};   // zuletzt Ausloesung angekommen
volatile int64_t  lastT1[N_KNOTEN]      = {0, 0, 0, 0};   // letzter Zeitstempel des Boards (Neustart-Erkennung)
volatile uint16_t neustarts[N_KNOTEN]   = {0, 0, 0, 0};   // erkannte Neustarts seit "Zuruecksetzen"
volatile uint8_t  zAusl[N_KNOTEN]       = {0, 0, 0, 0};   // gemeldete Zaehler der Boards (Diagnose)
volatile uint8_t  zStoer[N_KNOTEN]      = {0, 0, 0, 0};

volatile bool     startGueltig  = false;
volatile int64_t  startMasterUs = 0;
volatile uint32_t startWallMs   = 0;
volatile uint8_t  startKnoten   = 1;     // welcher Knoten den aktuellen Lauf gestartet hat

volatile uint8_t  betriebsart   = 0;     // 0 = Einzel (Start/Zwischentor/Ziel), 1 = zwei Bahnen
volatile bool     laneADone     = false; // 2 Bahnen: Bahn 1 (Ziel-Board) ist im Ziel
volatile int64_t  laneAUs       = 0;     //            ihre Zielzeit (Uhr des Ziel-Boards)

struct Lauf {
  uint32_t gesamt;      // Einzel: Start -> Ziel in us;  2 Bahnen: Zeit Bahn 1
  uint32_t split[2];    // Einzel: Start -> Zwischentor 1 / 2;  2 Bahnen: split[0] = Zeit Bahn 2 (0 = nicht gemessen)
  uint8_t  modus;       // 0 = Einzel, 1 = zwei Bahnen
};
Lauf     hist[10];
int      histN     = 0;
uint16_t resultSeq = 0;

WebServer server(80);

bool verbunden(int k) {
  uint32_t t = lastSeenMs[k];
  return t != 0 && (millis() - t) < VERBINDUNG_TIMEOUT_MS;
}

// ============================================================
//  ESP-NOW Empfang
// ============================================================
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  int64_t tRx = esp_timer_get_time();
  if (len != (int)sizeof(Msg)) return;
  Msg m;
  memcpy(&m, data, sizeof(Msg));
  if (m.magic != MAGIC) return;

  if (IST_ZIEL) {
    if (m.node == 0 || m.node >= N_KNOTEN) return;
    lastSeenMs[m.node] = millis();
    zAusl[m.node]  = m.ausl;
    zStoer[m.node] = m.stoer;
    if (m.pegel && (m.type == MSG_SYNC_REQ || m.type == MSG_LEVEL)) lastPegelMs[m.node] = millis();
    if (m.type == MSG_SYNC_REQ) {
      // Zeitstempel des Boards ist seit dessen Start gezaehlt: springt er zurueck, hat es neu gestartet
      if (m.t1 + 500000LL < lastT1[m.node]) neustarts[m.node]++;
      lastT1[m.node] = m.t1;
      portENTER_CRITICAL(&mux);
      uint8_t next = (anfrHead + 1) & 7;
      if (next != anfrTail) {
        anfrRing[anfrHead] = { m.node, m.seq, m.t1, tRx };
        anfrHead = next;
      }
      portEXIT_CRITICAL(&mux);
    } else if (m.type == MSG_EVENT) {
      if ((int32_t)m.seq != lastEvtSeq[m.node]) {   // Wiederholungen ignorieren
        // Start-Knoten: Knoten 1, falls verbunden, sonst Knoten 2 (fliegender Sprint)
        // (bei 2 Bahnen ist Knoten 2 die zweite Bahn im Ziel und nie ein Start)
        int sk = verbunden(1) ? 1 : ((verbunden(2) && betriebsart == 0) ? 2 : 0);
        portENTER_CRITICAL(&mux);
        lastEvtSeq[m.node] = m.seq;
        lastEvtMs[m.node]  = millis();
        if (sk != 0 && m.node == sk) {               // Start: neuer Lauf
          startMasterUs = m.t1;
          startWallMs   = millis();
          startKnoten   = (uint8_t)sk;
          startGueltig  = true;
          laneADone     = false;
          for (int k = 0; k < N_KNOTEN; k++) evtValid[k] = false;
        } else if (startGueltig && m.node > startKnoten) {   // Zwischentor
          evtUs[m.node]    = m.t1;
          evtValid[m.node] = true;
        }
        portEXIT_CRITICAL(&mux);
      }
    }
  } else {
    if (m.type == MSG_SYNC_RESP && m.node == KNOTEN) {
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
#status{padding:12px;font-size:clamp(16px,4.5vw,32px);font-weight:bold;color:#fff;background:#c00}
#zeit{font-size:clamp(60px,26vw,240px);font-weight:bold;line-height:1.1;margin:14px 0 0}
#zeit.z2{font-size:clamp(40px,15vw,130px);line-height:1.15}
#zeit .bn{font-size:.4em;font-weight:normal;margin-right:.5em}
#zeit .win{color:#080}
#seg{font-size:clamp(18px,5vw,34px);margin:8px auto 14px;max-width:700px}
#seg div{padding:4px 0;border-top:1px solid #ccc}
.row{font-size:clamp(16px,4vw,26px);margin:10px}
input{font-size:inherit;width:3.5em;text-align:center}
button{font-size:clamp(16px,4vw,26px);padding:10px 22px;margin:8px}
.mbtn{font-size:clamp(14px,3.6vw,22px);padding:8px 16px;margin:4px}
.mbtn.on{background:#06c;color:#fff}
#hist{font-size:clamp(15px,4vw,24px);list-style:none;padding:0;margin:10px 0}
#hist li{padding:4px 0;border-top:1px solid #ccc}
#plan{margin:6px auto;max-width:520px}
#dots{margin:10px 6px 0;font-size:clamp(14px,3.6vw,22px)}
.dg{display:inline-block;margin:4px 12px;white-space:nowrap}
.dot{display:inline-block;box-sizing:border-box;width:1.4em;height:1.4em;border-radius:50%;vertical-align:middle;margin:0 .8em 0 .45em;color:#fff;font-weight:bold;font-size:.9em;line-height:1.4em}
.dot.v1{background:#080}
.dot.v0{background:#c00}
.dot.p{box-shadow:0 0 0 5px #f90,0 0 16px 8px rgba(255,153,0,.65);animation:pl .35s infinite alternate}
@keyframes pl{from{box-shadow:0 0 0 5px #f90,0 0 6px 2px rgba(255,153,0,.3)}to{box-shadow:0 0 0 7px #f90,0 0 20px 10px rgba(255,153,0,.8)}}
small{color:#555}
</style></head><body>
<div id="status">Verbinde ...</div>
<div id="dots"></div>
<div><small id="diag"></small></div>
<div id="zeit">-,--</div>
<div id="seg">&nbsp;</div>
<div class="row" id="rowF">Strecke: <input id="pf" value="10" inputmode="decimal"> m</div>
<div class="row" id="rowM" style="display:none">Tor 1 bei <input id="p1" value="10" inputmode="decimal"> m
 &nbsp; Ziel bei <input id="pz" value="30" inputmode="decimal"> m</div>
<ul id="hist"></ul>
<button onclick="fetch('/reset',{method:'POST'})">Zur&uuml;cksetzen</button>
<div class="row">Betriebsart:
 <button class="mbtn" id="b0" onclick="setMode(0)">Einzel</button>
 <button class="mbtn" id="b1" onclick="setMode(1)">2 Bahnen</button></div>
<div id="plan"></div>
<div><small>Punkte: gr&uuml;n = Board verbunden, rot = keine Verbindung, oranger Ring = Eingang aktiv (Strahl unterbrochen / Kontakt zu),
 H&auml;kchen = Ausl&ouml;sung angekommen, St&ouml;rimpulse = kurze Fehlimpulse am Eingang, wurden herausgefiltert, &bdquo;2&times; neu&ldquo; = Board hat neu gestartet (Wackelkontakt Stromversorgung?)</small></div>
<div><small>Aufl&ouml;sung 0,01 s. Bei Klappenstart enth&auml;lt die Zeit bis Tor 1 die Reaktionszeit.</small></div>
<script>
const S={0:['Kein Start-Tor verbunden','#c00'],1:['Bereit','#080'],2:['Läuft ...','#e80']};
let lastMd=-1;
const tx=(x,y,s,c)=>'<text x="'+x+'" y="'+y+'" text-anchor="middle" font-size="11" fill="'+(c||'#333')+'">'+s+'</text>';
const gt=(x,y,h,c)=>'<rect x="'+(x-3)+'" y="'+y+'" width="6" height="'+h+'" rx="2" fill="'+c+'"/>';
const ln=(y,h)=>'<rect x="14" y="'+y+'" width="332" height="'+h+'" rx="'+(h/2)+'" fill="#eef1f4" stroke="#c5ccd3"/>';
function planSvg(md){
  let s='<svg viewBox="0 0 360 '+(md===1?152:122)+'" width="100%" xmlns="http://www.w3.org/2000/svg">';
  if(md===1){
    s+=ln(36,26)+ln(88,26);
    s+=tx(190,53,'Bahn 1','#888')+tx(190,105,'Bahn 2','#888');
    s+=gt(46,26,98,'#e80');
    s+=tx(66,16,'Start: Klappe (Board 1)','#c60');
    s+=gt(320,26,46,'#080')+gt(320,78,46,'#080');
    s+=tx(282,16,'Ziel 1: Board 0 + Handy','#080');
    s+=tx(282,138,'Ziel 2: Board 2','#080');
    s+=tx(110,138,'beide starten gleichzeitig','#888');
  }else{
    s+=ln(48,28);
    s+=gt(40,36,52,'#e80')+gt(130,36,52,'#06c')+gt(320,36,52,'#080');
    s+=tx(40,28,'Start','#c60')+tx(130,28,'Tor 1','#06c')+tx(320,28,'Ziel','#080');
    s+=tx(85,66,'&#8594;','#888')+tx(225,66,'&#8594;','#888');
    s+=tx(40,106,'Klappe','#c60')+tx(40,118,'Board 1','#c60');
    s+=tx(130,106,'Zwischentor','#06c')+tx(130,118,'Board 2','#06c');
    s+=tx(320,106,'Board 0','#080')+tx(320,118,'+ Handy','#080');
  }
  s+='</svg>';
  if(md!==1)s+='<div><small>Nur 2 Boards (Tor + Ziel): fliegender Sprint</small></div>';
  return s;
}

let data=null;
const el=id=>document.getElementById(id);
const f2=x=>x.toFixed(2).replace('.',',');
const f1=x=>x.toFixed(1).replace('.',',');
const dm=x=>x>0?String(x).replace('.',','):'?';
function num(id){const v=parseFloat(el(id).value.replace(',','.'));return v>0?v:0;}
function setMode(m){fetch('/modus?m='+m,{method:'POST'}).then(poll);}
function dots(){
  if(!data.d)return;
  const md=data.md;
  const nm=['Ziel (B0)','Start (B1)','Tor 1 (B2)','Tor 2 (B3)'];
  if(md===1){nm[0]='Bahn 1 (B0)';nm[2]='Bahn 2 (B2)';}
  const order=(md===1)?[1,0,2]:[1,2,3,0];
  let h='';
  for(const k of order){
    const d=data.d[k];
    if(!d[4])continue;
    h+='<span class="dg"><span class="dot v'+d[0]+(d[1]?' p':'')+'">'+(d[2]?'&#10003;':'')+'</span>'
      +nm[k]+(d[3]?' <small>('+d[3]+'&times; neu)</small>':'')+'</span>';
  }
  el('dots').innerHTML=h;
  let g='';
  for(const k of order){
    const d=data.d[k];
    if(!d[4])continue;
    g+=' &nbsp;'+nm[k]+': '+d[5]+' Ausl.'+(d[6]?' / <b style="color:#c60">'+d[6]+' St&ouml;rimpulse</b>':'');
  }
  el('diag').innerHTML=g;
}
function render(){
  if(!data)return;
  const md=data.md,m=data.m,s=S[data.st];let txt=s[0];
  if(data.st>0){
    txt+='  |  '+data.tn+' Tore verbunden';
    if(md===1&&!data.c2)txt+=' (Bahn 2 fehlt)';
  }
  el('status').textContent=txt;el('status').style.background=s[1];
  dots();
  el('b0').className='mbtn'+(md===0?' on':'');
  el('b1').className='mbtn'+(md===1?' on':'');
  if(lastMd!==md){lastMd=md;el('plan').innerHTML=planSvg(md);}
  el('rowF').style.display=(md===0&&m<2)?'block':'none';
  el('rowM').style.display=(md===0&&m>=2)?'block':'none';
  const h=data.h,z=el('zeit');
  if(h.length){
    const l=h[0];
    if(l[3]===1){
      z.className='z2';
      const a=l[0]/1e6,b=l[1]/1e6;
      const wa=(a>0&&(b<=0||a<b)),wb=(b>0&&(a<=0||b<a));
      z.innerHTML='<div'+(wa?' class="win"':'')+'><span class="bn">Bahn 1</span>'+(a>0?f2(a)+' s':'--')+'</div>'
        +'<div'+(wb?' class="win"':'')+'><span class="bn">Bahn 2</span>'+(b>0?f2(b)+' s':'--')+'</div>';
      el('seg').innerHTML=(a>0&&b>0)?'<div>Abstand: '+f2(Math.abs(a-b))+' s ('+(a<b?'Bahn 1':'Bahn 2')+' vorn)</div>':'&nbsp;';
    }else{
      z.className='';
      const t=l[0]/1e6;
      z.textContent=f2(t)+' s';
      let html='';
      if(m>=2){
        if(l[1]>0)html+='<div>Zeit bis Tor 1 ('+dm(num('p1'))+' m): '+f2(l[1]/1e6)+' s</div>';
        if(l[2]>0)html+='<div>Zeit bis Tor 2: '+f2(l[2]/1e6)+' s</div>';
        html+='<div>Endzeit ('+dm(num('pz'))+' m): '+f2(t)+' s</div>';
      }else{
        const d=num('pf')||10;
        html='<div>'+f1(d/t)+' m/s &nbsp;|&nbsp; '+f1(d/t*3.6)+' km/h</div>';
      }
      el('seg').innerHTML=html;
    }
  }else{
    z.className='';z.textContent='-,--';el('seg').innerHTML='&nbsp;';
  }
  let hh='';
  for(let i=0;i<h.length;i++){
    const l=h[i];let tx;
    if(l[3]===1){
      tx='Bahn 1: '+(l[0]>0?f2(l[0]/1e6):'--')+' | Bahn 2: '+(l[1]>0?f2(l[1]/1e6):'--');
    }else{
      const t=l[0]/1e6;tx=f2(t)+' s';
      if(m>=2){
        if(l[1]>0)tx+=' | Tor 1: '+f2(l[1]/1e6);
        if(l[2]>0)tx+=' | Tor 2: '+f2(l[2]/1e6);
      }else{
        const d=num('pf')||10;
        tx+=' ('+f1(d/t*3.6)+' km/h)';
      }
    }
    hh+='<li>'+(data.n-i)+':&nbsp; '+tx+'</li>';
  }
  el('hist').innerHTML=hh;
}
async function poll(){
  try{
    const r=await fetch('/status',{cache:'no-store'});
    data=await r.json();render();
  }catch(e){
    el('status').textContent='Keine Verbindung zum Ziel-Tor';el('status').style.background='#c00';
  }
}
const KEYS=['pf','p1','pz'];
try{
  for(const k of KEYS){const v=localStorage.getItem(k);if(v!==null)el(k).value=v;}
}catch(e){}
for(const k of KEYS){
  el(k).addEventListener('input',()=>{
    try{localStorage.setItem(k,el(k).value);}catch(e){}
    render();
  });
}
setInterval(poll,250);poll();
</script></body></html>
)rawliteral";

void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", PAGE);
}

void handleStatus() {
  bool k1 = verbunden(1), k2 = verbunden(2), k3 = verbunden(3);
  int md = betriebsart;
  int mode = (k1 && k2) ? 2 : ((k1 || k2) ? 1 : 0);   // Einzel: 0 = kein Start, 1 = zwei Tore, 2 = drei Tore
  int tore = 1 + (k1 ? 1 : 0) + (k2 ? 1 : 0) + (k3 ? 1 : 0);
  int st;
  if (md == 1) st = !k1 ? 0 : (startGueltig ? 2 : 1);   // 2 Bahnen: Start (Klappe) ist Knoten 1
  else         st = (mode == 0) ? 0 : (startGueltig ? 2 : 1);
  String s;
  s.reserve(900);
  s += "{\"st\":";
  s += st;
  s += ",\"m\":";
  s += mode;
  s += ",\"md\":";
  s += md;
  s += ",\"c2\":";
  s += (k2 ? 1 : 0);
  s += ",\"tn\":";
  s += tore;
  s += ",\"n\":";
  s += resultSeq;
  s += ",\"h\":[";
  for (int i = 0; i < histN; i++) {
    s += "[";
    s += hist[i].gesamt;
    s += ",";
    s += hist[i].split[0];
    s += ",";
    s += hist[i].split[1];
    s += ",";
    s += hist[i].modus;
    s += "]";
    if (i < histN - 1) s += ",";
  }
  // Statusanzeige: je Board [verbunden, Eingang aktiv, Ausloesung angekommen, Neustarts, bekannt]
  s += "],\"d\":[";
  uint32_t jetzt = millis();
  for (int k = 0; k < N_KNOTEN; k++) {
    int gesehen = (k == 0 || lastSeenMs[k] != 0) ? 1 : 0;
    int verb    = (k == 0 || verbunden(k)) ? 1 : 0;
    int pegel   = (lastPegelMs[k] != 0 && (jetzt - lastPegelMs[k]) < 2500) ? 1 : 0;
    int evt     = (lastEvtMs[k]   != 0 && (jetzt - lastEvtMs[k])   < 4000) ? 1 : 0;
    s += "[";
    s += verb;
    s += ",";
    s += pegel;
    s += ",";
    s += evt;
    s += ",";
    s += neustarts[k];
    s += ",";
    s += gesehen;
    s += ",";
    s += (k == 0) ? (int)auslZaehler : (int)zAusl[k];
    s += ",";
    s += (k == 0) ? (int)stoerZaehler : (int)zStoer[k];
    s += "]";
    if (k < N_KNOTEN - 1) s += ",";
  }
  s += "]}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", s);
}

void handleModus() {
  int m = server.arg("m").toInt();
  if (m < 0 || m > 1) m = 0;
  portENTER_CRITICAL(&mux);
  betriebsart  = (uint8_t)m;
  startGueltig = false;
  laneADone    = false;
  for (int k = 0; k < N_KNOTEN; k++) evtValid[k] = false;
  portEXIT_CRITICAL(&mux);
  Serial.printf("Betriebsart: %s\n", m == 1 ? "2 Bahnen" : "Einzel");
  server.send(200, "text/plain", "ok");
}

void handleReset() {
  portENTER_CRITICAL(&mux);
  startGueltig = false;
  laneADone    = false;
  for (int k = 0; k < N_KNOTEN; k++) evtValid[k] = false;
  portEXIT_CRITICAL(&mux);
  histN = 0;
  resultSeq = 0;
  for (int k = 0; k < N_KNOTEN; k++) neustarts[k] = 0;
  server.send(200, "text/plain", "ok");
}

// ============================================================
//  Aussen-Tore: Hauptschleife
// ============================================================
void loopAussen() {
  pruefeAusloesung();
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
        q.node  = KNOTEN;
        q.seq   = ++syncSeq;
        q.pegel = (digitalRead(PIN_LICHTSCHRANKE) == PEGEL_AUSGELOEST) ? 1 : 0;
        q.ausl  = auslZaehler;
        q.stoer = stoerZaehler;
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

  // --- Eingangspegel melden (Statusanzeige: sieht das Board seinen Sensor/Taster?) ---
  static int      letzterPegel   = -1;
  static uint32_t letzterPegelMs = 0;
  int pegel = (digitalRead(PIN_LICHTSCHRANKE) == PEGEL_AUSGELOEST) ? 1 : 0;
  if (pegel != letzterPegel && (nowMs - letzterPegelMs) >= 30) {
    letzterPegel   = pegel;
    letzterPegelMs = nowMs;
    Msg p = {};
    p.magic = MAGIC;
    p.type  = MSG_LEVEL;
    p.node  = KNOTEN;
    p.pegel = (uint8_t)pegel;
    p.ausl  = auslZaehler;
    p.stoer = stoerZaehler;
    p.t1    = esp_timer_get_time();
    sendeMsg(p);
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
      m.type  = MSG_EVENT;
      m.node  = KNOTEN;
      m.seq   = ++eventSeq;
      m.t1    = t + off;                 // Zeit in der Uhr des Ziel-Tors
      m.ausl  = auslZaehler;
      m.stoer = stoerZaehler;
      for (int i = 0; i < 3; i++) {      // 3 Wiederholungen (Broadcast hat kein ACK)
        sendeMsg(m);
        delay(4);
      }
      Serial.printf("Knoten %d: Ausloesung gesendet\n", KNOTEN);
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
  pruefeAusloesung();
  server.handleClient();

  // Statusanzeige: eigener Eingang des Ziel-Boards
  if (digitalRead(PIN_LICHTSCHRANKE) == PEGEL_AUSGELOEST) lastPegelMs[0] = millis();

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
    r.node  = a.node;
    r.seq   = a.seq;
    r.t1    = a.t1;
    r.t2    = a.t2;
    r.t3    = esp_timer_get_time();   // unmittelbar vor dem Senden
    sendeMsg(r);
  }

  // --- Start verfaellt nach Timeout ---
  if (startGueltig && (millis() - startWallMs) > (uint32_t)(MAX_ZEIT_US / 1000)) {
    portENTER_CRITICAL(&mux);
    startGueltig = false;
    portEXIT_CRITICAL(&mux);
  }

  // --- Ausloesung am Ziel ---
  if (trigFlag) {
    lastEvtMs[0] = millis();                 // Statusanzeige
    int64_t tB, st;
    bool gv;
    uint8_t sk, bm;
    bool ev[N_KNOTEN];
    int64_t eu[N_KNOTEN];
    portENTER_CRITICAL(&mux);
    tB = trigUs;
    trigFlag = false;
    gv = startGueltig;
    st = startMasterUs;
    sk = startKnoten;
    bm = betriebsart;
    for (int k = 0; k < N_KNOTEN; k++) { ev[k] = evtValid[k]; eu[k] = evtUs[k]; }
    portEXIT_CRITICAL(&mux);

    if (!gv) {
      Serial.println("Ziel ausgeloest, aber kein Start -> ignoriert");
    } else if (bm == 1) {
      // 2 Bahnen: dieses Board = Bahn 1. Abgeschlossen wird erst weiter unten.
      if (!laneADone) {
        portENTER_CRITICAL(&mux);
        laneAUs   = tB;
        laneADone = true;
        portEXIT_CRITICAL(&mux);
        Serial.printf("Bahn 1: %.3f s\n", (double)(tB - st) / 1e6);
      }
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
        Lauf L = {};
        L.modus  = 0;
        L.gesamt = (uint32_t)dt;
        int64_t last = 0;
        for (int k = sk + 1; k < N_KNOTEN; k++) {
          if (k < 2 || !ev[k]) continue;
          int64_t sp = eu[k] - st;
          if (sp > last && sp < dt) {
            L.split[k - 2] = (uint32_t)sp;
            last = sp;
          }
        }
        portENTER_CRITICAL(&mux);
        startGueltig = false;
        for (int k = 0; k < N_KNOTEN; k++) evtValid[k] = false;
        portEXIT_CRITICAL(&mux);

        memmove(&hist[1], &hist[0], 9 * sizeof(Lauf));
        hist[0] = L;
        if (histN < 10) histN++;
        resultSeq++;
        Serial.printf("ZEIT: %.3f s  (T1 %.3f  T2 %.3f)\n", (double)dt / 1e6,
                      (double)L.split[0] / 1e6, (double)L.split[1] / 1e6);
        ledSet(false); delay(80); ledSet(true);
      }
    }
  }

  // --- 2 Bahnen: Lauf abschliessen, wenn beide im Ziel sind (oder 10 s nach der ersten) ---
  static uint32_t ersterZielMs = 0;
  if (!startGueltig) {
    ersterZielMs = 0;
  } else if (betriebsart == 1) {
    bool dA = laneADone, dB = evtValid[2];
    if ((dA || dB) && ersterZielMs == 0) ersterZielMs = millis();
    if ((dA && dB) || ((dA || dB) && (millis() - ersterZielMs) > 10000UL)) {
      int64_t st2, a, b;
      bool okA, okB;
      portENTER_CRITICAL(&mux);
      st2  = startMasterUs;
      okA  = laneADone;  a = laneAUs;
      okB  = evtValid[2]; b = evtUs[2];
      startGueltig = false;
      laneADone    = false;
      for (int k = 0; k < N_KNOTEN; k++) evtValid[k] = false;
      portEXIT_CRITICAL(&mux);
      ersterZielMs = 0;

      int64_t ta = okA ? (a - st2) : 0;
      int64_t tb = okB ? (b - st2) : 0;
      Lauf L = {};
      L.modus = 1;
      if (ta >= MIN_ZEIT_US && ta <= MAX_ZEIT_US) L.gesamt   = (uint32_t)ta;   // Bahn 1
      if (tb >= MIN_ZEIT_US && tb <= MAX_ZEIT_US) L.split[0] = (uint32_t)tb;   // Bahn 2
      if (L.gesamt == 0 && L.split[0] == 0) {
        Serial.println("2 Bahnen: keine gueltige Zeit -> verworfen");
      } else {
        memmove(&hist[1], &hist[0], 9 * sizeof(Lauf));
        hist[0] = L;
        if (histN < 10) histN++;
        resultSeq++;
        Serial.printf("BAHNEN: B1 %.3f s  B2 %.3f s\n", (double)L.gesamt / 1e6, (double)L.split[0] / 1e6);
        ledSet(false); delay(80); ledSet(true);
      }
    }
  }

  ledSet(verbunden(1) || verbunden(2));
}

// ============================================================
//  setup / loop
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);             // LED aus (wird nur mit LED_AKTIV = true benutzt)
  pinMode(PIN_LICHTSCHRANKE, INPUT_PULLUP);   // Sensor mit externem 10k-Pullup, Taster nur nach GND
  pinMode(PIN_TEST_TASTER, INPUT_PULLUP);

  if (IST_ZIEL) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASSWORT, WLAN_KANAL);
  } else {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
  }
  WiFi.setSleep(false);
  esp_wifi_set_channel(WLAN_KANAL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW Initialisierung fehlgeschlagen");
    while (true) { delay(1000); }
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

  attachInterrupt(digitalPinToInterrupt(PIN_LICHTSCHRANKE), isrSensor, CHANGE);
  if (TEST_TASTER_AKTIV) attachInterrupt(digitalPinToInterrupt(PIN_TEST_TASTER), isrAusloesung, FALLING);

  if (IST_ZIEL) {
    server.on("/", handleRoot);
    server.on("/status", handleStatus);
    server.on("/modus", HTTP_POST, handleModus);
    server.on("/reset", handleReset);
    server.begin();
    Serial.println("ZIEL-TOR bereit. WLAN: Sprintzeit, Seite: http://192.168.4.1");
  } else {
    eventSeq = (uint16_t)(esp_random() & 0xFFFF);
    // Aussen-Tore versetzt abgleichen, damit sich die Abgleiche nicht ueberlappen
    lastBurstMs = millis() - SYNC_INTERVAL_MS + (uint32_t)KNOTEN * 400UL;
    Serial.printf("TOR %d bereit.\n", KNOTEN);
  }
}

void loop() {
  if (IST_ZIEL) loopZiel(); else loopAussen();
  delay(1);
}
