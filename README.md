# Sprintzeitmessung mit zwei ESP32 (Version 0.1) + Zielfotoauswertung mit Webcam

Zwei Tore (Start und Ziel), je ein ESP32 mit Omron-Lichtschranke. Das Ziel-Tor spannt ein WLAN auf und zeigt die Zeit auf einer Webseite an (Handy oder Notebook).

**Wichtig vorab:** Der Code ist von mir geschrieben, aber noch **nicht auf echter Hardware getestet**. Rechne mit ein oder zwei kleinen Anpassungen beim ersten Flashen. Schick mir einfach die Fehlermeldung bzw. die Ausgabe vom seriellen Monitor, dann korrigieren wir das.

---

## 1. Arduino-IDE einrichten (einmalig)

1. **Arduino IDE 2.x** installieren (arduino.cc).
2. Datei -> Voreinstellungen -> "Zusätzliche Boardverwalter-URLs":
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
3. Werkzeuge -> Board -> Boardverwalter -> nach **esp32** suchen -> "esp32 by Espressif Systems" installieren. **Version 3.0 oder neuer** (der Code nutzt die Funktions-Signaturen von Core 3.x).
4. Board wählen: Werkzeuge -> Board -> esp32 -> **ESP32 Dev Module**.
   **Bei ESP32-S3-DevKitC-1 (N16R8):** Board **"ESP32S3 Dev Module"** wählen und dann einstellen:
   PSRAM: **Disabled** (wird nicht gebraucht, eine falsche PSRAM-Einstellung kann das Booten verhindern), Flash Size: 16MB oder Standard, USB CDC On Boot: **Disabled**. Zum Programmieren und für den Seriellen Monitor die USB-C-Buchse mit der Beschriftung **UART** benutzen. GPIO 35, 36, 37 sind beim N16R8 belegt und für eigene Zwecke nicht nutzbar. Die Onboard-LED ist eine RGB-LED und leuchtet unter Umständen weiß statt blau oder gar nicht, das ist unkritisch.
5. USB-Treiber: Je nach Board ist ein CP2102- oder CH340-Chip drauf. Windows installiert den meist selbst, sonst Treiber vom Chiphersteller laden.
6. Die Datei `sprintzeit.ino` öffnen. Die IDE fragt, ob sie einen Ordner `sprintzeit` anlegen soll: **Ja**.

Keine zusätzlichen Bibliotheken nötig.

## 2. Beide ESP32 flashen

Am Anfang der Datei steht unter EINSTELLUNGEN:

```cpp
const bool IST_ZIEL = false;   // false = Start-Tor, true = Ziel-Tor
```

1. Mit `false` auf den **ersten** ESP32 hochladen (das ist das Start-Tor, Tor A).
2. Auf `true` ändern und auf den **zweiten** ESP32 hochladen (das ist das Ziel-Tor, Tor B).
3. Beschriften, welcher welcher ist.

Hängt der Upload bei "Connecting...", die **BOOT**-Taste am Board gedrückt halten, bis der Upload startet.

## 3. Erster Test ohne Lichtschranken (nur Tastendruck)

Die **BOOT-Taste** jedes Boards löst genauso aus wie eine Lichtschranke.

1. Beide Boards per USB mit Strom versorgen (Powerbank oder Rechner).
2. Nach ein paar Sekunden leuchtet die **blaue LED** auf beiden Boards dauerhaft: Das Start-Tor hat dann einen gültigen Uhrenabgleich, das Ziel-Tor sieht das Start-Tor.
3. Handy: WLAN **Sprintzeit** verbinden (Passwort `sprint1234`). Das Handy meldet "kein Internet": Verbindung trotzdem behalten, ggf. mobile Daten kurz ausschalten.
4. Im Browser `http://192.168.4.1` öffnen. Oben sollte grün **Bereit** stehen.
5. **BOOT-Taste am Start-Tor** drücken (Anzeige: "Läuft ..."), eine Sekunde warten, dann **BOOT-Taste am Ziel-Tor** drücken. Die Zeit erscheint auf dem Handy.

Zusätzlich gibt der Serielle Monitor (115200 Baud) Meldungen aus, z. B. `Sync ok: Laufzeit(min) ...`, `START gesendet`, `ZEIT: ...`.

Wenn die LED nicht leuchtet: siehe Fehlersuche unten.

## 4. Lichtschranken anschließen (je Tor)

Omron-Sensor (NPN, Standardfarben, **bitte gegen Typenschild/Datenblatt prüfen**):

| Sensor-Ader | Anschluss |
|---|---|
| Braun | +12 V |
| Blau | 0 V (GND) |
| Schwarz (Ausgang) | über **1 kΩ** an **GPIO 4** |

Zusätzlich:
- **10 kΩ** von GPIO 4 nach **3,3 V** (Pullup). Den Pullup **niemals** an 12 V legen, sonst ist der GPIO hin.
- GND vom Sensor und GND vom ESP32 verbinden.
- Versorgung: 12-V-Quelle, daraus ein **Buck-Wandler auf 5 V** für den **5V/VIN-Pin** des ESP32. Der Sensor hängt direkt an den 12 V.

Am Sensor die Schaltart so einstellen, dass der **Ausgang bei Unterbrechung des Strahls nach LOW geht** (Dark-ON). Dann passt die Voreinstellung `AUSLOESE_FLANKE FALLING`. Ist es bei dir umgekehrt, `RISING` eintragen.

Reflektor gegenüber des Sensors anbringen, beide auf **Hüfthöhe**, fest montiert (Stativ).

## 5. Test mit Lichtschranken

1. Hand durch den Strahl des Start-Tors ziehen: Auf dem Seriellen Monitor erscheint `START gesendet`, die Webseite zeigt "Läuft ...".
2. Hand durch den Strahl am Ziel-Tor: Die Zeit erscheint.
3. Plausibilitätstest: beide Tore **dicht hintereinander** (1 bis 2 m), Hand oder Ball mit bekannter Geschwindigkeit durchziehen. Die Zeiten müssen stimmig und wiederholbar sein.
4. Genauigkeit prüfen: die Zeit zusätzlich per Handyvideo mit 120 oder 240 fps gegenmessen (Einzelbildzählung).

## 6. Einsatz in der Halle

- Tore z. B. 10 m auseinander (Fliegender Sprint: Anlauf vor dem Start-Tor).
- Auf der Webseite die **Strecke in Metern** eintragen (merkt sich der Browser), die Webseite rechnet m/s und km/h.
- Nach einem Lauf ist das System sofort wieder bereit.
- "Zurücksetzen" löscht die Liste.

## Einstellungen im Code

| Konstante | Bedeutung |
|---|---|
| `TOTZEIT_US` | Nach einer Auslösung wird 1,5 s lang jede weitere ignoriert (Arme und Beine). |
| `MIN_ZEIT_US` | Kürzere Zeiten (< 0,2 s) gelten als Fehlauslösung. |
| `MAX_ZEIT_US` | Nach 30 s ohne Ziel verfällt der Start. |
| `SYNC_INTERVAL_MS` | Alle 2 s gleicht das Start-Tor die Uhr ab. |
| `WLAN_KANAL` | Muss bei beiden Toren gleich sein. |

## Fehlersuche

- **LED bleibt aus / Webseite zeigt "Kein Start-Tor verbunden":** Beide Boards neu starten, der Serielle Monitor am Start-Tor sollte `Sync ok` zeigen. Steht dort "keine Antwort", ist die Funkverbindung das Problem: gleicher `WLAN_KANAL`, Boards nicht direkt nebeneinander an einem 5-V-Netzteil mit starker Störung, Abstand zunächst 1 bis 2 m.
- **Kompilierfehler bei `onReceive` oder `esp_now_register_recv_cb`:** Core-Version prüfen (muss 3.x sein).
- **Sensor löst nicht aus:** Mit Voltmeter am GPIO 4 messen: ca. 3,3 V im Ruhezustand, nahe 0 V bei ausgelöstem Sensor. Sonst Schaltart (Light-ON / Dark-ON) oder `AUSLOESE_FLANKE` anpassen.
- **Mehrfachauslösungen:** `TOTZEIT_US` erhöhen, Strahlhöhe auf Rumpf einstellen.
- **Handy springt aus dem WLAN:** Beim Verbinden "trotzdem verbunden bleiben" wählen oder mobile Daten ausschalten.

## Bekannte Grenzen von Version 0.1

- Anzeige in 0,01 s. Intern wird mit Mikrosekunden gerechnet, die tatsächliche Genauigkeit hängt an Sensor (ca. 1 ms) und Funk-Abgleich (ca. 1 ms).
- Nur ein Läufer gleichzeitig.
- Keine Verschlüsselung der ESP-NOW-Pakete, das WLAN-Passwort steht im Code.
- Reichweite auf 100 m noch nicht getestet (Reichweitentest im Frühjahr).

## Ausblick

- Startklappe (dritter ESP32, Kontakt oder Beschleunigungssensor) als zusätzliches Start-Tor.
- Reichweite: ESP-NOW Long-Range-Modus und/oder externe Antenne.
- Zielvideo (120/240 fps) mit Einzelzeit-Auswertung.
