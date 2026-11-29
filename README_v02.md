# Sprintzeitmessung Version 0.2: Startklappe + Zwischentor + Ziel

**Stand:** Version 0.1 hat bei dir auf dem Tisch funktioniert. Version 0.2 ist neu geschrieben und noch **ungetestet**. Falls etwas nicht läuft, weiter mit 0.1 arbeiten und mir die Ausgabe des Seriellen Monitors schicken.

## Was ist neu

- Ein Sketch (`sprintzeit_v02.ino`) für **alle** Tore, die Rolle legst du oben mit `KNOTEN` fest:

| KNOTEN | Rolle |
|---|---|
| 0 | **Ziel** (WLAN "Sprintzeit", Webseite, sammelt alle Zeiten) |
| 1 | **Start**: Startklappe oder Lichtschranke am Start |
| 2 | **Zwischentor 1** |
| 3 | Zwischentor 2 (optional) |

- Mit nur **zwei Boards (KNOTEN 1 und 0)** läuft alles wie in 0.1. Das ist dein Hardwaretest.
- Die Webseite zeigt jetzt **Abschnittszeiten und Geschwindigkeiten**. Oben trägst du die Positionen der Tore ab Start ein (z. B. Tor 1 bei 10 m, Ziel bei 30 m).
- Die Statuszeile zeigt, welche Tore gerade verbunden sind.

## Einrichten

1. Datei `sprintzeit_v02.ino` in einen Ordner `sprintzeit_v02` legen und öffnen (die IDE fragt ggf. selbst).
2. Board-Einstellungen wie bei 0.1 ("ESP32S3 Dev Module", PSRAM Disabled).
3. Für jeden ESP32 `KNOTEN` ändern und hochladen:
   - Ziel: `const uint8_t KNOTEN = 0;`
   - Start/Klappe: `1`
   - Zwischentor: `2`
4. Boards beschriften.

## Startklappe anschließen

Der Taster der Klappe wird wie eine Lichtschranke angeschlossen, aber einfacher:
- Taster zwischen **GPIO 4** und **GND** (Schließer: im Ruhezustand offen, beim Zuschlagen geschlossen).
- Der interne Pullup ist eingeschaltet. Bei langem Kabel zusätzlich 10 kΩ von GPIO 4 nach 3,3 V und 100 nF von GPIO 4 nach GND.
- Prellen des Kontakts fängt die Totzeit (1,5 s) ab.
- Die **Startzeit ist der Moment des Zuschlagens**. Die Reaktionszeit des Läufers steckt damit im ersten Abschnitt.

## Test mit zwei Boards (ohne Lichtschranken)

1. Start-Board (KNOTEN 1) und Ziel-Board (KNOTEN 0) mit Strom versorgen. Beide LEDs sollten nach ein paar Sekunden leuchten.
2. Handy: WLAN "Sprintzeit", Seite `http://192.168.4.1`. Oben steht "Bereit | Start verbunden".
3. BOOT-Taste am Start-Board, eine Sekunde warten, BOOT-Taste am Ziel-Board. Die Zeit erscheint.

## Test mit drei Boards

1. Dritter ESP32 mit `KNOTEN = 2`. In der Statuszeile erscheint "Start + Tor 1 verbunden".
2. Reihenfolge: BOOT-Taste am Start-Board, nach 1 s BOOT-Taste am Zwischen-Board (Tor 1), nach nochmals 1 s BOOT-Taste am Ziel-Board.
3. Die Webseite zeigt die Zeit "Start → Tor 1", "Tor 1 → Ziel" und die Geschwindigkeiten, sobald du die Positionen eingetragen hast (z. B. Tor 1 bei 10, Ziel bei 30).

## Hinweise

- **Reaktionszeit:** Mit Klappe und zwei Lichtschranken bekommst du sie nicht direkt. "Start → Tor 1" ist Reaktion plus Anlaufzeit. Die reine Laufgeschwindigkeit liefert "Tor 1 → Ziel".
- **Reihenfolge ist wichtig:** Ein Zwischentor, das vor dem Start oder nach dem Ziel auslöst, wird ignoriert.
- **Fehlt ein Zwischentor** (z. B. Funkpaket verloren), erscheint nur die Gesamtzeit.
- Es ist immer nur **ein Läufer gleichzeitig** möglich.
- **Beschleunigung:** Mit einem Zwischentor siehst du Abschnittsgeschwindigkeiten. Eine echte Beschleunigungskurve braucht mehr Tore (Version 0.3, bis zu Knoten 3 ist schon vorbereitet).

## Fehlersuche

- **Zwischentor wird nicht angezeigt:** Serieller Monitor am Zwischen-Board: Steht dort `Sync ok`? Wenn nicht, gleicher `WLAN_KANAL`, Abstand zunächst klein halten.
- **Zeiten wirken verrutscht:** Prüfe, ob alle Boards denselben Sketch-Stand (0.2) haben. Boards mit Version 0.1 und 0.2 verstehen sich nicht.
- **Keine Verbindung:** Beide Boards neu starten.
