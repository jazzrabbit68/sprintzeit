# Zielfoto (zielfoto.py), Version 0.2

Zielfoto-Programm für den Laptop (Prototyp). Es nimmt von einer Kamera nur einen senkrechten Streifen an der Ziellinie auf und legt die Streifen nebeneinander. So entsteht ein Zielfoto, in dem die Läufer "abgerollt" erscheinen und die Zeit nach links läuft. Die Bahnen liegen im Bild übereinander, die Zeiten werden per Klick abgelesen.

**Stand:** Prototyp. Es zeigt den **Abstand zum Ersten**, noch keine Zeit seit dem Start. Die Kopplung an die Lichtschranken (ESP32) fehlt noch.

## Installation

```
pip install opencv-python numpy pillow
```

Linux Mint, Python 3. Pillow sorgt für glatte Schrift; ohne Pillow läuft das Programm mit einfacherer Schrift. Die Kamera wird direkt über V4L2 geöffnet.

## Start

```
python3 zielfoto.py                      # Kamera 0, 4 Bahnen
python3 zielfoto.py --kamera 2           # externe Kamera
python3 zielfoto.py --sim                # ohne Kamera, simulierte Läufer
```

Welche Nummer die Kamera hat: `ls /dev/video*` oder `v4l2-ctl --list-devices` (die gerade Nummer ist meist das Bild). Beenden: Q im Videofenster, das X oder Strg+C im Terminal.

### Optionen

| Option | Bedeutung | Standard |
|---|---|---|
| `--kamera N` | Kameranummer | 0 |
| `--breite`, `--hoehe` | Auflösung | 640 × 480 |
| `--fps N` | gewünschte Bildrate (die Kamera nimmt, was sie kann) | 60 |
| `--puffer S` | so viele Sekunden werden rückwirkend gespeichert und im Zielfoto gezeigt | 10 |
| `--linie F` | Lage der Ziellinie im Bild, 0 bis 1 | 0,5 |
| `--streifen N` | Halbbreite des Streifens in Pixel (Mittelwert) | 1 |
| `--richtung rechts/links` | Laufrichtung im Kamerabild | rechts |
| `--bahnen N` | Anzahl Bahnen | 4 |
| `--bahn1 unten/oben` | Lage von Bahn 1 im Bild | unten |
| `--beschneiden` | Zielfoto automatisch auf den Bereich mit Bewegung zuschneiden (sonst wird der ganze Puffer gezeigt) | aus |
| `--ohne-korrektur` | Flackerkorrektur ausschalten (siehe unten) | aus (Korrektur ist an) |
| `--sim`, `--test` | Simulation, Selbsttest ohne Fenster | |

Beispiel Global-Shutter-Kamera: `python3 zielfoto.py --kamera 2 --breite 1280 --hoehe 800 --fps 120`. Welche Auflösungen die Kamera kann: `v4l2-ctl -d /dev/video2 --list-formats-ext`.

## Funktion

- Von jedem Kamerabild bleibt nur der Streifen an der Ziellinie. Er wird mit dem Zeitstempel in einem **Ringpuffer im Arbeitsspeicher** gehalten (letzte `--puffer` Sekunden). Es wird **kein Video** gespeichert.
- Beim Einfrieren werden die Streifen des ganzen Puffers zum Zielfoto zusammengesetzt (mit `--beschneiden` nur der Bereich mit Bewegung). Die Leertaste also möglichst kurz nach dem Lauf drücken.
- Der automatische Vorschlag (`v`) sucht je Bahn die erste Veränderung gegenüber dem Hintergrund. Gleichmäßige Helligkeitsänderungen (Belichtungsregelung der Kamera) werden dabei herausgerechnet.
- Bei `--richtung rechts` läuft die Zeit im Bild nach links, damit die Läufer natürlich aussehen. Das Zeitlineal unter dem Bild zeigt die Zeit in Sekunden.
- Die Bahnen sind waagerechte Bänder im Bild. Die Bahn eines Klicks ergibt sich aus der Höhe.
- Die Zeitauflösung ist der Bildtakt (30 fps ≈ 33 ms, 120 fps ≈ 8 ms). Er steht im Lineal.

## Bedienung

Die wichtigsten Tasten stehen immer **im Fenster am unteren Rand** (Live-Ansicht und Zielfoto). Tasten gelten nur, wenn das Videofenster den Fokus hat (vorher einmal hineinklicken).

**Live-Ansicht**

| Eingabe | Wirkung |
|---|---|
| Leertaste | Bild einfrieren (Zielfoto) |
| Klick ins Bild | nächste blaue Bahnlinie springt an die Klickstelle (bei 4 Bahnen gibt es 5 Linien: obere Außenlinie, 3 Trennlinien, untere Außenlinie) |
| `+` / `-` | Anzahl Bahnen ändern (1 bis 8), Linien werden neu verteilt, danach auf die echten Bahnen ziehen |
| `p` / `o` | Puffer 2 s länger / kürzer (2 bis 60 s), steht unten im Bild |
| `r` | Bahnlinien gleichmäßig zurücksetzen |
| `a` / `d` oder Pfeil links/rechts | gelbe Ziellinie 1 Pixel verschieben; `A` / `D` oder Bild hoch/runter: 10 Pixel |
| `q` / Esc / X | Beenden |

**Zielfoto**

| Eingabe | Wirkung |
|---|---|
| Linksklick | Marke setzen: Zeit der angeklickten Stelle für die Bahn dieser Höhe (Brust anklicken). Neuer Klick in derselben Bahn ersetzt die alte Marke |
| Rechtsklick | letzte Marke löschen, `c` alle Marken löschen |
| `v` | automatischer Vorschlag (Vorderkante je Bahn), danach per Klick korrigieren |
| `b` | **Bahnlinien-Modus**: Klicks verschieben jetzt die Bahnlinien (nochmal `b` = fertig). Die Marken ordnen sich danach den Bahnen neu zu |
| Pfeil hoch/runter oder `+` / `-` oder Mausrad | Zeitachse zoomen |
| Pfeil links/rechts oder `,` / `.` | Ausschnitt schieben; Bild hoch/runter oder `<` / `>`: schneller |
| `s` | als PNG speichern (mit Ergebnisliste), die Liste steht auch im Terminal |
| Leertaste | zurück zur Live-Ansicht (Marken und Puffer werden gelöscht) |
| `q` / Esc / X | Beenden |

Die Liste unter dem Bild: Platz, Bahn und Abstand zum Ersten, zum Beispiel "2. Bahn 3 +0,043 s".

Falls eine Taste nicht reagiert: Programm mit `--tastentest` starten, dann steht der Tastencode im Terminal.

## Aufbau

- Die Kamera steht seitlich der Ziellinie, **erhöht** (etwa 2 bis 3 m) und schaut leicht schräg nach unten, damit die Bahnen im Bild übereinander liegen und sich nicht verdecken. Fest montiert (Stativ), nicht wackeln.
- Die Ziellinie im Bild ist die gelbe Linie der Live-Ansicht. Damit sie auf der echten Ziellinie liegt, braucht der Boden eine sichtbare Markierung quer über alle Bahnen (z. B. ein Streifen helles Klebeband, oder die Lichtschranken selbst als Bezug). Auf grünem Hallenboden mit dunklen Linien fällt eine weiße Linie am besten auf.
- Die Ziellinie muss im Bild senkrecht sein: Kamera gerade ausrichten und die gelbe Linie auf die Ziellinie schieben.
- Möglichst hell, einfacher Hintergrund. Bei Kunstlicht und hoher Bildrate kann es flackern, in dunklen Hallen fällt die Bildrate. Die Live-Ansicht zeigt die tatsächliche Rate.
- Ausgewertet wird die **Brust** des Läufers an der Linie.

## Fehlersuche

- **Kein Bild von der Kamera:** andere `--kamera`-Nummer probieren, Kamera darf nicht von einem anderen Programm benutzt werden.
- **Kamera blockiert nach hartem Beenden:** `fuser -v /dev/video0`, dann `pkill -f zielfoto.py`, notfalls USB-Kabel ab- und anstecken.
- **Die Tasten reagieren nicht:** erst ins Videofenster klicken, nicht in die Mitte des Zielfotos (dort setzt der Klick eine Marke).
- **Die Bildrate ist niedriger als erwartet:** mehr Licht, oder kleinere Auflösung wählen. Das Programm gibt beim Start aus, welche Einstellung funktioniert hat.
- **Der Lauf ist nicht im Bild:** nach mehr als `--puffer` Sekunden ist er aus dem Speicher. Leertaste früher drücken oder `--puffer 20` setzen.
- **Das Bild sieht gespiegelt aus:** Laufrichtung im Kamerabild mit `--richtung links` bzw. `rechts` einstellen (nur Darstellung, die Zeiten stimmen in beiden Fällen).

## Noch nicht enthalten

- Kopplung an die Zeiten der Lichtschranken (Zeit seit Start statt Abstand zum Ersten) und Kalibrierung der Kameraverzögerung.
- Rohvideo speichern, Video-Datei als Quelle (`--video`).
