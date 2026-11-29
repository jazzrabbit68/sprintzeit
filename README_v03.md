# Sprintzeitmessung Version 0.3: Einzel und 2 Bahnen

**Stand:** Version 0.3 ist neu und noch **nicht auf Hardware getestet** (der Code wurde nur auf Syntax geprüft). Die Version 0.2.2 bleibt als Rückfalllösung.

**Wichtig:** Alle Boards müssen auf Version 0.3 sein (Ziel, Start, Tor 2). Die Rollen (`KNOTEN`) bleiben wie bisher:

| Board | KNOTEN | Aufgabe |
|---|---|---|
| Board 0 | 0 | Ziel, WLAN und Webseite, Handy |
| Board 1 | 1 | Startklappe |
| Board 2 | 2 | Zwischentor (Einzel) **oder** zweite Bahn im Ziel (2 Bahnen) |

Die Betriebsart schaltest du auf der Webseite um (Knöpfe **Einzel** / **2 Bahnen** unten). Unter den Knöpfen zeigt die Seite das passende Aufbauschema. Nach einem Neustart von Board 0 ist wieder **Einzel** aktiv.

---

## Betriebsart 1: Einzel (wie bisher)

Ein Läufer, Start mit Klappe, Zwischentor und Ziel.

```
 Start        Tor 1                  Ziel
 [Klappe]-----[Tor]------------------[Tor]
  Board 1      Board 2                Board 0 + Handy
 |<--- 10 m --->|<------ 20 m ------->|
```

- Die Seite zeigt **Zeit bis Tor 1** und **Endzeit** (Positionen nur als Beschriftung, 10 m / 30 m änderbar).
- Mit nur zwei Boards (Klappe und Ziel, oder Tor und Ziel) bekommst du den **fliegenden Sprint** mit Zeit und Geschwindigkeit über die eingestellte Strecke.

## Betriebsart 2: 2 Bahnen

Zwei Läufer starten gleichzeitig mit dem Klappensignal, beide werden im Ziel gestoppt.

```
                 Startblöcke
 Bahn 1:  [Block 1] ================================== [Tor]  Board 0 + Handy (Bahn 1)
                      ^ Klappe (Board 1)
 Bahn 2:  [Block 2] ================================== [Tor]  Board 2 (Bahn 2)
```

- **Board 2 wandert vom Zwischentor ins Ziel** und steht neben Bahn 2. Board 0 steht an Bahn 1.
- Beide Zielzeiten laufen ab dem Klappenschlag. Die Seite zeigt **Bahn 1** und **Bahn 2** untereinander, den **Abstand** und färbt den schnelleren grün.
- Beide Lichtschranken müssen **auf gleicher Höhe der Ziellinie** stehen, sonst sind die Zeiten nicht vergleichbar.
- Der Lauf wird abgeschlossen, wenn beide im Ziel sind. Kommt nur einer an, wird **10 s nach dem ersten** abgeschlossen und die andere Bahn mit "--" angezeigt.
- In dieser Betriebsart gibt es **keine Zwischenzeiten** (zwei Lichtschranken reichen dafür nicht).

## Umbau zwischen den Betriebsarten

1. Auf der Webseite die Betriebsart wählen (Schema beachten).
2. Board 2 samt Lichtschranke an die gezeigte Stelle versetzen.
3. Mit **Zurücksetzen** die alte Liste löschen (der Wechsel selbst bricht nur einen laufenden Lauf ab, die Liste bleibt).

## Hinweise

- Reflexlichtschranken mit Reflektor in benachbarten Bahnen: Strahlen parallel und mit Abstand (ca. 1 bis 2 m), nicht kreuzen.
- Die Klappe braucht nach jedem Schlag weiterhin **2 s Offenzeit** (aus Version 0.2.2).
- Das erste Ergebnis nach einem Wechsel bitte kurz mit der Pappe gegenprüfen (beide Strahlen gleichzeitig unterbrechen: beide Zeiten sollten fast gleich sein).

## Fehlersuche

- **"Bahn 2 fehlt" in der Statuszeile:** Board 2 nicht verbunden. Neu starten, Serieller Monitor von Board 2 zeigt `Sync ok`?
- **Beide Bahnen zeigen "--":** Start verpasst (Klappe war nicht lange genug offen) oder keine gültige Zeit (< 0,2 s oder > 30 s).
- **Zeiten der beiden Bahnen konstant verschoben:** Die Relais der Sensoren schalten unterschiedlich schnell (Pappe-Test); eine Korrekturkonstante pro Bahn lässt sich einbauen.
