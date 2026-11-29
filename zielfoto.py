#!/usr/bin/env python3
"""
Zielfoto (Slit-Scan) - Prototyp 0.2 (mit Bahnen)

Die Kamera schaut quer auf die Ziellinie. Aus jedem Kamerabild wird nur ein senkrechter
Streifen an der Ziellinie benutzt. Die Streifen werden nebeneinander gelegt: die Zeit laeuft
nach links (bei --richtung rechts) bzw. rechts, jeder Laeufer erscheint "abgerollt".
Die Bahnen liegen im Bild uebereinander (Kamera erhoeht, schraeg von oben, siehe README).

Start:   python3 zielfoto.py                 (Kamera 0, 4 Bahnen)
         python3 zielfoto.py --kamera 2 --bahnen 4
         python3 zielfoto.py --sim           (ohne Kamera, 4 simulierte Laeufer)

Live-Fenster (erst ins Fenster klicken, damit es die Tasten bekommt):
   a / d       Ziellinie nach links / rechts (A / D = 10 Pixel)
   Linksklick  naechste blaue Linie an die Klickstelle ziehen (n+1 Linien: obere Aussenlinie,
               Trennlinien, untere Aussenlinie; ausserhalb ist das Bild abgedunkelt)
   r           Linien gleichmaessig zuruecksetzen
   SPACE       Bild einfrieren (die letzten --puffer Sekunden, Standard 10 s, werden gezeigt)
   q / Esc     Beenden
Eingefrorenes Bild:
   Linksklick  Zeit der angeklickten Stelle fuer die Bahn dieser Hoehe (Brust anklicken!);
               ein neuer Klick in derselben Bahn ersetzt die alte Marke
   Rechtsklick letzte Marke loeschen
   v           automatische Vorschlaege (Vorderkante je Bahn), danach per Klick korrigieren
   c           alle Marken loeschen
   + / -       Zeitachse zoomen (auch Mausrad); , und . schieben den Ausschnitt, < und > schneller
   s           Bild als PNG speichern (Ergebnisliste wird ins Bild geschrieben)
   SPACE       zurueck zur Live-Ansicht
Die Liste unter dem Bild zeigt Platz, Bahn und den Abstand zum Ersten.

Benoetigt: pip install opencv-python numpy
"""
import argparse
import atexit
import collections
import signal
import sys
import time

import cv2
import numpy as np

# ------------------------------------------------------------------ Quellen


class KameraQuelle:
    """Oeffnet die Kamera direkt ueber V4L2 (Linux). Das GStreamer-Backend von OpenCV macht mit
    manchen Kameras Probleme. Es werden mehrere Einstellungen nacheinander versucht, bis ein
    Bild kommt; die Variante, die geklappt hat, wird ausgegeben."""

    def __init__(self, index, breite, hoehe, fps):
        versuche = [
            ("V4L2, MJPG", cv2.CAP_V4L2, True, True),
            ("V4L2, Standardformat", cv2.CAP_V4L2, False, True),
            ("V4L2, nur Aufloesung", cv2.CAP_V4L2, False, False),
            ("Standard-Backend", cv2.CAP_ANY, False, False),
        ]
        self.cap = None
        for name, backend, mjpg, mit_fps in versuche:
            cap = cv2.VideoCapture(index, backend)
            if not cap.isOpened():
                cap.release()
                continue
            if mjpg:
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, breite)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, hoehe)
            if mit_fps:
                cap.set(cv2.CAP_PROP_FPS, fps)
            ok = False
            for _ in range(10):          # die ersten Bilder koennen fehlen
                ok, _fr = cap.read()
                if ok:
                    break
                time.sleep(0.05)
            if ok:
                atexit.register(cap.release)     # Kamera auch bei Absturz/Abbruch freigeben
                print("Kamera %d offen: %s, %dx%d" % (index, name, _fr.shape[1], _fr.shape[0]))
                self.cap = cap
                break
            cap.release()
        if self.cap is None:
            raise RuntimeError(
                "Kamera %d liefert kein Bild. Pruefen: 'ls /dev/video*', andere --kamera-Nummer "
                "(oft ist die gerade Nummer die Bildquelle, die ungerade nur Metadaten), "
                "Kamera von keinem anderen Programm benutzt?" % index)

    def lies(self):
        ok, frame = self.cap.read()
        return ok, frame, time.perf_counter()

    def ende(self):
        self.cap.release()


class SimQuelle:
    """Simulierte Laeufer: bewegen sich mit konstanter Geschwindigkeit nach rechts.
    laeufer = Liste (y0, y1, versatz_s): Bahnband im Bild und Ankunftsversatz in Sekunden.
    Die Vorderkante des ersten Laeufers erreicht x = ziel_x zur Zeit t_ziel (virtuelle Zeit)."""

    def __init__(self, fps=30.0, breite=640, hoehe=480, ziel_x=320, t_ziel=3.0,
                 v_px_s=260.0, echtzeit=False, dauer=6.0, laeufer=None, farben=None, sprung=None):
        self.fps, self.b, self.h = fps, breite, hoehe
        self.ziel_x, self.t_ziel, self.v = ziel_x, t_ziel, v_px_s
        self.n, self.echtzeit, self.dauer = 0, echtzeit, dauer
        self.laeufer = laeufer
        self.farben = farben
        self.sprung = sprung          # (Zeit_s, Helligkeitsaenderung) wie eine Belichtungsregelung
        rng = np.random.default_rng(1)
        gx = np.linspace(90, 150, breite, dtype=np.float32)[None, :].repeat(hoehe, 0)
        tex = rng.normal(0, 4, (hoehe, breite)).astype(np.float32)
        self.hg = np.clip(gx + tex, 0, 255).astype(np.uint8)
        self.t0 = time.perf_counter()

    def lies(self):
        if self.n / self.fps > self.dauer:
            return False, None, 0.0
        t = self.n / self.fps
        if self.echtzeit:
            ziel = self.t0 + t
            while time.perf_counter() < ziel:
                time.sleep(0.001)
        fr = cv2.cvtColor(self.hg, cv2.COLOR_GRAY2BGR)
        if self.sprung and t >= self.sprung[0]:
            fr = np.clip(fr.astype(np.int16) + self.sprung[1], 0, 255).astype(np.uint8)
        ph = (self.n % 8) / 8.0
        if self.laeufer is None:
            bahnen = [(150, 300, 0.0, 1.0)]       # ein grosser Laeufer wie in Version 0.1
        else:
            bahnen = [(y0, y1, dt, 0.0) for (y0, y1, dt) in self.laeufer]
        for k, (y0, y1, dt, _) in enumerate(bahnen):
            vorne = self.ziel_x + (t - (self.t_ziel + dt)) * self.v
            hb = (y1 - y0) if self.laeufer is not None else 150
            rumpf = 40 if self.laeufer is not None else 55
            x0, x1 = int(vorne - rumpf), int(vorne)
            if x1 > 0 and x0 < self.b:
                farbe = (self.farben or [(40, 60, 200), (60, 160, 60), (200, 120, 40), (150, 50, 150)])[k % 4]
                if self.laeufer is None:
                    cv2.rectangle(fr, (x0, 150), (x1, 300), farbe, -1)
                    cv2.circle(fr, (x1 - 10, 125), 22, (120, 170, 220), -1)
                    kopf_y, fuss_y, hueft_y, dick = 125, 420, 300, 14
                else:
                    top = int(y0 + 0.22 * hb)
                    hueft_y = int(y0 + 0.62 * hb)
                    cv2.rectangle(fr, (x0, top), (x1, hueft_y), farbe, -1)
                    cv2.circle(fr, (x1 - 6, int(y0 + 0.13 * hb)), max(4, int(0.1 * hb)), (120, 170, 220), -1)
                    fuss_y, dick = int(y0 + 0.95 * hb), 6
                for sgn in (0, 1):
                    d = int(0.2 * rumpf * np.sin(2 * np.pi * (ph + 0.5 * sgn)) * (2 if self.laeufer is None else 1))
                    cv2.line(fr, (x0 + rumpf // 2, hueft_y), (x0 + rumpf // 2 + d, fuss_y), (30, 30, 30), dick)
        self.n += 1
        return True, fr, (self.t0 + t) if not self.echtzeit else time.perf_counter()

    def ende(self):
        pass


def standard_laeufer(h, n, unten_ist_1, versatz=(0.0, 0.05, 0.12, 0.20)):
    """n Laeufer, je einer pro Bahnband. Bahn 1 ist der schnellste."""
    out = []
    for b in range(1, n + 1):
        pos = (n - b) if unten_ist_1 else (b - 1)      # 0 = oberstes Band
        out.append((int(h * pos / n), int(h * (pos + 1) / n), versatz[(b - 1) % len(versatz)]))
    return out


# ------------------------------------------------------------------ Bahnen


def bahngrenzen_standard(h, n):
    """n+1 Linien: obere Aussenlinie, n-1 Trennlinien, untere Aussenlinie."""
    return [int(round(h * i / n)) for i in range(n + 1)]


def bahn_von_y(y, grenzen, unten_ist_1):
    """Bahnnummer zur Bildhoehe y, None ausserhalb der Aussenlinien."""
    if y < grenzen[0] or y >= grenzen[-1]:
        return None
    n = len(grenzen) - 1
    pos = sum(1 for g in grenzen[1:-1] if y >= g)     # 0 = oberstes Band
    return (n - pos) if unten_ist_1 else (pos + 1)


def band_von_bahn(bahn, grenzen, h, unten_ist_1):
    n = len(grenzen) - 1
    pos = (n - bahn) if unten_ist_1 else (bahn - 1)
    return grenzen[pos], grenzen[pos + 1]


def abdunkeln(img, grenzen):
    """Bereiche ausserhalb der Aussenlinien abdunkeln (gehoeren zu keiner Bahn)."""
    h = img.shape[0]
    if grenzen[0] > 0:
        img[:grenzen[0]] = (img[:grenzen[0]] * 0.4).astype(np.uint8)
    if grenzen[-1] < h:
        img[grenzen[-1]:] = (img[grenzen[-1]:] * 0.4).astype(np.uint8)


def auto_marken(bild, ts, grenzen, unten_ist_1):
    """Vorderkante je Bahnband. Rueckgabe: Liste (Spaltenindex, Bahn)."""
    h = bild.shape[0]
    out = []
    for bahn in range(1, len(grenzen)):
        y0, y1 = band_von_bahn(bahn, grenzen, h, unten_ist_1)
        a = aktivitaet(bild[y0:y1], ts)
        if a:
            out.append((a[0], bahn))
    return out


def ergebnisse(marken, ts):
    """Sortierte Liste (Platz, Bahn, Zeit, Abstand zum Ersten)."""
    if not marken:
        return []
    ordnung = sorted(marken, key=lambda m: ts[m[0]])
    t_erst = ts[ordnung[0][0]]
    return [(i + 1, m[1], ts[m[0]], abs(ts[m[0]] - t_erst)) for i, m in enumerate(ordnung)]


def zahl(x):
    return ("%.3f" % x).replace(".", ",")


def streifen(frame, x, halbbreite):
    """Mittelwert aus 2*halbbreite+1 Spalten an Position x -> (hoehe, 3)."""
    h, b = frame.shape[:2]
    x0, x1 = max(0, x - halbbreite), min(b, x + halbbreite + 1)
    return frame[:, x0:x1].mean(axis=1).astype(np.uint8)


def baue_bild(puffer, richtung_rechts):
    """puffer: Liste (t, Spalte). Rueckgabe: Bild (h, n, 3) und Zeitvektor je Spalte.
    richtung_rechts=True: Laeufer laufen im Kamerabild von links nach rechts. Dann kommt die
    Vorderkante in der Zeit zuerst; fuer ein natuerliches Bild wird die Zeitachse umgedreht
    (Zeit laeuft nach links)."""
    ts = np.array([p[0] for p in puffer])
    bild = np.stack([p[1] for p in puffer], axis=1)
    if richtung_rechts:
        bild = bild[:, ::-1]
        ts = ts[::-1]
    return bild, ts


def aktivitaet(bild, ts, ende=False):
    """Zeitpunkt der ersten deutlichen Aenderung gegenueber dem Hintergrund (Median je Zeile).
    Gibt (Spaltenindex der Vorderkante in Zeitreihenfolge, Zeit) oder None."""
    ordnung = np.argsort(ts)
    g = bild[:, ordnung].astype(np.float32).mean(axis=2)
    bg = np.median(g, axis=1, keepdims=True)
    d = g - bg
    d = d - np.median(d, axis=0, keepdims=True)   # gleichmaessige Helligkeitsaenderung (Belichtungsregelung) abziehen
    diff = np.abs(d).mean(axis=0)
    rausch = np.median(diff) + 1e-3
    schwelle = max(3.0, 5.0 * rausch)
    idx = np.where(diff > schwelle)[0]
    if len(idx) < 2:
        return None
    if ende:                                  # letzte Stelle mit mindestens 2 Treffern in Folge
        for i in idx[::-1]:
            if i > 0 and diff[i - 1] > schwelle:
                return int(ordnung[i]), float(ts[ordnung[i]])
        return None
    # erste Stelle mit mindestens 2 aufeinanderfolgenden Treffern
    for i in idx[:-1]:
        if diff[i + 1] > schwelle:
            return int(ordnung[i]), float(ts[ordnung[i]])
    return None


def beschneide(puffer, grenzen=None, unten_ist_1=True, vor_s=1.0, nach_s=1.0, max_s=12.0):
    """Nur den Bereich von der ersten bis zur letzten erkannten Aktivitaet behalten (mit Rand).
    Die Aktivitaet wird je Bahnband gesucht (empfindlicher als ueber das ganze Bild: ein blasser
    Laeufer in einer Bahn faellt sonst im Mittel ueber alle Zeilen durch). Frueheste und
    spaeteste Aktivitaet ueber alle Bahnen zaehlen."""
    bild, ts = baue_bild(puffer, False)
    h = bild.shape[0]
    if grenzen:
        baender = [band_von_bahn(b, grenzen, h, unten_ist_1) for b in range(1, len(grenzen))]
    else:
        baender = [(0, h)]
    anfang, ende = [], []
    for y0, y1 in baender:
        a = aktivitaet(bild[y0:y1], ts)
        if a:
            anfang.append(a[1])
            e = aktivitaet(bild[y0:y1], ts, ende=True)
            ende.append(e[1] if e else a[1])
    if not anfang:
        return puffer
    t_a, t_e = min(anfang), max(ende)
    sel = [p for p in puffer if t_a - vor_s <= p[0] <= min(t_e + nach_s, t_a + max_s)]
    return sel if len(sel) > 5 else puffer


# ------------------------------------------------------------------ Zoom / Ausschnitt

ANSICHT_BREITE = 1400      # Breite des angezeigten Ausschnitts in Pixel
ZOOM_MAX = 40


def klemme_offset(off, bildbreite, vb=ANSICHT_BREITE):
    return int(max(0, min(off, max(0, bildbreite - vb))))


def zoom_aendern(off, zoom, neu, anker_x, ncols, vb=ANSICHT_BREITE):
    """Neuen Zoom setzen, sodass die Spalte unter anker_x (Pixel im Fenster) stehen bleibt.
    Rueckgabe: (neuer Zoom, neuer Offset)."""
    neu = int(max(1, min(ZOOM_MAX, neu)))
    spalte = (off + anker_x) / float(zoom)
    off2 = int(round(spalte * neu - anker_x))
    return neu, klemme_offset(off2, ncols * neu, vb)


# ------------------------------------------------------------------ Darstellung


def zeichne(bild, ts, marken, vorschlag_t, zoom, fps_mess, grenzen=None, unten_ist_1=True):
    """Anzeigebild: Zielfoto + Zeitlineal + Bahntrennlinien + Marken + Ergebnisliste.
    marken = Liste (Spaltenindex, Bahn)."""
    h, n = bild.shape[:2]
    gross = cv2.resize(bild, (n * zoom, h), interpolation=cv2.INTER_NEAREST)
    breite = gross.shape[1]
    lineal = np.full((46, breite, 3), 245, np.uint8)
    rel = ts - ts.min()
    for i in range(1, n):
        a, b = rel[i - 1], rel[i]
        for k in range(int(min(a, b) * 10) + 1, int(max(a, b) * 10) + 1):
            x = i * zoom
            lang = (k % 5 == 0)
            cv2.line(lineal, (x, 0), (x, 14 if lang else 7), (0, 0, 0), 1)
            if lang:
                cv2.putText(lineal, "%.1f" % (k / 10.0), (x + 3, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
    cv2.putText(lineal, "Zeit in s (Bild-Takt ca. %.0f ms, Messwert %.1f Bilder/s)" % (1000.0 / max(fps_mess, 1), fps_mess),
                (6, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (90, 90, 90), 1)

    # (Die gelbe Linie gibt es nur in der Live-Ansicht. Im Zielfoto ist das ganze Bild die Ziellinie,
    #  Vorschlaege fuer die Zeit kommen mit der Taste v.)
    if grenzen:
        abdunkeln(gross, grenzen)
        for g in grenzen:
            cv2.line(gross, (0, min(g, h - 1)), (breite, min(g, h - 1)), (255, 160, 0), 1)
        for bahn in range(1, len(grenzen)):
            y0, y1 = band_von_bahn(bahn, grenzen, h, unten_ist_1)
            cv2.putText(gross, "Bahn %d" % bahn, (4, y0 + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 160, 0), 1)
    for idx, bahn in marken:
        x = idx * zoom
        if grenzen:
            y0, y1 = band_von_bahn(bahn, grenzen, h, unten_ist_1)
        else:
            y0, y1 = 0, h
        cv2.line(gross, (x, y0), (x, y1), (0, 0, 255), 2)

    res = ergebnisse(marken, ts)
    zeilen = []
    for platz, bahn, t, dt in res:
        zeilen.append("%d. Bahn %d   %s" % (platz, bahn, "Erster" if platz == 1 else "+" + zahl(dt) + " s"))
    panel_h = 24 * max(1, len(zeilen)) + 8
    panel = np.full((panel_h, breite, 3), 255, np.uint8)
    if not zeilen:
        cv2.putText(panel, "Marken: Brust jedes Laeufers anklicken (v = automatischer Vorschlag)", (6, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (90, 90, 90), 1)
    for i, z in enumerate(zeilen):
        cv2.putText(panel, z, (6, 20 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 200), 2)
    return np.vstack([gross, lineal, panel])


# ------------------------------------------------------------------ Programm


def main():
    # Beenden von aussen (Terminal schliessen, kill, Strg+C) soll die Kamera sauber freigeben
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(sig, lambda *a: sys.exit(0))
    ap = argparse.ArgumentParser(description="Zielfoto-Prototyp")
    ap.add_argument("--kamera", type=int, default=0)
    ap.add_argument("--breite", type=int, default=640)
    ap.add_argument("--hoehe", type=int, default=480)
    ap.add_argument("--fps", type=float, default=60, help="gewuenschte Bildrate (Kamera nimmt, was sie kann)")
    ap.add_argument("--puffer", type=float, default=10.0, help="Sekunden, die rueckwirkend ausgewertet werden")
    ap.add_argument("--linie", type=float, default=0.5, help="Position der Ziellinie im Bild (0..1)")
    ap.add_argument("--streifen", type=int, default=1, help="Halbbreite des Streifens in Pixel")
    ap.add_argument("--richtung", choices=["rechts", "links"], default="rechts",
                    help="Laufrichtung im Kamerabild (Standard: Laeufer laufen nach rechts)")
    ap.add_argument("--bahnen", type=int, default=4, help="Anzahl Bahnen (im Bild uebereinander)")
    ap.add_argument("--bahn1", choices=["unten", "oben"], default="unten",
                    help="Wo liegt Bahn 1 im Bild (Standard: unten = der Kamera am naechsten)")
    ap.add_argument("--beschneiden", action="store_true",
                    help="Zielfoto automatisch auf den Bereich mit Bewegung zuschneiden (sonst: ganzer Puffer)")
    ap.add_argument("--sim", action="store_true", help="simulierte Laeufer statt Kamera")
    ap.add_argument("--test", action="store_true", help="Selbsttest ohne Fenster (mit --sim)")
    args = ap.parse_args()
    unten1 = args.bahn1 == "unten"
    nb = max(1, args.bahnen)

    if args.sim or args.test:
        q = SimQuelle(fps=args.fps if args.fps <= 60 else 30, echtzeit=not args.test, breite=args.breite,
                      hoehe=args.hoehe, ziel_x=int(args.linie * args.breite),
                      laeufer=standard_laeufer(args.hoehe, nb, unten1))
    else:
        q = KameraQuelle(args.kamera, args.breite, args.hoehe, args.fps)

    x = int(args.linie * args.breite)
    ring = collections.deque()
    zeiten = collections.deque(maxlen=60)
    richtung_rechts = args.richtung == "rechts"
    grenzen = bahngrenzen_standard(args.hoehe, nb)

    def auswerten(puffer):
        puffer = list(puffer)
        if args.beschneiden:
            puffer = beschneide(puffer, grenzen, unten1)
        bild, ts = baue_bild(puffer, richtung_rechts)
        a = aktivitaet(bild, ts)
        return bild, ts, (a[1] if a else None)

    if args.test:
        while True:
            ok, fr, t = q.lies()
            if not ok:
                break
            ring.append((t, streifen(fr, x, args.streifen)))
        bild, ts, tv = auswerten(ring)
        grenzen = bahngrenzen_standard(bild.shape[0], nb)
        marken = auto_marken(bild, ts, grenzen, unten1)
        print("Spalten im Bild:", bild.shape[1], " Bildtakt: %.1f ms" % (1000.0 / q.fps))
        schlecht = 0
        for idx, bahn in sorted(marken, key=lambda m: m[1]):
            soll = q.t0 + q.t_ziel + dict((b, dt) for b, dt in
                                          ((i + 1, standard_laeufer(1, nb, unten1)[i][2]) for i in range(nb)))[bahn]
            fehler = abs(ts[idx] - soll) * 1000
            ok_ = fehler <= 1500.0 / q.fps
            schlecht += 0 if ok_ else 1
            print("Bahn %d: erkannt %s s, Soll %s s, Abweichung %.1f ms  %s" % (
                bahn, zahl(ts[idx] - ts.min()), zahl(soll - ts.min()), fehler, "OK" if ok_ else "ZU GROSS"))
        if len(marken) != nb:
            print("FEHLER: %d von %d Bahnen erkannt" % (len(marken), nb))
            schlecht += 1
        print("Ergebnis:", ", ".join("%d. Bahn %d (+%s)" % (p, b, zahl(d)) for p, b, t, d in ergebnisse(marken, ts)))
        cv2.imwrite("zielfoto_test.png", zeichne(bild, ts, marken, tv, 3, q.fps, grenzen, unten1))
        print("zielfoto_test.png geschrieben ->", "ALLES OK" if not schlecht else "FEHLER")
        return

    cv2.namedWindow("Zielfoto", cv2.WINDOW_NORMAL)
    eingefroren = None   # (bild, ts, vorschlag_t, zoom)
    marken = []          # Liste (Spaltenindex, Bahn)
    fps_m = 0.0
    letzte_anzeige = 0.0
    ansicht = {"off": 0}      # waagerechter Versatz des angezeigten Ausschnitts im Zielfoto

    def maus(ev, mx, my, flags, param):
        nonlocal eingefroren
        if eingefroren is None:                               # Live: Bahntrennlinie verschieben
            if ev == cv2.EVENT_LBUTTONDOWN and grenzen:
                i = int(np.argmin([abs(g - my) for g in grenzen]))
                grenzen[i] = int(my)
                grenzen.sort()
            return
        bild, ts_, tv_, zoom = eingefroren
        if ev == cv2.EVENT_MOUSEWHEEL:                           # Mausrad: Zoom um die Mausposition
            try:
                delta = cv2.getMouseWheelDelta(flags)
            except Exception:
                delta = 0
            if delta:
                neu, off = zoom_aendern(ansicht["off"], zoom, zoom + (1 if delta > 0 else -1) * max(1, zoom // 4),
                                        mx, bild.shape[1])
                ansicht["off"] = off
                eingefroren = (bild, ts_, tv_, neu)
            return
        if ev == cv2.EVENT_LBUTTONDOWN and my < bild.shape[0]:
            idx = int(min(max((mx + ansicht["off"]) // zoom, 0), bild.shape[1] - 1))
            bahn = bahn_von_y(my, grenzen, unten1)
            if bahn is not None:
                marken[:] = [m for m in marken if m[1] != bahn] + [(idx, bahn)]
        elif ev == cv2.EVENT_RBUTTONDOWN and marken:
            marken.pop()

    cv2.setMouseCallback("Zielfoto", maus)

    def fenster_zu():
        """True, wenn das Fenster mit dem X geschlossen wurde."""
        try:
            return cv2.getWindowProperty("Zielfoto", cv2.WND_PROP_VISIBLE) < 1
        except cv2.error:
            return True

    def einfrieren():
        bild, ts, tv = auswerten(ring)
        zoom = max(1, min(6, ANSICHT_BREITE // bild.shape[1]))
        marken.clear()
        ansicht["off"] = 0
        return (bild, ts, tv, zoom)

    while True:
        if eingefroren is None:
            ok, fr, t = q.lies()
            if not ok:
                if len(ring) > 10:          # Simulation zu Ende (oder Kamera hat aufgehoert)
                    eingefroren = einfrieren()
                    continue
                print("Kein Bild von der Kamera")
                break
            if fr.shape[0] != args.hoehe:   # Kamera liefert andere Hoehe: Bahnlinien neu skalieren
                grenzen[:] = bahngrenzen_standard(fr.shape[0], nb)
                args.hoehe = fr.shape[0]
            zeiten.append(t)
            ring.append((t, streifen(fr, x, args.streifen)))
            while ring and t - ring[0][0] > args.puffer:
                ring.popleft()
            fps_m = (len(zeiten) - 1) / (zeiten[-1] - zeiten[0]) if len(zeiten) > 5 else 0
            # Anzeige nur etwa 25x pro Sekunde, damit sie bei hohen Bildraten (200+ fps) nicht bremst
            if t - letzte_anzeige < 0.04:
                continue
            letzte_anzeige = t
            anz = fr.copy()
            cv2.line(anz, (x, 0), (x, anz.shape[0]), (0, 255, 255), 1)
            abdunkeln(anz, grenzen)
            for g in grenzen:
                gg = min(g, anz.shape[0] - 1)
                cv2.line(anz, (0, gg), (anz.shape[1], gg), (255, 160, 0), 1)
            for bahn in range(1, nb + 1):
                y0, y1 = band_von_bahn(bahn, grenzen, anz.shape[0], unten1)
                cv2.putText(anz, "Bahn %d" % bahn, (4, y0 + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 160, 0), 1)
            cv2.putText(anz, "%.0f Bilder/s  Linie x=%d  SPACE=einfrieren  Klick: Bahnlinie schieben" % (fps_m, x),
                        (8, anz.shape[0] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            cv2.imshow("Zielfoto", anz)
            k = cv2.waitKey(1) & 0xFF
            if k in (ord("q"), ord("Q"), 27) or fenster_zu():
                break
            if k == ord("a"):
                x = max(0, x - 1)
            elif k == ord("d"):
                x = min(fr.shape[1] - 1, x + 1)
            elif k == ord("A"):
                x = max(0, x - 10)
            elif k == ord("D"):
                x = min(fr.shape[1] - 1, x + 10)
            elif k == ord("r"):
                grenzen[:] = bahngrenzen_standard(fr.shape[0], nb)
            elif k == 32 and len(ring) > 10:
                eingefroren = einfrieren()
        else:
            bild, ts, tv, zoom = eingefroren
            voll = zeichne(bild, ts, marken, tv, zoom, fps_m or (q.fps if args.sim else 30), grenzen, unten1)
            ansicht["off"] = klemme_offset(ansicht["off"], voll.shape[1])
            cv2.imshow("Zielfoto", voll[:, ansicht["off"]:ansicht["off"] + ANSICHT_BREITE])
            k = cv2.waitKey(30) & 0xFF
            if k in (ord("q"), ord("Q"), 27) or fenster_zu():
                break
            if k == 32:                      # zurueck zur Live-Ansicht
                eingefroren = None
                ring.clear()
                zeiten.clear()
            elif k == ord("v"):
                marken[:] = auto_marken(bild, ts, grenzen, unten1)
            elif k == ord("c"):
                marken.clear()
            elif k in (ord("+"), ord("=")):                  # Zoom in (um die Mitte des Ausschnitts)
                neu, off = zoom_aendern(ansicht["off"], zoom, zoom + max(1, zoom // 4), ANSICHT_BREITE // 2, bild.shape[1])
                ansicht["off"] = off
                eingefroren = (bild, ts, tv, neu)
            elif k in (ord("-"), ord("_")):                  # Zoom out
                neu, off = zoom_aendern(ansicht["off"], zoom, zoom - max(1, zoom // 4), ANSICHT_BREITE // 2, bild.shape[1])
                ansicht["off"] = off
                eingefroren = (bild, ts, tv, neu)
            elif k == ord(","):                              # Ausschnitt nach links / rechts schieben
                ansicht["off"] -= 200
            elif k == ord("."):
                ansicht["off"] += 200
            elif k == ord("<"):
                ansicht["off"] -= 800
            elif k == ord(">"):
                ansicht["off"] += 800
            elif k == ord("s"):
                name = time.strftime("zielfoto_%Y%m%d_%H%M%S.png")
                cv2.imwrite(name, zeichne(bild, ts, marken, tv, zoom, fps_m or 30, grenzen, unten1))
                print("gespeichert:", name)
                for platz, bahn, t_, dt in ergebnisse(marken, ts):
                    print("  %d. Bahn %d  %s" % (platz, bahn, "Erster" if platz == 1 else "+" + zahl(dt) + " s"))
    q.ende()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
