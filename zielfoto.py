#!/usr/bin/env python3
"""
Zielfoto (Slit-Scan) - Prototyp 0.4 (mit Bahnen, Kopplung an die Zeitmessung)

Die Kamera schaut quer auf die Ziellinie. Aus jedem Kamerabild wird nur ein senkrechter
Streifen an der Ziellinie benutzt. Die Streifen werden nebeneinander gelegt: die Zeit laeuft
nach links (bei --richtung rechts) bzw. rechts, jeder Laeufer erscheint "abgerollt".
Die Bahnen liegen im Bild uebereinander (Kamera erhoeht, schraeg von oben, siehe README).

Start:   python3 zielfoto.py                 (Kamera 0, 4 Bahnen)
         python3 zielfoto.py --kamera 2 --bahnen 4
         python3 zielfoto.py --sim           (ohne Kamera, 4 simulierte Laeufer)
         python3 zielfoto.py --esp 192.168.4.1 --tor-bahn 1   (Zeit seit Start vom ESP32-Zieltor, siehe README)

Die wichtigsten Tasten stehen immer im Fenster am unteren Rand. Alle Tasten:
(erst ins Fenster klicken, damit es die Tasten bekommt)
Live-Ansicht:
   Leertaste        Bild einfrieren (die letzten --puffer Sekunden)
   Klick ins Bild   naechste blaue Bahnlinie springt an die Klickstelle (5 Linien bei 4 Bahnen)
   r                Bahnlinien gleichmaessig zuruecksetzen
   a / d, Pfeil links/rechts    gelbe Ziellinie 1 Pixel (A / D, Bild hoch/runter: 10 Pixel)
   q / Esc          Beenden
Eingefrorenes Zielfoto:
   Klick            Zeit der angeklickten Stelle fuer die Bahn dieser Hoehe (Brust anklicken!)
   Rechtsklick      letzte Marke loeschen          c   alle Marken loeschen
   v                automatische Vorschlaege (Vorderkante je Bahn), danach per Klick korrigieren
   b                Bahnlinien-Modus: Klicks verschieben jetzt die Bahnlinien (nochmal b = fertig);
                    die Marken ordnen sich danach neu den Bahnen zu
   Pfeil hoch/runter oder + / -       Zeitachse zoomen (auch Mausrad)
   Pfeil links/rechts oder , / .      Ausschnitt schieben (Bild hoch/runter oder < / >: schneller)
   s                Bild als PNG speichern (Ergebnisliste wird ins Bild geschrieben)
   Leertaste        zurueck zur Live-Ansicht
   q / Esc          Beenden
Mit --tastentest werden die Tastencodes im Terminal ausgegeben (falls eine Taste nicht reagiert).

Benoetigt: pip install opencv-python numpy pillow   (pillow nur fuer glatte Schrift)
"""
import argparse
import atexit
import collections
import json
import signal
import sys
import threading
import time
import urllib.request

import cv2
import numpy as np

try:                                   # fuer glatte Schrift (pip install pillow); ohne PIL: einfache OpenCV-Schrift
    from PIL import Image, ImageDraw, ImageFont
except ImportError:                    # pragma: no cover
    Image = ImageDraw = ImageFont = None

# ------------------------------------------------------------------ Quellen


# Tastencodes von cv2.waitKeyEx fuer Sondertasten (GTK/X11, Qt, Windows). Buchstaben und Zeichen sind
# normale ASCII-Werte. Wichtig: waitKeyEx statt waitKey()&0xFF, sonst werden die Pfeiltasten als
# Buchstaben gelesen (Pfeil links = 'Q' = Beenden, Pfeil rechts = 'S' = Speichern).
TASTEN = {
    "links": {65361, 2424832, 16777234},
    "hoch": {65362, 2490368, 16777235},
    "rechts": {65363, 2555904, 16777236},
    "runter": {65364, 2621440, 16777237},
    "bild_hoch": {65365, 2162688, 16777238},
    "bild_runter": {65366, 2228224, 16777239},
}


def zeichen(k):
    """Taste als Zeichen (nur normale ASCII-Tasten, sonst leer)."""
    return chr(k) if 0 < k < 256 else ""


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
                 v_px_s=260.0, echtzeit=False, dauer=6.0, laeufer=None, farben=None, sprung=None, flackern=0.0):
        self.fps, self.b, self.h = fps, breite, hoehe
        self.ziel_x, self.t_ziel, self.v = ziel_x, t_ziel, v_px_s
        self.n, self.echtzeit, self.dauer = 0, echtzeit, dauer
        self.laeufer = laeufer
        self.farben = farben
        self.flackern = flackern      # Amplitude des simulierten Hallenlicht-Flackerns (0..1)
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
        if self.flackern:
            fr = np.clip(fr.astype(np.float32) * (1.0 + self.flackern * np.sin(2 * np.pi * 0.37 * self.n)), 0, 255).astype(np.uint8)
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


class EspQuelle:
    """Fragt die Zeitmessung (ESP32, Webseite /status) im Hintergrund ab. Sobald dort eine neue Zeit
    fertig ist (Zaehler 'n' aendert sich), steht sie in self.neu. Das Laptop-WLAN muss dazu im WLAN
    des ESP32 sein (Adresse meist 192.168.4.1). Verbindungsabbrueche sind unkritisch: es wird weiter
    versucht, die Anzeige im Fenster zeigt den Zustand."""

    def __init__(self, adresse, intervall=0.25, timeout=1.0):
        self.url = "http://%s/status" % adresse
        self.intervall, self.timeout = intervall, timeout
        self.lock = threading.Lock()
        self.ok = False
        self.zuletzt_ok = 0.0
        self.n = None                    # letzter bekannter Ergebniszaehler (None = noch nichts gesehen)
        self.neu = []                    # neue Ergebnisse, noch nicht abgeholt
        self.letztes = None              # zuletzt empfangenes Ergebnis
        self.stop = False
        threading.Thread(target=self._lauf, daemon=True).start()

    @staticmethod
    def auswerten_status(d):
        """JSON des ESP -> (n, Ergebnis oder None). h[0] = neuester Lauf [gesamt_us, split0, split1, modus]."""
        n = int(d["n"])
        h = d.get("h") or []
        erg = None
        if h:
            g, s0, s1, md = h[0][:4]
            erg = {"n": n, "gesamt": g / 1e6, "split": [s0 / 1e6, s1 / 1e6], "modus": int(md)}
        return n, erg

    def verarbeite(self, d, jetzt):
        n, erg = self.auswerten_status(d)
        with self.lock:
            self.ok = True
            self.zuletzt_ok = jetzt
            if self.n is not None and n != self.n and erg is not None and n > self.n:
                erg["t_an"] = jetzt      # Ankunftszeit am Laptop (gleiche Uhr wie die Kamerabilder)
                self.neu.append(erg)
                self.letztes = erg
            self.n = n                   # beim ersten Mal / nach ESP-Neustart nur neu abgleichen

    def _lauf(self):
        while not self.stop:
            try:
                with urllib.request.urlopen(self.url, timeout=self.timeout) as r:
                    d = json.loads(r.read().decode("utf-8", "replace"))
                self.verarbeite(d, time.perf_counter())
            except Exception:
                with self.lock:
                    self.ok = False
            time.sleep(self.intervall)

    def hole_neu(self):
        with self.lock:
            out, self.neu = self.neu, []
        return out

    def status(self):
        with self.lock:
            return self.ok, self.letztes


def siegerzeiten(marken, ts, tor_bahn, erg):
    """Zeit je Bahn (Sekunden seit Start) aus der Zeit des Zieltors und den Marken im Zielfoto.
    marken: Liste (Spalte, Bahn). Das Zieltor steht in Bahn tor_bahn; deren Marke ist der Bezug:
    Zeit(Bahn) = Zieltorzeit + (Zeit der Marke - Zeit der Bezugsmarke). Die Kameraverzoegerung faellt
    dadurch heraus. Rueckgabe: dict Bahn -> Zeit, oder None, wenn in der Tor-Bahn noch keine Marke ist."""
    if not erg:
        return None
    ref = [m for m in marken if m[1] == tor_bahn]
    if not ref:
        return None
    t_ref = ts[ref[0][0]]
    return {b: erg["gesamt"] + (ts[idx] - t_ref) for idx, b in marken}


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


def gleiche_helligkeit_an(bild):
    """Flackerkorrektur: Helligkeitsschwankungen von Bild zu Bild (Hallenlicht, Belichtungsregelung)
    zeigen sich als senkrechte Baender. Jede Spalte wird so skaliert, dass ihre mittlere Helligkeit
    (Median ueber alle Zeilen, ein Laeufer verfaelscht ihn kaum) gleich bleibt."""
    g = bild.astype(np.float32)
    hell = np.median(g.mean(axis=2), axis=0)
    ref = np.median(hell)
    gain = np.clip(ref / np.maximum(hell, 1.0), 0.6, 1.6)
    return np.clip(g * gain[None, :, None], 0, 255).astype(np.uint8)


def baue_bild(puffer, richtung_rechts, flackerkorrektur=True):
    """puffer: Liste (t, Spalte). Rueckgabe: Bild (h, n, 3) und Zeitvektor je Spalte.
    richtung_rechts=True: Laeufer laufen im Kamerabild von links nach rechts. Dann kommt die
    Vorderkante in der Zeit zuerst; fuer ein natuerliches Bild wird die Zeitachse umgedreht
    (Zeit laeuft nach links)."""
    ts = np.array([p[0] for p in puffer])
    bild = np.stack([p[1] for p in puffer], axis=1)
    if flackerkorrektur:
        bild = gleiche_helligkeit_an(bild)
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

_FONT_PFADE = {
    False: ["/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/usr/share/fonts/truetype/ubuntu/Ubuntu-R.ttf",
            "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf", "DejaVuSans.ttf", "arial.ttf"],
    True: ["/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", "/usr/share/fonts/truetype/ubuntu/Ubuntu-B.ttf",
           "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf", "DejaVuSans-Bold.ttf", "arialbd.ttf"],
}
_font_cache = {}


def _schrift(groesse, fett):
    key = (groesse, fett)
    if key not in _font_cache:
        f = None
        for pfad in _FONT_PFADE[fett]:
            try:
                f = ImageFont.truetype(pfad, groesse)
                break
            except Exception:
                continue
        if f is None:
            try:
                f = ImageFont.load_default(groesse)
            except TypeError:
                f = ImageFont.load_default()
        _font_cache[key] = f
    return _font_cache[key]


def schreibe(img, texte):
    """Texte glatt (antialiased) in ein BGR-Bild schreiben.
    texte = Liste (Text, (x, y_oben), Groesse_px, (b, g, r), fett, mit_dunklem_Rand)."""
    if not texte:
        return img
    if Image is None:                                  # Notloesung ohne Pillow (nur ASCII moeglich)
        for t, (x, y), gr, farbe, fett, rand in texte:
            for a, b in (("ä", "ae"), ("ö", "oe"), ("ü", "ue"), ("Ä", "Ae"), ("Ö", "Oe"), ("Ü", "Ue"), ("ß", "ss"),
                         ("·", "|"), ("←", "<-"), ("→", "->"), ("↑", "hoch"), ("↓", "runter"), ("−", "-")):
                t = t.replace(a, b)
            cv2.putText(img, t, (x, y + gr), cv2.FONT_HERSHEY_SIMPLEX, gr / 26.0, farbe, 2 if fett else 1, cv2.LINE_AA)
        return img
    pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
    d = ImageDraw.Draw(pil)
    for t, (x, y), gr, farbe, fett, rand in texte:
        d.text((x, y), t, font=_schrift(gr, fett), fill=(farbe[2], farbe[1], farbe[0]),
               stroke_width=2 if rand else 0, stroke_fill=(0, 0, 0))
    return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)


LIVE_HINWEISE = ["Leertaste = einfrieren", "Klick = nächste Bahnlinie dorthin ziehen", "r = Bahnlinien zurücksetzen",
                 "+ − = Anzahl Bahnen", "p o = Puffer länger/kürzer","a d / ← → = Ziellinie (Shift: 10 px)", "q = Ende"]
FROZEN_HINWEISE = ["Klick = Zeit der Bahn markieren (Brust)", "Rechtsklick = Marke weg", "↑ ↓ / + − = Zoom",
                   "← → / , . = schieben", "v = Vorschlag", "b = Bahnlinien ändern", "c = Marken löschen",
                   "s = speichern", "Leertaste = zurück zu Live", "q = Ende"]
LINIEN_HINWEISE = ["BAHNLINIEN-MODUS:  ins Bild klicken, die nächste Linie springt dorthin", "b = fertig"]


def text_breite(t, groesse, fett=False):
    if Image is None:
        return int(len(t) * groesse * 0.55)
    return int(_schrift(groesse, fett).getlength(t))


def umbrechen(items, breite, groesse, sep="   ·   "):
    """Hinweise so auf Zeilen verteilen, dass keine Zeile breiter als breite wird."""
    zeilen, akt = [], ""
    for it in items:
        probe = it if not akt else akt + sep + it
        if akt and text_breite(probe, groesse) > breite - 24:
            zeilen.append(akt)
            akt = it
        else:
            akt = probe
    if akt:
        zeilen.append(akt)
    return zeilen


def marken_zu_bahnen(marken_xy, grenzen, unten_ist_1):
    """Marken (Spalte, y) -> (Spalte, Bahn). Die Bahn ergibt sich aus der Hoehe y und den aktuellen
    Bahnlinien; je Bahn zaehlt die zuletzt gesetzte Marke."""
    d = {}
    for idx, y in marken_xy:
        b = bahn_von_y(y, grenzen, unten_ist_1)
        if b is not None:
            d[b] = (idx, b)
    return list(d.values())


def zeichne(bild, ts, marken, vorschlag_t, zoom, fps_mess, grenzen=None, unten_ist_1=True, off=0, vb=None,
            hinweise=None, linienmodus=False, erg=None, tor_bahn=1):
    """Anzeigebild: Zielfoto + Zeitlineal + Bahnlinien + Marken + Ergebnisliste.
    marken = Liste (Spaltenindex, Bahn). off/vb: nur den Ausschnitt ab Pixel off in Breite vb zeigen;
    Beschriftungen (Bahnnamen, Ergebnisse) bleiben dabei immer am linken Fensterrand stehen."""
    h, n = bild.shape[:2]
    gross = cv2.resize(bild, (n * zoom, h), interpolation=cv2.INTER_NEAREST)
    breite = gross.shape[1]
    lineal = np.full((52, breite, 3), 245, np.uint8)
    rel = ts - ts.min()
    skala = []                                          # (Text, x_absolut) Zahlen am Lineal
    for i in range(1, n):
        a, b = rel[i - 1], rel[i]
        for k in range(int(min(a, b) * 10) + 1, int(max(a, b) * 10) + 1):
            x = i * zoom
            lang = (k % 5 == 0)
            cv2.line(lineal, (x, 0), (x, 14 if lang else 7), (0, 0, 0), 1)
            if lang:
                skala.append(("%.1f" % (k / 10.0), x + 3))

    # (Die gelbe Linie gibt es nur in der Live-Ansicht. Im Zielfoto ist das ganze Bild die Ziellinie,
    #  Vorschlaege fuer die Zeit kommen mit der Taste v.)
    if grenzen:
        abdunkeln(gross, grenzen)
        for g in grenzen:
            cv2.line(gross, (0, min(g, h - 1)), (breite, min(g, h - 1)), (255, 160, 0), 1)
    for idx, bahn in marken:
        x = idx * zoom
        y0, y1 = band_von_bahn(bahn, grenzen, h, unten_ist_1) if grenzen else (0, h)
        cv2.line(gross, (x, y0), (x, y1), (0, 0, 255), 2)

    # Ausschnitt waagerecht
    if vb is None:
        vb, off = breite, 0
    off = klemme_offset(off, breite, vb)
    b_aus = min(vb, breite)
    bild_t = gross[:, off:off + b_aus]
    lineal_t = lineal[:, off:off + b_aus]
    b_voll = max(b_aus, 760)                                 # schmale Zielfotos: Fenster trotzdem breit genug fuer Text
    if b_voll > b_aus:
        bild_t = np.pad(bild_t, ((0, 0), (0, b_voll - b_aus), (0, 0)), constant_values=30)
        lineal_t = np.pad(lineal_t, ((0, 0), (0, b_voll - b_aus), (0, 0)), constant_values=245)

    # Ergebnisliste mit fester Hoehe (Fenstergroesse aendert sich beim Markieren nicht)
    nb = (len(grenzen) - 1) if grenzen else 4
    res = ergebnisse(marken, ts)
    items = LINIEN_HINWEISE if linienmodus else hinweise
    hz = umbrechen(items, b_voll, 15) if items else []
    hint_h = (22 * len(hz) + 10) if hz else 0
    panel = np.full((34 * max(nb, 1) + 12 + hint_h, b_voll, 3), 255, np.uint8)
    if hz:                                                   # feine Trennlinie ueber den Hinweisen
        cv2.line(panel, (0, 34 * max(nb, 1) + 10), (b_voll, 34 * max(nb, 1) + 10), (210, 210, 210), 1)

    ausg = np.vstack([bild_t, lineal_t, panel])
    texte = []
    for z, x in skala:                                   # Zahlen am Lineal wandern mit dem Ausschnitt
        xx = x - off
        if -40 < xx < b_aus:
            texte.append((z, (xx, h + 14), 15, (0, 0, 0), False, False))
    texte.append(("Zeit in s   (Bildtakt ca. %.0f ms, %.1f Bilder/s)" % (1000.0 / max(fps_mess, 1), fps_mess),
                  (8, h + 33), 14, (110, 110, 110), False, False))
    sz = siegerzeiten(marken, ts, tor_bahn, erg)
    if erg:
        if sz is None:
            texte.append(("Zieltor: %s s   -> Marke in Bahn %d setzen" % (
                zahl(erg["gesamt"]), tor_bahn), (400, h + 33), 14, (200, 90, 0), True, False))
        else:
            texte.append(("Zieltor: %s s (Bahn %d)" % (zahl(erg["gesamt"]), tor_bahn),
                          (400, h + 33), 14, (0, 130, 0), True, False))
    if grenzen:
        for bahn in range(1, len(grenzen)):
            y0, y1 = band_von_bahn(bahn, grenzen, h, unten_ist_1)
            texte.append(("Bahn %d" % bahn, (8, y0 + 4), 17, (255, 210, 120), True, True))
    y_panel = h + 52 + 6
    if not res:
        texte.append(("Brust jedes Läufers anklicken   (v = automatischer Vorschlag)", (10, y_panel + 4), 18,
                      (110, 110, 110), False, False))
    for i, (platz, bahn, t, dt) in enumerate(res):
        if sz is not None:
            zeile = "%d.  Bahn %d      %s s%s" % (platz, bahn, zahl(sz[bahn]),
                                                 "" if platz == 1 else "   (+" + zahl(dt) + ")")
        else:
            zeile = "%d.  Bahn %d      %s" % (platz, bahn, "Erster" if platz == 1 else "+" + zahl(dt) + " s")
        texte.append((zeile, (10, y_panel + 34 * i), 24, (0, 0, 190), True, False))
    for i, z in enumerate(hz):
        texte.append((z, (10, y_panel + 34 * max(nb, 1) + 10 + 22 * i), 15,
                      (0, 110, 230) if linienmodus else (90, 90, 90), linienmodus, False))
    return schreibe(ausg, texte)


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
    ap.add_argument("--ohne-korrektur", action="store_true",
                    help="Flackerkorrektur (Helligkeit je Bildspalte angleichen) ausschalten")
    ap.add_argument("--esp", metavar="ADRESSE", default=None,
                    help="Kopplung an die Zeitmessung: Adresse des ESP32, meist 192.168.4.1 (Laptop im ESP-WLAN)")
    ap.add_argument("--tor-bahn", type=int, default=1,
                    help="Bahn, in der das Zieltor (Lichtschranke) steht (Bezug fuer die Zeit), Standard 1")
    ap.add_argument("--nachlauf", type=float, default=1.5,
                    help="Sekunden, die nach der Zieltor-Zeit noch weiter aufgenommen wird, bevor automatisch "
                         "eingefroren wird (Nachzuegler); 0 = nicht automatisch einfrieren")
    ap.add_argument("--drehen", choices=["links", "rechts", "180"], default=None,
                    help="Kamerabild drehen: 'links' = Bild 90 Grad gegen den Uhrzeigersinn (Kamera wurde von "
                         "hinten gesehen gegen den Uhrzeigersinn gedreht), 'rechts' = im Uhrzeigersinn, '180' = auf den Kopf")
    ap.add_argument("--tastentest", action="store_true", help="Tastencodes im Terminal ausgeben")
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

    dreh_code = {"links": cv2.ROTATE_90_COUNTERCLOCKWISE, "rechts": cv2.ROTATE_90_CLOCKWISE,
                 "180": cv2.ROTATE_180}.get(args.drehen)
    if args.drehen in ("links", "rechts"):      # nach dem Drehen sind Breite und Hoehe vertauscht
        args.breite, args.hoehe = args.hoehe, args.breite
    quelle_lies = q.lies

    def lies():
        ok, fr, t = quelle_lies()
        if ok and dreh_code is not None:
            fr = cv2.rotate(fr, dreh_code)
        return ok, fr, t

    x = int(args.linie * args.breite)
    ring = collections.deque()
    zeiten = collections.deque(maxlen=60)
    richtung_rechts = args.richtung == "rechts"
    grenzen = bahngrenzen_standard(args.hoehe, nb)

    def auswerten(puffer):
        puffer = list(puffer)
        if args.beschneiden:
            puffer = beschneide(puffer, grenzen, unten1)
        bild, ts = baue_bild(puffer, richtung_rechts, not args.ohne_korrektur)
        a = aktivitaet(bild, ts)
        return bild, ts, (a[1] if a else None)

    if args.test:
        while True:
            ok, fr, t = lies()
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

    esp = EspQuelle(args.esp) if args.esp else None
    erg_info = {"erg": None, "faellig": None}   # Zeit des Zieltors zum eingefrorenen Bild / Zeitpunkt des Auto-Einfrierens
    cv2.namedWindow("Zielfoto", cv2.WINDOW_NORMAL)
    eingefroren = None   # (bild, ts, vorschlag_t, zoom)
    marken = []          # Liste (Spaltenindex, y); die Bahn ergibt sich aus der Hoehe y und den Bahnlinien
    modus = {"linien": False}
    fps_m = 0.0
    letzte_anzeige = 0.0
    ansicht = {"off": 0}      # waagerechter Versatz des angezeigten Ausschnitts im Zielfoto
    form = None               # zuletzt eingestellte Fenstergroesse ('live' oder (hoehe, breite))

    def linie_verschieben(my):
        i = int(np.argmin([abs(g - my) for g in grenzen]))
        grenzen[i] = int(my)
        grenzen.sort()

    def maus(ev, mx, my, flags, param):
        nonlocal eingefroren
        if eingefroren is None:                               # Live: naechste Bahnlinie verschieben
            if ev == cv2.EVENT_LBUTTONDOWN and grenzen:
                linie_verschieben(my)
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
            if modus["linien"]:                                   # Bahnlinien-Modus: Linie verschieben
                linie_verschieben(my)
                return
            idx = int(min(max((mx + ansicht["off"]) // zoom, 0), bild.shape[1] - 1))
            bahn = bahn_von_y(my, grenzen, unten1)
            if bahn is not None:
                marken[:] = [m for m in marken if bahn_von_y(m[1], grenzen, unten1) != bahn] + [(idx, int(my))]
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
        modus["linien"] = False
        ansicht["off"] = 0
        erg_info["faellig"] = None
        erg_info["erg"] = None
        if esp:                      # neueste Zieltor-Zeit nehmen, wenn sie zum Puffer gehoert
            letztes = esp.status()[1]
            if letztes and ring and letztes["t_an"] >= ring[0][0]:
                erg_info["erg"] = letztes
        return (bild, ts, tv, zoom)

    while True:
        if eingefroren is None:
            ok, fr, t = lies()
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
            if esp:
                for e in esp.hole_neu():          # neue Zeit vom Zieltor: nach dem Nachlauf automatisch einfrieren
                    if args.nachlauf > 0:
                        erg_info["faellig"] = e["t_an"] + args.nachlauf
                if erg_info["faellig"] is not None and t >= erg_info["faellig"] and len(ring) > 10:
                    eingefroren = einfrieren()
                    continue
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
            texte = []
            for bahn in range(1, nb + 1):
                y0, y1 = band_von_bahn(bahn, grenzen, anz.shape[0], unten1)
                texte.append(("Bahn %d" % bahn, (8, y0 + 4), 17, (255, 210, 120), True, True))
            # Tastenhinweise als dunkle Leiste unten
            hz = umbrechen(LIVE_HINWEISE, anz.shape[1], 14)
            leiste = 20 * len(hz) + 8
            y_l = anz.shape[0] - leiste
            anz[y_l:] = (anz[y_l:] * 0.3).astype(np.uint8)
            for i_, z in enumerate(hz):
                texte.append((z, (10, y_l + 4 + 20 * i_), 14, (235, 235, 235), False, False))
            texte.append(("%.0f Bilder/s   Linie x=%d   Puffer %d s" % (fps_m, x, args.puffer), (8, y_l - 24), 15, (0, 255, 255), False, True))
            if esp:
                e_ok, e_l = esp.status()
                if e_ok:
                    txt = "Zeitmessung verbunden" + ("   letzte Zeit %s s" % zahl(e_l["gesamt"]) if e_l else "")
                    texte.append((txt, (8, y_l - 46), 15, (0, 210, 0), False, True))
                else:
                    texte.append(("Zeitmessung: KEINE Verbindung (WLAN?)", (8, y_l - 46), 15, (0, 0, 240), True, True))
            anz = schreibe(anz, texte)
            if form != "live":                     # Fenster auf die Bildgroesse bringen (Schrift bleibt scharf)
                try:
                    cv2.resizeWindow("Zielfoto", anz.shape[1], anz.shape[0])
                except cv2.error:
                    pass
                form = "live"
            cv2.imshow("Zielfoto", anz)
            k = cv2.waitKeyEx(1)
            c = zeichen(k)
            if args.tastentest and k not in (-1, 255):
                print("Taste: Code", k, repr(c))
            if c in ("q", "Q") or k == 27 or fenster_zu():
                break
            if c == "a" or k in TASTEN["links"]:
                x = max(0, x - 1)
            elif c == "d" or k in TASTEN["rechts"]:
                x = min(fr.shape[1] - 1, x + 1)
            elif c == "A" or k in TASTEN["bild_hoch"]:
                x = max(0, x - 10)
            elif c == "D" or k in TASTEN["bild_runter"]:
                x = min(fr.shape[1] - 1, x + 10)
            elif c == "r":
                grenzen[:] = bahngrenzen_standard(fr.shape[0], nb)
            elif c in ("p", "o"):                   # Puffer laenger / kuerzer (2 s Schritte, 2 bis 60 s)
                args.puffer = min(60, args.puffer + 2) if c == "p" else max(2, args.puffer - 2)
                print("Puffer:", args.puffer, "s")
            elif c in ("+", "=", "-", "_"):         # Bahnzahl im Betrieb aendern (Linien werden neu verteilt)
                nb = min(8, nb + 1) if c in ("+", "=") else max(1, nb - 1)
                grenzen[:] = bahngrenzen_standard(fr.shape[0], nb)
                marken.clear()
                print("Bahnen:", nb)
            elif k == 32 and len(ring) > 10:
                eingefroren = einfrieren()
        else:
            bild, ts, tv, zoom = eingefroren
            ansicht["off"] = klemme_offset(ansicht["off"], bild.shape[1] * zoom)
            mb = marken_zu_bahnen(marken, grenzen, unten1)
            voll = zeichne(bild, ts, mb, tv, zoom, fps_m or (q.fps if args.sim else 30), grenzen, unten1,
                           off=ansicht["off"], vb=ANSICHT_BREITE, hinweise=FROZEN_HINWEISE,
                           linienmodus=modus["linien"], erg=erg_info["erg"], tor_bahn=args.tor_bahn)
            if form != voll.shape[:2]:
                try:
                    cv2.resizeWindow("Zielfoto", voll.shape[1], voll.shape[0])
                except cv2.error:
                    pass
                form = voll.shape[:2]
            cv2.imshow("Zielfoto", voll)
            k = cv2.waitKeyEx(30)
            c = zeichen(k)
            if args.tastentest and k not in (-1, 255):
                print("Taste: Code", k, repr(c))
            schritt = max(60, ANSICHT_BREITE // 6)
            if c in ("q", "Q") or k == 27 or fenster_zu():
                break
            if k == 32:                      # zurueck zur Live-Ansicht
                eingefroren = None
                form = None
                ring.clear()
                zeiten.clear()
                erg_info["erg"] = None
                erg_info["faellig"] = None
            elif c == "v":
                marken[:] = [(idx_, sum(band_von_bahn(b_, grenzen, bild.shape[0], unten1)) // 2)
                             for idx_, b_ in auto_marken(bild, ts, grenzen, unten1)]
            elif c == "c":
                marken.clear()
            elif c == "b":
                modus["linien"] = not modus["linien"]
            elif c in ("+", "=") or k in TASTEN["hoch"]:         # Zoom in (um die Mitte des Ausschnitts)
                neu, off = zoom_aendern(ansicht["off"], zoom, zoom + max(1, zoom // 4), ANSICHT_BREITE // 2, bild.shape[1])
                ansicht["off"] = off
                eingefroren = (bild, ts, tv, neu)
            elif c in ("-", "_") or k in TASTEN["runter"]:       # Zoom out
                neu, off = zoom_aendern(ansicht["off"], zoom, zoom - max(1, zoom // 4), ANSICHT_BREITE // 2, bild.shape[1])
                ansicht["off"] = off
                eingefroren = (bild, ts, tv, neu)
            elif c == "," or k in TASTEN["links"]:               # Ausschnitt nach links / rechts schieben
                ansicht["off"] -= schritt
            elif c == "." or k in TASTEN["rechts"]:
                ansicht["off"] += schritt
            elif c == "<" or k in TASTEN["bild_hoch"]:
                ansicht["off"] -= 4 * schritt
            elif c == ">" or k in TASTEN["bild_runter"]:
                ansicht["off"] += 4 * schritt
            elif c == "s":
                import os
                tag = time.strftime("%Y%m%d")
                nr = 1
                while os.path.exists("zielfoto_%s_%03d.png" % (tag, nr)):
                    nr += 1
                name = "zielfoto_%s_%03d.png" % (tag, nr)
                cv2.imwrite(name, zeichne(bild, ts, mb, tv, zoom, fps_m or 30, grenzen, unten1,
                                          erg=erg_info["erg"], tor_bahn=args.tor_bahn))
                print("gespeichert:", name)
                sz = siegerzeiten(mb, ts, args.tor_bahn, erg_info["erg"])
                for platz, bahn, t_, dt in ergebnisse(mb, ts):
                    if sz is not None:
                        print("  %d. Bahn %d  %s s" % (platz, bahn, zahl(sz[bahn])))
                    else:
                        print("  %d. Bahn %d  %s" % (platz, bahn, "Erster" if platz == 1 else "+" + zahl(dt) + " s"))
    q.ende()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
