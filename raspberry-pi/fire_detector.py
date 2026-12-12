#!/usr/bin/env python3
"""
Otonom yangin sondurme araci - Raspberry Pi alev algilayici.

Camera Module 3 NoIR'dan goruntu alir, alevi bulur ve Arduino'ya USB seri uzerinden
su satirlari gonderir:

    A,<x>     alev var; x = alevin yatay konumu, -1 = en sol, 0 = orta, +1 = en sag
              ornek: A,-0.35
    Y         alev yok

fire_robot.ino ile ayni protokol, 9600 baud. Her karede bir satir gonderilir;
Arduino 500 ms mesaj alamazsa alevi "yok" sayar.

v5: karanlik goruntude sahte kamera kaymasi (~180 px) yok sayilir (takibin kopmasinin asil
  nedeni); sabit pozlamada titreme olcusu kirpilmis ortalama (kucuk doygun alev noktasinda medyan 0 cikip
  alev 'sabit isik' sayiliyordu); hale rengi (mor/notr) kullanilmaz; beyaz dengesi otomatik oldugu icin renk
  ortama gore kayiyor ve alev 'notr beyaz isik' sanilip eleniyordu.
v4 (sabit pozlama icin, sadece --exposure > 0 iken etkin): uzaktaki kucuk alev noktasi da aday;
  alev kilitli takip edilir (robot donerken kisa kayiplarda kilit 1.5 sn korunur, titreme
  zayiflasa da karar 3 sn korunur); guven sayaci 0.5 sn'den kisa kesintilerde sifirlanmaz.
v3 (gercek kamera testine gore): kaynak = en buyuk doygun cekirdek; lens yansimasi (ghost)
  optik merkez simetrisiyle elenir; yakin buyuk alev topu mor hale indirimini geri aldi;
  ALEV karari 0.3 sn surmeden Arduino'ya gonderilmez.
v2 EKLERI (aydinlanan yuzeylerin alev sanilmasina karsi):
  - Senkron titreme: alevle AYNI ANDA parlayip sonen yuzey (el, duvar, yansima) alev degil.
  - Kaynak secimi: alev kucuk ve cekirdegi yogun doygun noktasal kaynaktir; robot ona yonelir.
  - Frekans: alev ~10 Hz titrer; 3 Hz altinda yavas degisen parlaklik icin esik yukselir.
  - NoIR'da gunes/halojen de mor gorunur: buyuk mor alanlara mor hale indirimi yok.
  - Karenin %10'undan buyuk parlak alan alev sayilmaz.
  - Alevin aydinlattigi oda parlakligi artik 'sebeke titremesi' sanilip alev cezalandirilmiyor.

NASIL KARAR VERIYOR (varsayilan --detector hybrid)
  1. Her karede goruntudeki parlak lekeler bulunur (alev de lamba da parlaktir).
  2. Her leke kareden kareye TAKIP edilir ve son ~1.5 sn'lik gecmisi tutulur.
  3. Kamera hareket ederken de calisir: lekeler kameranin kaymasina gore eslestirilir ve
     duzgun hareket titreme sayilmaz. Sadece sarsintili kareler (hizin aniden degistigi, ornegin
     elde sallanma ya da robotun kalkis/durusu) olcume katilmaz. Ince seritler ve dagnik
     parlamalar (yansima) elenir.
  4. TITREME analizi: alevin hem parlak alani hem boyu (sekli) surekli, duzensiz oynar. Lamba,
     pencere ve yansimalarda en fazla parlaklik degisir, sekil sabit kalir; ikisi birden
     oynamadikca skor yukselmez. Lamba, pencere,
     parlak yuzey sabittir. Robot hareket ederken lambanin alani yavas ve duzgun degisir;
     titreme olcusu (ikinci fark) bu duzgun degisimi saymaz, sadece hizli oynamayi sayar.
     Sebeke kaynakli lamba titremesi tum odayi birlikte oynattigi icin ayrica elenir.
  5. Sadece yeterince uzun sure titreyen leke ALEV sayilir ve Arduino'ya F
     gonderilir. Inceleme sirasinda hicbir sey alev diye isaretlenmez.
  6. YOLO modeli (best.pt) arka planda calisir ve sadece DESTEK olarak kullanilir: bir lekeyi
     alev olarak goruyorsa o lekenin titreme esigi dusurulur. Tamamen sabit bir isik YOLO ne
     derse desin alev sayilmaz.
     Not: bu model buyuk yangin videolariyla egitildi; kucuk alevleri ve isik halelerini
     siklikla "smoke" (duman) saniyor. Bu yuzden duman sadece parlak bir kaynaga degmiyorsa,
     yuksek guvenle ve arka arkaya birkac kez gorulurse gosterilir (deneysel).

  --detector bright : ayni takip + titreme analizi, YOLO yok (en hizli)
  --detector yolo   : eski yontem, sadece YOLO

Web arayuzu (varsayilan acik, port 8080):
    Ayni agdaki bilgisayarda tarayicidan  http://<pi-adresi>:8080  acin.
    Canli goruntu, her lekenin durumu ve titreme skoru, yon, FPS, Arduino durumu.
    "10 sn kaydet" dugmesi ham goruntuyu kayitlar/ klasorune video olarak kaydeder;
    bu kayitlarla esikler bilgisayarda tekrar tekrar test edilip ayarlanabilir:
        python3 fire_detector.py --source kayitlar/kayit_....avi --no-serial --no-web --report

Ornek kullanimlar:
    python3 fire_detector.py                                  # Pi uzerinde, otomatik ayarlar
    python3 fire_detector.py --no-serial                      # Arduino olmadan test
    python3 fire_detector.py --source 0 --no-serial --show    # bilgisayarda webcam ile test
"""

import argparse
import glob
import json
import os
import signal
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

FIRE_CLASS = 0
HERE = Path(__file__).resolve().parent
RECORD_DIR = HERE / "kayitlar"
SETTINGS_FILE = HERE / "ayarlar.json"

# Web arayuzunden (/config) canli degistirilebilen ayarlar ve izin verilen araliklari
TUNABLE = {
    "bright_min": (150, 254), "min_area": (0.00005, 0.01), "min_thick": (1.0, 10.0),
    "max_tilt": (5.0, 90.0), "max_aspect": (1.0, 10.0),
    "flicker_on": (0.005, 0.2), "flicker_off": (0.002, 0.2), "window": (0.5, 4.0),
    "min_age": (0.2, 3.0), "hold": (0.2, 5.0), "warm_ratio": (0.8, 3.0),
    "cold_ratio": (0.8, 3.0), "jerk_px": (0.5, 20.0), "motion_px": (2.0, 100.0),
    "violet_ratio": (0.02, 0.9), "neutral_ratio": (0.0, 0.3),
    "motion_diff": (2.0, 60.0), "yolo_conf": (0.1, 0.95), "left": (0.1, 0.5),
    "right": (0.5, 0.9),
    # performans (algilama kararlarini degistirmez)
    "camera_fps": (10, 60), "yolo_enabled": (0, 1), "stream_every": (1, 5),
    "max_flame_area": (0.01, 1.0), "violet_max_area": (0.001, 1.0), "sync_corr": (0.3, 1.0),
    "min_hf": (0.0, 0.9), "confirm_time": (0.0, 2.0), "lock_time": (0.0, 5.0),
    "lock_hold_mult": (1.0, 10.0), "lock_min_area": (0.00001, 0.01), "lock_flicker_mult": (0.3, 2.0),
}


def apply_settings(args, values, source=""):
    """Ayarlari args nesnesine uygula (aralik disi degerler sinira cekilir)."""
    changed = {}
    for k, v in values.items():
        if k not in TUNABLE:
            continue
        lo, hi = TUNABLE[k]
        try:
            v = float(v)
        except (TypeError, ValueError):
            continue
        v = min(hi, max(lo, v))
        if k == "bright_min":
            v = int(v)
        setattr(args, k, v)
        changed[k] = v
    if changed and source:
        log(f"[ayar] {source}: {changed}")
    return changed


def load_settings(args):
    if SETTINGS_FILE.is_file():
        try:
            apply_settings(args, json.loads(SETTINGS_FILE.read_text()), "ayarlar.json yuklendi")
        except Exception as e:
            log(f"[ayar] ayarlar.json okunamadi: {e}")


def save_settings(args):
    try:
        SETTINGS_FILE.write_text(json.dumps({k: getattr(args, k) for k in TUNABLE}, indent=1))
    except Exception as e:
        log(f"[ayar] kaydedilemedi: {e}")


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def parse_args():
    p = argparse.ArgumentParser(description="Alev algilayici -> Arduino")
    p.add_argument("--detector", choices=["hybrid", "bright", "yolo"], default="hybrid",
                   help="'hybrid': parlak leke takibi + titreme analizi + YOLO destegi (varsayilan); "
                        "'bright': YOLO'suz; 'yolo': sadece YOLO (eski yontem)")
    p.add_argument("--source", default="picam",
                   help="'picam' (Raspberry Pi kamerasi), webcam numarasi (0, 1...) ya da video dosyasi")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)

    g = p.add_argument_group("parlak leke")
    g.add_argument("--bright-min", type=int, default=230,
                   help="bu parlakligin (0-255) ustundeki pikseller leke adayi")
    g.add_argument("--min-area", type=float, default=0.00025,
                   help="en kucuk leke (kutu alani / kare alani)")
    g.add_argument("--max-aspect", type=float, default=2.5,
                   help="eni boyunun bu katindan genis lekeler (floresan/LED serit) isik sayilir")
    g.add_argument("--min-thick", type=float, default=2.0,
                   help="parlak cekirdegin en ince yeri bundan (piksel) inceyse yansima/parlama sayilir")
    g.add_argument("--max-tilt", type=float, default=35.0,
                   help="uzun ince lekeler dikeyden en fazla bu kadar (derece) egik olabilir; "
                        "daha egik olanlar yansima sayilir (alev yukari uzanir)")
    g.add_argument("--warm", action="store_true",
                   help="sadece sicak renkli parlak lekeler (NoIR'da renk kaydigi icin varsayilan kapali)")
    g.add_argument("--exposure", type=int, default=0,
                   help="sabit pozlama (mikrosaniye). 0 = otomatik")

    g = p.add_argument_group("titreme analizi")
    g.add_argument("--flicker-on", type=float, default=0.025,
                   help="titreme skoru bunun ustundeyse leke ALEV olur")
    g.add_argument("--flicker-off", type=float, default=0.015,
                   help="alev olan leke skoru bunun altinda --hold sn kalirsa alev olmaktan cikar")
    g.add_argument("--window", type=float, default=1.5, help="titreme icin bakilan sure (sn)")
    g.add_argument("--min-age", type=float, default=0.7,
                   help="bir leke sarsintisiz karelerde toplam en az bu kadar sn izlenmeden alev sayilmaz")
    g.add_argument("--warm-ratio", type=float, default=1.25,
                   help="hale rengi: kirmizi/yesil orani bunun ustundeyse 'kizilotesi/sicak' (alev "
                        "gibi). NoIR kamerada alevin kizilotesi isigi kirmizi kanala duser")
    g.add_argument("--cold-ratio", type=float, default=1.08,
                   help="hale rengi: kirmizi/yesil orani bunun altindaysa 'notr beyaz' (LED lamba gibi)")
    g.add_argument("--violet-ratio", type=float, default=0.10,
                   help="hale piksellerinin bu orandan fazlasi mor/eflatunsa leke ALEV gibi. NoIR "
                        "kamerada alevin kizilotesi isigi mor gorunur; olcumde alevde 0.15-0.95, "
                        "lambalarda 0.00-0.02 cikti")
    g.add_argument("--neutral-ratio", type=float, default=0.03,
                   help="hale mor orani bunun altindaysa leke notr beyaz isik (lamba/LED)")
    g.add_argument("--camera-fps", type=float, default=30,
                   help="kamera kare hizi (10-60). Titreme olcumu her FPS'te ~30 Hz ornekle yapilir, "
                        "kararlar ayni kalir; yuksek FPS takibi ve tepkiyi hizlandirir")
    g.add_argument("--yolo-enabled", type=float, default=1,
                   help="1: YOLO arka planda destek olarak calisir, 0: kapali (islemci bosalir, FPS artar)")
    g.add_argument("--stream-every", type=float, default=1,
                   help="web arayuzune her N karede bir goruntu gonder (1 = her kare)")
    g.add_argument("--lock-time", type=float, default=1.5,
                   help="[sabit pozlama] kaybolan alev bu sure icinde ayni yerde gorulurse kilit devam eder")
    g.add_argument("--lock-hold-mult", type=float, default=3.0,
                   help="[sabit pozlama] alev karari titreme zayiflasa da --hold'un bu kati kadar korunur")
    g.add_argument("--lock-min-area", type=float, default=0.00008,
                   help="[sabit pozlama] en kucuk leke (uzaktaki alev noktasi icin)")
    g.add_argument("--lock-flicker-mult", type=float, default=0.8,
                   help="[sabit pozlama] titreme esigi carpani (karanlik goruntude aday az oldugu icin)")
    g.add_argument("--confirm-time", type=float, default=0.3,
                   help="ALEV karari en az bu kadar sn kesintisiz surmeden Arduino'ya gonderilmez")
    g.add_argument("--max-flame-area", type=float, default=0.10,
                   help="karenin bu oranindan buyuk parlak alan alev sayilmaz (aydinlanan yuzey)")
    g.add_argument("--violet-max-area", type=float, default=0.015,
                   help="titremesiz 'guclu mor hale' karari sadece bundan kucuk lekelerde")
    g.add_argument("--sync-corr", type=float, default=0.45,
                   help="iki lekenin titreme korelasyonu bunun ustundeyse biri digerinin aydinlattigi yuzey")
    g.add_argument("--min-hf", type=float, default=0.40,
                   help="titreme gucunun 3 Hz ustundeki payi bunun altindaysa (yavas degisim) esik yukselir")
    g.add_argument("--hold", type=float, default=1.0,
                   help="alevin kisa sakinlesmelerinde kararin korunacagi sure (sn)")
    g.add_argument("--jerk-px", type=float, default=2.5,
                   help="kameranin hizi bir kareden digerine bundan (piksel) fazla degisirse o kare "
                        "sarsintili sayilir ve olcume katilmaz (duzgun hareket sorun degil)")
    g.add_argument("--motion-px", type=float, default=25.0,
                   help="goruntu kare basina bundan fazla kayarsa (asiri bulaniklik) kare olcume katilmaz")
    g.add_argument("--motion-diff", type=float, default=15.0,
                   help="kareler arasi ortalama parlaklik farki bunu gecerse (ani sahne/pozlama "
                        "degisimi) kare olcume katilmaz")

    g = p.add_argument_group("YOLO")
    g.add_argument("--model", default="auto",
                   help="'auto' (best_ncnn_model varsa o, yoksa best.pt), veya model yolu")
    g.add_argument("--imgsz", type=int, default=416,
                   help="YOLO giris boyutu. Model 800 ile egitildi; 416, 320'den belirgin sekilde "
                        "daha cok alev yakaliyor. NCNN modeli de ayni boyutla donusturulmeli")
    g.add_argument("--yolo-conf", type=float, default=0.45,
                   help="YOLO'nun bir lekeyi 'alev' diye desteklemesi icin en dusuk guven")
    g.add_argument("--yolo-boost", type=float, default=0.6,
                   help="YOLO destekledigi lekede titreme esigi bu katsayiyla carpilir")
    g.add_argument("--smoke-conf", type=float, default=0.60, help="duman gostermek icin en dusuk guven")
    g.add_argument("--smoke-streak", type=int, default=3,
                   help="duman gostermek icin arka arkaya kac YOLO sonucunda gorulmeli")
    g.add_argument("--conf", type=float, default=0.50, help="[yolo modu] guven esigi")
    g.add_argument("--confirm", type=int, default=3, help="[yolo modu] ardisik algilama sayisi")
    g.add_argument("--lost", type=int, default=3, help="[yolo modu] kayip icin ardisik bos kare")

    g = p.add_argument_group("yon ve baglantilar")
    g.add_argument("--left", type=float, default=0.40, help="kutu merkezi bu oranin solundaysa L")
    g.add_argument("--right", type=float, default=0.60, help="kutu merkezi bu oranin sagindaysa R")
    g.add_argument("--port", default="auto", help="'auto' veya /dev/ttyACM0 gibi bir port")
    g.add_argument("--baud", type=int, default=9600, help="fire_robot.ino Serial.begin(9600) ile ayni")
    g.add_argument("--no-serial", action="store_true", help="Arduino olmadan calistir (test)")
    g.add_argument("--web-port", type=int, default=8080, help="web arayuzu portu")
    g.add_argument("--no-web", action="store_true", help="web arayuzunu kapat")
    g.add_argument("--show", action="store_true", help="goruntuyu pencerede goster (ekran gerekir)")
    g.add_argument("--save-dir", default=None, help="alev karelerini bu klasore kaydet")
    g.add_argument("--report", action="store_true",
                   help="cikista her lekenin titreme ozetini yazdir (kayit analizi icin)")
    return p.parse_args()


def resolve_model(arg):
    if arg != "auto":
        return arg
    ncnn = HERE / "best_ncnn_model"
    if ncnn.is_dir():
        return str(ncnn)
    pt = HERE / "best.pt"
    if pt.is_file():
        return str(pt)
    raise FileNotFoundError(f"Model bulunamadi: {pt} (setup_pi.sh calistirildi mi?)")


def find_arduino_port():
    for pattern in ("/dev/serial/by-id/*Arduino*", "/dev/serial/by-id/*",
                    "/dev/ttyACM*", "/dev/ttyUSB*"):
        ports = sorted(glob.glob(pattern))
        if ports:
            return ports[0]
    return None


def direction(cx, left, right):
    if cx < left:
        return "L"
    if cx > right:
        return "R"
    return "C"


# ---------------------------------------------------------------------------
# Kamera (acilista hazir degilse tekrar dener)
# ---------------------------------------------------------------------------
class Camera:
    def __init__(self, source, width, height, exposure=0):
        self.source, self.width, self.height = source, width, height
        self.exposure = exposure
        self.picam = None
        self.cap = None
        self.is_file = source != "picam" and not source.isdigit()
        self.file_fps = 0.0

    def open(self):
        if self.source == "picam":
            from picamera2 import Picamera2
            info = Picamera2.global_camera_info()
            if not info:
                raise RuntimeError("kamera bulunamadi (kamera_kur.sh calistirin)")
            model = info[0].get("Model", "")
            tuning = None
            if model == "imx708":
                # Camera Module 3 NoIR otomatik algilamada normal imx708 gorunebilir;
                # IR filtresiz sensorun renkleri icin NoIR ayar dosyasini kullan.
                try:
                    tuning = Picamera2.load_tuning_file("imx708_noir.json")
                    model += " (NoIR ayarlari)"
                except Exception:
                    tuning = None
            log(f"[kamera] sensor: {model}")
            self.picam = Picamera2(tuning=tuning)
            # "RGB888" Picamera2'de bellekte BGR sirasiyla gelir; OpenCV/YOLO'nun bekledigi de bu.
            cfg = self.picam.create_video_configuration(
                main={"size": (self.width, self.height), "format": "RGB888"})
            self.picam.configure(cfg)
            self.picam.start()
            self.fps = None
            self.set_fps(getattr(self, "want_fps", 30))
            ctrl = self.picam.camera_controls
            if self.exposure > 0:
                self.picam.set_controls({"AeEnable": False, "ExposureTime": self.exposure,
                                         "AnalogueGain": 1.0})
                log(f"[kamera] sabit pozlama: {self.exposure} us")
            elif "AeFlickerMode" in ctrl and "AeFlickerPeriod" in ctrl:
                # Turkiye sebekesi 50 Hz -> lambalar 100 Hz titrer (10 ms). Pozlamayi 10 ms'nin
                # katlarina oturtmak, lambalarin kareden kareye parlaklik oynamasini (ve sahte
                # "titreme"yi) engeller.
                try:
                    self.picam.set_controls({"AeFlickerMode": 1, "AeFlickerPeriod": 10000})
                    log("[kamera] 50 Hz lamba titremesi onleme acik")
                except Exception as e:
                    log(f"[kamera] titreme onleme ayarlanamadi: {e}")
            time.sleep(1.0)                                   # pozlama/beyaz dengesi otursun
        else:
            src = int(self.source) if self.source.isdigit() else self.source
            self.cap = cv2.VideoCapture(src)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            if not self.cap.isOpened():
                raise RuntimeError(f"Kamera acilamadi: {self.source}")
            if self.is_file:
                self.file_fps = self.cap.get(cv2.CAP_PROP_FPS) or 15.0

    def open_with_retry(self, should_run):
        while should_run():
            try:
                self.open()
                log(f"[kamera] acildi ({self.source}, {self.width}x{self.height})")
                return True
            except Exception as e:
                log(f"[kamera] acilamadi ({e}), 3 sn sonra tekrar")
                self.close()
                time.sleep(3)
        return False

    def set_fps(self, fps):
        """Kamera kare hizini ayarla (sadece Pi kamerasi)."""
        self.want_fps = fps
        if self.picam is None or fps == self.fps:
            return
        try:
            us = int(1_000_000 / max(1.0, float(fps)))
            self.picam.set_controls({"FrameDurationLimits": (us, us)})
            self.fps = fps
            log(f"[kamera] kare hizi: {fps:.0f} FPS")
        except Exception as e:
            log(f"[kamera] kare hizi ayarlanamadi: {e}")
            self.fps = fps

    def read(self):
        if self.picam is not None:
            return self.picam.capture_array("main")
        ok, frame = self.cap.read()
        if not ok:
            return None
        if frame.shape[1] != self.width or frame.shape[0] != self.height:
            frame = cv2.resize(frame, (self.width, self.height))
        return frame

    def close(self):
        try:
            if self.picam is not None:
                self.picam.stop()
                self.picam.close()
            if self.cap is not None:
                self.cap.release()
        except Exception:
            pass
        self.picam = None
        self.cap = None


# ---------------------------------------------------------------------------
# Arduino seri baglantisi
#   - port otomatik bulunur, kablo cikip takilirsa yeniden baglanir
#   - Arduino'dan gelen satirlar (varsa) loglanir. fire_robot.ino geri mesaj gondermedigi icin
#     "cevap gelmezse baglantiyi yenile" kontrolu kapali; yoksa port her acilista Uno'yu resetlerdi.
# ---------------------------------------------------------------------------
class ArduinoLink:
    RX_TIMEOUT = None    # fire_robot.ino cevap gondermiyor -> kontrol kapali

    def __init__(self, port, baud, enabled=True):
        self.port_arg, self.baud, self.enabled = port, baud, enabled
        self.ser = None
        self.connected_at = 0.0
        self.last_rx = 0.0
        self.last_try = 0.0
        self.last_telemetry = ""
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        if enabled:
            threading.Thread(target=self._reader, daemon=True).start()

    def _connect(self):
        import serial
        if time.time() - self.last_try < 2.0:     # her karede tekrar deneme, 2 sn'de bir dene
            return
        self.last_try = time.time()
        port = find_arduino_port() if self.port_arg == "auto" else self.port_arg
        if port is None:
            log("[seri] Arduino bulunamadi (USB kablosu takili mi?)")
            return
        try:
            ser = serial.Serial(port, self.baud, timeout=0.1, write_timeout=0.5)
            time.sleep(2.0)            # port acilinca Uno reset atar; bootloader'in bitmesini bekle
            ser.reset_input_buffer()
            self.ser = ser
            self.connected_at = self.last_rx = time.time()
            log(f"[seri] Arduino baglandi: {port} @ {self.baud}")
        except Exception as e:
            self.ser = None
            log(f"[seri] {port} acilamadi: {e}")

    def send(self, line):
        if not self.enabled:
            return
        with self.lock:
            if (self.RX_TIMEOUT is not None and self.ser is not None
                    and time.time() - self.last_rx > self.RX_TIMEOUT):
                log("[seri] Arduino'dan 5 sn veri gelmedi, baglanti yenileniyor")
                self._close()
            if self.ser is None:
                self._connect()
                if self.ser is None:
                    return
            try:
                self.ser.write((line + "\n").encode("ascii"))
            except Exception as e:
                log(f"[seri] yazma hatasi: {e}")
                self._close()

    def _reader(self):
        while not self.stop_event.is_set():
            ser = self.ser
            if ser is None:
                time.sleep(0.2)
                continue
            try:
                raw = ser.readline()
            except Exception:
                time.sleep(0.2)
                continue
            if not raw:
                continue
            self.last_rx = time.time()
            text = raw.decode("ascii", "replace").strip()
            if text.startswith("T,"):
                self.last_telemetry = text
            else:
                log(f"[arduino] {text}")

    def status(self):
        if not self.enabled:
            return "seri kapali"
        if self.ser is None:
            return "Arduino YOK"
        return self.last_telemetry or "Arduino bagli"

    def _close(self):
        try:
            if self.ser is not None:
                self.ser.close()
        except Exception:
            pass
        self.ser = None

    def close(self):
        self.stop_event.set()
        if self.enabled and self.ser is not None:
            self.send("Y")
        with self.lock:
            self._close()



# ---------------------------------------------------------------------------
# 1) Parlak leke bulma
# ---------------------------------------------------------------------------
class Blob:
    """Bir karedeki tek parlak leke."""
    __slots__ = ("box", "soft_area", "y_spread", "cx", "area", "border", "too_wide", "streak",
                 "warmth", "aspect", "taper", "violet", "vbright", "ncore")

    def __init__(self, box, soft_area, y_spread, cx, area, border, too_wide, streak, warmth=None,
                 aspect=1.0, taper=1.0, violet=None, vbright=0.0, ncore=0):
        self.box = box                  # (x1, y1, x2, y2) piksel
        self.soft_area = soft_area      # yumusak esikli parlak alan (gurultuye dayanikli)
        self.y_spread = y_spread        # parlakligin dikey yayilimi (alev boyunun olcusu)
        self.cx = cx                    # kutu merkezi / genislik (0-1)
        self.area = area                # kutu alani / kare alani
        self.border = border            # kare kenarina degiyor mu (kesik leke, olcum guvenilmez)
        self.too_wide = too_wide        # cok yatay (floresan/LED serit)
        self.streak = streak            # ince/dagnik parlama (yansima, raf kenari)
        self.warmth = warmth            # hale rengi: kirmizi/yesil (None = olculemedi)
        self.aspect = aspect            # boy / en
        self.taper = taper              # ust ucte birin eni / alt ucte birin eni (alevde < 1)
        self.violet = violet            # halenin mor piksel orani (NoIR'da alev: yuksek)
        self.vbright = vbright          # mor piksellerin parlakligi (medyan V)
        self.ncore = ncore              # doygun (en parlak) cekirdek piksel sayisi


def halo_color(frame, hsv, v, comp, x, y, bw, bh):
    """Halenin rengi: (kirmizi/yesil orani, mor piksel orani).

    Gercek NoIR kamera olcumu: alevin cevresi parlak MOR/eflatun (hue 125-175, doygun),
    lambalar ve LED seritler notr BEYAZ. Mor oran alevde 0.15-0.95, lambalarda 0.00-0.02.
    Halka genisligi lekenin boyuna gore ayarlanir (buyuk parlak topun halesi de genistir).
    """
    pad = int(min(30, max(6, 0.6 * max(bw, bh))))
    h, w = v.shape[:2]
    x0, y0 = max(0, x - pad), max(0, y - pad)
    x1, y1 = min(w, x + bw + pad), min(h, y + bh + pad)
    big = np.zeros((y1 - y0, x1 - x0), np.uint8)
    big[y - y0:y - y0 + bh, x - x0:x - x0 + bw] = comp
    # Halka = lekeye en fazla `pad` piksel uzakliktaki pikseller (buyuk cekirdekli genisletme
    # yerine mesafe donusumu: ayni sekil, cok daha hizli). 8-komsular haric.
    dist = cv2.distanceTransform((big == 0).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    ring = (dist <= pad + 0.5) & (dist > 1.5)
    vv = v[y0:y1, x0:x1]
    ring &= (vv > 60) & (vv < 235)                # karanlik arka plan ve doygun pikseller haric
    if np.count_nonzero(ring) < 15:
        return None, None
    px = frame[y0:y1, x0:x1][ring].astype(np.float32)   # BGR
    hh = hsv[y0:y1, x0:x1, 0][ring]
    ss = hsv[y0:y1, x0:x1, 1][ring]
    # Alevin mor paritisi parlaktir (gercek olcum: V medyan 162-226); sahnedeki mor nesneler
    # (kiyafet, logo) daha soluk (114-145). Sadece parlak mor pikseller sayilir.
    isv = (hh >= 125) & (hh <= 175) & (ss >= 40)
    violet = float(isv.mean())
    # mor piksellerin parlakligi: alevde parlak (gercek olcum 162-226), mor nesnelerde soluk
    vbright = float(np.median(vv[ring][isv])) if isv.any() else 0.0
    return float(px[:, 2].mean() / max(1.0, px[:, 1].mean())), (violet, vbright)


def find_blobs(frame, cfg):
    """Parlak lekeleri bulur. (lekeler, maske, ortalama_parlaklik) dondurur.

    Histerezis esikleme: leke en az birkac pikseli --bright-min'i gecen (cekirdek) bolgelerden
    baslar, ama sinirlari biraz daha dusuk bir esikle (bright_min - 20) cizilir. Boylece
    parlakligi esige yakin bir yansima kareden kareye parcalanip birlesmez.
    Alan "yumusak esik" ile olculur (dusuk esikten 40 birim yukari 0->1 agirlik): sensor
    gurultusu kenar piksellerini acip kapatinca alan zipliyor gibi gorunmez; titreme olcumu
    sadece gercek sekil degisimini gorur.
    """
    h, w = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    v = hsv[:, :, 2]
    k3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    core = cv2.inRange(v, cfg.bright_min, 255)
    if cfg.warm:
        hue, sat = hsv[:, :, 0], hsv[:, :, 1]
        warm = (((hue <= 35) | (hue >= 165)) | (sat < 60)).astype(np.uint8) * 255
        core = cv2.bitwise_and(core, warm)
    core = cv2.morphologyEx(core, cv2.MORPH_OPEN, k3)          # tek piksellik gurultuyu sil
    lo = float(cfg.bright_min - 20)
    low = cv2.morphologyEx(cv2.inRange(v, int(lo), 255), cv2.MORPH_CLOSE, k3)
    # Ayni bolgenin "cekirdege yakin" hali: cekirdegin en fazla ~6 piksel cevresi. Dusuk esikli
    # bolge cekirdeginden cok buyukse (alev arkasindaki parlak duvar/kutuyla birlesmis) bu
    # dar hali kullanilir; aksi halde parcali yansimalar tek leke olarak kalsin diye genis hali.
    near = cv2.bitwise_and(low, cv2.dilate(core, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (13, 13))))
    near_cc = []                                  # gerekirse (bolge bolunecekse) bir kez hesapla

    n, labels, stats, _ = cv2.connectedComponentsWithStats(low, connectivity=8)
    _, core_lab, core_st, _ = cv2.connectedComponentsWithStats((core > 0).astype(np.uint8), connectivity=8)
    regions = []                                  # (etiket_haritasi, etiket, istatistik)
    for lab in np.unique(labels[core > 0]):
        if lab == 0:
            continue
        x, y, bw, bh, npx = stats[lab]
        comp = labels[y:y + bh, x:x + bw] == lab
        ncore = int(np.count_nonzero(core[y:y + bh, x:x + bw][comp]))
        # Bolgenin icinde birbirinden ayri birden fazla buyuk cekirdek var mi? (or. alev, arkasindaki
        # lamba ya da LED serit ile tek bolge olmus) -> her cekirdegi ayri leke yap
        cl = np.unique(core_lab[y:y + bh, x:x + bw][comp])
        cl = cl[cl > 0]
        multi = int((core_st[cl, 4] >= 6).sum()) >= 2 and npx > 150
        if multi or (npx > 400 and npx > 6 * ncore):
            if not near_cc:
                near_cc.append(cv2.connectedComponentsWithStats(near, connectivity=8))
            _, lab_near, st_near, _ = near_cc[0]
            sub = lab_near[y:y + bh, x:x + bw][comp & (core[y:y + bh, x:x + bw] > 0)]
            for sl in np.unique(sub):
                if sl:
                    regions.append((lab_near, sl, st_near[sl]))
        else:
            regions.append((labels, lab, stats[lab]))

    # Mor parilti tohumlari: NoIR kamerada alevin cevresi mor/eflatun parlar, lambalar parlamaz.
    # Alev arkasindaki beyaz pano ya da LED seritle tek parlak bolge olsa bile, mor parilti ve ona
    # bitisik parlak cekirdek ayrica bir aday leke olarak eklenir.
    vmask = cv2.inRange(hsv, (125, 40, 110), (175, 255, 255))
    vmask = cv2.morphologyEx(vmask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    nv, vlab, vst, _ = cv2.connectedComponentsWithStats(vmask, connectivity=8)
    if nv > 1:
        umap = np.zeros((h, w), np.int32)
        k9 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
        uid = 0
        for i in range(1, nv):
            vx, vy, vw, vh, va = vst[i]
            if va < 25:
                continue
            x0, y0 = max(0, vx - 8), max(0, vy - 8)
            x1, y1 = min(w, vx + vw + 8), min(h, vy + vh + 8)
            cm = (vlab[y0:y1, x0:x1] == i).astype(np.uint8)
            near_core = (core[y0:y1, x0:x1] > 0) & (cv2.dilate(cm, k9) > 0)
            if int(near_core.sum()) < 6:
                continue
            uid += 1
            union = (cm > 0) | near_core
            umap[y0:y1, x0:x1][union] = uid
            ys, xs = np.nonzero(union)
            regions.append((umap, uid, (x0 + xs.min(), y0 + ys.min(), xs.max() - xs.min() + 1,
                                        ys.max() - ys.min() + 1, int(union.sum()))))

    blobs = []
    for lmap, lab, st in regions:
        x, y, bw, bh, npx = st
        area = (bw * bh) / float(w * h)
        min_area = min(cfg.min_area, cfg.lock_min_area) if cfg.exposure > 0 else cfg.min_area
        if area < min_area:
            continue
        comp = lmap[y:y + bh, x:x + bw] == lab
        # 1-2 m uzaktaki cakmak alevi 640x480 goruntude ~5x15 piksel: kucuk lekeler de olculur
        ncore = int(np.count_nonzero(core[y:y + bh, x:x + bw][comp]))
        if ncore < 6:
            continue
        # Sekil: alev dolu, tombul bir damladir. Yansimalar ve raf kenari parlamalari ince
        # seritler ya da dagnik noktalardir.
        cm8 = comp.astype(np.uint8)
        cnts, _ = cv2.findContours(cm8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        (_, _), (rw, rh), _ = cv2.minAreaRect(np.vstack(cnts))     # kontur = ayni dis zarf
        thick, longs = min(rw, rh) + 1.0, max(rw, rh) + 1.0
        fill = npx / (thick * longs)
        elong = longs / thick
        streak = thick < cfg.min_thick or fill < 0.30 or elong > 10.0
        if not streak and elong > 3.0:
            # Uzun ince leke ancak dik duruyorsa alev olabilir (alev yukari dogru uzanir).
            # Capraz/yatay ince parlamalar yansimadir.
            p = cv2.findNonZero(cm8).reshape(-1, 2).astype(np.float32)
            evals, evecs = np.linalg.eigh(np.cov(p.T))
            ax = evecs[:, np.argmax(evals)]                     # ana eksen (x, y)
            tilt = np.degrees(np.arctan2(abs(ax[0]), abs(ax[1])))   # dikeyden sapma
            streak = tilt > cfg.max_tilt
        roi = v[y:y + bh, x:x + bw].astype(np.float32)
        soft = np.clip((roi - lo) / 40.0, 0.0, 1.0) * comp
        a = float(soft.sum())
        rows = soft.sum(axis=1)
        ys = np.arange(bh, dtype=np.float32)
        my = float((rows * ys).sum() / a)
        spread = float(np.sqrt(max(0.0, (rows * (ys - my) ** 2).sum() / a)))
        border = x <= 1 or y <= 1 or x + bw >= w - 1 or y + bh >= h - 1
        warmth, vio = halo_color(frame, hsv, v, comp, x, y, bw, bh)
        violet, vbright = vio if vio is not None else (None, 0.0)
        # Sekil: cakmak/mum alevi dik durur, alti genis, ucu sivri (yukari dogru incelir).
        widths = comp.sum(axis=1).astype(np.float32)
        rows = widths[widths > 0]
        if len(rows) >= 6:
            k = len(rows) // 3
            taper = float(rows[:k].mean() / max(1.0, rows[-k:].mean()))
        else:
            taper = 1.0
        aspect = bh / float(max(1, bw))
        blobs.append(Blob((int(x), int(y), int(x + bw), int(y + bh)), a, spread,
                          (x + bw / 2.0) / w, area, border, bw > cfg.max_aspect * bh, streak,
                          warmth, aspect, taper, violet, vbright, ncore))
    gmean = float(v[::4, ::4].mean())
    return blobs, core, gmean


class Motion:
    __slots__ = ("dx", "dy", "diff", "moving")

    def __init__(self, dx=0.0, dy=0.0, diff=0.0, moving=False):
        self.dx, self.dy, self.diff, self.moving = dx, dy, diff, moving


class MotionMeter:
    """Kameranin kendi hareketini olcer (robot donuyor/ilerliyor ya da elde sallaniyor).

    Kucultulmus gri goruntuler arasinda faz korelasyonu ile tum goruntunun kaymasini, ayrica
    ortalama parlaklik farkini olcer. Kayma, takipte lekeleri eslestirmek icin kullanilir;
    hizdaki ani degisim (sarsinti) ise o karenin titreme olcumune katilmamasi icin.
    """

    SW, SH = 160, 120

    def __init__(self, cfg):
        self.cfg = cfg
        self.prev = None
        self.win = cv2.createHanningWindow((self.SW, self.SH), cv2.CV_32F)

    def update(self, frame):
        h, w = frame.shape[:2]
        g = cv2.cvtColor(cv2.resize(frame, (self.SW, self.SH), interpolation=cv2.INTER_AREA),
                         cv2.COLOR_BGR2GRAY).astype(np.float32)
        if self.prev is None:
            self.prev = g
            return Motion()
        diff = float(np.abs(g - self.prev).mean())
        # Not: bazi OpenCV surumlerinde phaseCorrelate girdisini yerinde degistiriyor -> kopya ver
        (dx, dy), resp = cv2.phaseCorrelate(self.prev.copy(), g.copy(), self.win)
        self.prev = g
        dx, dy = dx * w / self.SW, dy * h / self.SH
        if resp < 0.05:                       # dokusuz sahne: kayma olcumu guvenilmez
            dx = dy = 0.0
        # Karanlik sahne (sabit kisa pozlamada goruntu neredeyse siyah) ya da fiziksel olarak
        # imkansiz buyuk kayma: faz korelasyonu yaniliyor (olcumde kamera dururken ~180 px
        # 'kayma' cikti). Bu durumda kayma yok sayilir, yoksa takip lekeleri yanlis eslestirir.
        if float(g.mean()) < 20.0 or abs(dx) > 0.15 * w or abs(dy) > 0.15 * h:
            dx = dy = 0.0
        return Motion(dx, dy, diff, False)


def iou(a, b):
    ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
    ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
    if inter == 0:
        return 0.0
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / float(ua)


def boxes_touch(a, b, margin=0.10):
    """a kutusu, b'nin her yandan %10 genisletilmis haliyle kesisiyor mu?"""
    mx, my = (b[2] - b[0]) * margin, (b[3] - b[1]) * margin
    return a[0] < b[2] + mx and a[2] > b[0] - mx and a[1] < b[3] + my and a[3] > b[1] - my


class Track:
    """Kareden kareye takip edilen tek bir parlak leke."""
    _next_id = 1

    def __init__(self, blob, t):
        self.id = Track._next_id
        Track._next_id += 1
        self.blob = blob
        self.first = self.last = t
        # Sarsintisiz karelerdeki olcumler: (t, soft_area, y_spread, parlaklik, bolum_no)
        # Her sarsintida yeni bir "bolum" baslar; olcumler bolumler boyunca birikir.
        self.hist = deque()
        self.yolo = deque(maxlen=3)         # son 3 YOLO sonucunda alev destegi var mi
        self.state = "check"                # check | light | fire
        self.score = 0.0
        self.reason = "inceleniyor"
        self.low_since = None
        self.max_score = 0.0
        self.scores = []
        self.frames = 0
        self.last_sample = -1e9
        self.streak_frames = 0              # kac karede ince parlama sekli goruldu
        self.warm = deque(maxlen=30)        # son karelerin hale rengi olcumleri
        self.violet = deque(maxlen=20)      # son karelerin hale mor orani
        self.vbright = deque(maxlen=20)     # mor piksellerin parlakligi
        self.shape_hist = deque(maxlen=30)  # (boy/en, sivrilme)
        self.shape = "?"                    # alev | cubuk | nokta | ?
        self.color = "?"                    # mor | notr | ?
        self.vm = None                      # hale mor orani (medyan)
        self.hf = None                      # titreme gucunun 3 Hz ustundeki payi
        self.lit_by, self.lit_t = None, -1e9  # hangi kaynagin aydinlattigi yuzey (varsa)
        self.inherited = False              # kaybolan alevin kilidini devraldi mi
        self.vetoed = False                 # kullanici "bu alev degil" dedi
        self.veto_score = 0.0               # itiraz anindaki titreme skoru
        self.last_learn = 0.0

    @property
    def age(self):
        return self.last - self.first

    def still_time(self):
        """Bu leke sarsintisiz karelerde toplam kac saniye izlendi (bolumlerin toplami)."""
        total, seg, s0, s1 = 0.0, None, 0.0, 0.0
        for t, *_, sg in self.hist:
            if sg != seg:
                total += s1 - s0
                seg, s0 = sg, t
            s1 = t
        return total + (s1 - s0)

    def yolo_support(self):
        return sum(self.yolo) >= 2


def segment_jitter(values, segs, trimmed=False):
    """Hizli, duzensiz oynamanin olcusu: medyan |ikinci fark| / ortalama.

    Ikinci fark x[i] - (x[i-1] + x[i+1]) / 2 duzgun (dogrusal) degisimi sifir sayar: robot
    lambaya yaklasirken lambanin buyumesi titreme sayilmaz. Ucluler sadece ayni bolum
    icinden alinir; bir hareketin oncesi ile sonrasi karsilastirilmaz.
    """
    same = (segs[:-2] == segs[1:-1]) & (segs[1:-1] == segs[2:])
    if not same.any():
        return 0.0, np.zeros(0)
    d = (values[1:-1] - 0.5 * (values[:-2] + values[2:]))[same]
    # Medyan: tek karelik siclamalar (iki lekenin bir an birlesip ayrilmasi) skoru sisirmez;
    # alevin titremesi ise surekli oldugu icin medyan yuksek kalir.
    ad = np.abs(d)
    if trimmed:
        # Kucuk doygun lekede alan piksel adimlariyla degisir; cogu karede degismez ve medyan 0
        # cikar. Ust %10'u kirpilmis ortalama: tek karelik sicramalar yine etkisiz, adimlar sayilir.
        stat = float(np.minimum(ad, np.percentile(ad, 90)).mean())
    else:
        stat = float(np.median(ad))
    return stat / max(1e-6, float(np.abs(values).mean())), d


class FlameJudge:
    """Lekeleri takip eder ve her biri icin alev / isik / inceleniyor karari verir."""

    MIN_TRIPLETS = 6            # karar icin en az bu kadar olcum uclusu
    LOST_AFTER = 0.4            # bu kadar sn gorulmeyen takip silinir
    LOST_AFTER_MOVING = 1.0     # kamera sarsilirken (bulaniklik) daha toleransli
    MAX_HISTORY = 8.0           # bundan eski olcumler (gercek zaman) atilir

    def __init__(self, cfg):
        self.cfg = cfg
        self.tracks = []
        self.finished = []          # --report icin
        self.moving = False         # bu kare sarsintili mi (olcume katilmaz)
        self.segment = 0            # her sarsintili karede artar; ucluler bolum icinden alinir
        self.pdx = self.pdy = 0.0   # onceki karedeki kamera kaymasi
        self.prev_t = None
        # Ortam kalibrasyonu: bu kamerada/ortamda sabit isiklarin titreme skoru ve hale rengi
        self.light_scores = deque(maxlen=1500)
        self.light_warm = deque(maxlen=400)
        self.vetoes = []            # kullanicinin "alev degil" dedigi yerler: (kutu, zaman)
        self.frame_size = (640, 480)
        self.fire_run_since = None
        self.last_fire = None       # ((cx, cy, boyut), zaman): kilitli takip icin
        self.acc_dx = self.acc_dy = 0.0
        self.last_fire_seen = None
        self.user_floor = 0.0       # kullanicinin itirazlarindan gelen en dusuk esik
        self.on_eff = cfg.flicker_on
        self.noise = None
        self.lamp_rg = None
        self.warm_thr = cfg.warm_ratio
        self.cold_thr = cfg.cold_ratio

    # -- takip --------------------------------------------------------------
    def update(self, blobs, t, gmean, motion=None, frame_size=None):
        if frame_size is not None:
            self.frame_size = frame_size
        motion = motion or Motion()
        cfg = self.cfg
        # Kayma esikleri 30 FPS icin: farkli FPS'te kare basina kaymayi 30 FPS esdegerine cevir
        dt = t - self.prev_t if self.prev_t is not None else 1.0 / 30
        self.prev_t = t
        k = min(3.0, max(0.33, (1.0 / 30) / max(1e-3, dt)))
        motion = Motion(motion.dx * k, motion.dy * k, motion.diff, motion.moving)
        speed = (motion.dx ** 2 + motion.dy ** 2) ** 0.5
        jerk = ((motion.dx - self.pdx) ** 2 + (motion.dy - self.pdy) ** 2) ** 0.5
        self.pdx, self.pdy = motion.dx, motion.dy
        # Duzgun hareket (robot sabit hizla ilerliyor/donuyor) olcumu bozmaz: titreme olcusu
        # duzgun degisimi saymaz. Sadece sarsintili / asiri bulanik kareler atlanir.
        self.moving = (jerk > cfg.jerk_px or speed > cfg.motion_px
                       or motion.diff > cfg.motion_diff)
        if self.moving:
            self.segment += 1

        sx, sy = motion.dx, motion.dy
        self.acc_dx += sx                   # son alevden beri toplam kamera kaymasi
        self.acc_dy += sy
        pairs = []
        for ti, tr in enumerate(self.tracks):
            # takibin kutusunu kameranin kaymasi kadar ilerlet, sonra eslestir
            ob = tr.blob.box
            tb = (ob[0] + sx, ob[1] + sy, ob[2] + sx, ob[3] + sy)
            for bi, b in enumerate(blobs):
                o = iou(tb, b.box)
                if o == 0.0:
                    # kutular kesismiyorsa merkez mesafesine bak (hizli hareket / kucuk leke)
                    tcx, tcy = (tb[0] + tb[2]) / 2, (tb[1] + tb[3]) / 2
                    bcx, bcy = (b.box[0] + b.box[2]) / 2, (b.box[1] + b.box[3]) / 2
                    size = max(tb[2] - tb[0], tb[3] - tb[1], 8)
                    dist = ((tcx - bcx) ** 2 + (tcy - bcy) ** 2) ** 0.5
                    if dist < 0.75 * size:
                        o = 0.01 * (1 - dist / (0.75 * size))
                if o > 0:
                    pairs.append((o, ti, bi))
        pairs.sort(reverse=True)
        used_t, used_b = set(), set()
        for o, ti, bi in pairs:
            if ti in used_t or bi in used_b:
                continue
            used_t.add(ti)
            used_b.add(bi)
            self._add(self.tracks[ti], blobs[bi], t, gmean)
        for bi, b in enumerate(blobs):
            if bi not in used_b:
                tr = Track(b, t)
                self._add(tr, b, t, gmean)
                if self._reacquire(b, t, sx, sy):
                    tr.state, tr.reason, tr.inherited = "fire", "kilitli takip (alev yeniden bulundu)", True
                self.tracks.append(tr)

        lost_after = self.LOST_AFTER_MOVING if self.moving else self.LOST_AFTER
        if cfg.exposure > 0:
            lost_after = max(lost_after, 0.8)   # robot donerken alev birkac kare kaybolabilir
        alive = []
        for tr in self.tracks:
            if t - tr.last <= lost_after:
                alive.append(tr)
            else:
                self.finished.append(tr)
        self.tracks = alive
        self._calibrate()
        for tr in self.tracks:
            self._judge(tr, t)
        self._suppress_lit(t)
        # Guven icin sureklilik: herhangi bir lekede ALEV karari kesintisiz ne zamandan beri var?
        # (Ayni alev bazen iki leke arasinda el degistirir; bu yuzden leke bazinda degil.)
        fires_now = [tr for tr in self.tracks if tr.state == "fire"]
        if fires_now:
            self.fire_run_since = self.fire_run_since if self.fire_run_since is not None else t
            self.last_fire_seen = t
            f = max(fires_now, key=self._source_rank)
            x1, y1, x2, y2 = f.blob.box
            self.last_fire = (((x1 + x2) / 2.0, (y1 + y2) / 2.0, float(max(x2 - x1, y2 - y1))), t)
            self.acc_dx = self.acc_dy = 0.0
        elif self.last_fire_seen is None or t - self.last_fire_seen > 0.5:
            self.fire_run_since = None
        for tr in self.tracks:
            self._learn(tr, t)

    def _hold(self):
        return self.cfg.hold * (self.cfg.lock_hold_mult if self.cfg.exposure > 0 else 1.0)

    def _reacquire(self, b, t, sx, sy):
        """Sabit pozlamada: az once ALEV olan takip kaybolduysa ve yeni leke onun yerindeyse True.

        Robot donerken/sarsilirken alev birkac kare goruntuden cikabilir ya da bulaniklasabilir.
        Bu durumda alevi bastan incelemek (1 sn) yerine kilit devam eder.
        """
        if self.cfg.exposure <= 0 or self.last_fire is None:
            return False
        (fx, fy, fsize), ft = self.last_fire
        if t - ft > self.cfg.lock_time:
            return False
        bx = (b.box[0] + b.box[2]) / 2.0
        by = (b.box[1] + b.box[3]) / 2.0
        # son goruldugu yer + o andan beri biriken kamera kaymasi
        dx = bx - (fx + self.acc_dx)
        dy = by - (fy + self.acc_dy)
        tol = max(60.0, 3.0 * fsize)
        return abs(dx) <= 1.5 * tol and abs(dy) <= tol

    def _add(self, tr, b, t, gmean):
        tr.blob = b
        tr.last = t
        tr.frames += 1
        tr.streak_frames += b.streak
        # Olcum ornekleri kare hizindan bagimsiz ~30 Hz'de alinir: kamera 60 FPS'e cikarilsa da
        # titreme skoru ve kararlar ayni kalir (takip ve yon her karede guncellenir).
        if t - tr.last_sample < 0.030:
            return
        tr.last_sample = t
        if b.warmth is not None and not self.moving:
            tr.warm.append(b.warmth)
        if b.violet is not None:
            tr.violet.append(b.violet)
            tr.vbright.append(b.vbright)
        if not self.moving:
            tr.shape_hist.append((b.aspect, b.taper))
        # Kenarda kesik leke ya da hareketli kamera: olcum yaniltici, kaydetme
        if not b.border and not self.moving:
            tr.hist.append((t, b.soft_area, b.y_spread, gmean, self.segment))
        # Eski olcumleri at: toplam sabit-izleme suresi pencereyi asinca en eskiler gider
        while tr.hist and (t - tr.hist[0][0] > self.MAX_HISTORY):
            tr.hist.popleft()
        while len(tr.hist) > 3 and tr.still_time() > self.cfg.window:
            tr.hist.popleft()

    # -- karar --------------------------------------------------------------
    @staticmethod
    def _source_rank(tr):
        """Isik KAYNAGI olma puani: doygun (en parlak) cekirdegin buyuklugu.

        Gercek NoIR goruntulerinde cakmak alevi en buyuk doygun beyaz toptur; aydinlattigi kol,
        parmak ve lensin icindeki yansimasi (ghost) ondan belirgin sekilde daha sonuktur.
        """
        return float(tr.blob.ncore)

    def _ghost_of(self, tr, o):
        """tr, o kaynaginin lens yansimasi (ghost) mi?

        Lens yansimalari kaynakla goruntunun optik merkezine gore simetrik dogru uzerinde, kaynagin
        karsi tarafinda ya da merkezle kaynak arasinda cikar (Dai vd., CVPR 2023). Cok daha sonuktur.
        """
        if o.blob.ncore < 3 * max(1, tr.blob.ncore):
            return False
        w, h = self.frame_size
        cx, cy = w / 2.0, h / 2.0
        sx = (o.blob.box[0] + o.blob.box[2]) / 2.0 - cx
        sy = (o.blob.box[1] + o.blob.box[3]) / 2.0 - cy
        gx = (tr.blob.box[0] + tr.blob.box[2]) / 2.0 - cx
        gy = (tr.blob.box[1] + tr.blob.box[3]) / 2.0 - cy
        rs = (sx * sx + sy * sy) ** 0.5
        if rs < 0.05 * w:
            return False                    # kaynak tam merkezde: yon belirsiz
        # ghost'un kaynak dogrultusundaki izdusumu: kaynagin tersi yonde (<0) ya da merkeze yakin
        along = (gx * sx + gy * sy) / rs
        perp = abs(gx * sy - gy * sx) / rs
        return along <= 0.5 * rs and perp <= 0.12 * w

    def _synced(self, a, b):
        """Iki lekenin parlak alani AYNI ANDA mi oynuyor? (Pearson, ikinci farklar uzerinde)

        Bir yuzey alevle aydinlaniyorsa ya da alevin yansimasiysa parlakligi alevin titremesini
        birebir takip eder (fiziksel olarak ayni isik). Bagimsiz iki alev ya da lamba ile alev
        birbirini takip etmez.
        """
        ha = {round(r[0], 3): r[1] for r in a.hist}
        hb = {round(r[0], 3): r[1] for r in b.hist}
        common = sorted(set(ha) & set(hb))
        if len(common) < 15:
            return False
        xa = np.array([ha[k] for k in common])
        xb = np.array([hb[k] for k in common])
        da = xa[1:-1] - 0.5 * (xa[:-2] + xa[2:])
        db = xb[1:-1] - 0.5 * (xb[:-2] + xb[2:])
        if da.std() < 1e-9 or db.std() < 1e-9:
            return False
        return float(np.corrcoef(da, db)[0, 1]) >= self.cfg.sync_corr

    def _adjacent(self, a, b):
        ax1, ay1, ax2, ay2 = a.blob.box
        bx1, by1, bx2, by2 = b.blob.box
        gap_x = max(0, max(ax1, bx1) - min(ax2, bx2))
        gap_y = max(0, max(ay1, by1) - min(ay2, by2))
        size = max(ax2 - ax1, ay2 - ay1, bx2 - bx1, by2 - by1)
        return gap_x <= size and gap_y <= size

    def _suppress_lit(self, t):
        """Alevin aydinlattigi yuzeyleri ve yansimalarini 'isik' yap; her grupta tek kaynak kalsin.

        ALEV denen lekeler 'kaynak olma' puanina gore buyukten kucuge siralanir. Her leke,
        kendinden once kabul edilmis bir kaynakla (a) bitisikse (ayni alevin parcasi ya da
        alevin hemen yanindaki parmak) veya (b) uzakliktan bagimsiz AYNI ANDA titriyorsa
        (alevin aydinlattigi duvar, el, cam yansimasi) aydinlanan yuzey sayilir. Sira sabit
        oldugu icin en guclu kaynak her zaman ALEV olarak kalir.
        """
        fires = [tr for tr in self.tracks if tr.state == "fire" and tr.blob.ncore > 0]
        fires.sort(key=self._source_rank, reverse=True)
        kept = []
        for tr in fires:
            src = None
            for o in kept:
                if (o.id == tr.lit_by and t - tr.lit_t < 2.0) or self._adjacent(tr, o) \
                        or self._synced(tr, o) or self._ghost_of(tr, o):
                    src = o
                    break
            if src is None:
                kept.append(tr)
            else:
                tr.state, tr.reason, tr.low_since = "light", "alevin aydinlattigi yuzey", None
                tr.lit_by, tr.lit_t = src.id, t

    def _judge(self, tr, t):
        cfg = self.cfg
        if tr.blob.too_wide:
            tr.state, tr.score, tr.reason = "light", 0.0, "yatay isik (serit/floresan)"
            return
        if tr.blob.area > cfg.max_flame_area:
            # Cakmak/mum alevi robotun durdugu 20 cm'de bile karenin birkac yuzdesini kaplar.
            # Cok buyuk parlak alan: gunes vuran duvar/zemin, pencere, aydinlanan yuzey.
            tr.state, tr.score, tr.reason = "light", 0.0, "cok buyuk parlak alan (aydinlanan yuzey)"
            return
        if tr.state != "fire" and tr.streak_frames > 0.3 * tr.frames:
            # karelerin %30'undan fazlasinda ince/dagnik gorunen leke yansimadir (karar yapiskan)
            tr.state, tr.score, tr.reason = "light", 0.0, "ince parlama / yansima"
            return

        h = np.array(tr.hist, dtype=np.float64) if tr.hist else np.zeros((0, 5))
        segs = h[:, 4] if len(h) else np.zeros(0)
        n_trip = int(((segs[:-2] == segs[1:-1]) & (segs[1:-1] == segs[2:])).sum()) if len(h) >= 3 else 0
        if n_trip < self.MIN_TRIPLETS:
            if tr.state != "fire":
                if tr.blob.border and tr.age >= cfg.min_age:
                    # kare kenarinda kesik leke (or. tavan lambasi): sekli olculemez, alev sayilmaz.
                    # Gercek bir alev kenardaysa robot donunce ortaya gelir ve olculur.
                    tr.state, tr.reason = "light", "kenarda, tam gorunmuyor"
                else:
                    tr.state, tr.reason = "check", "inceleniyor"
            return

        area, spread, glob_b, times = h[:, 1], h[:, 2], h[:, 3], h[:, 0]
        # Bozuk olcumleri at: alani lekenin medyanindan %60'tan fazla sapan kareler (iki lekenin
        # bir an birlesmesi/ayrilmasi gibi). Atilan karenin iki yani ayni uclude birlesmesin
        # diye orada bolum de bolunur.
        med = float(np.median(area))
        keep = np.abs(area - med) <= 0.6 * med
        if not keep.all():
            segs = (segs * 1000 + np.cumsum(~keep))[keep]
            area, spread, glob_b, times = area[keep], spread[keep], glob_b[keep], times[keep]
        trim = cfg.exposure > 0
        ja, da = segment_jitter(area, segs, trim)
        js, _ = segment_jitter(spread, segs, trim)
        # Geometrik ortalama: alevin hem parlak alani hem de BOYU/SEKLI oynar. Yansima ve
        # lambalarda bakis acisi ya da sebeke yuzunden sadece parlaklik (alan) degisir, sekil
        # (dikey yayilim) sabit kalir -> skor dusuk kalir.
        score = float(np.sqrt(ja * js))

        # Sebeke titremesi: odadaki tum isik birlikte oynuyorsa lekenin oynamasi da ondandir.
        jg, dg = segment_jitter(glob_b, segs, trim)
        mains = False
        if jg > 0.004 and len(da) > 2 and da.std() > 0 and dg.std() > 0:
            # Sebeke titremesinde tum oda lekeyle AYNI ORANDA oynar. Alev ise cevresini aydinlatip
            # odanin ortalama parlakligini da oynatir ama cok daha az: bu durumda alev cezalanmasin.
            mains = float(np.corrcoef(da, dg)[0, 1]) > 0.5 and jg >= 0.3 * ja
        if mains:
            score = 0.0

        # Frekans: alev titremesi ~10 Hz civarindadir (Chamberlin & Rose 1965; Toreyin vd. 2006).
        # Gunes lekesinin bulut/yaprakla yavasca degismesi, robotun yaklasmasi gibi yavas
        # degisimlerde enerji 3 Hz'in altinda toplanir: bu durumda esik yukseltilir.
        tr.hf = self._hf_ratio(area, segs, times)
        tr.score = score
        tr.max_score = max(tr.max_score, score)
        tr.scores.append(score)

        # Hale rengi: NoIR kamerada alevin halesi MOR, lambalarinki notr BEYAZ (gercek olcum).
        base_on = self.on_eff
        on = base_on * (cfg.yolo_boost if tr.yolo_support() else 1.0)
        min_age = cfg.min_age
        tr.color = "?"
        vm = float(np.median(tr.violet)) if len(tr.violet) >= 4 else None
        if cfg.exposure > 0:
            # Sabit pozlamada beyaz dengesi hala otomatik: hale rengi ortama gore kayar (mor
            # gorunmeyebilir). Renk ipucu kullanilmaz; karar titreme + sekil + parlakliktan.
            vm = None
            on *= cfg.lock_flicker_mult
        if vm is not None:
            if vm >= cfg.violet_ratio:
                tr.color = "mor"
            elif vm <= cfg.neutral_ratio:
                tr.color = "notr"
                on *= 1.8
                # Gercek NoIR olcumu: lambalarin halesi 0.00-0.02, alevlerinki en az 0.15.
                # Notr beyaz haleli leke ancak cok guclu titrer VE alev seklindeyse alev olabilir
                # (or. hale olculemeyen, parlak bir yuzeyin onundeki alev). Lambalar titremez.
                strong = (score >= 2.0 * base_on and len(tr.shape_hist) >= 5
                          and float(np.median(np.array(tr.shape_hist)[:, 0])) >= 1.3
                          and float(np.median(np.array(tr.shape_hist)[:, 1])) <= 0.85)
                if tr.state != "fire" and not strong:
                    tr.state, tr.reason = "light", "notr beyaz isik (mor hale yok)"
                    return
        tr.vm = vm

        # Sekil ipucu: dik ve yukari sivrilen leke alev gibi -> daha kolay/hizli;
        # eni sabit dik cubuk (sise/kutu yansimasi) ya da yuvarlak nokta (lamba, LED) -> daha zor.
        tr.shape = "?"
        if len(tr.shape_hist) >= 5:
            sh = np.array(tr.shape_hist)
            asp, tap = float(np.median(sh[:, 0])), float(np.median(sh[:, 1]))
            if asp >= 1.3 and tap <= 0.8:
                tr.shape = "alev"
                on *= 0.75
                min_age *= 0.75
            elif asp >= 1.3 and tap >= 0.9:
                tr.shape = "cubuk"
                on *= 1.5
            elif asp < 1.15:
                tr.shape = "nokta"
                if tr.color != "mor":       # NoIR'da alev de yuvarlak bir top gibi gorunur
                    on *= 1.3
        if tr.hf is not None and tr.hf < cfg.min_hf:
            on *= 1.6
        # Ipuclari birbirini katlayarak tek basina karar vermesin: toplam etki 0.5x - 1.8x
        on = min(max(on, 0.5 * base_on), 1.8 * base_on)
        min_age = max(min_age, 0.35)
        if tr.color == "mor":
            # Mor hale en guclu ipucu: lambalarda hic gorulmedi. Doygun alev topunun titremesi
            # zor gorunur, bu yuzden cok az titreme ve kisa sure yeter.
            on = max(0.4 * base_on, 0.010)
            x1, y1, x2, y2 = tr.blob.box
            dense = tr.blob.ncore >= 0.25 * max(1, (x2 - x1) * (y2 - y1))
            if tr.blob.area > cfg.violet_max_area and not dense:
                # Buyuk mor alan (NoIR'da gunes/halojen vuran yuzey de mor gorunur): mor hale
                # indirimi yok, normal titreme esigi gecerli.
                on = base_on
                min_age = cfg.min_age       # kucuk alev once dogrulansin, sonra senkron kontrolu
            if tr.hf is not None and tr.hf < cfg.min_hf:
                on *= 1.6                   # mor ama yavas degisen: gunes lekesi olabilir
            min_age = 0.3
        elif self._in_cluster(tr):
            # Yilbasi agaci / dekor isiklari: birbirine yakin cok sayida titreyen kucuk isik.
            # Alev tek basinadir.
            if tr.state != "fire":
                tr.state, tr.reason = "light", "dekor isiklari (grup halinde yanip sonuyor)"
            return

        if tr.state == "fire":
            if tr.color == "mor" and vm is not None and vm >= 0.5 * cfg.violet_ratio:
                # mor hale suruyorsa alev suruyor; ama hic titremiyorsa (mor bir nesne olabilir)
                # 2 sn sonra birak
                if score < 0.4 * on:
                    tr.low_since = tr.low_since or t
                    if t - tr.low_since >= 2.0 * self._hold():
                        tr.state, tr.reason, tr.low_since = "light", "titreme durdu", None
                else:
                    tr.low_since = None
                return
            if score < cfg.flicker_off:
                tr.low_since = tr.low_since or t
                if t - tr.low_since >= self._hold():
                    tr.state, tr.reason, tr.low_since = "light", "titreme durdu", None
            else:
                tr.low_since = None
            return
        if tr.vetoed:
            # Itiraz edilen leke ancak itiraz anindakinin 2 katindan fazla titrerse alev olabilir
            # (ayni yerde gercek bir alev yakilirsa yine yakalanir).
            on = max(on, 2.0 * tr.veto_score)
        if tr.still_time() >= min_age and score >= on and self._near_veto(tr, t):
            on *= 1.6                       # kullanicinin itiraz ettigi yerde daha temkinli ol
        # Titreme olmadan sadece mor hale ile karar: hale guclu VE parlak olmali (alev paritisi).
        # Parlak bir noktanin yanindaki mor bir nesne (logo, kiyafet) soluk kalir.
        # NoIR kamerada gunes ve halojen isigi da kizilotesi icerdigi icin MOR gorunur: gunes
        # vuran yuzey de mor haleli olabilir. Bu yuzden titremesiz karar sadece kucuk (cakmak
        # boyutunda) bir leke icin ve en az biraz titreme varken verilir.
        strong_violet = (tr.color == "mor" and tr.vm is not None and tr.vm >= 0.30
                         and tr.age >= 0.5 and len(tr.violet) >= 8
                         and float(np.median(tr.vbright)) >= 150
                         and (tr.blob.area <= cfg.violet_max_area
                              or tr.blob.ncore >= 0.25 * max(1, (tr.blob.box[2] - tr.blob.box[0])
                                                              * (tr.blob.box[3] - tr.blob.box[1])))
                         and score >= 0.5 * max(0.4 * base_on, 0.010))
        if (tr.still_time() >= min_age and score >= on) or (strong_violet and not tr.vetoed):
            tr.state, tr.low_since = "fire", None
            tr.reason = ("titriyor" + (" + mor hale" if tr.color == "mor" else "")
                         + (" + alev sekli" if tr.shape == "alev" else "")
                         + (" + YOLO" if tr.yolo_support() else ""))
        elif tr.vetoed:
            tr.state, tr.reason = "light", "kullanici: alev degil"
        elif tr.color == "mor":
            tr.state, tr.reason = "check", "mor hale, titreme bekleniyor"
        elif score < cfg.flicker_off or (tr.color == "notr" and score < on * 0.5):
            tr.state = "light"
            tr.reason = ("sebeke titremesi" if mains else
                         "notr beyaz isik (LED)" if tr.color == "notr" else "sabit isik")
        else:
            tr.state, tr.reason = "check", "inceleniyor"

    def _hf_ratio(self, values, segs, times):
        """Parlak alanin degisim gucunun 3 Hz ustundeki payi (en uzun kesintisiz bolumde)."""
        if len(values) < 24:
            return None
        best, start = (0, 0), 0
        for i in range(1, len(segs) + 1):
            if i == len(segs) or segs[i] != segs[start]:
                if i - start > best[1] - best[0]:
                    best = (start, i)
                start = i
        x = np.asarray(values[best[0]:best[1]], dtype=np.float64)
        tt = np.asarray(times[best[0]:best[1]], dtype=np.float64)
        if len(x) < 24:
            return None
        fs = 1.0 / max(1e-3, float(np.median(np.diff(tt))))
        if fs < 12.0:
            return None                 # 6 Hz'in ustu gorulemiyor: frekans karari verme
        x = x - x.mean()
        p = np.abs(np.fft.rfft(x * np.hanning(len(x)))) ** 2
        f = np.fft.rfftfreq(len(x), 1.0 / fs)
        tot = float(p[f >= 0.7].sum())
        return float(p[f >= 3.0].sum()) / tot if tot > 1e-12 else None

    # -- YOLO destegi ---------------------------------------------------------
    def add_yolo(self, fire_boxes):
        """Yeni bir YOLO sonucu geldiginde her takip icin destek var mi yaz."""
        for tr in self.tracks:
            hit = any(c >= self.cfg.yolo_conf and boxes_touch(tr.blob.box, b)
                      for b, c in fire_boxes)
            tr.yolo.append(hit)

    # -- ortam kalibrasyonu ----------------------------------------------------
    def _learn(self, tr, t):
        """Sabit isik oldugu anlasilan lekelerden ortamin 'gurultu' seviyesini ogren."""
        if tr.state != "light" or tr.age < 1.5 or t - tr.last_learn < 0.5:
            return
        # Sadece kendiliginden "sabit isik" olarak taninanlardan ogren. Kullanicinin isaretledigi
        # lekeler zaten user_floor ile hesaba katiliyor; onlari gurultuye eklemek esigi sisirir.
        if tr.vetoed or tr.reason not in ("sabit isik", "notr beyaz isik (LED)"):
            return
        tr.last_learn = t
        self.light_scores.append(tr.score)
        if len(tr.warm) >= 5:
            self.light_warm.append(float(np.median(tr.warm)))

    def _calibrate(self):
        """Ogrenilenlere gore esikleri ayarla (sadece yukari; alev esigi asiri yukselmez)."""
        cfg = self.cfg
        if len(self.light_scores) >= 30:
            self.noise = float(np.percentile(self.light_scores, 90))
            self.on_eff = float(min(0.08, max(cfg.flicker_on, 2.5 * self.noise)))
        else:
            self.noise, self.on_eff = None, cfg.flicker_on
        self.on_eff = max(self.on_eff, self.user_floor)
        if len(self.light_warm) >= 10:
            self.lamp_rg = float(np.median(self.light_warm))
            self.warm_thr = max(cfg.warm_ratio, self.lamp_rg + 0.15)
            self.cold_thr = max(cfg.cold_ratio, self.lamp_rg + 0.05)
        else:
            self.lamp_rg, self.warm_thr, self.cold_thr = None, cfg.warm_ratio, cfg.cold_ratio

    def mark_false_alarm(self, t):
        """Kullanici 'bu alev degil' dedi: su anki alevleri isik yap ve esigi buna gore yukselt."""
        n = 0
        for tr in self.tracks:
            if tr.state != "fire":
                continue
            n += 1
            tr.vetoed = True
            tr.veto_score = float(np.median(tr.scores)) if tr.scores else tr.score
            tr.state, tr.reason = "light", "kullanici: alev degil"
            # Esik, bu lekenin skorunun biraz ustune cikar (en fazla 0.06): ayni tip isik bir
            # daha alev sayilmaz, ama ondan belirgin sekilde guclu titreyen gercek alev hala gecer.
            sc = float(np.median(tr.scores)) if tr.scores else tr.score
            self.user_floor = min(0.06, max(self.user_floor, 1.15 * sc))
            if len(tr.warm) >= 5:
                self.light_warm.extend([float(np.median(tr.warm))] * 5)
            self.vetoes.append((tr.blob.box, t))
        self._calibrate()
        log(f"[kullanici] yanlis alarm isaretlendi ({n} leke). Yeni titreme esigi: {self.on_eff:.3f}")
        return n

    def _in_cluster(self, tr):
        """Bu lekenin ~150 piksel cevresinde 3+ baska kucuk isik var mi? (dekor isiklari)"""
        x1, y1, x2, y2 = tr.blob.box
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        n = 0
        for o in self.tracks:
            if o is tr or o.blob.area > 0.004:
                continue
            ox1, oy1, ox2, oy2 = o.blob.box
            if abs((ox1 + ox2) / 2 - cx) < 150 and abs((oy1 + oy2) / 2 - cy) < 150:
                n += 1
        return n >= 3 and tr.blob.area <= 0.004

    def _near_veto(self, tr, t):
        """Kullanicinin 'alev degil' dedigi yerde (son 60 sn, kamera sabitse) yeni takip."""
        return any(t - vt < 60 and iou(tr.blob.box, vb) > 0.3 for vb, vt in self.vetoes)

    def best_fire(self):
        t = self.prev_t if self.prev_t is not None else 0.0
        if self.fire_run_since is None or t - self.fire_run_since < self.cfg.confirm_time:
            return None
        fires = [tr for tr in self.tracks if tr.state == "fire"]
        if not fires:
            return None
        # Once mor haleli (gercek alev), sonra buyuk olan; alevin aydinlattigi el/parmak degil
        return max(fires, key=lambda tr: (tr.color == "mor", self._source_rank(tr)))

    def report(self):
        rows = [tr for tr in self.finished + self.tracks if tr.age >= 1.0]
        log(f"[rapor] {len(rows)} leke (1 sn'den uzun izlenen)")
        for tr in sorted(rows, key=lambda r: r.first):
            med = float(np.median(tr.scores)) if tr.scores else 0.0
            wm = f"{float(np.median(tr.violet)):.2f}" if tr.violet else " -  "
            x1, y1, x2, y2 = tr.blob.box
            log(f"[rapor] #{tr.id:<3d} sure={tr.age:5.1f}s  kutu=({x1},{y1})-({x2},{y2})  "
                f"titreme medyan={med:.3f} en_yuksek={tr.max_score:.3f}  hale_mor={wm}  "
                f"yansima_kare={tr.streak_frames}/{tr.frames}  son durum={tr.state}  ({tr.reason})")


class SmokeFilter:
    """YOLO'nun duman ciktisini temizler.

    Bu model isik halelerini duman saniyor. Duman ancak (1) yeterince yuksek guvenle,
    (2) arka arkaya birkac YOLO sonucunda ve (3) hicbir parlak lekeye degmeden gorulurse
    gosterilir.
    """

    def __init__(self, cfg):
        self.cfg = cfg
        self.streak = 0
        self.boxes = []

    def add(self, smoke_boxes, blobs):
        good = [(b, c) for b, c in smoke_boxes
                if c >= self.cfg.smoke_conf
                and not any(boxes_touch(bl.box, b) for bl in blobs)]
        self.streak = self.streak + 1 if good else 0
        self.boxes = good if self.streak >= self.cfg.smoke_streak else []

    @property
    def active(self):
        return bool(self.boxes)

    @property
    def conf(self):
        return max((c for _, c in self.boxes), default=None)


# ---------------------------------------------------------------------------
# YOLO: ana donguyu bekletmeden arka planda calisir
# ---------------------------------------------------------------------------
class YoloWorker:
    def __init__(self, model_arg, imgsz, sync=False):
        self.model_arg, self.imgsz = model_arg, imgsz
        self.lock = threading.Lock()
        self.new_frame = threading.Event()
        self.ready = threading.Event()
        self.stop_event = threading.Event()
        self.frame = None
        self.fire, self.smoke = [], []          # [(xyxy, guven), ...]
        self.seq = 0                            # her yeni sonucta artar
        self.fps = 0.0
        self.state = "yukleniyor"
        self.model = None
        self.fire_ids, self.smoke_ids = [FIRE_CLASS], []
        if sync:
            self._load()
        else:
            threading.Thread(target=self._run, daemon=True).start()

    def _load(self):
        try:
            from ultralytics import YOLO
            path = resolve_model(self.model_arg)
            log(f"[yolo] yukleniyor: {path}")
            self.model = YOLO(path, task="detect")
        except Exception as e:
            self.state = "hata"
            log(f"[yolo] model yuklenemedi ({e}); YOLO destegi olmadan devam")
            self.ready.set()
            return False
        names = {int(k): str(v).lower() for k, v in self.model.names.items()}
        self.fire_ids = [k for k, v in names.items() if v == "fire"] or [FIRE_CLASS]
        self.smoke_ids = [k for k, v in names.items() if v == "smoke"]
        log(f"[yolo] hazir. siniflar: {self.model.names}")
        self.state = "calisiyor"
        self.ready.set()
        return True

    def submit(self, frame):
        with self.lock:
            self.frame = frame
        self.new_frame.set()

    def result(self):
        with self.lock:
            return self.seq, list(self.fire), list(self.smoke)

    def infer(self, frame):
        t0 = time.time()
        r = self.model.predict(frame, imgsz=self.imgsz, conf=0.25,
                               classes=self.fire_ids + self.smoke_ids, verbose=False)[0]
        fire, smoke = [], []
        if r.boxes is not None:
            for xyxy, c, cls in zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist(),
                                    r.boxes.cls.tolist()):
                box = tuple(int(v) for v in xyxy)
                (fire if int(cls) in self.fire_ids else smoke).append((box, float(c)))
        dt = max(1e-3, time.time() - t0)
        with self.lock:
            self.fire, self.smoke = fire, smoke
            self.seq += 1
            self.fps = 1.0 / dt if self.fps == 0 else 0.7 * self.fps + 0.3 / dt

    def _run(self):
        # YOLO dusuk oncelikle calissin: islemci sikisinca ana dongu (takip + titreme) once gelsin.
        try:
            os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 10)
        except Exception:
            pass
        if not self._load():
            return
        while not self.stop_event.is_set():
            if not self.new_frame.wait(0.5):
                continue
            self.new_frame.clear()
            with self.lock:
                frame, self.frame = self.frame, None
            if frame is None:
                continue
            try:
                self.infer(frame)
            except Exception as e:
                log(f"[yolo] hata: {e}")
                time.sleep(1)

    def close(self):
        self.stop_event.set()


def largest_fire(result, frame_w, frame_h):
    """[yolo modu] En buyuk Fire kutusunu (cx_orani, guven, alan_orani, xyxy) olarak dondurur."""
    best = None
    boxes = result.boxes
    if boxes is None or len(boxes) == 0:
        return None
    for xyxy, conf, cls in zip(boxes.xyxy.tolist(), boxes.conf.tolist(), boxes.cls.tolist()):
        if int(cls) != FIRE_CLASS:
            continue
        x1, y1, x2, y2 = xyxy
        area = max(0.0, x2 - x1) * max(0.0, y2 - y1) / float(frame_w * frame_h)
        if best is None or area > best[2]:
            cx = (x1 + x2) / 2.0 / frame_w
            best = (cx, conf, area, (int(x1), int(y1), int(x2), int(y2)))
    return best


# ---------------------------------------------------------------------------
# Web arayuzu: canli MJPEG goruntu + durum paneli (sadece Python standart kutuphanesi)
#   /               -> sayfa
#   /stream         -> MJPEG canli goruntu
#   /status         -> JSON durum
#   POST /record    -> ham goruntuyu ?sec=10 saniye kaydet
# ---------------------------------------------------------------------------
WEB_PAGE = """<!DOCTYPE html>
<html lang="tr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Yangin Robotu</title>
<style>
 *{box-sizing:border-box}
 body{margin:0;background:#101114;color:#eee;font-family:system-ui,sans-serif}
 #banner{padding:18px 20px;font-size:30px;font-weight:800;text-align:center;transition:background .2s}
 #banner small{display:block;font-size:14px;font-weight:500;opacity:.85;margin-top:4px}
 .b-fire{background:#d62f22;color:#fff} .b-none{background:#1d6b3a;color:#fff}
 .b-wait{background:#3a3d45;color:#fff} .b-off{background:#55301f;color:#fff}
 main{display:flex;flex-wrap:wrap;gap:16px;padding:16px;max-width:1300px;margin:auto}
 #cam{flex:1 1 620px} #cam img{width:100%;border-radius:10px;background:#000;display:block}
 #side{flex:0 1 330px;display:flex;flex-direction:column;gap:12px}
 .card{background:#1b1d22;border:1px solid #2c2f36;border-radius:10px;padding:14px}
 .label{font-size:12px;color:#9aa0aa;text-transform:uppercase;letter-spacing:.06em;margin-bottom:8px}
 .dirs{display:flex;gap:8px}
 .dirs div{flex:1;text-align:center;padding:16px 0;border-radius:8px;background:#2a2d34;font-weight:800;font-size:18px;color:#777}
 .dirs div.on{background:#d62f22;color:#fff}
 .row{display:flex;justify-content:space-between;padding:5px 0;font-size:14px;border-bottom:1px solid #262930}
 .row:last-child{border-bottom:0} .row b{font-weight:600}
 .ok{color:#6fd18a} .warn{color:#f0c14b} .bad{color:#ff6b5e}
 button{width:100%;padding:11px;border:0;border-radius:8px;background:#2f6fd6;color:#fff;font-weight:700;font-size:14px;cursor:pointer;margin-top:6px}
 button.sec{background:#3a3d45} button:disabled{background:#444;cursor:default}
 #details{display:none} .small{font-size:13px;color:#aab;line-height:1.6}
 .sw{display:inline-block;width:11px;height:11px;border-radius:2px;margin-right:5px;vertical-align:-1px}
</style></head><body>
<div id="banner" class="b-wait">Baglaniyor...<small></small></div>
<main>
 <div id="cam"><img src="/stream" alt="kamera"></div>
 <div id="side">
  <div class="card" id="facard" style="display:none">
   <button style="background:#8a3b12" onclick="fa()">Bu alev degil (yanlis alarm)</button>
   <div class="small" style="margin-top:6px">Basinca bu leke alev sayilmaz ve sistem esigini buna gore yukseltir.</div></div>
  <div class="card"><div class="label">Alev yonu</div>
   <div class="dirs"><div id="dL">SOL</div><div id="dC">ORTA</div><div id="dR">SAG</div></div></div>
  <div class="card"><div class="label">Sistem</div>
   <div class="row"><span>Arduino</span><b id="ard">-</b></div>
   <div class="row"><span>Hiz</span><b id="fps">-</b></div>
   <div class="row"><span>Duman (deneysel)</span><b id="smoke">-</b></div></div>
  <div class="card">
   <button id="dbg" class="sec" onclick="toggleDbg()">Detaylari goster</button>
   <div id="details">
    <div class="small" style="margin-top:10px">
     <span class="sw" style="background:#ff3030"></span>ALEV
     <span class="sw" style="background:#ccc;margin-left:8px"></span>inceleniyor
     <span class="sw" style="background:#7fa7d9;margin-left:8px"></span>isik (alev degil)<br>
     Kutulardaki ilk sayi titreme skoru, "mor" halenin mor orani (alevde 0.15+, lambada ~0).
    </div>
    <div class="row"><span>Durum aciklamasi</span><b id="reason">-</b></div>
    <div class="row"><span>En yuksek titreme / esik</span><b id="score">-</b></div>
    <div class="row"><span>Ortam kalibrasyonu</span><b id="calib">-</b></div>
    <div class="row"><span>Lekeler</span><b id="counts">-</b></div>
    <div class="row"><span>Guven / alev buyuklugu</span><b id="conf">-</b></div>
    <div class="row"><span>Pi -> Arduino</span><b id="msg">-</b></div>
    <div class="row"><span>Kamera</span><b id="mov">-</b></div>
    <div class="row"><span>YOLO</span><b id="yolo">-</b></div>
    <div class="label" style="margin-top:12px">Test kaydi (esik ayari icin)</div>
    <button id="rec" onclick="rec()">10 sn kaydet</button>
    <div id="recinfo" class="small"></div>
   </div>
  </div>
 </div>
</main>
<script>
let dbg=false;
async function toggleDbg(){ try{ const r=await fetch('/debug',{method:'POST'}); dbg=(await r.json()).debug; show(); }catch(e){} }
function show(){ document.getElementById('details').style.display=dbg?'block':'none';
 document.getElementById('dbg').textContent=dbg?'Detaylari gizle':'Detaylari goster'; }
async function fa(){ try{ await fetch('/false_alarm',{method:'POST'}); }catch(e){} }
async function rec(){ try{ await fetch('/record?sec=10',{method:'POST'}); }catch(e){} }
const D={L:'SOL',C:'ORTA',R:'SAG'};
async function tick(){
 const bn=document.getElementById('banner');
 try{
  const r=await fetch('/status',{cache:'no-store'}); const s=await r.json();
  if(s.debug!==dbg){dbg=s.debug;show();}
  if(s.state==='fire'){bn.className='b-fire';bn.innerHTML='ALEV VAR - '+(D[s.dir]||'')+'<small>Robot aleve yoneliyor</small>';}
  else if(s.state==='check'){bn.className='b-wait';bn.innerHTML='Inceleniyor...<small>Parlak bir kaynak goruldu, alev mi diye bakiliyor</small>';}
  else{bn.className='b-none';bn.innerHTML='Alev yok<small>'+(s.state==='light'?'Gorulen parlak kaynaklar alev degil (isik/yansima)':'Goruntude parlak kaynak yok')+'</small>';}
  ['L','C','R'].forEach(d=>document.getElementById('d'+d).className=(s.state==='fire'&&s.dir===d)?'on':'');
  document.getElementById('facard').style.display=s.state==='fire'?'block':'none';
  const c=s.calib; document.getElementById('calib').textContent=c?(c.noise==null?'ogreniliyor...':
    `lamba gurultusu ${c.noise} | lamba R/G ${c.lamp_rg??'-'} | alev R/G > ${c.warm_thr}`):'-';
  const a=document.getElementById('ard'); const ok=s.arduino&&!/YOK|yok/.test(s.arduino);
  a.textContent=ok?'Bagli':'Bagli degil'; a.className=ok?'ok':'warn';
  document.getElementById('fps').textContent=s.fps.toFixed(0)+' kare/sn';
  const sm=document.getElementById('smoke'); sm.textContent=s.smoke?'VAR '+(s.smoke_conf*100).toFixed(0)+'%':'Yok'; sm.className=s.smoke?'bad':'ok';
  document.getElementById('reason').textContent=s.reason||'-';
  document.getElementById('score').textContent=(s.score!=null?s.score.toFixed(3):'-')+' / '+s.flicker_on;
  document.getElementById('counts').textContent=`${s.n_fire} alev, ${s.n_check} inceleniyor, ${s.n_light} isik`;
  document.getElementById('conf').textContent=s.conf!=null?`${(s.conf*100).toFixed(0)}% / ${(s.area*100).toFixed(1)}%`:'-';
  document.getElementById('msg').textContent=s.msg;
  const mv=document.getElementById('mov'); mv.textContent=s.moving?'sarsinti':'normal'; mv.className=s.moving?'warn':'ok';
  const y=document.getElementById('yolo');
  y.textContent=s.yolo==='calisiyor'?((s.yolo_fps?s.yolo_fps.toFixed(1)+' FPS':'calisiyor')+(s.yolo_fire?', alev goruyor':'')):s.yolo;
  const b=document.getElementById('rec');
  if(s.rec_left>0){b.disabled=true;b.textContent='Kaydediliyor... '+Math.ceil(s.rec_left)+' sn';}
  else{b.disabled=false;b.textContent='10 sn kaydet';}
  document.getElementById('recinfo').textContent=s.last_record?('Son kayit: '+s.last_record):'';
 }catch(e){bn.className='b-off';bn.innerHTML='Pi ile baglanti yok<small>Pi acik mi, program calisiyor mu?</small>';}
}
setInterval(tick,300); tick();
</script></body></html>"""


class WebUI:
    def __init__(self, port):
        self.port = port
        self.cond = threading.Condition()
        self.jpeg = None
        self.vis = None
        self.frame_id = 0
        self.viewers = 0
        self.record_request = 0.0
        self.debug = False
        self.false_alarm = False
        self.args = None            # /config icin (main atar)
        self.raw = None             # son ham kare (/snapshot.jpg)
        self.status = {"state": "none", "reason": "", "dir": None, "conf": None, "area": None,
                       "score": None, "flicker_on": 0.0, "n_fire": 0, "n_check": 0, "n_light": 0,
                       "fps": 0.0, "msg": "Y", "arduino": "-", "yolo": "kapali", "yolo_fps": None,
                       "yolo_fire": False, "smoke": False, "smoke_conf": None,
                       "moving": False, "rec_left": 0, "last_record": ""}
        ui = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):          # her istegi loglama
                pass

            def _send(self, code, ctype, body):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_POST(self):
                u = urlparse(self.path)
                if u.path == "/config":
                    n = int(self.headers.get("Content-Length") or 0)
                    try:
                        vals = json.loads(self.rfile.read(n) or b"{}")
                    except ValueError:
                        vals = {}
                    if ui.args is None or vals.get("reset"):
                        if ui.args is not None:
                            try:
                                SETTINGS_FILE.unlink()
                            except FileNotFoundError:
                                pass
                        self._send(200, "application/json",
                                   b'{"ok":true,"note":"ayarlar.json silindi; varsayilanlar icin servisi yeniden baslatin"}')
                        return
                    changed = apply_settings(ui.args, vals, "web arayuzunden")
                    save_settings(ui.args)
                    self._send(200, "application/json", json.dumps({"changed": changed}).encode())
                    return
                if u.path == "/false_alarm":
                    with ui.cond:
                        ui.false_alarm = True
                    self._send(200, "application/json", b'{"ok":true}')
                    return
                if u.path == "/debug":
                    ui.debug = not ui.debug
                    self._send(200, "application/json", json.dumps({"debug": ui.debug}).encode())
                    return
                if u.path == "/record":
                    try:
                        sec = float(parse_qs(u.query).get("sec", ["10"])[0])
                    except ValueError:
                        sec = 10.0
                    with ui.cond:
                        ui.record_request = max(1.0, min(60.0, sec))
                    self._send(200, "application/json", b'{"ok":true}')
                else:
                    self.send_error(404)

            def do_GET(self):
                if self.path.startswith("/snapshot.jpg"):
                    raw = ui.raw
                    if raw is None:
                        self.send_error(503)
                        return
                    ok, buf = cv2.imencode(".jpg", raw, [cv2.IMWRITE_JPEG_QUALITY, 95])
                    self._send(200, "image/jpeg", buf.tobytes())
                    return
                if self.path.startswith("/config"):
                    cfg = {k: getattr(ui.args, k) for k in TUNABLE} if ui.args else {}
                    self._send(200, "application/json", json.dumps(cfg, indent=1).encode())
                    return
                if self.path in ("/", "/index.html"):
                    self._send(200, "text/html; charset=utf-8", WEB_PAGE.encode("utf-8"))
                elif self.path.startswith("/status"):
                    with ui.cond:
                        body = json.dumps(dict(ui.status, debug=ui.debug)).encode("utf-8")
                    self._send(200, "application/json", body)
                elif self.path.startswith("/stream"):
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    with ui.cond:
                        ui.viewers += 1
                    last = -1
                    try:
                        while True:
                            with ui.cond:
                                ui.cond.wait_for(lambda: ui.frame_id != last, timeout=2.0)
                                last = ui.frame_id
                            jpg = ui._jpeg()
                            if jpg is None:
                                continue
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                             b"Content-Length: " + str(len(jpg)).encode() +
                                             b"\r\n\r\n" + jpg + b"\r\n")
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                    finally:
                        with ui.cond:
                            ui.viewers -= 1
                else:
                    self.send_error(404)

        self.server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        log(f"[web] arayuz acik: http://<pi-adresi>:{port}")

    def has_viewers(self):
        return self.viewers > 0

    def take_false_alarm(self):
        with self.cond:
            fa, self.false_alarm = self.false_alarm, False
        return fa

    def take_record_request(self):
        with self.cond:
            sec, self.record_request = self.record_request, 0.0
        return sec

    def update(self, vis=None, **status):
        # JPEG'e cevirme isi ana donguyu bekletmesin: kareyi birak, web is parcacigi kodlasin
        with self.cond:
            self.status.update(status)
            if vis is not None:
                self.vis = vis
                self.jpeg = None
                self.frame_id += 1
            self.cond.notify_all()

    def _jpeg(self):
        """Son karenin JPEG'i (ilk isteyen kodlar, sonrakiler ayni sonucu kullanir)."""
        with self.cond:
            if self.jpeg is not None or self.vis is None:
                return self.jpeg
            vis, fid = self.vis, self.frame_id
        ok, buf = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 70])   # kilit disinda
        jpg = buf.tobytes() if ok else None
        with self.cond:
            if self.frame_id == fid:
                self.jpeg = jpg
        return jpg

    def close(self):
        try:
            self.server.shutdown()
        except Exception:
            pass


class Recorder:
    """Ham kareleri (cizimsiz) video dosyasina yazar; esik ayari icin tekrar oynatilabilir."""

    def __init__(self):
        self.writer = None
        self.until = 0.0
        self.path = ""

    def start(self, sec, fps, size):
        RECORD_DIR.mkdir(parents=True, exist_ok=True)
        self.path = str(RECORD_DIR / time.strftime("kayit_%Y%m%d_%H%M%S.avi"))
        self.writer = cv2.VideoWriter(self.path, cv2.VideoWriter_fourcc(*"MJPG"),
                                      max(5.0, min(30.0, fps)), size)
        self.until = time.time() + sec
        log(f"[kayit] basladi ({sec:.0f} sn, ~{fps:.0f} FPS): {self.path}")

    def write(self, frame):
        if self.writer is None:
            return
        self.writer.write(frame)
        if time.time() >= self.until:
            self.writer.release()
            self.writer = None
            log(f"[kayit] bitti: {self.path}")

    @property
    def left(self):
        return max(0.0, self.until - time.time()) if self.writer is not None else 0.0

    def close(self):
        if self.writer is not None:
            self.writer.release()
            self.writer = None


# ---------------------------------------------------------------------------
# Goruntu uzerine cizim
# ---------------------------------------------------------------------------
STATE_STYLE = {"fire": ((48, 48, 255), 2, "ALEV"),
               "check": ((204, 204, 204), 1, "?"),
               "light": ((217, 167, 127), 1, "isik")}


def draw_overlay(frame, tracks, msg, fps, left, right, mask=None,
                 yolo_fire=(), smoke=(), det_box=None, moving=False, debug=False, det=None):
    """debug=False: sade gorunum (sadece alev kutusu + ust serit). debug=True: her leke + degerler."""
    vis = frame.copy()
    h, w = vis.shape[:2]
    w1, w2 = int(left * w), int(right * w)
    if not debug:
        # Sade gorunum: SOL/ORTA/SAG sinirlari ince, sadece dogrulanmis alev ve duman ciziliyor
        cv2.line(vis, (w1, 0), (w1, h), (200, 200, 200), 1)
        cv2.line(vis, (w2, 0), (w2, h), (200, 200, 200), 1)
        for (x1, y1, x2, y2), c in smoke:
            cv2.rectangle(vis, (x1, y1), (x2, y2), (160, 160, 160), 2)
        for tr in tracks:
            if tr.state != "fire":
                continue
            x1, y1, x2, y2 = tr.blob.box
            m = 6
            cv2.rectangle(vis, (x1 - m, y1 - m), (x2 + m, y2 + m), (0, 0, 255), 3)
            cv2.putText(vis, "ALEV", (x1 - m, max(18, y1 - m - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        if det is not None:
            d = {"L": "SOL", "C": "ORTA", "R": "SAG"}[direction(det[0], left, right)]
            cv2.rectangle(vis, (0, 0), (w, 34), (0, 0, 200), -1)
            cv2.putText(vis, f"ALEV VAR - {d}", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (255, 255, 255), 2)
        return vis

    if mask is not None:
        # sag ust koseye parlaklik maskesini kucuk resim olarak koy
        th, tw = h // 4, w // 4
        vis[0:th, w - tw:w] = cv2.cvtColor(cv2.resize(mask, (tw, th)), cv2.COLOR_GRAY2BGR)
        cv2.rectangle(vis, (w - tw, 0), (w - 1, th), (255, 255, 255), 1)
    cv2.line(vis, (w1, 0), (w1, h), (255, 255, 0), 1)
    cv2.line(vis, (w2, 0), (w2, h), (255, 255, 0), 1)
    for (x1, y1, x2, y2), c in yolo_fire:
        cv2.rectangle(vis, (x1, y1), (x2, y2), (255, 64, 255), 1)
    for (x1, y1, x2, y2), c in smoke:
        cv2.rectangle(vis, (x1, y1), (x2, y2), (144, 144, 144), 2)
        cv2.putText(vis, f"duman {c:.2f}", (x1, max(14, y1 - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (170, 170, 170), 1)
    short = {"ince parlama / yansima": "yansima", "yatay isik (serit/floresan)": "yatay",
             "kenarda, tam gorunmuyor": "kenar", "notr beyaz isik (LED)": "LED"}
    for tr in tracks:
        color, thick, name = STATE_STYLE[tr.state]
        x1, y1, x2, y2 = tr.blob.box
        if det_box is not None and tr.blob.box == det_box:
            thick = 3
        cv2.rectangle(vis, (x1, y1), (x2, y2), color, thick)
        warm = f" mor {tr.vm:.2f}" if tr.vm is not None else ""
        shp = {"alev": " sekil:alev", "cubuk": " sekil:cubuk", "nokta": " sekil:nokta"}.get(tr.shape, "")
        label = f"{name} {tr.score:.3f}{warm}{shp}" + (" Y" if tr.yolo_support() else "")
        if tr.state == "light" and tr.reason in short:
            label += f" ({short[tr.reason]})"
        cv2.putText(vis, label, (x1, max(14, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1)
    cv2.putText(vis, f"{msg}   {fps:.1f} FPS", (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    if moving:
        cv2.putText(vis, "sarsinti - bu kare olcume katilmadi", (10, h - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)
    return vis


# ---------------------------------------------------------------------------
# Ana dongu
# ---------------------------------------------------------------------------
def main():
    args = parse_args()
    load_settings(args)

    running = True

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    # Arduino baglantisini modelden once kur: model yuklenirken de Arduino "Pi yok" modunda bekler
    link = ArduinoLink(args.port, args.baud, enabled=not args.no_serial)
    link.send("Y")

    cam = Camera(args.source, args.width, args.height,
                 args.exposure if args.detector != "yolo" else 0)
    cam.want_fps = args.camera_fps
    is_file = cam.is_file

    # --- algilayicilar
    model = None                    # sadece --detector yolo
    yolo = None                     # hibrit modda arka plan YOLO
    judge = FlameJudge(args) if args.detector != "yolo" else None
    motion_meter = MotionMeter(args) if judge is not None else None
    smoke = SmokeFilter(args)
    if args.detector == "yolo":
        from ultralytics import YOLO
        model_path = resolve_model(args.model)
        log(f"[model] yukleniyor: {model_path}")
        model = YOLO(model_path, task="detect")
    elif args.detector == "hybrid":
        # Video dosyasinda YOLO'yu senkron calistir: sonuclar her seferinde ayni ciksin
        yolo = YoloWorker(args.model, args.imgsz, sync=is_file)
    log(f"[algilama] mod={args.detector} | parlaklik esigi={args.bright_min} | "
        f"titreme esigi={args.flicker_on}/{args.flicker_off} | pencere={args.window}s")

    web = None
    if not args.no_web:
        try:
            web = WebUI(args.web_port)
        except Exception as e:
            log(f"[web] arayuz acilamadi ({e}), arayuzsuz devam")

    if not cam.open_with_retry(lambda: running):
        link.close()
        if web:
            web.close()
        return 0

    save_dir = Path(args.save_dir) if args.save_dir else None
    if save_dir:
        save_dir.mkdir(parents=True, exist_ok=True)

    recorder = Recorder()
    hits = misses = 0                   # [yolo modu]
    confirmed = False
    last_det = None
    fps_t, fps_n = time.time(), 0
    fps_now, prev_t = 0.0, time.time()
    last_save = 0.0
    bad_frames = 0
    frame_idx = 0
    yolo_seq = 0
    yolo_next_t = 0.0
    yfire, ysmoke = [], []

    try:
        while running:
            try:
                frame = cam.read()
            except Exception as e:
                log(f"[kamera] okuma hatasi: {e}")
                frame = None
            if frame is None:
                if is_file:                     # video bitti
                    break
                bad_frames += 1
                link.send("Y")
                if bad_frames >= 10:            # kamera dustu: kapat ve yeniden ac
                    cam.close()
                    cam.open_with_retry(lambda: running)
                    bad_frames = 0
                time.sleep(0.2)
                continue
            bad_frames = 0
            h, w = frame.shape[:2]
            # Zaman: canli kamerada gercek saat, video dosyasinda videonun kendi zamani
            t = frame_idx / cam.file_fps if is_file else time.time()
            frame_idx += 1

            mask = None
            det = None                          # (cx, guven, alan, kutu)
            reason = ""
            tracks = []
            if model is not None:
                # ---- eski yontem: sadece YOLO
                result = model.predict(frame, imgsz=args.imgsz, conf=args.conf,
                                       classes=[FIRE_CLASS], verbose=False)[0]
                d = largest_fire(result, w, h)
                if d is not None:
                    hits, misses, last_det = hits + 1, 0, d
                    confirmed = confirmed or hits >= args.confirm
                else:
                    misses, hits = misses + 1, 0
                    if misses >= args.lost:
                        confirmed, last_det = False, None
                det = last_det if confirmed else None
                state = "fire" if det else "none"
            else:
                # ---- parlak leke takibi + titreme analizi (+ YOLO destegi)
                blobs, mask, gmean = find_blobs(frame, args)
                if yolo is not None and yolo.state == "calisiyor":
                    if is_file:
                        if t >= yolo_next_t:        # video zamaninda saniyede ~2 YOLO
                            yolo.infer(frame)
                            yolo_next_t = t + 0.5
                    else:
                        if args.yolo_enabled >= 0.5:
                            yolo.submit(frame)
                    seq, yfire, ysmoke = yolo.result()
                    if seq != yolo_seq:             # yeni YOLO sonucu
                        yolo_seq = seq
                        judge.add_yolo(yfire)
                        smoke.add(ysmoke, blobs)
                judge.update(blobs, t, gmean, motion_meter.update(frame), (w, h))
                tracks = judge.tracks
                best = judge.best_fire()
                if best is not None:
                    b = best.blob
                    conf = 0.5 + 0.5 * min(1.0, best.score / (2 * args.flicker_on))
                    if best.yolo_support():
                        conf = min(1.0, conf + 0.1)
                    det = (b.cx, conf, b.area, b.box)
                    state, reason = "fire", best.reason
                elif any(tr.state == "check" and tr.score >= args.flicker_off for tr in tracks):
                    # sadece alev olma ihtimali olan (titreyen) bir leke varsa "inceleniyor" goster
                    state, reason = "check", "titreyen parlak leke inceleniyor"
                elif tracks:
                    state = "light"
                    reason = ", ".join(sorted({tr.reason for tr in tracks}))
                else:
                    state = "none"

            if det is not None:
                cx, conf, area, box = det
                x = max(-1.0, min(1.0, 2.0 * cx - 1.0))   # goruntu konumu 0..1 -> -1..+1
                msg = f"A,{x:.2f}"
            else:
                msg = "Y"
            link.send(msg)

            # ---- FPS
            fps_n += 1
            now = time.time()
            dt = now - prev_t
            prev_t = now
            if dt > 0:
                fps_now = 1.0 / dt if fps_now == 0 else 0.8 * fps_now + 0.2 / dt
            if now - fps_t >= 5.0:
                log(f"[durum] {fps_n / (now - fps_t):.1f} FPS | Pi->Arduino: {msg} | "
                    f"Arduino->Pi: {link.status()}")
                fps_t, fps_n = now, 0

            # ---- kayit (ham kare)
            if web is not None:
                web.args = args
                web.raw = frame
            if web is not None and judge is not None and web.take_false_alarm():
                judge.mark_false_alarm(t)
            if web is not None:
                sec = web.take_record_request()
                if sec > 0 and recorder.writer is None:
                    recorder.start(sec, fps_now or 15.0, (w, h))
            recorder.write(frame)

            # ---- cizim ve arayuz
            if cam.picam is not None and cam.fps != args.camera_fps:
                cam.set_fps(args.camera_fps)
            want_web = (web is not None and web.has_viewers()
                        and frame_idx % max(1, int(args.stream_every)) == 0)
            vis = None
            if args.show or want_web or (save_dir and det is not None):
                vis = draw_overlay(frame, tracks, msg, fps_now, args.left, args.right, mask,
                                   yfire, smoke.boxes, det[3] if det else None,
                                   moving=bool(judge and judge.moving),
                                   debug=args.show or bool(web and web.debug), det=det)
            if web is not None:
                top = max(tracks, key=lambda tr: tr.score, default=None)
                web.update(
                    vis if want_web else None,
                    state=state, reason=reason,
                    dir=direction(det[0], args.left, args.right) if det else None,
                    conf=round(float(det[1]), 3) if det else None,
                    area=round(float(det[2]), 4) if det else None,
                    score=round(top.score, 4) if top else None,
                    flicker_on=round(judge.on_eff, 3) if judge else args.flicker_on,
                    n_fire=sum(tr.state == "fire" for tr in tracks),
                    n_check=sum(tr.state == "check" for tr in tracks),
                    n_light=sum(tr.state == "light" for tr in tracks),
                    fps=round(fps_now, 2), msg=msg, arduino=link.status(),
                    moving=bool(judge and judge.moving),
                    tracks=[{"id": tr.id, "box": list(tr.blob.box), "state": tr.state,
                             "reason": tr.reason, "score": round(tr.score, 4),
                             "rg": round(float(np.median(tr.warm)), 2) if tr.warm else None,
                             "violet": round(tr.vm, 2) if tr.vm is not None else None,
                             "color": tr.color,
                             "shape": tr.shape, "aspect": round(tr.blob.aspect, 2),
                             "taper": round(tr.blob.taper, 2), "area": round(tr.blob.area, 5),
                             "soft_area": round(tr.blob.soft_area, 1),
                             "streak": f"{tr.streak_frames}/{tr.frames}",
                             "still_time": round(tr.still_time(), 2), "age": round(tr.age, 1)}
                            for tr in sorted(tracks, key=lambda r: -r.blob.area)[:15]],
                    calib=({"on": round(judge.on_eff, 3),
                            "noise": round(judge.noise, 4) if judge.noise is not None else None,
                            "lamp_rg": round(judge.lamp_rg, 2) if judge.lamp_rg is not None else None,
                            "warm_thr": round(judge.warm_thr, 2)} if judge else None),
                    yolo=(yolo.state if yolo else ("calisiyor" if model else "kapali")),
                    yolo_fps=round(yolo.fps, 2) if yolo else None,
                    yolo_fire=any(c >= args.yolo_conf for _, c in yfire),
                    smoke=smoke.active, smoke_conf=smoke.conf,
                    rec_left=round(recorder.left, 1),
                    last_record=os.path.basename(recorder.path) if recorder.path else "")
            if vis is not None:
                if save_dir and det is not None and now - last_save > 1.0:
                    cv2.imwrite(str(save_dir / f"alev_{int(now * 1000)}.jpg"), vis)
                    last_save = now
                if args.show:
                    cv2.imshow("alev", vis)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break
    finally:
        log("[cikis] kapatiliyor, Arduino'ya N gonderiliyor")
        link.close()
        cam.close()
        recorder.close()
        if web is not None:
            web.close()
        if yolo is not None:
            yolo.close()
        if args.show:
            cv2.destroyAllWindows()
        if args.report and judge is not None:
            judge.report()
    return 0


if __name__ == "__main__":
    sys.exit(main())
