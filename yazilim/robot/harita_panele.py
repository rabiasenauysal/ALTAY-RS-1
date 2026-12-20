# -*- coding: utf-8 -*-
"""
ALTAY RS-1  ROS HARİTASINI VE KAMERAYI WEB PANELE YOLLAR, Nav2'YE SANAL DUVARLI HARİTA VERİR

Görevleri:
  1. RTAB-Map haritasını (/rtabmap/map) alır; robotu, izi, Nav2 yolunu, isimli yerleri, sanal duvarları ve
     yasak alanları üstüne çizip saniyede bir web panele yollar. ZED görüntüsünü de panele aktarır.
  2. Sanal duvar ve yasak alanları haritaya "engel" olarak ekleyip /altay/map konusunda yayınlar.
     Nav2 ve keşif bu haritayı kullanır: cam önüne çizilen duvardan geçmez, yasak alana girmez.
  3. Robot kayıtlı haritada kendini buldu mu, takip eder (RTAB-Map'in döngü kapatma / yer bulma bilgisi)
     ve /tmp/altay_konum.json dosyasına yazar. Panel ve surucu_kol.py buna bakar.
     Robot kendini bulmadan duvar ve yerler haritaya uygulanmaz (koordinatlar o zamana kadar yanlış olur).

ÇALIŞTIRMA: altay_baslat.sh başlatır (kapanırsa yeniden açar).  Elle:  python3 harita_panele.py
"""
import array
import http.client
import json
import threading
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import CompressedImage
from geometry_msgs.msg import PoseWithCovarianceStamped
import tf2_ros

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import harita_yonetim as hy

try:
    from rtabmap_msgs.msg import Info as RtabInfo
except Exception:                       # paket yoksa yer bulma sadece localization_pose'dan anlaşılır
    RtabInfo = None

# ---------------- AYARLAR ----------------
PANEL = "http://localhost:8000"
ASIL_KONU = "/rtabmap/map"      # RTAB-Map'in haritası
YEDEK_KONULAR = ["/map", "/grid_map", "/rtabmap/grid_map"]   # asıl konu gelmiyorsa bunlar denenir
CIKIS_KONUSU = "/altay/map"     # sanal duvar + yasak alan eklenmiş harita (Nav2 ve keşif kullanır)
KAMERA_KONUSU = "/zed/zed_node/rgb/color/rect/image/compressed"
HARITA_CERCEVE = "map"
ROBOT_CERCEVE = "base_link"
HARITA_PX = 480                 # panelin beklediği harita resmi boyutu
HARITA_ARALIK = 1.0             # s, panele harita yollama aralığı
KAMERA_ARALIK = 0.12            # s, panele kamera karesi (saniyede ~8)
KAMERA_GENISLIK = 640
ROBOT_YARICAP = 0.25            # m, haritada robot çemberi (gövde 484 x 371 mm)
IZ_ARALIK = 0.10                # m, gezilen iz bu aralıkla kaydedilir
DOLU_ESIK = 65                  # OccupancyGrid: bu ve üstü engel
DUVAR_KALINLIK = 0.10           # m, sanal duvarın haritadaki kalınlığı
PLAN_KONUSU = "/plan"           # Nav2'nin bulduğu yol
ONIZLEME_ARALIK = 30.0          # s, harita listesindeki küçük resim bu aralıkla güncellenir
# ---- konum doğrulama (8 Aralık) ----
ONAY_PENCERE = 20.0             # s, "bulundu" için bu süre içinde iki tutarlı eşleşme gerekir
ONAY_MESAFE, ONAY_ACI = 0.30, math.radians(15)   # iki eşleşmenin düzeltmesi bu kadar yakın olmalı
SICRAMA_MESAFE, SICRAMA_ACI = 1.0, math.radians(30)   # bulunmuşken düzeltme bundan çok değişirse şüpheli
RED_MESAFE, RED_ACI, RED_SURE = 0.5, math.radians(20), 600.0   # "yanlış" işaretlenen konuma yakın eşleşmeler yok sayılır
SUPHE_SURE = 3.0                # s, robot bu kadar süre engelin ya da haritanın dışında görünürse konum şüpheli
# -----------------------------------------


class Gonderici:
    """Panele gönderimi ROS'tan ayırır (24 Kasım). Eskiden her kare ROS geri çağırmasının içinde ayrı bir HTTP
    bağlantısıyla yollanıyordu: panel bir an gecikince ROS döngüsü de bekliyor, kareler ve harita takılıyordu.
    Şimdi ROS sadece son kareyi bırakır; bu thread tek açık bağlantıdan en yenisini yollar, eskiler atlanır."""

    def __init__(self):
        self.kilit = threading.Condition()
        self.son = {}                 # yol -> (veri, tür)   her yol için sadece en yenisi
        self.loglar = []
        self.baglanti = None
        self.hata_zamani = 0.0
        threading.Thread(target=self._dongu, daemon=True).start()

    def koy(self, yol, veri, tur='image/jpeg'):
        with self.kilit:
            self.son[yol] = (veri, tur)
            self.kilit.notify()

    def log(self, m, s="bilgi"):
        with self.kilit:
            self.loglar.append(json.dumps({"m": m, "s": s}).encode())
            self.kilit.notify()

    def _yolla(self, yol, veri, tur):
        for deneme in (1, 2):                      # bağlantı kapanmışsa bir kez yeniden aç
            try:
                if self.baglanti is None:
                    self.baglanti = http.client.HTTPConnection("localhost", 8000, timeout=2.0)
                self.baglanti.request("POST", yol, body=veri, headers={"Content-Type": tur})
                self.baglanti.getresponse().read()
                return True
            except Exception:
                try:
                    self.baglanti.close()
                except Exception:
                    pass
                self.baglanti = None
        return False

    def _dongu(self):
        while True:
            with self.kilit:
                while not self.son and not self.loglar:
                    self.kilit.wait()
                isler = [('/api/log', v, 'application/json') for v in self.loglar] + \
                        [(y, v, t) for y, (v, t) in self.son.items()]
                self.son, self.loglar = {}, []
            for yol, veri, tur in isler:
                if yol == '/api/kare' and isinstance(veri, tuple):      # ham ZED karesi: burada küçült
                    veri = kare_hazirla(*veri)
                    if veri is None:
                        continue
                if not self._yolla(yol, veri, tur):
                    if time.time() - self.hata_zamani > 10:
                        print("Web panele ulaşılamadı (web_panel.py açık mı?)", flush=True)
                    self.hata_zamani = time.time()
                    time.sleep(1.0)
                    break


def kare_hazirla(veri, genislik):
    """ZED'in sıkıştırılmış karesi -> panele uygun JPEG (genişlik en fazla 640)"""
    kare = cv2.imdecode(np.frombuffer(veri, np.uint8), cv2.IMREAD_COLOR)
    if kare is None:
        return None
    h, w = kare.shape[:2]
    if w <= genislik:
        return veri                               # zaten küçük: yeniden sıkıştırmaya gerek yok
    kare = cv2.resize(kare, (genislik, int(h * genislik / w)), interpolation=cv2.INTER_AREA)
    return cv2.imencode('.jpg', kare, [cv2.IMWRITE_JPEG_QUALITY, 60])[1].tobytes()


GONDERICI = Gonderici()


def panel_log(m, s="bilgi"):
    GONDERICI.log(m, s)


def izgara(veri, H, W):
    """OccupancyGrid.data -> (H, W) int8 dizi (kopya)"""
    try:
        a = np.frombuffer(veri, dtype=np.int8)
    except TypeError:
        a = np.asarray(veri, dtype=np.int8)
    return a.reshape(H, W).copy()


def engelleri_ekle(info, g, duvar):
    """Haritaya önce silinen engel alanlarını (kayıtlı haritadaki hayalet engeller boş sayılır), sonra sanal duvar
    ve yasak alanları engel (100) olarak uygular. g: (H, W) int8 dizi (değiştirilir). Kayıtlı harita değişmez."""
    res = info.resolution
    ox, oy = info.origin.position.x, info.origin.position.y

    def h(x, y):
        return int(round((x - ox) / res)), int(round((y - oy) / res))   # (sütun, satır): satır y ile artar
    if duvar.get("silinen"):
        sil = np.zeros(g.shape, np.uint8)
        for x1, y1, x2, y2 in duvar["silinen"]:
            cv2.rectangle(sil, h(x1, y1), h(x2, y2), 1, -1)
        g[(sil > 0) & (g >= DOLU_ESIK)] = 0
    if not duvar["duvarlar"] and not duvar["yasaklar"] and not duvar.get("gecici"):
        return g
    maske = np.zeros(g.shape, np.uint8)
    kal = max(1, int(round(DUVAR_KALINLIK / res)))
    for x1, y1, x2, y2 in duvar["duvarlar"] + duvar.get("gecici", []):
        cv2.line(maske, h(x1, y1), h(x2, y2), 1, kal)
    for x1, y1, x2, y2 in duvar["yasaklar"]:
        cv2.rectangle(maske, h(x1, y1), h(x2, y2), 1, -1)
    g[maske > 0] = 100
    return g


def harita_ciz(info, g, robot=None, iz=(), yazi="", plan=(), donusum=None, katman=None, konum_var=True):
    """info: OccupancyGrid.info, g: (H, W) dizi, robot: (x, y, yaw) ya da None.
    katman: {"duvarlar", "yasaklar", "yerler"} (harita koordinatında)"""
    img = np.full((HARITA_PX, HARITA_PX, 3), 40, np.uint8)
    W, H, res = info.width, info.height, info.resolution
    ox, oy = info.origin.position.x, info.origin.position.y
    g = np.asarray(g, dtype=np.int16).reshape(H, W)
    bilinen = g >= 0
    if not bilinen.any():
        cv2.putText(img, "Harita bos", (180, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 1)
        return img
    katman = katman or {"duvarlar": [], "yasaklar": [], "silinen": [], "yerler": []}
    # bilinen bölge + 1 m pay (robot ve çizilen yerler de içinde kalsın)
    ii, jj = np.nonzero(bilinen)
    pay = int(1.0 / res)
    i0, i1, j0, j1 = ii.min() - pay, ii.max() + pay + 1, jj.min() - pay, jj.max() + pay + 1
    noktalar = [(p["x"], p["y"]) for p in katman["yerler"]]
    for x1, y1, x2, y2 in katman["duvarlar"] + katman["yasaklar"] + katman.get("silinen", []):
        noktalar += [(x1, y1), (x2, y2)]
    if robot is not None:
        noktalar.append(robot[:2])
    for x, y in noktalar:
        nj, ni = int((x - ox) / res), int((y - oy) / res)
        i0, i1, j0, j1 = min(i0, ni - pay), max(i1, ni + pay + 1), min(j0, nj - pay), max(j1, nj + pay + 1)
    i0, j0 = max(i0, 0), max(j0, 0)
    i1, j1 = min(i1, H), min(j1, W)
    k = g[i0:i1, j0:j1]
    renk = np.full(k.shape + (3,), 110, np.uint8)            # gri: bilinmiyor
    renk[(k >= 0) & (k < DOLU_ESIK)] = (235, 235, 235)       # beyaz: boş
    renk[k >= DOLU_ESIK] = (20, 20, 20)                      # siyah: engel
    renk = renk[::-1]                                         # y yukarı
    Hc, Wc = k.shape
    olcek = min(HARITA_PX / Wc, HARITA_PX / Hc)
    w, h = max(1, int(Wc * olcek)), max(1, int(Hc * olcek))
    kucuk = cv2.resize(renk, (w, h), interpolation=cv2.INTER_NEAREST)
    px0, py0 = (HARITA_PX - w) // 2, (HARITA_PX - h) // 2
    img[py0:py0 + h, px0:px0 + w] = kucuk

    def px(x, y):
        j = (x - ox) / res - j0
        i = (y - oy) / res - i0
        return int(px0 + j * olcek), int(py0 + (Hc - i) * olcek)

    if donusum is not None:
        donusum.update(i0=int(i0), j0=int(j0), res=float(res), olcek=float(olcek), px0=int(px0), py0=int(py0),
                       Hc=int(Hc), ox=float(ox), oy=float(oy), boyut=HARITA_PX)
    # silinen engel alanları (yeşil çerçeve): içindeki kayıtlı engeller boş sayılıyor
    for x1, y1, x2, y2 in katman.get("silinen", []):
        cv2.rectangle(img, px(x1, y1), px(x2, y2), (60, 200, 60), 1)
    # yasak alanlar (yarı saydam kırmızı), sanal duvarlar (kırmızı çizgi)
    if katman["yasaklar"]:
        ust = img.copy()
        for x1, y1, x2, y2 in katman["yasaklar"]:
            cv2.rectangle(ust, px(x1, y1), px(x2, y2), (40, 40, 220), -1)
        img = cv2.addWeighted(ust, 0.35, img, 0.65, 0)
        for x1, y1, x2, y2 in katman["yasaklar"]:
            cv2.rectangle(img, px(x1, y1), px(x2, y2), (40, 40, 220), 2)
    for x1, y1, x2, y2 in katman["duvarlar"]:
        cv2.line(img, px(x1, y1), px(x2, y2), (40, 40, 230), max(3, int(DUVAR_KALINLIK / res * olcek)))
    for x1, y1, x2, y2 in katman.get("gecici", []):          # geçilemez nokta: turuncu
        cv2.line(img, px(x1, y1), px(x2, y2), (0, 140, 255), max(3, int(DUVAR_KALINLIK / res * olcek)))
    if len(iz) > 1:
        cv2.polylines(img, [np.array([px(x, y) for x, y in iz], np.int32)], False, (255, 160, 0), 1)
    if len(plan) > 1:
        cv2.polylines(img, [np.array([px(x, y) for x, y in plan], np.int32)], False, (255, 0, 160), 2)
        cv2.drawMarker(img, px(*plan[-1]), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 14, 2)
    # isimli yerler (turuncu nokta + ad)
    for p in katman["yerler"]:
        c = px(p["x"], p["y"])
        cv2.circle(img, c, 6, (255, 255, 255), -1)
        cv2.circle(img, c, 5, (0, 140, 255), -1)
        cv2.putText(img, p["ad"], (c[0] + 8, c[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 3)
        cv2.putText(img, p["ad"], (c[0] + 8, c[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 160, 255), 1)
    if robot is not None:
        x, y, yaw = robot
        c = px(x, y)
        rr = (0, 170, 0) if konum_var else (140, 140, 140)       # kendini bulmadıysa gri
        cv2.circle(img, c, max(3, int(ROBOT_YARICAP / res * olcek)), rr, 2)
        cv2.line(img, c, px(x + 0.45 * math.cos(yaw), y + 0.45 * math.sin(yaw)), rr, 2)
    # ölçek çubuğu: 1 m
    m1 = int(olcek / res)
    cv2.line(img, (10, HARITA_PX - 14), (10 + m1, HARITA_PX - 14), (230, 230, 230), 2)
    cv2.putText(img, "1 m", (14 + m1, HARITA_PX - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (230, 230, 230), 1)
    if yazi:
        cv2.putText(img, yazi, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
        cv2.putText(img, yazi, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    if not konum_var:
        t = "KONUM ARANIYOR"
        cv2.putText(img, t, (130, 250), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4)
        cv2.putText(img, t, (130, 250), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 200, 255), 2)
    return img


def tr_ascii(s):
    """OpenCV Türkçe harf çizemiyor"""
    return str(s).translate(str.maketrans("çğıöşüÇĞİÖŞÜ", "cgiosuCGIOSU"))


class HaritaPanele(Node):
    def __init__(self):
        super().__init__('harita_panele')
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)        # her yayıncıyla uyumlu
        self.harita = None             # RTAB-Map'in son haritası (mesaj)
        self.g = None                  # duvarlar eklenmiş hali (H, W) int8
        self.harita_zaman = 0.0
        self.asil_zaman = 0.0
        self.harita_konu = None
        for k in [ASIL_KONU] + YEDEK_KONULAR:
            self.create_subscription(OccupancyGrid, k, lambda m, k=k: self._harita_geldi(m, k), qos)
        # RTAB-Map haritayı "kalıcı" (transient local) yayınlıyor: bu abonelik açılır açılmaz son haritayı alır.
        # Robot dururken RTAB-Map haritayı tekrar yollamadığı için yeniden açılıştan sonra panel
        # "harita bekleniyor"da kalıyordu (24 Kasım). Yayıncı uyumsuzsa ROS sadece uyarı verir, bir şey bozulmaz.
        self.create_subscription(OccupancyGrid, ASIL_KONU, lambda m: self._harita_geldi(m, ASIL_KONU),
                                 QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            history=HistoryPolicy.KEEP_LAST, depth=1))
        self.yayin = self.create_publisher(OccupancyGrid, CIKIS_KONUSU,
                                           QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                                      durability=DurabilityPolicy.VOLATILE,
                                                      history=HistoryPolicy.KEEP_LAST, depth=1))
        self.create_subscription(CompressedImage, KAMERA_KONUSU, self._kare_geldi, qos)
        self.plan, self.plan_zaman = [], 0.0
        self.create_subscription(Path, PLAN_KONUSU, self._plan_geldi, qos)
        if RtabInfo is not None:
            self.create_subscription(RtabInfo, '/rtabmap/info', self._info_geldi, qos)
        self.create_subscription(PoseWithCovarianceStamped, '/rtabmap/localization_pose', self._yer_bulundu, qos)
        self.tf_buf = tf2_ros.Buffer()
        self.tf_dinle = tf2_ros.TransformListener(self.tf_buf, self)
        self.iz = []
        self.son_kare = 0.0
        self.panel_hata = 0.0
        self.basla = time.time()
        self.uyarildi = False
        # konum durumu (RTAB-Map her açılışta sıfırlanır). Başlangıç dosyası yoksa (elle çalıştırma) bulundu sayılır.
        self.bas_t, self.kip, self.hid = None, None, None
        self.bulundu = True
        self.bulma_t = 0.0             # son "bulundu" zamanı (surucu_kol yeniden aramada buna bakar)
        self.olaylar = []              # [(zaman, dx, dy, dyaw)] son eşleşmelerdeki map -> odom düzeltmesi
        self.kabul = None              # bulunduğunda kabul edilen düzeltme
        self.reddedilen = []           # [(dx, dy, dyaw, zaman)] kullanıcının "yanlış" dediği düzeltmeler
        self.bekleyen_olay = 0.0       # eşleşme geldi: RTAB-Map düzeltmeyi yayınlayınca (0.3 sn sonra) değerlendir
        self.suphe_bas = None
        self.komut_t = time.time()     # konum komut dosyasındaki son işlenen komut (eskileri yok say)
        self.neden = ""
        self.katman = {"duvarlar": [], "yasaklar": [], "silinen": [], "yerler": []}
        self.katman_imza = None
        self.son_onizleme = 0.0
        self.son_yayin = 0.0
        self.create_timer(HARITA_ARALIK, self._harita_yolla)
        self.create_timer(0.2, self._konum_denetle)
        self.get_logger().info("Başladı: harita ve kamera web panele, sanal duvarlı harita " + CIKIS_KONUSU)

    # ---- RTAB-Map açılışı ve yer bulma ----
    def _baslangic_kontrol(self):
        try:
            p = open(hy.BASLANGIC_DOSYASI).read().split()
            t, kip, hid = float(p[0]), p[1], p[2]
        except Exception:
            return
        if t == self.bas_t:
            return
        ilk = self.bas_t is None
        self.bas_t, self.kip, self.hid = t, kip, hid
        self.bulundu = kip == "YENI"          # boş haritada robot zaten başlangıç noktasında
        self.bulma_t = time.time() if self.bulundu else 0.0
        self.olaylar, self.kabul, self.suphe_bas, self.neden = [], None, None, ""
        if not ilk:
            self.harita, self.g = None, None  # eski haritanın resmi kalmasın
            self.asil_zaman = 0.0             # bu açılışta asıl konu henüz gelmedi
        self.iz = []
        self.katman_imza = None
        if not self.bulundu:
            panel_log("Robot kayıtlı haritada yerini arıyor: bildiği bir yeri görünce bulur "
                      "(otonom başlatınca ya da KONUM BUL ile yerinde dönerek arar)", "uyari")

    # ---- konum doğrulama (8 Aralık) ----
    # Eskiden RTAB-Map'in İLK "burayı tanıdım" sinyali "bulundu" sayılıyordu. Atölyenin beyaz duvarları birbirine
    # benzediği için robot bir kez haritanın dışında "bulundu" ve öyle kaldı. Şimdi:
    #   A) iki tutarlı eşleşme ve robotun haritada boş bir yerde olması gerekir,
    #   B) bulunmuşken robot 3 sn engelin içinde / haritanın dışında görünürse ya da düzeltme 1 m sıçrarsa şüpheli,
    #   C) panelden KONUM BUL / "yanlış" her zaman yeniden aratır, "doğru" elle onaylar.
    # Eşleşme: RTAB-Map'in yaptığı map -> odom düzeltmesi. Gerçek bir eşleşmede ardışık düzeltmeler tutarlıdır.
    def _info_geldi(self, m):
        if getattr(m, 'loop_closure_id', 0) > 0 or getattr(m, 'proximity_detection_id', 0) > 0:
            self.bekleyen_olay = time.time() + 0.3

    def _yer_bulundu(self, m):
        self.bekleyen_olay = time.time() + 0.3

    def _duzeltme(self):
        """RTAB-Map'in şu anki map -> odom düzeltmesi (dx, dy, dyaw) ya da None"""
        try:
            t = self.tf_buf.lookup_transform(HARITA_CERCEVE, 'odom', rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    @staticmethod
    def _fark(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1]), abs((a[2] - b[2] + math.pi) % (2 * math.pi) - math.pi)

    def _robot_hucre(self):
        """Robotun haritadaki yeri: 'bos', 'dolu', 'bilinmiyor' ya da None (harita / konum yok).
        3 x 3 hücreye bakılır: haritadaki tek tük gürültü noktası yüzünden şüpheye düşülmesin."""
        r = self._robot()
        if r is None or self.harita is None:
            return None
        info = self.harita.info
        j, i = int((r[0] - info.origin.position.x) / info.resolution), int((r[1] - info.origin.position.y) / info.resolution)
        if not (1 <= i < info.height - 1 and 1 <= j < info.width - 1):
            return 'bilinmiyor'
        try:
            a = np.frombuffer(self.harita.data, dtype=np.int8).reshape(info.height, info.width)
        except TypeError:
            a = np.asarray(self.harita.data, dtype=np.int8).reshape(info.height, info.width)
        k = a[i - 1:i + 2, j - 1:j + 2]
        if (k >= DOLU_ESIK).sum() >= 5:
            return 'dolu'
        if (k < 0).all():
            return 'bilinmiyor'
        return 'bos'

    def _bulundu_yap(self, neden, duz):
        self.bulundu, self.bulma_t, self.kabul, self.suphe_bas, self.neden = True, time.time(), duz, None, ""
        self.get_logger().info("Konum bulundu: " + neden)
        panel_log(f"Robot kendini haritada buldu ✓ ({neden})", "basari")

    def _suphe(self, neden, olay=None):
        self.bulundu, self.kabul, self.suphe_bas, self.neden = False, None, None, neden
        self.olaylar = [olay] if olay else []
        self.iz = []
        self.get_logger().warn("Konum şüpheli: " + neden)
        panel_log(f"KONUM ŞÜPHELİ: {neden}. Robot kendini yeniden arayacak", "uyari")

    def _konum_komutu(self):
        """Panelden: sifirla (KONUM BUL), yanlis (bu konumu bir daha kabul etme), onayla (konum doğru)"""
        k = hy._oku(hy.KONUM_KOMUT_DOSYASI, None)
        if not k or k.get("t", 0) <= self.komut_t:
            return
        self.komut_t = k["t"]
        komut = k.get("komut")
        if komut == "onayla":
            duz = self._duzeltme()
            if duz is not None:
                self._bulundu_yap("panelden elle onaylandı", duz)
        elif komut in ("sifirla", "yanlis"):
            duz = self._duzeltme()
            if komut == "yanlis" and duz is not None:
                self.reddedilen.append((duz[0], duz[1], duz[2], time.time()))
            self.bulundu, self.kabul, self.olaylar, self.suphe_bas, self.iz = False, None, [], None, []
            self.neden = "panelden 'yanlış' işaretlendi" if komut == "yanlis" else "panelden KONUM BUL"
            panel_log("Konum unutuldu, yeniden aranıyor" + (" (bu yanlış konum bir daha kabul edilmeyecek)" if komut == "yanlis" else ""),
                      "uyari" if komut == "yanlis" else "bilgi")

    def _konum_denetle(self):
        """5 Hz: komutlar, yeni eşleşmelerin değerlendirilmesi, bulunmuşken sürekli denetim"""
        self._konum_komutu()
        simdi = time.time()
        if self.kip == "YENI" or self.bas_t is None:
            return
        # --- yeni eşleşme ---
        if self.bekleyen_olay and simdi >= self.bekleyen_olay:
            self.bekleyen_olay = 0.0
            duz = self._duzeltme()
            if duz is not None:
                self.reddedilen = [r for r in self.reddedilen if simdi - r[3] < RED_SURE]
                if any(self._fark(duz, r)[0] < RED_MESAFE and self._fark(duz, r)[1] < RED_ACI for r in self.reddedilen):
                    self.get_logger().info("Eşleşme yanlış işaretlenen konuma yakın, yok sayıldı", throttle_duration_sec=10.0)
                    return
                olay = (simdi, duz[0], duz[1], duz[2])
                if self.bulundu:
                    if self.kabul is not None:
                        m, a = self._fark(duz, self.kabul)
                        if m > SICRAMA_MESAFE or a > SICRAMA_ACI:
                            self._suphe(f"konum birden {m:.1f} m / {math.degrees(a):.0f} derece sıçradı", olay)
                            return
                    self.kabul = duz                       # küçük düzeltmeler: normal
                else:
                    self.olaylar = [o for o in self.olaylar if simdi - o[0] < ONAY_PENCERE]
                    tutarli = any(self._fark(duz, o[1:])[0] < ONAY_MESAFE and self._fark(duz, o[1:])[1] < ONAY_ACI
                                  for o in self.olaylar)
                    self.olaylar.append(olay)
                    if tutarli:
                        yer = self._robot_hucre()
                        if yer == 'bos':
                            self._bulundu_yap("iki eşleşme tutarlı", duz)
                        elif yer is not None:
                            self.get_logger().info("Eşleşme tutarlı ama robot haritada " + ("engelin içinde" if yer == 'dolu' else "haritanın dışında")
                                                   + " görünüyor: kabul edilmedi",
                                                   throttle_duration_sec=5.0)
        # --- bulunmuşken sürekli denetim ---
        if self.bulundu:
            yer = self._robot_hucre()
            kotu = yer == 'dolu' or (yer == 'bilinmiyor' and self.kip == "KONUM")   # genişletmede bilinmeyen yer olağan
            if not kotu:
                self.suphe_bas = None
            elif self.suphe_bas is None:
                self.suphe_bas = simdi
            elif simdi - self.suphe_bas > SUPHE_SURE:
                self._suphe("robot haritada " + ("engelin içinde" if yer == 'dolu' else "haritanın dışında") + " görünüyor")

    def _katman_oku(self):
        """Etkin haritanın yerleri ve sanal duvarları (dosyalar küçük, saniyede bir okunur)"""
        if self.hid is None:
            a = hy.aktif()
            if a is None:
                return
            self.hid = a["id"]
        d = hy.duvarlar(self.hid)
        gecici = [g["k"] for g in hy.gecici_liste()] if self.hid == (hy.aktif() or {}).get("id") else []
        self.katman = {"duvarlar": d["duvarlar"], "yasaklar": d["yasaklar"], "silinen": d["silinen"],
                       "gecici": gecici, "yerler": hy.yerler(self.hid)}
        d = dict(d, gecici=gecici)
        imza = json.dumps([d, self.bulundu])
        if imza != self.katman_imza:              # duvar değişti ya da konum bulundu: Nav2'ye hemen yeni harita
            self.katman_imza = imza
            if self.harita is not None:
                self._filtreli_yayinla()

    def _uygulanan(self):
        """Robot kendini bulmadan duvarlar uygulanmaz (koordinatlar o zaman eski haritanın)"""
        return self.katman if self.bulundu else {"duvarlar": [], "yasaklar": [], "silinen": [], "yerler": []}

    # ---- ROS geri çağırmaları ----
    def _harita_geldi(self, m, konu):
        simdi = time.time()
        if konu == ASIL_KONU:
            self.asil_zaman = simdi
        elif self.asil_zaman > 0:
            # 24 Kasım: bu RTAB-Map açılışında asıl konu bir kez geldiyse yedeklere hiç bakılmaz. Eskiden robot
            # dururken 10 sn sonra yedek konulara geçiliyor, eski harita ile yenisi panelde sırayla görünüyordu.
            return
        if self.harita_konu != konu:
            self.get_logger().info(f"Harita bulundu: {konu}  ({m.info.width}x{m.info.height}, {m.info.resolution*100:.0f} cm hücre)")
            self.harita_konu = konu
        self.harita = m
        self.harita_zaman = simdi
        self._filtreli_yayinla()

    def _filtreli_yayinla(self):
        m = self.harita
        g = izgara(m.data, m.info.height, m.info.width)
        try:
            g = engelleri_ekle(m.info, g, self._uygulanan())
        except Exception as e:
            self.get_logger().warn(f"Sanal duvar eklenemedi: {e}", throttle_duration_sec=10.0)
        c = OccupancyGrid()
        c.header = m.header
        c.info = m.info
        c.data = array.array('b', g.tobytes())
        self.yayin.publish(c)
        self.g = g
        self.son_yayin = time.time()

    def _plan_geldi(self, m):
        self.plan = [(ps.pose.position.x, ps.pose.position.y) for ps in m.poses]
        self.plan_zaman = time.time()

    def _robot(self):
        try:
            t = self.tf_buf.lookup_transform(HARITA_CERCEVE, ROBOT_CERCEVE, rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (t.transform.translation.x, t.transform.translation.y, yaw)

    # ---- saniyede bir ----
    def _harita_yolla(self):
        self._baslangic_kontrol()
        self._katman_oku()
        if self.harita is not None and time.time() - self.son_yayin > 5.0:
            self._filtreli_yayinla()     # robot dururken RTAB-Map haritayı tekrar yollamıyor; sonradan açılan Nav2 de alsın
        a = hy.aktif() or {}
        ad = a.get("ad") if a.get("id") == self.hid else self.hid
        try:
            hy._yaz(hy.KONUM_DOSYASI, {"bulundu": self.bulundu, "mod": self.kip, "id": self.hid, "ad": ad,
                                       "baslangic": self.bas_t or 0, "zaman": time.time(),
                                       "bulma_t": self.bulma_t, "neden": self.neden})
        except OSError:
            pass
        robot = self._robot()
        if robot is not None and self.bulundu:
            if not self.iz or math.hypot(robot[0] - self.iz[-1][0], robot[1] - self.iz[-1][1]) > IZ_ARALIK:
                self.iz.append((robot[0], robot[1]))
                if len(self.iz) > 5000:
                    self.iz = self.iz[-5000:]
        if self.harita is None or self.g is None:
            img = np.full((HARITA_PX, HARITA_PX, 3), 40, np.uint8)
            cv2.putText(img, "RTAB-Map haritasi bekleniyor", (95, 235), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
            if not self.uyarildi and time.time() - self.basla > 15:
                self.uyarildi = True
                konular = [n for n, t in self.get_topic_names_and_types() if 'nav_msgs/msg/OccupancyGrid' in t]
                self.get_logger().warn("15 sn'dir harita gelmedi. Bulunan harita konuları: " + (", ".join(konular) or "YOK (RTAB-Map çalışıyor mu?)"))
        else:
            gecen = time.time() - self.harita_zaman
            kip = {"YENI": "yeni", "GENISLET": "genisletme", "KONUM": "konum"}.get(self.kip, "")
            yazi = (f"{tr_ascii(ad)} ({kip})" if ad and kip else "RTAB-Map") \
                + ("" if robot is not None else "  (robot konumu yok)") \
                + (f"  harita {gecen:.0f} sn once" if gecen > 5 and self.kip != "KONUM" else "")   # konum kipinde harita zaten sabit
            plan = self.plan if time.time() - self.plan_zaman < 5 else []
            donusum = {}
            kt = self._uygulanan()
            kt = dict(kt, yerler=[dict(p, ad=tr_ascii(p["ad"])) for p in kt["yerler"]])
            img = harita_ciz(self.harita.info, self.g, robot, self.iz, yazi, plan, donusum, kt, self.bulundu)
            donusum.update(harita_id=self.hid, bulundu=self.bulundu)
            try:
                hy._yaz(hy.DONUSUM_DOSYASI, donusum)
            except OSError:
                pass
            if self.bulundu and self.hid and time.time() - self.son_onizleme > ONIZLEME_ARALIK and hy.var_mi(self.hid):
                self.son_onizleme = time.time()
                cv2.imwrite(os.path.join(hy.klasor(self.hid), "onizleme.jpg"), cv2.resize(img, (160, 160)))
        self._yolla('/api/harita', cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes())

    def _kare_geldi(self, m):
        simdi = time.time()
        if simdi - self.son_kare < KAMERA_ARALIK:
            return
        self.son_kare = simdi
        GONDERICI.koy('/api/kare', (bytes(m.data), KAMERA_GENISLIK))   # çözme ve küçültme gönderici thread'inde

    def _yolla(self, yol, jpeg):
        GONDERICI.koy(yol, jpeg)                          # beklemez; panel yavaşsa eski resim atlanır


def main():
    rclpy.init()
    dugum = HaritaPanele()
    try:
        rclpy.spin(dugum)
    except KeyboardInterrupt:
        pass
    finally:
        dugum.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
