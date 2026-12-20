# -*- coding: utf-8 -*-
"""
ALTAY RS-1  HARİTALAMA + HARİTALI SERBEST DOLAŞMA (ROS gerekmez)

Ne yapar
  1) ZED konum takibi (alan hafızası açık) ile robotun atölyedeki yerini bulur.
  2) Derinlikten 2B doluluk haritası çıkarır (5 cm hücre): 5..45 cm yükseklikteki noktalar engel, zemin noktaları boş.
  3) Haritada robot yarıçapı kadar şişirilmiş engellerden kaçan en kısa yolu bulur ve o yolu izler.
  4) Önüne insan ya da haritada olmayan bir şey çıkarsa durur, bekler, olmazsa yeni yol bulur.
     Arduino'daki ön ultrasonik fren ve 0.7 sn komut zaman aşımı aynen çalışır.

Modlar (pencere seçiliyken tuşlar)
  e      KEŞİF: önce yerinde bir tur döner, sonra haritanın bilinmeyen kenarlarına gide gide atölyeyi kendisi haritalar.
         Gidilecek kenar kalmayınca durur ve haritayı kaydeder.
  g      SERBEST DOLAŞ: haritadaki boş yerlerden rastgele hedef seçer, oraya gider, 1 sn bekler, yenisini seçer.
  fare   Haritaya sol tıkla: robot oraya gider.
  boşluk DUR (her şey durur)
  s      haritayı ve ZED alan hafızasını kaydet
  k      kamera yüksekliğini yeniden ölç (önü 2 m boşken)
  c      haritayı sil (sıfırdan başla)
  q      kaydet ve çık
  Oyun kolu: sol analog oynatılınca otonom kapanır, elle sürersin. Üçgen = keşif aç/kapa, kare = serbest dolaş aç/kapa, çarpı = kilit.

Kullanım
  python3 altay_nav.py                 kayıtlı harita varsa yükler (atolye_harita.npz + atolye.area)
  python3 altay_nav.py --yeni          kayıtlı haritayı yok sayar, sıfırdan başlar
  python3 altay_nav.py --ad mutfak     başka bir harita adı
  python3 altay_nav.py --robotsuz      Bluetooth'a bağlanmaz: kamerayı elde gezdirerek harita çıkarmak için
  python3 altay_nav.py --eski          Arduino'da M komutu yoksa (eski kod) F/L/R ile sürer

Kayıtlı haritayla açılınca robot önce yerini tanımalı: robotu kayıttaki bir yere koy, 'KONUM ARANIYOR' yazısı
gidene kadar bekle (gerekirse kolla yavaşça çevir). Yerini tanımadan otonom çalışmaz.

GEREKENLER: ZED SDK + pyzed, numpy, opencv-python, scikit-image (yol bulma için hızlı; yoksa yavaş yedek çalışır),
            pygame (oyun kolu için, zorunlu değil)
"""
import math, os, sys, time, csv, select, socket, argparse
import numpy as np

try:
    import cv2
except ImportError:
    cv2 = None
try:
    from skimage.graph import MCP_Geometric
except ImportError:
    MCP_Geometric = None
sl = None          # pyzed.sl, main() içinde yüklenir (simülasyon ZED'siz çalışsın diye)

# ======================= AYARLAR =======================
BD_ADDR = "00:18:91:D6:96:3A"
PORT = 1

# ---- robot ölçüleri ----
KAMERA_YUKSEKLIK = 0.28     # m, ölçülemezse kullanılan değer
KAMERA_ON_PAY = 0.08        # m, kameradan robotun en ön noktasına
MERKEZ_OFSET = 0.13         # m, robotun dönme merkezi kameranın bu kadar arkasında
YARIM_GENISLIK = 0.25       # m
YAN_PAY = 0.07              # m
GOVDE_R = 0.26              # m, robotun kapladığı daire (harita bu dairede hep boş sayılır)

# ---- algılama ----
ENGEL_MIN_H = 0.05          # m, bunun altı zemin
ENGEL_MAX_H = 0.45          # m, bunun üstü robotun üstünden geçer (robotun en yüksek noktası + 5 cm olmalı)
CUKUR_H = -0.08
ZEMIN_TOL = 0.04            # m, zeminden bu kadar sapan nokta yine zemin sayılır
BAKIS = 3.0                 # m, yerel güvenlik için bakış
HARITA_MENZIL = 3.0         # m, haritaya işlenen en uzak nokta (uzakta derinlik hatası büyüyor)
SEKTOR_SAYISI = 11

# ---- harita ----
HUCRE = 0.05                # m
HARITA_BOYUT = 40.0         # m, kare harita kenarı (orta nokta başlangıç yeri)
PLAN_KAT = 2                # yol bulma 2x2 hücre birleşik (10 cm) ızgarada yapılır
MIN_NOKTA_ENGEL = 3         # bir hücrede bir karede en az bu kadar engel noktası
MIN_NOKTA_ZEMIN = 2
L_DOLU, L_BOS = 0.7, 0.35   # log olasılık artış / azalış
L_MIN, L_MAX = -2.0, 2.5
ISIN_ORAN = 0.6             # zemine giden ışının ilk %60'ı boyunca hücreler boş sayılır (giden insanın izi silinsin)
DOLU_ESIK, BOS_ESIK = 0.9, -0.6
DONME_HIZ_MAX = 90.0        # derece/sn, bundan hızlı dönerken haritaya yazılmaz (bulanık görüntü)

# ---- yol bulma ----
R_SERT = 0.32               # m, engel merkezine bundan yakın geçilmez
R_YUMUSAK = 0.70            # m, bu mesafeye kadar engel yakını pahalı (yol koridorun ortasından geçsin)
YUMUSAK_CEZA = 4.0
BILINMEYEN_CEZA = 2.0       # bilinmeyen hücreden geçmek boş hücreden 3 kat pahalı
PLAN_ARALIK = 2.0           # s, keşif ve dolaşmada yol bu aralıkla yeniden hesaplanır
KESIF_MIN_UZAK = 0.6        # m, robota bundan yakın keşif kenarı seçilmez
KESIF_MIN_KUME = 3          # hücre (10 cm), bundan kısa keşif kenarı yok sayılır
DOLAS_MIN, DOLAS_MAX = 2.0, 8.0   # m, serbest dolaşmada hedef uzaklığı (yol boyu)
HEDEF_TOL = 0.30            # m

# ---- sürüş (PWM, -255..255) ----
ILERI_GUC = 160
YAVAS_GUC = 125
DONUS_GUC = 210             # yerinde dönüş (Arduino başta 0.4 sn tam güç tekmesi de veriyor)
GERI_GUC = 150
DIREKSIYON_K = 1.2          # açı hatası (radyan) x hız
ON_BAKIS = 0.45             # m, yolda bu kadar ilerideki noktaya yönelir
YERINDE_DON_ACI = 30.0      # derece, açı hatası bundan büyükse yerinde döner
YOLA_DEVAM_ACI = 12.0       # derece, yerinde dönerken açı bu kadar küçülünce ileri gider

# ---- güvenlik ----
DUR_MESAFE = 0.35           # m, önde (ZED) bu kadar yakın engel varsa ileri gitmez
YAVAS_MESAFE = 0.80
YAN_SONAR_MIN = 18          # cm
ENGEL_BEKLE = 1.5           # s, önü kapanınca bu kadar bekler (insan geçsin), sonra yeni yol
TAKILMA_SN = 2.5            # s, ileri komutuna rağmen 5 cm ilerlemezse takıldı
DONUS_TAKILMA_SN = 3.5      # s, dönüş komutuna rağmen 10 derece dönmezse takıldı
GERI_SN = 0.6
BAK_MAX_SN = 40.0           # s, etrafa bakma turu en fazla
BAK_DON_SN, BAK_DUR_SN = 0.7, 0.5   # s, etrafa bakarken dön / dur süreleri
KOMUT_ARALIK = 0.10         # s

OTONOM_TUSU = 3             # üçgen: keşif (surucu_kol_launcher.py ile aynı numara)
DOLAS_TUSU = 2              # kare: serbest dolaş
KILIT_TUSU = 0              # çarpı
KOL_ESIK = 0.35
LOG_DOSYASI = "nav_log.csv"
# =======================================================


# ---------------- Bluetooth ----------------
def m_paketi(sol, sag):
    """M+SSS+GGGCC : CC = ilk 8 karakterin toplamı mod 256, onaltılık KÜÇÜK harf
    (küçük harf: paket yarıda bozulursa 'F' ya da 'B' harfi Arduino'da ileri/geri komutu sanılmasın)"""
    sol = int(max(-255, min(255, round(sol)))); sag = int(max(-255, min(255, round(sag))))
    govde = f"{sol:+04d}{sag:+04d}"
    return f"M{govde}{sum(map(ord, govde)) % 256:02x}\n"


def eski_komut(sol, sag):
    """M komutu olmayan Arduino için (sol, sağ) gücünü F/B/L/R/S harfine çevirir"""
    if sol == 0 and sag == 0:
        return 'S'
    if sol > 0 and sag > 0:
        if sag - sol > 0.5 * max(sol, sag): return 'L'
        if sol - sag > 0.5 * max(sol, sag): return 'R'
        return 'F'
    if sol < 0 and sag < 0:
        return 'B'
    return 'L' if sag > sol else 'R'


class Robot:
    def __init__(self):
        self.s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
        self.s.connect((BD_ADDR, PORT))
        self.s.settimeout(1.0)
        self.buf = ""
        self.tele = {'on': -1, 'sol': -1, 'sag': -1, 'kapak': None, 'fren': 0, 't': 0.0}
        self.son_komut, self.son_zaman = None, 0.0

    def gonder(self, k, zorla=False):
        simdi = time.time()
        if zorla or k != self.son_komut or simdi - self.son_zaman >= KOMUT_ARALIK:
            self.s.send(k.encode())
            self.son_komut, self.son_zaman = k, simdi

    def oku(self):
        hazir, _, _ = select.select([self.s], [], [], 0)
        if not hazir:
            return
        try:
            parca = self.s.recv(256)
        except OSError:
            return
        self.buf += parca.decode('ascii', errors='ignore')
        while '\n' in self.buf:
            satir, self.buf = self.buf.split('\n', 1)
            p = satir.strip().split(',')
            if len(p) == 6 and p[0] == 'D':
                try:
                    self.tele.update(on=int(p[1]), sol=int(p[2]), sag=int(p[3]), kapak=int(p[4]), fren=int(p[5]), t=time.time())
                except ValueError:
                    pass

    def kapat(self):
        try:
            self.s.send(b'S'); self.s.close()
        except OSError:
            pass


class RobotYok:
    """--robotsuz: komutlar gönderilmez"""
    tele = {'on': -1, 'sol': -1, 'sag': -1, 'kapak': None, 'fren': 0, 't': 0.0}
    def gonder(self, k, zorla=False): pass
    def oku(self): pass
    def kapat(self): pass


# ---------------- Geometri ----------------
def quat_rot(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])

def yaw_al(R):
    return math.atan2(R[1, 0], R[0, 0])

def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

def aci_fark(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi

def kamera_yuksekligi_olc(p):
    """Önü boşken zemin noktalarından kamera yüksekliğini bulur (p: yere paralel kamera noktaları)"""
    m = (p[:, 0] > 0.6) & (p[:, 0] < 2.0) & (np.abs(p[:, 1]) < 0.5) & (p[:, 2] < -0.1)
    z = p[m, 2]
    if len(z) < 300:
        return None
    hist, kenar = np.histogram(z, bins=np.arange(-0.8, -0.09, 0.01))
    i = int(np.argmax(hist))
    return -float((kenar[i] + kenar[i + 1]) / 2)

def algila(p, cam_h):
    """Yerel güvenlik: önündeki koridorda en yakın engel + açısal dilimlerde serbest mesafe (serbest_dolasma.py ile aynı)"""
    h = p[:, 2] + cam_h
    ileri = (p[:, 0] > 0.15) & (p[:, 0] < BAKIS)
    engel = ileri & (((h > ENGEL_MIN_H) & (h < ENGEL_MAX_H)) | ((h < CUKUR_H) & (p[:, 0] < 1.2)))
    e = p[engel]
    kor = e[np.abs(e[:, 1]) < YARIM_GENISLIK + YAN_PAY]
    on = float(np.sort(kor[:, 0])[14]) - KAMERA_ON_PAY if len(kor) >= 15 else BAKIS
    ac = np.degrees(np.arctan2(e[:, 1], e[:, 0]))
    r = np.hypot(e[:, 0], e[:, 1])
    kenarlar = np.linspace(-55, 55, SEKTOR_SAYISI + 1)
    sek = []
    for i in range(SEKTOR_SAYISI):
        rr = r[(ac >= kenarlar[i]) & (ac < kenarlar[i + 1])]
        sek.append(float(np.sort(rr)[9]) if len(rr) >= 10 else BAKIS)
    sek = np.array(sek)
    yari = SEKTOR_SAYISI // 2
    return {'on': max(on, 0.0), 'sek': sek, 'sol': float(np.mean(sek[yari + 1:])), 'sag': float(np.mean(sek[:yari]))}


# ---------------- Harita ----------------
class Harita:
    """log olasılık doluluk ızgarası. satır = y, sütun = x (dünya ekseni, metre)"""
    def __init__(self, boyut=HARITA_BOYUT, res=HUCRE):
        self.res = res
        self.n = int(round(boyut / res))
        self.n -= self.n % PLAN_KAT
        self.org = -self.n * res / 2.0
        self.L = np.zeros((self.n, self.n), np.float32)
        self.zemin_z = None
        self.surum = 0

    def ij(self, x, y, res=None):
        res = res or self.res
        return (np.floor((np.asarray(y) - self.org) / res).astype(np.int64),
                np.floor((np.asarray(x) - self.org) / res).astype(np.int64))

    def xy(self, i, j, res=None):
        res = res or self.res
        return self.org + (np.asarray(j) + 0.5) * res, self.org + (np.asarray(i) + 0.5) * res

    def guncelle(self, pw, kam, merkez):
        """pw: dünya noktaları Nx3, kam: kamera konumu (x,y,z), merkez: robot merkezi (x,y)"""
        h = pw[:, 2] - self.zemin_z
        d = np.hypot(pw[:, 0] - kam[0], pw[:, 1] - kam[1])
        menzil = (d > 0.25) & (d < HARITA_MENZIL)
        i, j = self.ij(pw[:, 0], pw[:, 1])
        icerde = menzil & (i >= 0) & (i < self.n) & (j >= 0) & (j < self.n)
        idx = i * self.n + j
        eng = icerde & (h > ENGEL_MIN_H) & (h < ENGEL_MAX_H)
        zem = icerde & (np.abs(h) < ZEMIN_TOL)
        ue, ce = np.unique(idx[eng], return_counts=True)
        uz, cz = np.unique(idx[zem], return_counts=True)
        dolu = ue[ce >= MIN_NOKTA_ENGEL]
        bos = np.setdiff1d(uz[cz >= MIN_NOKTA_ZEMIN], dolu, assume_unique=True)
        Lf = self.L.reshape(-1)
        # Kameradan zemin noktasına giden ışın, yolun başında engel bandının (5..45 cm) içinden geçer:
        # o hücrelerde engel olsaydı ışın zemine ulaşamazdı. Bu yüzden oralar da boş.
        zp = pw[zem][::4]
        if len(zp):
            fr = np.linspace(0.1, ISIN_ORAN, 12)[None, :]
            ri, rj = self.ij(kam[0] + (zp[:, 0:1] - kam[0]) * fr, kam[1] + (zp[:, 1:2] - kam[1]) * fr)
            ri, rj = ri.ravel(), rj.ravel()
            ic = (ri >= 0) & (ri < self.n) & (rj >= 0) & (rj < self.n)
            isin = np.setdiff1d(np.unique(ri[ic] * self.n + rj[ic]), dolu, assume_unique=True)
            Lf[isin] -= 0.5 * L_BOS
        Lf[dolu] += L_DOLU
        Lf[bos] -= L_BOS
        np.clip(Lf, L_MIN, L_MAX, out=Lf)
        self.govde_bosalt(merkez)
        self.surum += 1

    def govde_bosalt(self, merkez):
        r = int(GOVDE_R / self.res) + 1
        ci, cj = self.ij(merkez[0], merkez[1])
        i0, i1, j0, j1 = max(ci - r, 0), min(ci + r + 1, self.n), max(cj - r, 0), min(cj + r + 1, self.n)
        ii, jj = np.mgrid[i0:i1, j0:j1]
        m = (ii - ci) ** 2 + (jj - cj) ** 2 <= (GOVDE_R / self.res) ** 2
        blok = self.L[i0:i1, j0:j1]
        blok[m] = np.minimum(blok[m], BOS_ESIK - 0.5)

    def sanal_engel(self, x, y, yaw, mesafe, genislik=0.35):
        """Kameranın göremediği ama sonar/fren ile anlaşılan engeli haritaya yazar (cam, ince ayak vb.)"""
        for s in np.linspace(-genislik / 2, genislik / 2, 8):
            ex = x + mesafe * math.cos(yaw) - s * math.sin(yaw)
            ey = y + mesafe * math.sin(yaw) + s * math.cos(yaw)
            i, j = self.ij(ex, ey)
            if 0 <= i < self.n and 0 <= j < self.n:
                self.L[i, j] = L_MAX
        self.surum += 1

    def plan_izgara(self, merkez=None, pay=1.5):
        """10 cm ızgara: dolu / boş / bilinmeyen, bilinen bölgenin çevresi kadar kırpılmış. (occ, free, i0, j0, res)"""
        k = PLAN_KAT; m = self.n // k
        occ5 = self.L > DOLU_ESIK
        free5 = self.L < BOS_ESIK
        occ = occ5.reshape(m, k, m, k).any(axis=(1, 3))
        free = free5.reshape(m, k, m, k).any(axis=(1, 3)) & ~occ
        bilinen = occ | free
        res = self.res * k
        if not bilinen.any():
            return None
        ii, jj = np.nonzero(bilinen)
        p = int(pay / res)
        i0, i1, j0, j1 = ii.min() - p, ii.max() + p + 1, jj.min() - p, jj.max() + p + 1
        if merkez is not None:
            ci, cj = self.ij(merkez[0], merkez[1], res)
            i0, i1, j0, j1 = min(i0, ci - p), max(i1, ci + p + 1), min(j0, cj - p), max(j1, cj + p + 1)
        i0, j0 = max(i0, 0), max(j0, 0); i1, j1 = min(i1, m), min(j1, m)
        return occ[i0:i1, j0:j1], free[i0:i1, j0:j1], i0, j0, res

    def kaydet(self, yol):
        np.savez_compressed(yol, L=self.L, res=self.res, org=self.org, zemin_z=np.nan if self.zemin_z is None else self.zemin_z)

    def yukle(self, yol):
        d = np.load(yol)
        self.L = d['L'].astype(np.float32); self.res = float(d['res']); self.org = float(d['org'])
        self.n = self.L.shape[0]
        z = float(d['zemin_z']); self.zemin_z = None if math.isnan(z) else z
        self.surum += 1


# ---------------- Yol bulma ----------------
def _dijkstra_yedek(maliyet, bas):
    """scikit-image yoksa: 8 komşulu Dijkstra (yavaş ama aynı sonucu verir)"""
    import heapq
    H, W = maliyet.shape
    cum = np.full((H, W), np.inf); ata = np.full((H, W), -1, np.int64)
    cum[bas] = 0.0
    q = [(0.0, bas[0], bas[1])]
    kom = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
    while q:
        c, i, j = heapq.heappop(q)
        if c > cum[i, j]:
            continue
        for di, dj, u in kom:
            a, b = i + di, j + dj
            if 0 <= a < H and 0 <= b < W and np.isfinite(maliyet[a, b]):
                nc = c + u * 0.5 * (maliyet[i, j] + maliyet[a, b])
                if nc < cum[a, b]:
                    cum[a, b] = nc; ata[a, b] = i * W + j
                    heapq.heappush(q, (nc, a, b))
    return cum, ata


class Planlayici:
    """Robotun bulunduğu hücreden haritadaki her hücreye en ucuz yol (tek hesap, birden çok hedef seçimi için)"""
    def __init__(self, harita, merkez):
        self.ok = False
        g = harita.plan_izgara(merkez)
        if g is None:
            return
        occ, free, self.i0, self.j0, self.res = g
        self.h = harita
        self.occ, self.free = occ, free
        self.unk = ~(occ | free)
        if occ.any():
            self.uzak = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5) * self.res
        else:
            self.uzak = np.full(occ.shape, 99.0, np.float32)
        yum = np.clip((R_YUMUSAK - self.uzak) / (R_YUMUSAK - R_SERT), 0, 1)
        mal = 1.0 + YUMUSAK_CEZA * yum + BILINMEYEN_CEZA * self.unk
        mal[self.uzak < R_SERT] = np.inf
        bi, bj = self.hucre(merkez)
        H, W = mal.shape
        if not (0 <= bi < H and 0 <= bj < W):
            return
        # robot duvara çok yakınsa çıkabilsin: yakın çevredeki yasak hücreler pahalı ama geçilebilir
        ii, jj = np.ogrid[:H, :W]
        yakin = ((ii - bi) ** 2 + (jj - bj) ** 2) * self.res ** 2 < 0.5 ** 2
        mal[yakin & ~np.isfinite(mal) & ~occ] = 30.0
        mal[bi, bj] = 1.0
        self.mal = mal
        self.bas = (bi, bj)
        if MCP_Geometric is not None:
            m = np.where(np.isfinite(mal), mal, -1.0)          # skimage: negatif maliyet geçilmez
            self.mcp = MCP_Geometric(m, fully_connected=True)
            self.cum, _ = self.mcp.find_costs([self.bas])
            self.cum = np.where(np.isfinite(mal), self.cum, np.inf)
            self.ata = None
        else:
            self.cum, self.ata = _dijkstra_yedek(mal, self.bas)
        self.ok = True

    def hucre(self, xy):
        i, j = self.h.ij(xy[0], xy[1], self.res)
        return int(i) - self.i0, int(j) - self.j0

    def dunya(self, i, j):
        return self.h.xy(np.asarray(i) + self.i0, np.asarray(j) + self.j0, self.res)

    def yol(self, hedef_ij):
        if not self.ok or not np.isfinite(self.cum[hedef_ij]):
            return None
        if self.ata is None:
            hucreler = self.mcp.traceback(hedef_ij)
        else:
            W = self.cum.shape[1]; hucreler = []; k = hedef_ij[0] * W + hedef_ij[1]
            while k >= 0:
                hucreler.append((k // W, k % W)); k = self.ata[k // W, k % W]
            hucreler.reverse()
        hc = np.array(hucreler)
        x, y = self.dunya(hc[:, 0], hc[:, 1])
        return np.stack([x, y], axis=1)

    def hedefe(self, xy):
        """Tıklanan noktaya; nokta yasaksa ona en yakın ulaşılabilir hücreye"""
        if not self.ok:
            return None
        i, j = self.hucre(xy)
        H, W = self.cum.shape
        ii, jj = np.mgrid[:H, :W]
        d2 = (ii - i) ** 2 + (jj - j) ** 2
        aday = np.isfinite(self.cum) & (d2 * self.res ** 2 <= 0.6 ** 2)
        if not aday.any():
            return None
        k = np.argmin(np.where(aday, d2, np.inf))
        return self.yol((k // W, k % W))

    def kesif_hedefi(self, kara_liste, onceki=None):
        """Bilinen boş alanla bilinmeyenin sınırındaki ulaşılabilir hücrelerden en uygununu seçer"""
        if not self.ok:
            return None, None
        unk_kom = cv2.dilate(self.unk.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        sinir = self.free & unk_kom
        n, etiket, ist, _ = cv2.connectedComponentsWithStats(sinir.astype(np.uint8), connectivity=8)
        ulas = np.isfinite(self.cum) & (self.uzak >= R_SERT)
        en_iyi, en_skor = None, np.inf
        H, W = self.cum.shape
        for k in range(1, n):
            if ist[k, cv2.CC_STAT_AREA] < KESIF_MIN_KUME:
                continue
            m = (etiket == k)
            # sınır hücresi duvara yapışıksa, ona 0.4 m içindeki ulaşılabilir hücreye git
            yakin = cv2.dilate(m.astype(np.uint8), np.ones((9, 9), np.uint8)) > 0
            aday = yakin & ulas
            if not aday.any():
                continue
            c = np.where(aday, self.cum, np.inf)
            idx = int(np.argmin(c))
            hi, hj = idx // W, idx % W
            hx, hy = self.dunya(hi, hj)
            bx, by = self.dunya(*self.bas)
            if math.hypot(hx - bx, hy - by) < KESIF_MIN_UZAK:
                continue
            if any(math.hypot(hx - kx, hy - ky) < 0.6 for kx, ky in kara_liste):
                continue
            boy = ist[k, cv2.CC_STAT_AREA] * self.res
            skor = c[hi, hj] * self.res - 0.5 * min(boy, 3.0)
            if onceki is not None and math.hypot(hx - onceki[0], hy - onceki[1]) < 0.5:
                skor -= 1.0                                          # hedefi sık sık değiştirmesin
            if skor < en_skor:
                en_iyi, en_skor = (hi, hj), skor
        if en_iyi is None:
            return None, None
        return self.yol(en_iyi), tuple(float(v) for v in self.dunya(*en_iyi))

    def rastgele_hedef(self, rng):
        if not self.ok:
            return None
        yol_m = self.cum * self.res
        aday = np.isfinite(yol_m) & (yol_m > DOLAS_MIN) & (yol_m < DOLAS_MAX * 2) & (self.uzak >= 0.5) & self.free
        ii, jj = np.nonzero(aday)
        if len(ii) == 0:
            aday = np.isfinite(yol_m) & (yol_m > 1.0) & (self.uzak >= R_SERT) & self.free
            ii, jj = np.nonzero(aday)
            if len(ii) == 0:
                return None
        k = rng.integers(len(ii))
        return self.yol((ii[k], jj[k]))


def yol_engelli(harita, yol, k0, x, y, ileri=2.0):
    """Yolun önümüzdeki kısmı sonradan görülen engele çok yaklaşıyor mu?"""
    if yol is None:
        return False
    r = int(R_SERT * 0.8 / harita.res)
    top = 0.0; onceki = np.array([x, y])
    for p in yol[k0::2]:
        top += float(np.hypot(*(p - onceki))); onceki = p
        if top > ileri:
            break
        i, j = harita.ij(p[0], p[1])
        blok = harita.L[max(i - r, 0):i + r + 1, max(j - r, 0):j + r + 1]
        if (blok > DOLU_ESIK).sum() >= 2:
            return True
    return False


# ---------------- Yol izleme ----------------
def takip(poz, yol, k0, yerinde):
    """Saf takip: (sol, sag, yeni_k0, kalan_m, aci_hatasi_derece, yerinde_mi)"""
    x, y, yaw = poz
    n = len(yol)
    pencere = yol[k0:min(k0 + 40, n)]
    d = np.hypot(pencere[:, 0] - x, pencere[:, 1] - y)
    k0 = k0 + int(np.argmin(d))
    j = k0
    while j < n - 1 and math.hypot(yol[j, 0] - x, yol[j, 1] - y) < ON_BAKIS:
        j += 1
    hx, hy = yol[j]
    kalan = math.hypot(yol[-1, 0] - x, yol[-1, 1] - y)
    alfa = aci_fark(math.atan2(hy - y, hx - x), yaw)
    ad = math.degrees(abs(alfa))
    if ad > YERINDE_DON_ACI or (yerinde and ad > YOLA_DEVAM_ACI):
        g = DONUS_GUC if alfa > 0 else -DONUS_GUC          # alfa > 0: hedef solda -> sola dön (sol geri, sağ ileri)
        return -g, g, k0, kalan, math.degrees(alfa), True
    v = ILERI_GUC if kalan > 0.8 else YAVAS_GUC
    fark = max(-0.6 * v, min(0.6 * v, DIREKSIYON_K * alfa * v))
    return v - fark, v + fark, k0, kalan, math.degrees(alfa), False


class Gezgin:
    """Modlar: BEKLE, KESIF, DOLAS, HEDEF.  Durumlar: BAK (yerinde tur), PLAN, YOL, ENGEL, GERI, MOLA"""
    def __init__(self, harita, tohum=None):
        self.h = harita
        self.rng = np.random.default_rng(tohum)
        self.mod, self.durum = 'BEKLE', '-'
        self.mesaj = ''
        self.bitti = False
        self._sifirla()

    def _sifirla(self):
        self.yol, self.k0, self.yerinde = None, 0, False
        self.hedef = None
        self.tik = None
        self.kara = []
        self.t0 = 0.0
        self.son_plan = 0.0
        self.son_kontrol = 0.0
        self.engel_t = None
        self.ilerleme = None
        self.takilma_say = 0
        self.bak_top, self.bak_yaw = 0.0, None
        self.bos_bakti = False
        self.plan = None

    def mod_ayarla(self, mod, simdi, tik=None):
        self._sifirla()
        self.mod, self.bitti, self.mesaj = mod, False, ''
        if mod == 'KESIF':
            self._bak_basla(simdi)
        elif mod in ('DOLAS', 'HEDEF'):
            self.durum = 'PLAN'; self.tik = tik
        else:
            self.durum = '-'

    def _bak_basla(self, simdi):
        self.durum, self.t0, self.bak_top, self.bak_yaw = 'BAK', simdi, 0.0, None

    def _planla(self, simdi, poz):
        self.son_plan = simdi
        pl = Planlayici(self.h, poz[:2])
        self.plan = pl
        yol = None
        if pl.ok:
            if self.mod == 'KESIF':
                yol, self.hedef = pl.kesif_hedefi(self.kara, self.hedef)
            elif self.mod == 'HEDEF':
                yol = pl.hedefe(self.tik)
                self.hedef = self.tik
            elif self.mod == 'DOLAS':
                if self.hedef is not None and self.yol is not None:
                    i, j = pl.hucre(self.hedef)
                    H, W = pl.cum.shape
                    yol = pl.yol((i, j)) if 0 <= i < H and 0 <= j < W else None
                if yol is None:
                    yol = pl.rastgele_hedef(self.rng)
                    self.hedef = None if yol is None else (float(yol[-1, 0]), float(yol[-1, 1]))
        if yol is not None and len(yol) < 2:
            yol = None
        self.yol, self.k0 = yol, 0
        return yol is not None

    def adim(self, simdi, poz, a, tele):
        """poz: (x, y, yaw) robot merkezi ya da None. Dönüş: (sol, sag) PWM"""
        if self.mod == 'BEKLE':
            return 0, 0
        if poz is None:
            self.mesaj = 'KONUM YOK'
            return 0, 0
        x, y, yaw = poz
        fren = tele.get('fren', 0) == 1 and simdi - tele.get('t', 0) < 1.0

        if self.durum == 'GERI':
            if simdi < self.t0:
                return -GERI_GUC, -GERI_GUC
            self.durum = 'PLAN'

        if self.durum == 'MOLA':
            if simdi < self.t0:
                return 0, 0
            self.durum = 'PLAN'; self.hedef = None; self.yol = None

        if self.durum == 'BAK':
            if self.bak_yaw is not None:
                self.bak_top += abs(aci_fark(yaw, self.bak_yaw))
            self.bak_yaw = yaw
            if self.bak_top < 2 * math.pi * 0.95 and simdi - self.t0 < BAK_MAX_SN:
                # kesik kesik döner: dururken çekilen kareler net, harita temiz çıkar
                if (simdi - self.t0) % (BAK_DON_SN + BAK_DUR_SN) < BAK_DON_SN:
                    return -DONUS_GUC, DONUS_GUC
                return 0, 0
            self.durum = 'PLAN'

        if self.durum == 'ENGEL':
            if a['on'] > DUR_MESAFE + 0.1 and not fren:
                self.durum, self.engel_t = 'YOL', None
            elif simdi - self.engel_t < ENGEL_BEKLE:
                return 0, 0
            else:
                if a['on'] < DUR_MESAFE + 0.1:
                    mesafe = a['on'] + KAMERA_ON_PAY + MERKEZ_OFSET + 0.05
                elif tele.get('on', -1) > 0:
                    mesafe = tele['on'] / 100.0 + KAMERA_ON_PAY + MERKEZ_OFSET + 0.05
                else:
                    mesafe = 0.45
                self.h.sanal_engel(x, y, yaw, mesafe)
                self.durum, self.engel_t = 'PLAN', None

        yeniden = self.durum == 'PLAN'
        if self.durum == 'YOL':
            if self.mod == 'KESIF' and simdi - self.son_plan > PLAN_ARALIK:
                yeniden = True
            if simdi - self.son_kontrol > 0.3:
                self.son_kontrol = simdi
                if yol_engelli(self.h, self.yol, self.k0, x, y):
                    yeniden = True
        if yeniden:
            if not self._planla(simdi, poz):
                if self.mod == 'KESIF':
                    if not self.bos_bakti:
                        self.bos_bakti = True; self._bak_basla(simdi)
                        return 0, 0
                    self.mesaj = 'KESIF BITTI'; self.bitti = True
                    self.mod, self.durum = 'BEKLE', '-'
                elif self.mod == 'HEDEF':
                    self.mesaj = 'HEDEFE YOL YOK'; self.mod, self.durum = 'BEKLE', '-'
                else:
                    self.mesaj = 'GIDECEK YER YOK'; self.durum, self.t0 = 'MOLA', simdi + 2.0
                return 0, 0
            self.bos_bakti = False
            self.durum = 'YOL'; self.mesaj = ''

        # ---- YOL ----
        sol, sag, self.k0, kalan, alfa, self.yerinde = takip(poz, self.yol, self.k0, self.yerinde)
        if kalan < HEDEF_TOL:
            self.takilma_say = 0
            if self.mod == 'HEDEF':
                self.mesaj = 'HEDEFE VARILDI'; self.mod, self.durum = 'BEKLE', '-'
            elif self.mod == 'DOLAS':
                self.durum, self.t0 = 'MOLA', simdi + 1.0
            else:
                self.durum = 'PLAN'
            self.yol = None
            return 0, 0

        ileri = sol > 0 and sag > 0
        if ileri:
            if a['on'] < DUR_MESAFE or fren:
                self.durum, self.engel_t = 'ENGEL', simdi
                return 0, 0
            if a['on'] < YAVAS_MESAFE:
                sol, sag = sol * YAVAS_GUC / ILERI_GUC, sag * YAVAS_GUC / ILERI_GUC
            sol_s, sag_s = tele.get('sol', -1), tele.get('sag', -1)
            if 0 < sol_s < YAN_SONAR_MIN:
                sol, sag = sol + 25, sag - 25                   # soldaki duvardan sağa kaç
            elif 0 < sag_s < YAN_SONAR_MIN:
                sol, sag = sol - 25, sag + 25

        # ---- takılma ----
        tur = 'ileri' if ileri else ('don' if sol * sag < 0 else 'diger')
        if self.ilerleme is None or self.ilerleme[0] != tur:
            self.ilerleme = (tur, simdi, x, y, yaw)
        else:
            _, t_ref, x_ref, y_ref, yaw_ref = self.ilerleme
            if tur == 'ileri':
                if math.hypot(x - x_ref, y - y_ref) > 0.05:
                    self.ilerleme = (tur, simdi, x, y, yaw)
                elif simdi - t_ref > TAKILMA_SN:
                    return self._takildi(simdi, x, y)
            elif tur == 'don':
                if abs(aci_fark(yaw, yaw_ref)) > math.radians(10):
                    self.ilerleme = (tur, simdi, x, y, yaw)
                elif simdi - t_ref > DONUS_TAKILMA_SN:
                    return self._takildi(simdi, x, y)
        return int(max(-255, min(255, sol))), int(max(-255, min(255, sag)))

    def _takildi(self, simdi, x, y):
        self.ilerleme = None
        self.takilma_say += 1
        if self.takilma_say >= 3 and self.hedef is not None:
            self.kara.append(self.hedef); self.hedef = None; self.takilma_say = 0
            self.mesaj = 'HEDEF KARA LISTEYE ALINDI'
        else:
            self.mesaj = 'TAKILDI, GERI'
        self.durum, self.t0 = 'GERI', simdi + GERI_SN
        return -GERI_GUC, -GERI_GUC


# ---------------- Görselleştirme ----------------
HARITA_PX = 480

class HaritaCizici:
    def __init__(self):
        self.donusum = None          # (i0, j0, res, olcek, ox, oy, Hc)

    def ciz(self, h, poz, gez, kesif_goster=True):
        img = np.full((HARITA_PX, HARITA_PX, 3), 40, np.uint8)
        g = h.plan_izgara(poz[:2] if poz else None, pay=1.0)
        if g is None:
            cv2.putText(img, "harita bos", (180, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
            self.donusum = None
            return img
        occ, free, i0, j0, res = g
        Hc, Wc = occ.shape
        renk = np.full((Hc, Wc, 3), 110, np.uint8)
        renk[free] = (235, 235, 235)
        if occ.any():
            uzak = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5) * res
            renk[free & (uzak < R_SERT)] = (190, 190, 245)
        renk[occ] = (20, 20, 20)
        renk = renk[::-1]                              # y yukarı
        olcek = min(HARITA_PX / Wc, HARITA_PX / Hc)
        w, hh = max(1, int(Wc * olcek)), max(1, int(Hc * olcek))
        kucuk = cv2.resize(renk, (w, hh), interpolation=cv2.INTER_NEAREST)
        ox, oy = (HARITA_PX - w) // 2, (HARITA_PX - hh) // 2
        img[oy:oy + hh, ox:ox + w] = kucuk
        self.donusum = (i0, j0, res, olcek, ox, oy, Hc, h)

        def px(x, y):
            j = (x - h.org) / res - j0; i = (y - h.org) / res - i0
            return int(ox + j * olcek), int(oy + (Hc - i) * olcek)
        if gez.yol is not None:
            pts = np.array([px(p[0], p[1]) for p in gez.yol[gez.k0:]], np.int32)
            if len(pts) > 1:
                cv2.polylines(img, [pts], False, (255, 120, 0), 2)
        if gez.hedef is not None:
            cv2.drawMarker(img, px(*gez.hedef), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 14, 2)
        for kx, ky in gez.kara:
            cv2.drawMarker(img, px(kx, ky), (0, 0, 160), cv2.MARKER_SQUARE, 10, 1)
        if poz:
            x, y, yaw = poz
            c = px(x, y)
            cv2.circle(img, c, max(3, int(GOVDE_R / res * olcek)), (0, 160, 0), 2)
            cv2.line(img, c, px(x + 0.4 * math.cos(yaw), y + 0.4 * math.sin(yaw)), (0, 160, 0), 2)
        cv2.putText(img, f"1 kare = {res * 100:.0f} cm", (6, HARITA_PX - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (220, 220, 220), 1)
        return img

    def tikla_dunya(self, px_x, px_y):
        if self.donusum is None:
            return None
        i0, j0, res, olcek, ox, oy, Hc, h = self.donusum
        j = (px_x - ox) / olcek; i = Hc - (px_y - oy) / olcek
        return (h.org + (j + j0) * res, h.org + (i + i0) * res)


def kamera_ciz(frame, a, gez, komut, tele, cam_h, izleme, kayit_msg):
    img = cv2.resize(np.ascontiguousarray(frame[:, :, :3]), (640, 360))
    H, W = img.shape[:2]
    n = len(a['sek'])
    for i, d in enumerate(a['sek'][::-1]):
        x0 = int(i * W / n); x1 = int((i + 1) * W / n) - 2
        boy = int(min(d, BAKIS) / BAKIS * (H * 0.25))
        renk = (0, 200, 0) if d > YAVAS_MESAFE else ((0, 200, 255) if d > DUR_MESAFE else (0, 0, 255))
        cv2.rectangle(img, (x0, H - boy), (x1, H), renk, -1)
    alt = np.zeros((120, 640, 3), np.uint8)
    yazi = [f"MOD: {gez.mod}   durum: {gez.durum}   komut: {komut}   {gez.mesaj}",
            f"konum takibi: {izleme}   kamera h: {cam_h:.2f} m   on (ZED): {a['on']:.2f} m",
            f"sonar on/sol/sag: {tele['on']}/{tele['sol']}/{tele['sag']} cm   fren: {tele['fren']}   {kayit_msg}",
            "e: kesif  g: serbest dolas  fare: hedef  bosluk: dur",
            "s: kaydet  k: yukseklik olc  c: haritayi sil  q: kaydet+cikis"]
    for i, t in enumerate(yazi):
        cv2.putText(alt, t, (8, 20 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return np.vstack([img, alt])


# ---------------- ZED ----------------
def zed_ac(alan_dosyasi):
    zed = sl.Camera()
    init = sl.InitParameters()
    init.camera_resolution = sl.RESOLUTION.HD720
    init.camera_fps = 30
    for ad in ('NEURAL_LIGHT', 'PERFORMANCE', 'NEURAL'):      # en hafifi önce (SDK 5'te PERFORMANCE yok sayılıyor)
        if hasattr(sl.DEPTH_MODE, ad):
            init.depth_mode = getattr(sl.DEPTH_MODE, ad); break
    init.coordinate_units = sl.UNIT.METER
    init.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD
    init.depth_minimum_distance = 0.3
    try:
        init.depth_maximum_distance = max(BAKIS, HARITA_MENZIL) + 1
    except AttributeError:
        pass
    err = zed.open(init)
    if err != sl.ERROR_CODE.SUCCESS:
        raise RuntimeError(f"ZED açılamadı: {err}")
    tp = sl.PositionalTrackingParameters()
    tp.enable_area_memory = True
    for ad, deger in (('set_gravity_as_origin', True), ('enable_imu_fusion', True), ('set_floor_as_origin', False)):
        try:
            setattr(tp, ad, deger)
        except AttributeError:
            pass
    if alan_dosyasi:
        tp.area_file_path = alan_dosyasi
        print("Alan hafızası yükleniyor:", alan_dosyasi)
    err = zed.enable_positional_tracking(tp)
    if err != sl.ERROR_CODE.SUCCESS:
        zed.close(); raise RuntimeError(f"Konum takibi açılamadı: {err}")
    return zed


def takip_ac(zed, alan_dosyasi):
    """Konum takibini (yeniden) açar. alan_dosyasi None ise sıfırdan."""
    tp = sl.PositionalTrackingParameters()
    tp.enable_area_memory = True
    for ad, deger in (('set_gravity_as_origin', True), ('enable_imu_fusion', True), ('set_floor_as_origin', False)):
        try:
            setattr(tp, ad, deger)
        except AttributeError:
            pass
    if alan_dosyasi:
        tp.area_file_path = alan_dosyasi
    return zed.enable_positional_tracking(tp) == sl.ERROR_CODE.SUCCESS


def izleme_durumu(zed, poz, yuklu):
    """('OK' | 'ARANIYOR' | 'YOK').  yuklu: kayıtlı alan hafızası açıldı mı"""
    st = zed.get_position(poz, sl.REFERENCE_FRAME.WORLD)
    if st == sl.POSITIONAL_TRACKING_STATE.OK:
        if not yuklu:
            return 'OK'
        try:                                                     # SDK 4.1+: alan hafızası henüz yeri tanımadıysa bekle
            ss = zed.get_positional_tracking_status()
            if str(ss.spatial_memory_status).endswith('SEARCHING'):
                return 'ARANIYOR'
        except Exception:
            pass
        return 'OK'
    if st == getattr(sl.POSITIONAL_TRACKING_STATE, 'SEARCHING', None):
        return 'ARANIYOR'
    return 'YOK'


def alan_kaydet(zed, yol, robot):
    try:
        zed.save_area_map(yol)
    except Exception as e:
        print("Alan hafızası kaydedilemedi:", e); return False
    t0 = time.time()
    while time.time() - t0 < 20:
        robot.gonder('S')
        zed.grab()
        st = zed.get_area_export_state()
        if st == sl.AREA_EXPORTING_STATE.SUCCESS:
            return True
        if st not in (sl.AREA_EXPORTING_STATE.RUNNING, sl.AREA_EXPORTING_STATE.NOT_STARTED):
            print("Alan hafızası kaydı:", st); return False
        time.sleep(0.1)
    return False


# ---------------- Ana program ----------------
def main():
    global sl
    ap = argparse.ArgumentParser(description="ALTAY RS-1 haritalama ve haritalı serbest dolaşma")
    ap.add_argument('--ad', default='atolye', help="harita adı (dosyalar: AD_harita.npz ve AD.area)")
    ap.add_argument('--yeni', action='store_true', help="kayıtlı haritayı yok say")
    ap.add_argument('--robotsuz', action='store_true', help="Bluetooth'a bağlanma (kamerayı elde gezdirerek harita)")
    ap.add_argument('--eski', action='store_true', help="Arduino'da M komutu yok: F/L/R ile sür")
    arg = ap.parse_args()
    if cv2 is None:
        print("opencv gerekli: pip install opencv-python"); sys.exit(1)
    try:
        import pyzed.sl as _sl
        sl = _sl
    except ImportError:
        print("pyzed bulunamadı. ZED SDK'nın Python paketi kurulu olmalı."); sys.exit(1)
    if MCP_Geometric is None:
        print("UYARI: scikit-image yok, yol bulma yavaş olacak (pip install scikit-image)")

    npz_yol, alan_yol = f"{arg.ad}_harita.npz", f"{arg.ad}.area"
    harita = Harita()
    yuklu = (not arg.yeni) and os.path.exists(npz_yol) and os.path.exists(alan_yol)
    if yuklu:
        harita.yukle(npz_yol); print(f"Harita yüklendi: {npz_yol}")
    elif not arg.yeni and (os.path.exists(npz_yol) != os.path.exists(alan_yol)):
        print("Harita dosyalarından biri eksik, sıfırdan başlanıyor.")

    print("ZED açılıyor...")
    try:
        zed = zed_ac(alan_yol if yuklu else None)
    except RuntimeError as e:
        print(e); sys.exit(1)
    if arg.robotsuz:
        robot = RobotYok()
    else:
        print(f"Robota bağlanılıyor [{BD_ADDR}]...")
        try:
            robot = Robot()
        except Exception as e:
            print("Bluetooth bağlantı hatası:", e); zed.close(); sys.exit(1)
    robot.gonder('S', True)

    kol = None
    try:
        import pygame
        pygame.init(); pygame.joystick.init()
        if pygame.joystick.get_count() > 0:
            kol = pygame.joystick.Joystick(0); kol.init(); print("Oyun kolu:", kol.get_name())
    except ImportError:
        pygame = None

    rt = sl.RuntimeParameters()
    res = sl.Resolution(320, 180)
    pc, im, pz, sd = sl.Mat(), sl.Mat(), sl.Pose(), sl.SensorsData()
    gez = Gezgin(harita)
    cizici = HaritaCizici()
    pencere = 'ALTAY RS-1 harita'
    cv2.namedWindow(pencere)
    tik = {'xy': None}
    def fare(olay, x, y, flags, param):
        if olay == cv2.EVENT_LBUTTONDOWN and x >= 640:
            tik['xy'] = cizici.tikla_dunya(x - 640, y)
    cv2.setMouseCallback(pencere, fare)

    olc_istek = harita.zemin_z is None
    yer_tanindi = not yuklu          # yüklü haritada, alan hafızası yeri tanıyana kadar haritaya yazma, kaydetme
    onceki_yaw, onceki_t = None, None
    cam_h = KAMERA_YUKSEKLIK
    onceki_tus = {}
    kayit_msg = ''
    log = open(LOG_DOSYASI, 'a', newline=''); yaz = csv.writer(log)
    yaz.writerow(['zaman', 'mod', 'durum', 'sol', 'sag', 'x', 'y', 'yaw', 'on_zed', 'sonar_on', 'fren', 'izleme'])

    def kaydet():
        nonlocal kayit_msg
        if not yer_tanindi:
            kayit_msg = 'KAYDEDILMEDI: yer tanınmadı'; print(kayit_msg); return
        robot.gonder('S', True)
        harita.kaydet(npz_yol)
        ok = alan_kaydet(zed, alan_yol, robot)
        kayit_msg = f"kaydedildi {time.strftime('%H:%M:%S')}" + ('' if ok else ' (alan hafizasi YOK)')
        print(kayit_msg, npz_yol, alan_yol if ok else '')

    print("Hazır. Robot duruyor. 'e' keşif, 'g' serbest dolaş, haritaya tıkla: hedef.")
    try:
        while True:
            if zed.grab(rt) != sl.ERROR_CODE.SUCCESS:
                robot.gonder('S'); continue
            simdi = time.time()
            robot.oku()
            zed.retrieve_measure(pc, sl.MEASURE.XYZ, sl.MEM.CPU, res)
            zed.retrieve_image(im, sl.VIEW.LEFT, sl.MEM.CPU, res)
            p = pc.get_data()[:, :, :3].reshape(-1, 3)
            p = p[np.isfinite(p).all(axis=1)]
            izleme = izleme_durumu(zed, pz, yuklu and not yer_tanindi)
            robot_poz = None
            if izleme == 'OK':
                yer_tanindi = True
                R = quat_rot(pz.get_orientation().get())
                t = np.array(pz.get_translation(sl.Translation()).get(), float)
                yaw = yaw_al(R)
                pw = p @ R.T + t
                p_lvl = (pw - t) @ rz(-yaw).T                       # yere paralel, robotun baktığı yön X
                if olc_istek:
                    hh = kamera_yuksekligi_olc(p_lvl)
                    if hh and 0.15 < hh < 0.5:
                        print(f"Kamera yüksekliği ölçüldü: {hh:.3f} m")
                    else:
                        hh = KAMERA_YUKSEKLIK
                        print(f"Zemin bulunamadı, {hh:.2f} m kullanılıyor (önü 2 m boşken 'k')")
                    harita.zemin_z = float(t[2] - hh); olc_istek = False
                cam_h = float(t[2] - harita.zemin_z)
                mx, my = t[0] - MERKEZ_OFSET * math.cos(yaw), t[1] - MERKEZ_OFSET * math.sin(yaw)
                robot_poz = (float(mx), float(my), yaw)
                donme = 0.0
                if onceki_yaw is not None and simdi > onceki_t:
                    donme = math.degrees(abs(aci_fark(yaw, onceki_yaw))) / (simdi - onceki_t)
                onceki_yaw, onceki_t = yaw, simdi
                if donme < DONME_HIZ_MAX:
                    harita.guncelle(pw, t, (mx, my))
            else:
                sd_ok = zed.get_sensors_data(sd, sl.TIME_REFERENCE.IMAGE) == sl.ERROR_CODE.SUCCESS
                R = quat_rot(sd.get_imu_data().get_pose().get_orientation().get()) if sd_ok else np.eye(3)
                p_lvl = p @ (rz(-yaw_al(R)) @ R).T
                onceki_yaw = None
            a = algila(p_lvl, cam_h)

            # --- oyun kolu ---
            elle = None
            if kol is not None:
                pygame.event.pump()
                ileri, don = -kol.get_axis(1), kol.get_axis(0)
                if ileri > KOL_ESIK: elle = 'F'
                elif ileri < -KOL_ESIK: elle = 'B'
                elif don > KOL_ESIK: elle = 'R'
                elif don < -KOL_ESIK: elle = 'L'
                for b in range(kol.get_numbuttons()):
                    bas = bool(kol.get_button(b))
                    if bas and not onceki_tus.get(b):
                        if b == OTONOM_TUSU:
                            gez.mod_ayarla('BEKLE' if gez.mod == 'KESIF' else 'KESIF', simdi)
                        elif b == DOLAS_TUSU:
                            gez.mod_ayarla('BEKLE' if gez.mod == 'DOLAS' else 'DOLAS', simdi)
                        elif b == KILIT_TUSU:
                            robot.gonder('UUUUU', True)
                    onceki_tus[b] = bas
                if elle and gez.mod != 'BEKLE':
                    gez.mod_ayarla('BEKLE', simdi); print("Elle müdahale: otonom kapandı")
            if tik['xy'] is not None:
                if yer_tanindi:
                    gez.mod_ayarla('HEDEF', simdi, tik=tik['xy'])
                tik['xy'] = None
            if not yer_tanindi and gez.mod != 'BEKLE':
                gez.mod_ayarla('BEKLE', simdi); gez.mesaj = 'once yer tanınmalı'

            if elle:
                komut = elle; sol = sag = ''
            else:
                sol, sag = gez.adim(simdi, robot_poz, a, robot.tele)
                komut = eski_komut(sol, sag) if arg.eski else m_paketi(sol, sag)
            robot.gonder(komut)
            if gez.bitti:
                gez.bitti = False; kaydet()

            yaz.writerow([f"{simdi:.2f}", gez.mod, gez.durum, sol, sag] +
                         ([f"{v:.3f}" for v in robot_poz] if robot_poz else ['', '', '']) +
                         [f"{a['on']:.2f}", robot.tele['on'], robot.tele['fren'], izleme])

            izl_yazi = izleme
            if not yer_tanindi:
                izl_yazi = 'KONUM ARANIYOR: kayittaki bir yere koy, kolla yavasca cevir (yeni harita: --yeni)'
            sol_img = kamera_ciz(im.get_data(), a, gez, komut.strip(), robot.tele, cam_h, izl_yazi, kayit_msg)
            sag_img = cizici.ciz(harita, robot_poz, gez)
            ekran = np.zeros((480, 640 + HARITA_PX, 3), np.uint8)
            ekran[:, :640] = sol_img
            ekran[:, 640:] = sag_img
            cv2.imshow(pencere, ekran)
            k = cv2.waitKey(1) & 0xFF
            if k == ord('q'):
                break
            elif k == ord('e'):
                gez.mod_ayarla('KESIF', simdi)
            elif k == ord('g'):
                gez.mod_ayarla('DOLAS', simdi)
            elif k == ord(' '):
                gez.mod_ayarla('BEKLE', simdi); robot.gonder('S', True); print("DUR")
            elif k == ord('s'):
                kaydet()
            elif k == ord('k'):
                olc_istek = True
            elif k == ord('c'):
                z = harita.zemin_z; harita.L[:] = 0; harita.zemin_z = z; gez.mod_ayarla('BEKLE', simdi); print("Harita silindi")
    except KeyboardInterrupt:
        pass
    finally:
        robot.gonder('S', True)
        try:
            if yer_tanindi:
                harita.kaydet(npz_yol)
                zed.disable_positional_tracking(alan_yol)      # alan hafızasını da yazar
                print("Kaydedildi:", npz_yol, alan_yol)
            else:
                print("Yer tanınmadığı için kayıt yapılmadı (eski harita korundu).")
        except Exception as e:
            print("Kayıt hatası:", e)
        robot.kapat(); zed.close(); log.close()
        cv2.destroyAllWindows()
        print("Kapatıldı.")


if __name__ == '__main__':
    main()
