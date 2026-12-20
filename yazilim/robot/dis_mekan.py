# -*- coding: utf-8 -*-
"""ALTAY RS-1 dış mekan sürüşü: GPS + ZED konum birleştirme, rota takibi, kaldırım takibi, yol kaydı.

Nasıl çalışır
  1. KONUM: GPS (NEO-6M) konumu 2 ile 5 m oynar ve robotun hangi yöne baktığını söylemez (pusula yok).
     ZED'in görsel odometrisi kısa mesafede santim doğruluğunda ama nereden başladığını ve kuzeyi bilmez.
     İkisi birleştirilir: robot yürüdükçe ZED'in çizdiği iz ile GPS'in çizdiği iz üst üste oturtulur
     (en küçük kareler ile döndürme + kaydırma). Böylece kuzeye göre yön ve konum bulunur; GPS'in oynaması
     ZED izinin düzgünlüğüyle bastırılır. İlk 6 m bu yüzden "hizalama": robot kaldırımda düz ilerler.
  2. ROTA: dis_veri.rota_bul ile çizilen / kaydedilen yollar üstünden hedef yere en kısa yol.
  3. SÜRÜŞ: rota üstünde 2.5 m ilerideki noktaya doğru dönülür (pure pursuit). Kaldırım görünüyorsa
     (kaldirim_algila.py) robot kaldırımın ortasına ve yönüne göre sürülür; GPS sadece genel yönü ve
     dönülecek köşeleri belirler. Köşelerde (rota 35 dereceden fazla dönüyorsa) sadece rota izlenir.
  4. ENGEL: ZED derinliğinde önündeki koridorda 0.9 m'den yakın engel ya da Arduino ön sonar freni varsa durur.
     6 sn kalkmazsa boş olan yana (ZED'e göre) 35 derece dönüp 1.5 m ilerler, sonra rotaya geri döner.
  5. KAYIT: robot kumandayla sürülürken GPS izi her 1 m'de bir kaydedilir, bitince yol olarak eklenir.

surucu_kol.py RosKopru içinde çalışır; ROS olmadan da (testte) KonumBirlestir ve Surucu sınıfları kullanılabilir.
"""
import json
import math
import os
import threading
import time

import dis_veri as dv

# ---- konum birleştirme ----
HIZALAMA_M = 10.0
PENCERE_M = 40.0         # m, son bu kadar yolun eşleşmeleri kullanılır (ZED kayması zamanla düzeltilir)
YAKIN_AGIRLIK_M = 25.0   # m, eski eşleşmelerin ağırlığı bu ölçekte azalır
ESLESME_ARALIK = 0.3     # m, robot bu kadar ilerledikçe bir GPS-ZED eşleşmesi eklenir
HDOP_EN_COK = 5.0        # bundan kötü GPS ölçümü kullanılmaz
ODOM_SICRAMA = 1.5       # m, ZED odometrisi tek adımda bu kadar sıçrarsa (izleme sıfırlandı) hizalama baştan

# ---- sürüş ----
V_DIS = 0.40             # m/s, düz yolda hız
V_YAVAS = 0.30
ILERI_BAK = 2.5          # m, pure pursuit bakış mesafesi
W_EN_COK = 0.8           # rad/s
YERINDE_DON_ACI = math.radians(60)
DONUS_W = 0.6
KALDIRIM_GUVEN = 0.45    # kaldırım bundan güvenilirse sürüşe katılır
K_KAYMA, K_ACI = 0.8, 1.0
VIRAJ_ACI = math.radians(35)
VIRAJ_BAK = 4.0          # m, bu kadar ileride rota bu açıdan fazla dönüyorsa viraj
KALDIRIM_ROTA_FARK = math.radians(30)
DUZELTME_KAZANC = 0.01    # her 0.1 sn'de düzeltmenin yaklaşma oranı (~10 sn'de oturur)
DUZELTME_EN_COK = 8.0     # m
DUZELTME_ACI = math.radians(30)   # kaldırımın yönü rotadan bu kadar farklıysa kaldırım izlenmez
ENGEL_DUR = 0.9          # m
ENGEL_YAVAS = 2.0
ENGEL_BEKLE = 6.0        # s, engel kalkmazsa etrafından dolaşılır
KACIS_DONUS = math.radians(35)
KACIS_ILERI = 1.5
KACIS_GERI = 0.4
KACIS_HAK = 4
YOL_KAPALI_SN = 45.0
VARDI_M = 2.5
ILERLEME_SN = 25.0       # s, kalan mesafe bu sürede 1 m azalmazsa ilerleyemiyor
TAKILMA_SN = 4.0         # s, ileri sürülürken ZED'e göre hiç ilerlemiyorsa takılmış
HIZALAMA_EN_COK = 20.0   # m, bu kadar gidip hizalanamazsa dur
KALDIRIM_ESKI = 1.5      # s, kaldırım / derinlik verisi bundan eskiyse kör sayılır: dur
GPS_YOK_EN_COK = 40.0    # m, GPS kesikken ZED'le en fazla bu kadar gidilir
KAYIT_ARALIK = 1.0       # m
ROTA_DOSYASI = "/tmp/altay_dis_rota.json"


def aci_farki(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi


def pusula(yaw):
    """ENU yaw (doğu 0, sola +) -> pusula açısı (kuzey 0, saat yönü), derece"""
    return round((90.0 - math.degrees(yaw)) % 360.0, 1)


# ---------------- GPS + ZED birleştirme ----------------
class KonumBirlestir:
    def __init__(self):
        self.ref = None              # (lat, lon) yerel ENU başlangıcı
        self.eslesme = []            # [(s, ox, oy, gx, gy, w)]  s: ZED'e göre yol (m)
        self.odom = []               # [(t, x, y, yaw)] son 3 sn
        self.s = 0.0                 # ZED'e göre toplam yol
        self.son_es_s = -1e9
        self.donusum = None          # (teta, tx, ty)
        self.rms = None
        self.gps_son = None          # (t, x, y, hdop)
        self.sifirlandi = 0          # odometri kaç kez sıçradı

    # --- girişler ---
    def odom_ekle(self, t, x, y, yaw):
        if self.odom:
            _, px, py, _ = self.odom[-1]
            adim = math.hypot(x - px, y - py)
            if adim > ODOM_SICRAMA:
                self.eslesme, self.donusum, self.rms = [], None, None
                self.sifirlandi += 1
                self.odom = []
                adim = 0.0
            self.s += adim
        self.odom.append((t, x, y, yaw))
        while self.odom and t - self.odom[0][0] > 3.0:
            self.odom.pop(0)

    def _odom_an(self, t):
        o = self.odom
        if not o or t < o[0][0] - 0.3 or t > o[-1][0] + 0.5:
            return None
        if t >= o[-1][0]:
            return o[-1][1:3]
        for i in range(len(o) - 1, 0, -1):
            if o[i - 1][0] <= t <= o[i][0]:
                a, b = o[i - 1], o[i]
                k = (t - a[0]) / max(1e-6, b[0] - a[0])
                return a[1] + (b[1] - a[1]) * k, a[2] + (b[2] - a[2]) * k
        return o[0][1:3]

    def gps_ekle(self, t, lat, lon, hdop):
        if hdop is not None and hdop > HDOP_EN_COK:
            return
        if self.ref is None:
            self.ref = (lat, lon)
        gx, gy = dv.enu(lat, lon, self.ref)
        self.gps_son = (t, gx, gy, hdop or 2.0)
        o = self._odom_an(t)
        if o is None or self.s - self.son_es_s < ESLESME_ARALIK:
            return
        self.son_es_s = self.s
        w = 1.0 / max(0.8, hdop or 2.0) ** 2
        self.eslesme.append((self.s, o[0], o[1], gx, gy, w))
        self.eslesme = [e for e in self.eslesme if self.s - e[0] <= PENCERE_M][-800:]
        self._hesapla()

    # --- hesap ---
    def _uydur(self, es):
        W = sum(e[5] for e in es)
        mox = sum(e[5] * e[1] for e in es) / W; moy = sum(e[5] * e[2] for e in es) / W
        mgx = sum(e[5] * e[3] for e in es) / W; mgy = sum(e[5] * e[4] for e in es) / W
        sxx = sum(e[5] * (e[1] - mox) * (e[3] - mgx) for e in es)
        sxy = sum(e[5] * (e[1] - mox) * (e[4] - mgy) for e in es)
        syx = sum(e[5] * (e[2] - moy) * (e[3] - mgx) for e in es)
        syy = sum(e[5] * (e[2] - moy) * (e[4] - mgy) for e in es)
        teta = math.atan2(sxy - syx, sxx + syy)
        c, s = math.cos(teta), math.sin(teta)
        return teta, mgx - (c * mox - s * moy), mgy - (s * mox + c * moy)

    def _artik(self, d, e):
        teta, tx, ty = d
        c, s = math.cos(teta), math.sin(teta)
        return math.hypot(c * e[1] - s * e[2] + tx - e[3], s * e[1] + c * e[2] + ty - e[4])

    def _hesapla(self):
        es = self.eslesme
        if len(es) < 8:
            return
        ox = [e[1] for e in es]; oy = [e[2] for e in es]
        if math.hypot(max(ox) - min(ox), max(oy) - min(oy)) < HIZALAMA_M:
            if self.donusum is None:
                return
        agirlikli = [(e[0], e[1], e[2], e[3], e[4], e[5] * math.exp(-(self.s - e[0]) / YAKIN_AGIRLIK_M)) for e in es]
        d = self._uydur(agirlikli)
        artik = [self._artik(d, e) for e in agirlikli]
        rms = math.sqrt(sum(a * a * e[5] for a, e in zip(artik, agirlikli)) / sum(e[5] for e in agirlikli))
        iyi = [e for a, e in zip(artik, agirlikli) if a <= 2.5 * rms + 1.5]
        if len(iyi) >= 8 and len(iyi) < len(agirlikli):
            d = self._uydur(iyi)
            artik = [self._artik(d, e) for e in iyi]
            rms = math.sqrt(sum(a * a * e[5] for a, e in zip(artik, iyi)) / sum(e[5] for e in iyi))
        self.donusum, self.rms = d, rms

    # --- çıktılar ---
    @property
    def hizali(self):
        return self.donusum is not None

    def poz(self):
        """(x, y, yaw) ENU ya da None (hizalanmadı / odometri yok)"""
        if self.donusum is None or not self.odom:
            return None
        teta, tx, ty = self.donusum
        _, x, y, yaw = self.odom[-1]
        c, s = math.cos(teta), math.sin(teta)
        return c * x - s * y + tx, s * x + c * y + ty, aci_farki(yaw + teta, 0.0)

    def konum_latlon(self):
        """En iyi konum: hizalıysa birleştirilmiş, değilse ham GPS"""
        if self.ref is None:
            return None
        p = self.poz()
        if p is not None:
            return dv.latlon(p[0], p[1], self.ref)
        if self.gps_son is not None:
            return dv.latlon(self.gps_son[1], self.gps_son[2], self.ref)
        return None

    def hizalama_yolu(self):
        """hizalama için şimdiye kadar biriken ZED yolu (m)"""
        if not self.eslesme:
            return 0.0
        return self.s - self.eslesme[0][0]


# ---------------- rota takibi ----------------
class Surucu:
    """Saf hesap: tick() her 0.1 sn çağrılır, (v, w) ve durum döner. ROS'a bağlı değil (benzetimle test edilir)."""

    def __init__(self, gunluk=None, ses=None):
        self.gunluk = gunluk or (lambda m, s="bilgi": None)
        self.ses = ses or (lambda ad: None)
        self.asama = 'BEKLE'
        self.rota = None             # [(x, y)] ENU
        self.rota_ll = None
        self.hedef_ad = None
        self.toplam = 0.0
        self.kalan = None
        self.mesaj = ''
        self.i = 0
        self.kacis = None
        self.kacis_say = 0
        self.engel_bas = None
        self.ilerleme = None         # (t, kalan)
        self.hiz_iz = []             # [(t, s_odom)]
        self.hizalama_bas = None
        self.gps_kayip_s = None
        self.bitti_mesaj = None
        self._son_v = 0.0
        self.duz = (0.0, 0.0, 0.0)     # kaldırım izlenirken bulunan konum (dx, dy) ve yön düzeltmesi

    # --- başlat / durdur ---
    def basla(self, rota_xy, rota_ll, hedef_ad, birlestir):
        self.rota, self.rota_ll, self.hedef_ad = rota_xy, rota_ll, hedef_ad
        self.toplam = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(rota_xy, rota_xy[1:]))
        self.i = 0; self.kacis = None; self.kacis_say = 0; self.engel_bas = None
        self.ilerleme = None; self.hiz_iz = []; self.gps_kayip_s = None; self.bitti_mesaj = None
        self.kalan = self.toplam
        self.duz = (0.0, 0.0, 0.0)
        if birlestir.hizali:
            self.asama = 'GIT'
        else:
            self.asama = 'HIZALA'; self.hizalama_bas = birlestir.s
            self.gunluk("Yön bulunuyor: robot yol kenarında düz ilerleyecek (GPS ile ZED izi eşleşiyor)", "bilgi")

    def durdur(self, mesaj=None):
        if self.asama not in ('BEKLE',):
            self.bitti_mesaj = mesaj
        self.asama = 'BEKLE'; self.kacis = None

    @property
    def gidiyor(self):
        return self.asama in ('HIZALA', 'GIT', 'ENGEL', 'KACIS')

    # --- yardımcılar ---
    def _izdus(self, x, y):
        """robotun rota üstündeki izdüşümü: (segment, oran, yanal uzaklık). Sadece ilerideki birkaç segmente bakılır"""
        r = self.rota
        en = (1e18, self.i, 0.0)
        for k in range(self.i, min(len(r) - 1, self.i + 8)):
            (ax, ay), (bx, by) = r[k], r[k + 1]
            dx, dy = bx - ax, by - ay
            L2 = dx * dx + dy * dy or 1e-9
            u = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
            d = math.hypot(ax + u * dx - x, ay + u * dy - y)
            if d < en[0] - 1e-6:
                en = (d, k, u)
        return en[1], en[2], en[0]

    def _yuru(self, k, u, mesafe):
        """rota üstünde (k, u) noktasından 'mesafe' kadar ileri: (x, y, segment yönü)"""
        r = self.rota
        while True:
            (ax, ay), (bx, by) = r[k], r[k + 1]
            L = math.hypot(bx - ax, by - ay) or 1e-9
            kalan_seg = (1 - u) * L
            if mesafe <= kalan_seg or k == len(r) - 2:
                uu = min(1.0, u + mesafe / L)
                return ax + (bx - ax) * uu, ay + (by - ay) * uu, math.atan2(by - ay, bx - ax)
            mesafe -= kalan_seg; k += 1; u = 0.0

    def _kalan(self, k, u):
        r = self.rota
        (ax, ay), (bx, by) = r[k], r[k + 1]
        d = (1 - u) * math.hypot(bx - ax, by - ay)
        for j in range(k + 1, len(r) - 1):
            d += math.hypot(r[j + 1][0] - r[j][0], r[j + 1][1] - r[j][1])
        return d

    @staticmethod
    def _kaldirim_w(kd):
        return max(-W_EN_COK, min(W_EN_COK, K_KAYMA * kd['kayma'] + K_ACI * kd['aci']))

    # --- ana hesap ---
    def tick(self, simdi, birlestir, kd, fren, gps_var):
        """kd: kaldırım sözlüğü ('t' zamanlı) ya da None. Döner (v, w)"""
        if not self.gidiyor:
            return 0.0, 0.0
        kd_taze = kd is not None and simdi - kd.get('t', 0) < KALDIRIM_ESKI
        if not kd_taze:
            self.mesaj = "Kamera / yol algılama verisi gelmiyor: robot bekliyor (önünü göremiyor)"
            return 0.0, 0.0
        kaldirim_iyi = kd.get('kayma') is not None and kd.get('guven', 0) >= KALDIRIM_GUVEN
        engel = kd.get('engel_m')
        on_dolu = fren or (engel is not None and engel < ENGEL_DUR)
        # takılma: ileri sürülüyor ama ZED'e göre ilerlemiyor
        self.hiz_iz.append((simdi, birlestir.s))
        self.hiz_iz = [h for h in self.hiz_iz if simdi - h[0] <= TAKILMA_SN + 0.5]

        if self.asama == 'KACIS':
            self.ilerleme = None                        # dolaşırken ilerleme sayacı işlemez
            return self._kacis_tick(simdi, birlestir, kd, on_dolu)

        if self.asama == 'HIZALA':
            if birlestir.hizali:
                self.asama = 'GIT'
                self.gunluk(f"Yön bulundu (GPS ile ZED izi {birlestir.rms:.1f} m içinde örtüşüyor): rota başlıyor", "basari")
                self.ses('tanindi')
            else:
                gidilen = birlestir.s - self.hizalama_bas
                if gidilen > HIZALAMA_EN_COK:
                    self._bitir('HATA', f"{HIZALAMA_EN_COK:.0f} m gidildi ama yön bulunamadı (GPS zayıf olabilir)")
                    return 0.0, 0.0
                if not gps_var:
                    self.mesaj = "Hizalama için GPS bekleniyor"
                    return 0.0, 0.0
                if on_dolu:
                    self.mesaj = "Hizalama: önde engel, bekliyor"
                    return 0.0, 0.0
                self.mesaj = f"Yön bulunuyor: düz ilerliyor ({gidilen:.1f} / {HIZALAMA_M:.0f} m)"
                w = self._kaldirim_w(kd) if kaldirim_iyi else 0.0
                return V_YAVAS, w

        poz = birlestir.poz()
        if poz is None:
            self.asama = 'HIZALA'; self.hizalama_bas = birlestir.s
            self.gunluk("ZED konum takibi sıfırlandı: yön yeniden bulunuyor", "uyari")
            return 0.0, 0.0
        x, y, yaw = poz[0] + self.duz[0], poz[1] + self.duz[1], aci_farki(poz[2] + self.duz[2], 0.0)
        # GPS kesintisi: ZED ile sınırlı mesafe
        if gps_var:
            self.gps_kayip_s = None
        else:
            if self.gps_kayip_s is None:
                self.gps_kayip_s = birlestir.s
                self.gunluk("GPS kesildi: bir süre ZED ile devam", "uyari")
            elif birlestir.s - self.gps_kayip_s > GPS_YOK_EN_COK:
                self._bitir('HATA', f"GPS {GPS_YOK_EN_COK:.0f} m'dir yok: durdu")
                return 0.0, 0.0

        k, u, yanal = self._izdus(x, y)
        self.i = k
        self.kalan = self._kalan(k, u)
        hx, hy = self.rota[-1]
        if math.hypot(hx - x, hy - y) < VARDI_M or self.kalan < 0.5:
            self._bitir('VARDI', f"{self.hedef_ad or 'Hedef'} yerine varıldı")
            return 0.0, 0.0
        if self.ilerleme is None or self.ilerleme[1] - self.kalan >= 1.0:
            self.ilerleme = (simdi, self.kalan)
        elif simdi - self.ilerleme[0] > ILERLEME_SN and self.asama == 'GIT':
            self._bitir('HATA', f"{ILERLEME_SN:.0f} sn'dir ilerleyemiyor")
            return 0.0, 0.0

        # ---- engel ----
        if on_dolu:
            if self.engel_bas is None:
                self.engel_bas = simdi
                self.gunluk(f"Önde engel ({'sonar' if fren else '%.1f m' % engel}): bekliyor", "uyari")
            self.asama = 'ENGEL'
            beklenen = simdi - self.engel_bas
            if beklenen > YOL_KAPALI_SN:
                self._bitir('HATA', "Yol kapalı: engel kalkmadı, etrafından da geçilemedi")
                return 0.0, 0.0
            if beklenen > ENGEL_BEKLE and self.kacis_say < KACIS_HAK:
                taraf = self._bos_taraf(kd, aci_farki(math.atan2(self._yuru(k, u, ILERI_BAK)[1] - y,
                                                                 self._yuru(k, u, ILERI_BAK)[0] - x), yaw))
                if taraf is not None:
                    self._kacis_basla(birlestir, taraf, geri=fren)
            self.mesaj = f"Önde engel: {beklenen:.0f} sn'dir bekliyor"
            self.ilerleme = (simdi, self.kalan)
            return 0.0, 0.0
        if self.asama == 'ENGEL':
            self.asama = 'GIT'; self.engel_bas = None
            self.gunluk("Engel kalktı, devam", "bilgi")
        # takıldı mı
        if len(self.hiz_iz) > 5 and simdi - self.hiz_iz[0][0] >= TAKILMA_SN and \
                self.hiz_iz[-1][1] - self.hiz_iz[0][1] < 0.08 and getattr(self, '_son_v', 0) > 0.05:
            self.gunluk("Tekerlek dönüyor ama robot ilerlemiyor (takıldı): geri gelip yandan deneniyor", "uyari")
            taraf = self._bos_taraf(kd, 0.0) or 1
            self._kacis_basla(birlestir, taraf, geri=True)
            self.hiz_iz = []
            return 0.0, 0.0

        # ---- sürüş ----
        tx, ty, _ = self._yuru(k, u, ILERI_BAK)
        _, _, yon_simdi = self._yuru(k, u, 0.0)
        _, _, yon_ileri = self._yuru(k, u, VIRAJ_BAK)
        viraj = abs(aci_farki(yon_ileri, yon_simdi)) > VIRAJ_ACI
        kaldirim_takip = (kaldirim_iyi and not viraj
                          and abs(aci_farki(yaw + kd['aci'], yon_simdi)) < KALDIRIM_ROTA_FARK)
        if kaldirim_takip:
            # Düz kaldırımda: robot kaldırımın ortasından gider, GPS'in yanal hatası önemsizdir. Bu sırada
            # robotun çizilen yolun üstünde olduğu bilindiği için GPS + ZED konumunun yanal kayması ve yön hatası
            # ölçülüp yavaşça düzeltilir: köşeye gelince doğru yerde dönsün.
            ax, ay = self.rota[k]; bx, by = self.rota[k + 1]
            nx, ny = -(by - ay), bx - ax
            L = math.hypot(nx, ny) or 1e-9
            nx, ny = nx / L, ny / L
            capraz = (x - ax) * nx + (y - ay) * ny                      # rotanın solunda +
            hedef_dx, hedef_dy = self.duz[0] - capraz * nx, self.duz[1] - capraz * ny
            a = DUZELTME_KAZANC
            self.duz = (self.duz[0] + a * (hedef_dx - self.duz[0]), self.duz[1] + a * (hedef_dy - self.duz[1]),
                        self.duz[2] + a * aci_farki(yon_simdi - kd['aci'], yaw))
            b = math.hypot(self.duz[0], self.duz[1])
            if b > DUZELTME_EN_COK:
                self.duz = (self.duz[0] * DUZELTME_EN_COK / b, self.duz[1] * DUZELTME_EN_COK / b, self.duz[2])
            self.duz = (self.duz[0], self.duz[1], max(-DUZELTME_ACI, min(DUZELTME_ACI, self.duz[2])))
            v = V_DIS
            if engel is not None and engel < ENGEL_YAVAS:
                v = V_YAVAS
            w = self._kaldirim_w(kd)
            self.mesaj = f"Yol kenarı izleniyor · gidilecek çizgi {kd['kayma']:+.1f} m"
            self._son_v = v
            return v, w
        alfa = aci_farki(math.atan2(ty - y, tx - x), yaw)
        if abs(alfa) > YERINDE_DON_ACI:
            self.mesaj = "Rotaya dönüyor"
            self._son_v = 0.0
            return 0.0, math.copysign(DONUS_W, alfa)
        v = (V_YAVAS if viraj else V_DIS) * max(0.5, math.cos(alfa))
        w = 2.0 * v * math.sin(alfa) / ILERI_BAK
        if engel is not None and engel < ENGEL_YAVAS:
            v = min(v, V_YAVAS)
        w = max(-W_EN_COK, min(W_EN_COK, w))
        self.mesaj = ("Köşe: rota izleniyor" if viraj else "Rota izleniyor (yol kenarı görünmüyor)") + f" · rotadan {yanal:.1f} m"
        self._son_v = v
        return v, w

    def _bos_taraf(self, kd, tercih):
        sol, sag = kd.get('sol_bos_m'), kd.get('sag_bos_m')
        sol_bos = sol is None or sol > 1.5
        sag_bos = sag is None or sag > 1.5
        if sol_bos and sag_bos:
            return 1 if tercih >= 0 else -1
        if sol_bos:
            return 1
        if sag_bos:
            return -1
        return None

    def _kacis_basla(self, birlestir, taraf, geri=False):
        _, _, yaw0 = birlestir.odom[-1][1:] if birlestir.odom else (0, 0, 0)
        self.kacis_say += 1
        self.kacis = {'asama': 'GERI' if geri else 'DON', 's0': birlestir.s, 'yol_yaw': yaw0,
                      'yaw': aci_farki(yaw0 + taraf * KACIS_DONUS, 0.0), 'taraf': taraf}
        self.asama = 'KACIS'
        self.gunluk(f"Engelin {'solundan' if taraf > 0 else 'sağından'} dolaşılıyor ({self.kacis_say}/{KACIS_HAK})", "bilgi")

    def _kacis_tick(self, simdi, birlestir, kd, on_dolu):
        k = self.kacis
        yaw = birlestir.odom[-1][3] if birlestir.odom else 0.0
        self.mesaj = "Engelin etrafından dolaşıyor"
        if k['asama'] == 'GERI':
            if birlestir.s - k['s0'] >= KACIS_GERI:
                k['asama'] = 'DON'
            else:
                self._son_v = 0.0
                return -V_YAVAS, 0.0
        if k['asama'] == 'DON':
            hata = aci_farki(k['yaw'], yaw)
            if abs(hata) < math.radians(8):
                k['asama'] = 'ILERI'; k['s0'] = birlestir.s
            else:
                return 0.0, math.copysign(DONUS_W, hata)
        if k['asama'] in ('ILERI', 'ILERI2'):
            if on_dolu:
                self.asama = 'ENGEL'; self.kacis = None; self.engel_bas = simdi - ENGEL_BEKLE * 0.5
                return 0.0, 0.0
            if birlestir.s - k['s0'] >= KACIS_ILERI:
                if k['asama'] == 'ILERI':                   # yana açıldı: yolun yönüne dönüp engeli geç
                    k['asama'] = 'DUZ'
                else:
                    self.kacis = None; self.asama = 'GIT'; self.engel_bas = None
                    self.gunluk("Engel geçildi, rotaya dönülüyor", "bilgi")
                    return 0.0, 0.0
            else:
                self._son_v = V_YAVAS
                return V_YAVAS, 0.0
        if k['asama'] == 'DUZ':
            hata = aci_farki(k['yol_yaw'], yaw)
            if abs(hata) < math.radians(8):
                k['asama'] = 'ILERI2'; k['s0'] = birlestir.s
                return 0.0, 0.0
            return 0.0, math.copysign(DONUS_W, hata)
        return 0.0, 0.0

    def _bitir(self, sonuc, mesaj):
        self.asama = sonuc
        self.mesaj = mesaj
        self.bitti_mesaj = mesaj
        self.gunluk(mesaj, "basari" if sonuc == 'VARDI' else "hata")
        self.ses('bitti' if sonuc == 'VARDI' else 'hata')


# ---------------- ROS'a bağlı kısım ----------------
class DisMekan:
    """RosKopru içinden kurulur. komut() -> (v, w) ya da None. durum sözlüğüne 'gps' ve 'dis' yazar."""

    def __init__(self, node, panel, durum, tele_al, ses=None):
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
        import gps_okuyucu
        self.panel, self.durum, self.tele_al = panel, durum, tele_al
        self.ses = ses or (lambda ad: None)
        self.kilit = threading.Lock()
        self.b = KonumBirlestir()
        self.s = Surucu(panel.log, self.ses)
        self.kd = None
        self.cmd = (0.0, 0.0)
        self.kayit = None
        self.iz = []                  # robotun son izi (panel için) [(lat, lon)]
        self.rota_no = 0
        self.dosya_t = 0.0
        self.gps = gps_okuyucu.GPS(panel.log)
        self.gps.dinleyiciler.append(self._gps_geldi)
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=5)
        node.create_subscription(Odometry, '/zed/zed_node/odom', self._odom_geldi, qos)
        node.create_subscription(String, '/altay/kaldirim', self._kaldirim_geldi, 10)
        node.create_timer(0.1, self._tick)
        self._rota_yaz()

    # --- ROS / GPS geri çağırmaları ---
    def _odom_geldi(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self.kilit:
            once = self.b.sifirlandi
            self.b.odom_ekle(time.time(), p.x, p.y, yaw)
            if self.b.sifirlandi != once:
                self.panel.log("ZED konum takibi sıçradı: yön yeniden bulunacak", "uyari")

    def _gps_geldi(self, g):
        with self.kilit:
            self.b.gps_ekle(time.time(), g['lat'], g['lon'], g.get('hdop'))

    def _kaldirim_geldi(self, m):
        try:
            d = json.loads(m.data)
            d['t'] = time.time()
            self.kd = d
        except ValueError:
            pass

    # --- istekler (RosKopru'dan) ---
    def git(self, ad):
        yer = dv.yer_bul(ad)
        if yer is None:
            return False, f"Böyle bir dış mekan yeri yok: {ad}"
        with self.kilit:
            bas = self.b.konum_latlon()
        if bas is None:
            return False, "GPS konumu yok: açık havada fix bekle (panelde GPS yeşil olmalı)"
        rota, uzun, not_ = dv.rota_bul(bas, (yer['lat'], yer['lon']))
        if rota is None:
            return False, not_
        with self.kilit:
            ref = self.b.ref
            xy = [dv.enu(a, b, ref) for a, b in rota]
            self.s.basla(xy, rota, yer['ad'], self.b)
            self.rota_no += 1
        self._rota_yaz()
        self.ses('hedef')
        return True, f"{yer['ad']} yerine gidiliyor: {uzun:.0f} m" + (f" ({not_})" if not_ else "")

    def durdur(self, mesaj=None):
        with self.kilit:
            self.s.durdur(mesaj)
            self.cmd = (0.0, 0.0)

    def gidiyor(self):
        return self.s.gidiyor

    def kayit_basla(self, ad="", bas_ad=""):
        with self.kilit:
            self.kayit = {'ad': ad, 'bas_ad': bas_ad, 'noktalar': [], 't': time.time()}
        self.panel.log("Yol kaydı başladı: robotu kumandayla sür, her 1 m'de bir nokta alınıyor", "basari")
        return True, "Kayıt başladı"

    def kayit_bitir(self, son_ad="", iptal=False):
        with self.kilit:
            k, self.kayit = self.kayit, None
        if k is None:
            return False, "Kayıt yok"
        if iptal:
            return True, "Kayıt iptal edildi"
        n = k['noktalar']
        if len(n) < 2:
            return False, "Kayıtta yeterli nokta yok (GPS fix var mıydı, robot yürüdü mü?)"
        ref = n[0]
        xy = dv.sadelestir([dv.enu(a, b, ref) for a, b in n], 0.5)
        tamam, mesaj, no = dv.yol_ekle([dv.latlon(x, y, ref) for x, y in xy], k['ad'] or "", "kayit")
        if tamam and k.get('bas_ad'):
            dv.yer_ekle(k['bas_ad'], *n[0])
            mesaj += f", başlangıç yeri: {k['bas_ad']}"
        if tamam and son_ad:
            dv.yer_ekle(son_ad, *n[-1])
            mesaj += f", bitiş yeri: {son_ad}"
        return tamam, mesaj

    # --- ana döngünün kullandığı ---
    def komut(self):
        with self.kilit:
            return self.cmd

    # --- 10 Hz ---
    def _tick(self):
        simdi = time.time()
        try:
            g = self.gps.durum()
            tele = self.tele_al() or {}
            fren = bool(tele.get('fren')) and simdi - tele.get('t', 0) < 1.5
            with self.kilit:
                v, w = self.s.tick(simdi, self.b, self.kd, fren, g['var'])
                self.cmd = (v, w)
                konum = self.b.konum_latlon()
                poz = self.b.poz()
                if konum is not None and (not self.iz or dv.mesafe(self.iz[-1], konum) >= 1.0):
                    self.iz.append(konum); self.iz = self.iz[-400:]
                if self.kayit is not None and konum is not None and (self.b.hizali or (g['var'] and (g['hdop'] or 9) < HDOP_EN_COK)):
                    n = self.kayit['noktalar']
                    if not n or dv.mesafe(n[-1], konum) >= KAYIT_ARALIK:
                        n.append(konum)
            kd = self.kd if self.kd and simdi - self.kd.get('t', 0) < KALDIRIM_ESKI else None
            kay = self.kayit
            self.durum['gps'] = {'var': g['var'], 'fix': g['fix'], 'uydu': g['uydu'], 'hdop': g['hdop'],
                                 'lat': g['lat'], 'lon': g['lon'], 'port': g['port'], 'hata': g['hata'], 'hz': g['hz']}
            self.durum['dis'] = {
                'asama': self.s.asama, 'hedef': self.s.hedef_ad, 'mesaj': self.s.mesaj,
                'kalan_m': None if self.s.kalan is None else round(self.s.kalan, 1), 'toplam_m': round(self.s.toplam, 1),
                'hizali': self.b.hizali, 'hizalama_m': round(self.b.hizalama_yolu(), 1),
                'uyum_m': None if self.b.rms is None else round(self.b.rms, 2),
                'konum': [round(konum[0], 7), round(konum[1], 7)] if konum else None,
                'yon': pusula(poz[2]) if poz else None,
                'kaldirim': None if kd is None else {k_: kd.get(k_) for k_ in ('kayma', 'aci', 'guven', 'engel_m', 'oran', 'onu')},
                'kayit': None if kay is None else {'ad': kay['ad'], 'nokta': len(kay['noktalar']),
                                                   'sure': int(simdi - kay['t'])},
                'rota_no': self.rota_no, 'veri_imza': dv.imza(),
            }
            if simdi - self.dosya_t > 2.0:
                self._rota_yaz()
        except Exception as e:
            with self.kilit:
                self.cmd = (0.0, 0.0)
            self.panel.log(f"Dış mekan hatası: {e}", "hata")

    def _rota_yaz(self):
        self.dosya_t = time.time()
        try:
            with self.kilit:
                veri = {'no': self.rota_no, 'rota': self.s.rota_ll if self.s.gidiyor else None,
                        'iz': list(self.iz), 'kayit': list(self.kayit['noktalar']) if self.kayit else None}
            gecici = ROTA_DOSYASI + ".tmp"
            with open(gecici, "w") as f:
                json.dump(veri, f)
            os.replace(gecici, ROTA_DOSYASI)
        except OSError:
            pass
