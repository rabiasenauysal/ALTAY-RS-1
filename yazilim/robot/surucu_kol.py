# -*- coding: utf-8 -*-
"""
ALTAY RS-1  SÜRÜCÜ + OTONOM (her şey kumandadan, izleme web panelden)

surucu_kol_launcher.py içinden ÜÇGEN ile başlar. Laptop robotun üstündeyken klavyeye gerek yok.

KUMANDA (PS4)
  sol analog     elle sürüş (otonom açıksa anında kapanır, robot sende)
  ÜÇGEN          KEŞİF aç / kapat  (robot atölyeyi kendisi gezip haritalar, bitince kaydeder)
  KARE           SERBEST DOLAŞ aç / kapat  (haritadaki boş yerlere rastgele gider)
  DAİRE          otonomu DURDUR
  OPTIONS        haritayı kaydet (ROS modunda: RTAB-Map düzgünce kapanıp aynı haritayla açılır, 10 ile 20 sn)
  X              kilidi aç
  L1 / R1        elle sürüş hız kademesi
  SHARE 2 sn     sürücüyü kapat (harita kaydedilir, launcher yeniden ÜÇGEN bekler)
  Her mod değişiminde laptoptan kısa bir ses çalar.

WEB PANEL (telefondan http://<laptop-ip>:8000)
  kamera, harita, robotun yolu, otonom durumu, sensörler; KEŞİF / DOLAŞ / DUR / KAYDET / YENİ HARİTA düğmeleri,
  haritaya dokununca robot oraya gider. ACİL DURDUR otonomu da kapatır.

ZED yoksa ya da açılamazsa elle sürüş aynen çalışır, panel kendi kamerasını kullanır.
Elle sürerken de harita çıkarılmaya devam eder: istersen atölyeyi kolla gezdirerek de haritalayabilirsin.
"""
import json
import math
import os
import select
import socket
import sys
import threading
import time
import urllib.request

import numpy as np
import pygame

BURASI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BURASI)
import altay_nav as nav                      # noqa: E402  (aynı klasörde)
import harita_yonetim as hy                  # noqa: E402  (harita listesi, yerler, konum durumu)

try:
    import cv2
except ImportError:
    cv2 = None
try:
    import sounddevice as sd
except Exception:
    sd = None

# --- AYARLAR ---
BD_ADDR = "00:18:91:D6:96:3A"
PORT = 1

ILERI_GERI_TERS = False
TEKRAR_SN = 0.2              # elle sürüşte komut tekrar aralığı
OTONOM_TEKRAR_SN = 0.1       # otonomda M paketi tekrar aralığı
ESIK = 0.35

# PS4 kolu tuş numaraları (surucu_kol_launcher.py ile aynı düzen)
KILIT_TUSU = 0       # X
DUR_TUSU = 1         # daire
DOLAS_TUSU = 2       # kare
KESIF_TUSU = 3       # üçgen
CIKIS_TUSU = 4       # share (2 sn basılı tut)
KAYDET_TUSU = 6      # options
HIZ_AZALT_TUS = 9    # L1
HIZ_ARTIR_TUS = 10   # R1
CIKIS_SN = 2.0

TUS_GOSTER = False   # True: basılan tuş numaraları yazılır (tuşlar farklı çıkarsa yukarıyı düzelt)

PANEL = "http://localhost:8000"
WEB_PANEL_ARALIK = 0.2
KAMERA_ARALIK = 0.12         # panele kamera karesi (saniyede ~8)
HARITA_ARALIK = 0.5          # panele harita resmi
ZED_KOPMA_SN = 2.0           # bu kadar sn kare gelmezse ZED koptu say
ZED_YENIDEN_SN = 5.0         # kopan ZED bu aralıkla yeniden denenir
SENSOR_KOPMA_SN = 1.5        # otonomda Arduino'dan bu kadar sn veri gelmezse otonom durur
HARITA_ADI = os.path.join(BURASI, "atolye")      # atolye_harita.npz + atolye.area
# ROS modu: altay_baslat.sh ALTAY_ROS=1 ile başlatır. ZED'i ROS kullandığı için bu program ZED'e hiç dokunmaz.
ROS_MODU = os.environ.get("ALTAY_ROS") == "1"

KOMUT_METINLERI = {'F': "İLERİ ", 'B': "GERİ  ", 'L': "SOL   ", 'R': "SAĞ   ", 'S': "DUR   "}
HIZ_HARFLERI = {1: 'V1', 2: 'V2', 3: 'V3', 4: 'V4', 5: 'V5'}
MOD_ADI = {'BEKLE': 'BEKLE', 'KESIF': 'KEŞİF', 'DOLAS': 'SERBEST DOLAŞ', 'HEDEF': 'HEDEFE GİDİŞ', 'KONUM': 'KONUM ARIYOR',
           'GARSON': 'GARSON', 'DIS': 'DIŞ MEKAN'}


# ---------------- SES ----------------
SESLER = {
    'kesif': [(523, .10), (659, .10), (784, .16)],
    'dolas': [(659, .10), (784, .16)],
    'hedef': [(784, .12)],
    'dur': [(523, .12), (392, .20)],
    'kayit': [(880, .07), (880, .07)],
    'bitti': [(784, .10), (659, .10), (523, .22)],
    'tanindi': [(660, .08), (990, .14)],
    'hata': [(220, .20), (180, .30)],
}


def ses(ad):
    if sd is None or ad not in SESLER:
        return
    try:
        sr = 44100; parca = []
        for f, s_ in SESLER[ad]:
            t = np.linspace(0, s_, int(sr * s_), False)
            parca += [0.3 * np.sin(2 * np.pi * f * t), np.zeros(int(sr * 0.04))]
        sd.play(np.concatenate(parca).astype(np.float32), sr)     # beklemez
    except Exception:
        pass


def cm_yaz(deger):
    return "  ---  " if deger < 0 else f"{deger:4d} cm"


def gonder(sock, metin):
    try:
        sock.send(metin.encode('utf-8'))
        return True
    except OSError:
        return False


def post(yol, veri, tur='application/json', zaman=0.5):
    req = urllib.request.Request(PANEL + yol, data=veri, headers={'Content-Type': tur})
    with urllib.request.urlopen(req, timeout=zaman) as r:
        return r.read()


# ---------------- WEB PANEL (arka planda, sürüş beklemez) ----------------
class WebPanel:
    def __init__(self):
        self.kilit = threading.Lock()
        self.telemetri = {}
        self.loglar = []
        self.acil_dur = False
        self.kilit_istegi = False
        self.komutlar = []           # panelden gelen otonom komutları
        self.bagli = False
        self.kare = None; self.kare_yeni = False
        self.harita = None; self.harita_yeni = False
        threading.Thread(target=self._dongu, daemon=True).start()
        threading.Thread(target=self._resim_dongu, daemon=True).start()

    def log(self, mesaj, seviye="bilgi"):
        with self.kilit:
            self.loglar.append({"m": mesaj, "s": seviye})
            if len(self.loglar) > 80:
                del self.loglar[0]

    def guncelle(self, **veri):
        with self.kilit:
            self.telemetri.update(veri)

    def kilit_istegi_al(self):
        with self.kilit:
            v, self.kilit_istegi = self.kilit_istegi, False
            return v

    def komutlari_al(self):
        with self.kilit:
            k, self.komutlar = self.komutlar, []
            return k

    def kare_ver(self, jpeg):
        with self.kilit:
            self.kare, self.kare_yeni = jpeg, True

    def harita_ver(self, jpeg):
        with self.kilit:
            self.harita, self.harita_yeni = jpeg, True

    def kamera_birak(self):
        """Panel ZED'i kendi okuyorsa bıraksın (ZED SDK açabilsin)"""
        try:
            post('/api/kamera_birak', b'{}')
        except Exception:
            pass

    def _dongu(self):
        while True:
            time.sleep(WEB_PANEL_ARALIK)
            with self.kilit:
                paket = dict(self.telemetri)
                giden, self.loglar = self.loglar, []
            paket["loglar"] = giden
            try:
                yanit = json.loads(post('/api/telemetri', json.dumps(paket).encode('utf-8')).decode('utf-8'))
                with self.kilit:
                    self.bagli = True
                    self.acil_dur = bool(yanit.get("acil_dur"))
                    if yanit.get("kilit_ac"):
                        self.kilit_istegi = True
                    self.komutlar += yanit.get("komutlar") or []
            except Exception:
                with self.kilit:
                    self.bagli = False
                    self.loglar = giden + self.loglar
                    self.acil_dur = False
                time.sleep(1.0)

    def _resim_dongu(self):
        while True:
            time.sleep(0.03)
            with self.kilit:
                kare = self.kare if self.kare_yeni else None
                harita = self.harita if self.harita_yeni else None
                self.kare_yeni = self.harita_yeni = False
            try:
                if kare is not None:
                    post('/api/kare', kare, 'image/jpeg')
                if harita is not None:
                    post('/api/harita', harita, 'image/jpeg')
            except Exception:
                time.sleep(1.0)


# ---------------- OTONOM (ayrı thread: ZED + harita + yol) ----------------
class RobotKukla:
    """altay_nav.alan_kaydet robot.gonder çağırıyor; asıl gönderimi ana döngü yapıyor"""
    def gonder(self, *a, **k):
        pass


class Otonom:
    def __init__(self, panel):
        self.panel = panel
        self.kilit = threading.Lock()
        self.istekler = []
        self.cikis, self.cikis_t = (0, 0), 0.0
        self.tele = {'on': -1, 'sol': -1, 'sag': -1, 'kapak': None, 'fren': 0, 't': 0.0}
        self.harita = nav.Harita()
        self.gez = nav.Gezgin(self.harita)
        self.cizici = nav.HaritaCizici()
        self.zed = None
        self.sl = None
        self.yuklu = False
        self.yer_tanindi = True
        self.olc_istek = True
        self.durum = {'zed': 'KAPALI', 'izleme': '-', 'mod': 'BEKLE', 'nav_durum': '-', 'nav_mesaj': '',
                      'kayit': '', 'on_zed': None, 'konum': None}
        self.kapan = False
        self.koptu_t = None
        self.bitti_olay = threading.Event()
        self.th = threading.Thread(target=self._dongu, daemon=True)
        self.th.start()

    # ---- ana döngünün kullandıkları ----
    def istek(self, *a):
        with self.kilit:
            self.istekler.append(a)

    def aktif(self):
        return self.gez.mod != 'BEKLE'

    def komut(self):
        with self.kilit:
            if time.time() - self.cikis_t < 0.35:
                return self.cikis
        return None

    def kapat(self):
        self.kapan = True
        self.th.join(timeout=25)

    # ---- ZED ----
    def _zed_ac(self, sessiz=False):
        if self.sl is None:
            try:
                import pyzed.sl as sl
            except ImportError:
                self.durum['zed'] = 'YOK'
                self.panel.log("pyzed bulunamadı: otonom kapalı, elle sürüş çalışır", "uyari")
                return False
            self.sl = sl; nav.sl = sl
        npz, alan = HARITA_ADI + "_harita.npz", HARITA_ADI + ".area"
        self.yuklu = os.path.exists(npz) and os.path.exists(alan)
        self.durum['zed'] = 'AÇILIYOR'
        self.panel.kamera_birak()
        time.sleep(1.5)
        for deneme in range(1 if sessiz else 3):
            try:
                self.zed = nav.zed_ac(alan if self.yuklu else None)
                break
            except RuntimeError as e:
                if not sessiz:
                    self.panel.log(f"{e} (deneme {deneme + 1}/3)", "uyari")
                self.panel.kamera_birak()
                time.sleep(2.0)
        if self.zed is None:
            if sessiz:
                self.durum['zed'] = 'KOPTU'
                return False
            self.durum['zed'] = 'YOK'
            self.panel.log("ZED açılamadı: otonom kapalı, elle sürüş çalışır. Otonom tuşuna basınca yeniden denenir", "hata")
            ses('hata')
            return False
        self.harita = nav.Harita(); self.gez.h = self.harita
        if self.yuklu:
            self.harita.yukle(npz)
            self.yer_tanindi = False
            self.olc_istek = self.harita.zemin_z is None
            self.panel.log("Kayıtlı harita yüklendi. Robot yerini tanıyana kadar otonom kapalı: kolla yavaşça gezdir", "uyari")
        else:
            self.yer_tanindi = True; self.olc_istek = True
            self.panel.log("Yeni harita başlıyor (kayıtlı harita yok)")
        self.durum['zed'] = 'HAZIR'
        self.panel.log("ZED açıldı, konum takibi başladı", "basari")
        return True

    def _zed_koptu(self):
        """USB bağlantısı gitti: otonomu durdur, ZED'i kapat, birkaç saniyede bir yeniden dene"""
        if self.gez.mod != 'BEKLE':
            self.gez.mod_ayarla('BEKLE', time.time())
        self.panel.log("ZED BAĞLANTISI KOPTU: otonom durdu. USB kablosunu ve laptopun gücünü kontrol et. "
                       f"{ZED_YENIDEN_SN:.0f} sn'de bir yeniden denenecek", "hata")
        ses('hata')
        try:
            self.zed.close()
        except Exception:
            pass
        self.zed = None
        self.koptu_t = time.time()
        self.durum.update(zed='KOPTU', izleme='-', mod='BEKLE', nav_durum='-', on_zed=None, konum=None)

    def _kaydet(self):
        if self.zed is None:
            return
        if not self.yer_tanindi:
            self.durum['kayit'] = 'kaydedilmedi (yer tanınmadı)'
            self.panel.log("Harita kaydedilmedi: robot henüz yerini tanımadı", "uyari"); ses('hata'); return
        self.harita.kaydet(HARITA_ADI + "_harita.npz")
        ok = nav.alan_kaydet(self.zed, HARITA_ADI + ".area", RobotKukla())
        self.durum['kayit'] = time.strftime('%H:%M:%S') + ('' if ok else ' (alan hafızası yazılamadı)')
        self.panel.log("Harita kaydedildi" + ('' if ok else ', ama ZED alan hafızası yazılamadı'), "basari" if ok else "uyari")
        ses('kayit')

    def _yeni_harita(self):
        if self.zed is None:
            return
        self.gez.mod_ayarla('BEKLE', time.time())
        self.zed.disable_positional_tracking()
        if not nav.takip_ac(self.zed, None):
            self.panel.log("Konum takibi yeniden açılamadı", "hata"); ses('hata'); return
        self.harita = nav.Harita(); self.gez.h = self.harita
        self.yuklu, self.yer_tanindi, self.olc_istek = False, True, True
        self.panel.log("Yeni harita: eski harita silindi (dosyalar kaydedince üzerine yazılır)", "uyari")
        ses('dur')

    def _istekleri_isle(self, simdi):
        with self.kilit:
            istekler, self.istekler = self.istekler, []
        for ist in istekler:
            tur = ist[0]
            if self.zed is None:
                if ROS_MODU:
                    if tur != 'mod' or ist[1] != 'BEKLE':
                        self.panel.log("ROS modunda bu düğme henüz çalışmıyor (otonom Nav2 ile gelecek)", "uyari")
                elif tur == 'mod' and ist[1] != 'BEKLE':
                    self._zed_ac()                       # ZED yoksa bir daha dene
                continue
            if tur == 'mod':
                mod = ist[1]
                if mod != 'BEKLE' and not self.yer_tanindi:
                    self.panel.log("Otonom açılmadı: robot önce yerini tanımalı (kolla yavaşça gezdir) ya da YENİ HARİTA", "uyari")
                    ses('hata'); continue
                if mod != 'BEKLE' and self.harita.zemin_z is None:
                    self.panel.log("Otonom açılmadı: kamera yüksekliği ölçülemedi", "uyari"); ses('hata'); continue
                if mod == self.gez.mod:
                    continue
                self.gez.mod_ayarla(mod, simdi)
                self.panel.log(f"MOD: {MOD_ADI.get(mod, mod)}" + (f" ({ist[2]})" if len(ist) > 2 else ''),
                               "basari" if mod != 'BEKLE' else "bilgi")
                ses({'KESIF': 'kesif', 'DOLAS': 'dolas', 'BEKLE': 'dur'}.get(mod))
            elif tur == 'hedef':
                xy = self.cizici.tikla_dunya(ist[1] * nav.HARITA_PX, ist[2] * nav.HARITA_PX)
                if xy is None or not self.yer_tanindi:
                    self.panel.log("Hedef alınamadı (harita yok ya da yer tanınmadı)", "uyari"); continue
                self.gez.mod_ayarla('HEDEF', simdi, tik=xy)
                self.panel.log(f"Hedef: x={xy[0]:.1f} m  y={xy[1]:.1f} m", "basari"); ses('hedef')
            elif tur == 'kaydet':
                self._kaydet()
            elif tur == 'yeni':
                self._yeni_harita()

    def _dongu(self):
        if ROS_MODU:
            self.durum['zed'] = 'ROS'
            self.panel.log("ROS modu: kamera ve harita ROS'tan geliyor, bu program sadece sürüşü yapıyor", "basari")
        else:
            self._zed_ac()
        son_kare = son_harita = 0.0
        onceki_yaw = onceki_t = None
        onceki_mesaj, onceki_izleme = '', None
        cam_h = nav.KAMERA_YUKSEKLIK
        son_grab = time.time()
        while not self.kapan:
            simdi = time.time()
            self._istekleri_isle(simdi)
            if self.zed is None:
                if self.koptu_t and simdi - self.koptu_t > ZED_YENIDEN_SN:     # kopan ZED'i kendiliğinden yeniden dene
                    self.koptu_t = simdi
                    self.panel.log("ZED yeniden açılmaya çalışılıyor...")
                    if self._zed_ac(sessiz=True):
                        self.koptu_t = None; son_grab = time.time(); onceki_yaw = None
                        self.panel.log("ZED geri geldi", "basari"); ses('tanindi')
                time.sleep(0.2); continue
            sl = self.sl
            if not hasattr(self, 'rt'):
                self.rt = sl.RuntimeParameters(); self.res = sl.Resolution(320, 180)
                self.pc, self.im, self.pz, self.sd = sl.Mat(), sl.Mat(), sl.Pose(), sl.SensorsData()
            if self.zed.grab(self.rt) != sl.ERROR_CODE.SUCCESS:
                with self.kilit:
                    self.cikis, self.cikis_t = (0, 0), time.time()
                if time.time() - son_grab > ZED_KOPMA_SN:
                    self._zed_koptu()
                time.sleep(0.05); continue
            simdi = time.time()
            son_grab = simdi
            self.zed.retrieve_measure(self.pc, sl.MEASURE.XYZ, sl.MEM.CPU, self.res)
            self.zed.retrieve_image(self.im, sl.VIEW.LEFT, sl.MEM.CPU, self.res)
            p = self.pc.get_data()[:, :, :3].reshape(-1, 3)
            p = p[np.isfinite(p).all(axis=1)]
            izleme = nav.izleme_durumu(self.zed, self.pz, self.yuklu and not self.yer_tanindi)
            robot_poz = None
            if izleme == 'OK':
                if not self.yer_tanindi:
                    self.yer_tanindi = True
                    self.panel.log("Robot kayıtlı haritada yerini tanıdı, otonom kullanılabilir", "basari"); ses('tanindi')
                R = nav.quat_rot(self.pz.get_orientation().get())
                t = np.array(self.pz.get_translation(sl.Translation()).get(), float)
                yaw = nav.yaw_al(R)
                pw = p @ R.T + t
                p_lvl = (pw - t) @ nav.rz(-yaw).T
                if self.olc_istek:
                    hh = nav.kamera_yuksekligi_olc(p_lvl)
                    if hh and 0.15 < hh < 0.5:
                        self.panel.log(f"Kamera yüksekliği ölçüldü: {hh:.3f} m", "basari")
                    else:
                        hh = nav.KAMERA_YUKSEKLIK
                        self.panel.log(f"Zemin bulunamadı, kamera yüksekliği {hh:.2f} m alındı", "uyari")
                    self.harita.zemin_z = float(t[2] - hh); self.olc_istek = False
                cam_h = float(t[2] - self.harita.zemin_z)
                mx, my = t[0] - nav.MERKEZ_OFSET * math.cos(yaw), t[1] - nav.MERKEZ_OFSET * math.sin(yaw)
                robot_poz = (float(mx), float(my), yaw)
                donme = 0.0
                if onceki_yaw is not None and simdi > onceki_t:
                    donme = math.degrees(abs(nav.aci_fark(yaw, onceki_yaw))) / (simdi - onceki_t)
                onceki_yaw, onceki_t = yaw, simdi
                if donme < nav.DONME_HIZ_MAX:
                    self.harita.guncelle(pw, t, (mx, my))
            else:
                if self.zed.get_sensors_data(self.sd, sl.TIME_REFERENCE.IMAGE) == sl.ERROR_CODE.SUCCESS:
                    R = nav.quat_rot(self.sd.get_imu_data().get_pose().get_orientation().get())
                else:
                    R = np.eye(3)
                p_lvl = p @ (nav.rz(-nav.yaw_al(R)) @ R).T
                onceki_yaw = None
            a = nav.algila(p_lvl, cam_h)

            sol, sag = self.gez.adim(simdi, robot_poz, a, dict(self.tele))
            with self.kilit:
                self.cikis, self.cikis_t = (sol, sag), time.time()

            # olaylar
            if self.gez.mesaj and self.gez.mesaj != onceki_mesaj:
                seviye = 'basari' if self.gez.mesaj in ('KESIF BITTI', 'HEDEFE VARILDI') else 'uyari'
                self.panel.log("Otonom: " + self.gez.mesaj, seviye)
                if self.gez.mesaj in ('KESIF BITTI', 'HEDEFE VARILDI'):
                    ses('bitti')
            onceki_mesaj = self.gez.mesaj
            if izleme != onceki_izleme and onceki_izleme is not None:
                self.panel.log(f"Konum takibi: {izleme}", "basari" if izleme == 'OK' else "uyari")
            onceki_izleme = izleme
            if self.gez.bitti:
                self.gez.bitti = False; self._kaydet()

            self.durum.update(izleme=izleme if self.yer_tanindi else 'KONUM ARANIYOR', mod=self.gez.mod,
                              nav_durum=self.gez.durum, nav_mesaj=self.gez.mesaj, on_zed=round(a['on'], 2),
                              konum=[round(v, 2) for v in robot_poz[:2]] if robot_poz else None)

            # panele resimler
            if cv2 is not None and simdi - son_kare > KAMERA_ARALIK:
                son_kare = simdi
                self.panel.kare_ver(self._kamera_resmi(self.im.get_data(), a))
            if cv2 is not None and simdi - son_harita > HARITA_ARALIK:
                son_harita = simdi
                img = self.cizici.ciz(self.harita, robot_poz, self.gez)
                self.panel.harita_ver(cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes())

        # kapanış: kaydet ve ZED'i bırak
        if self.zed is not None:
            try:
                if self.yer_tanindi:
                    self.harita.kaydet(HARITA_ADI + "_harita.npz")
                    self.zed.disable_positional_tracking(HARITA_ADI + ".area")
                    self.panel.log("Kapanırken harita kaydedildi", "basari")
            except Exception as e:
                self.panel.log(f"Kapanışta kayıt hatası: {e}", "hata")
            self.zed.close()

    def _kamera_resmi(self, frame, a):
        img = cv2.resize(np.ascontiguousarray(frame[:, :, :3]), (640, 360))
        H, W = img.shape[:2]
        n = len(a['sek'])
        for i, d in enumerate(a['sek'][::-1]):
            x0 = int(i * W / n); x1 = int((i + 1) * W / n) - 2
            boy = int(min(d, nav.BAKIS) / nav.BAKIS * (H * 0.18))
            renk = (0, 200, 0) if d > nav.YAVAS_MESAFE else ((0, 200, 255) if d > nav.DUR_MESAFE else (0, 0, 255))
            cv2.rectangle(img, (x0, H - boy), (x1, H), renk, -1)
        return cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 60])[1].tobytes()


# ---------------- ROS MODU: Nav2 ve keşif köprüsü ----------------
VMAX = 0.70                 # m/s, 255 PWM'de düz hız (107 dev/dk, 125 mm teker)
IZ_ETKIN = 0.80             # m, kızaklı sürüşte etkin iz genişliği (dönüş hesabı için; dönüş az gelirse büyüt)
OTO_MIN_PWM = 115           # otonomda motorun kesin döndüğü en düşük güç (8 Aralık: 90'dı; yüklü robot hafif
                            # virajda ve yavaşlarken duruyor, tekmeyle yeniden kalkıyordu: "biri tutuyormuş gibi")
OTO_DONUS_MIN_PWM = 190     # yerinde dönüşte en düşük güç (lastik yere sürtünüyor)
ILERI_TEKME_PWM = 215       # ileri kalkışta ve takılınca (kablo, eşik) kısa süre verilen güç
ILERI_TEKME_SN = 0.35       # kalkış tekmesi süresi
TAKILMA_HIZ = 0.03          # m/s, ileri istendiği hâlde ölçülen hız bunun altındaysa takılmış sayılır
# ---- kurtulma (Nav2 ilerleyemeyince ultrasoniklere bakıp kendisi kurtulur, sonra aynı hedefi tekrar dener) ----
ITME_SURE = 2.5             # s, ileri komut varken robot bu kadar süre hiç ilerlemezse "önünde göremediği engel var"
                            # (8 Aralık: masa ayağının yere basan T kısmı; ZED ve sonar görmüyor)
CARPMA_ENGEL_ILERI = 0.33   # m, robot merkezinin bu kadar önüne geçici engel konur (ön kenar 0.205 m)
CARPMA_ENGEL_GENIS = 0.20   # m, geçici engelin genişliği (koridoru kapatmasın diye küçük)
CARPMA_DUVAR_UCU = 0.60     # m, robotun önüne bu kadar yakın bir sanal duvar ucu varsa ...
CARPMA_DUVAR_UZAT = 0.30    # m, ... o duvar bu kadar uzatılır (ucundan taşan masa ayağı)
ILERLEME_SURE = 6.0         # s, (12'ydi)
NAV_SESSIZ_SURE = 20.0      # s, Nav2 bu kadar süre robotu hiç sürmezse (yol bulamıyor) hedef ulaşılamaz sayılır
CIKIS_PAY = 0.22            # m, robot merkezi sanal duvara / engele bundan yakınsa "içine girmiş" sayılır: önce dışarı çıkar
HEDEF_KAYDIR_PAY = 0.35     # m, hedef engele bundan yakınsa en yakın açık noktaya kaydırılır ...
HEDEF_KAYDIR_EN_COK = 0.8   # m, ... en fazla bu kadar hedefe giderken bu süre boyunca robot HİÇ kıpırdamazsa (ZED'e göre) kurtulma başlar
TAKILMA_YOL = 0.10          # m, bu sürede bundan az yol aldıysa ...
TAKILMA_ACI = 0.5           # rad, ... ve bundan az döndüyse takılmış sayılır (dönüyorsa ya da gidiyorsa takılmış değildir)
KURTULMA_HAK = 3            # aynı hedef için en fazla bu kadar kurtulma denemesi
KURTULMA_DONUS = 1.0        # rad (~57 derece), önü doluyken boş tarafa dönülen açı
KURTULMA_ILERI = 0.35       # m, kurtulmada ileri gidilen yol
ON_DOLU_CM = 45             # ön ultrasonik bundan yakınsa ön dolu sayılır
YAN_YAKIN_CM = 25           # yan ultrasonik bundan yakınsa o taraf dolu: kurtulmada önce geri gelinir, o tarafa dönülmez
KURTULMA_GERI = 0.22        # m, bir sonar yakında engel görürken kurtulmanın ilk adımı: geri gel (geldiği yol boştur)
VARDI_MESAFE = 0.60         # m, hedefe bu kadar yaklaşmışken yerinde dönmeye başlarsa "vardı" sayılır (26 Kasım)
VARDI_DONUS = 1.0           # rad, ... son 3 sn'de bundan fazla döndüyse (yerinde, 10 cm'den az ilerleyerek)
DONME_SURE = 14.0           # s, bu süre içinde ...
DONME_ACI = 2 * math.pi     # rad, ... toplam bir turdan fazla dönüp ...
DONME_YOL = 0.15            # m, ... bundan az yer değiştirdiyse "dönüp duruyor" sayılır (26 Kasım)
TEMIZLEME_YASAK_CM = 35     # bir sonar bundan yakın görürken engel haritası temizlenmez (demir unutulmasın)
SONAR_GECERSIZ_CM = 5       # bundan kısa okumalar hatalı sayılır (sağ sensör bir ara sürekli 4 cm gösterdi)
CMD_ZAMAN_ASIMI = 0.5       # s, Nav2'den bu kadar komut gelmezse dur
YON_DOSYASI = os.path.join(BURASI, "yon_ayari.json")    # otomatik bulunan ileri / dönüş işaretleri      # altay_baslat.sh yazar
DONUSUM_DOSYASI = "/tmp/altay_harita_donusum.json"     # harita_panele.py yazar
HARITA_KONUSU = "/altay/map"   # harita_panele.py: RTAB-Map haritası + sanal duvar + yasak alan
KONUM_TUR = 2                  # kayıtlı haritada yer ararken en fazla kaç tur yerinde dönülür
KONUM_YENIDEN_SURE = 60.0      # s, harita değiştirilince RTAB-Map'in yeniden açılması için beklenen en uzun süre
# ---- ultrasonikler Nav2'nin engel haritasına (cam gibi ZED'in göremediği yüzeyler için) ----
# Yer ve yön base_link'e göre (x ileri, y sola, z yukarı, m; yön rad, sola +). base_link: iki aks arasının ortası, zeminde.
# Gövde v9 modelinden (altay_goruntuleyici.html): ön sensör ön eteğin ortasında, yüzü merkezden 194 mm önde, yerden ~88 mm;
# yan sensörler yan kapakların ortasında (aksların tam arası), yüzü merkezden 224 mm yanda, yerden ~93 mm.
# Yükseklikler 125 mm tekere göre (aks, gövde tabanının 14.5 mm üstünde).
SONARLAR = {'on':  (0.194, 0.000, 0.088, 0.0),
            'sol': (0.000, 0.224, 0.093, math.pi / 2),
            'sag': (0.000, -0.224, 0.093, -math.pi / 2)}
SONAR_PENCERE = 1.0         # s, bir ölçüm ancak son 1 sn'deki ölçümlerle tutarlıysa haritaya girer
SONAR_EN_AZ = 3             # pencerede en az bu kadar ölçüm (Arduino saniyede 4 yollar)
SONAR_SAPMA_CM = 10         # pencerede en büyük ile en küçük arasındaki fark en fazla bu (ya da ölçümün %10'u)...
SONAR_SAPMA_ORAN = 0.10     # ...artı robotun o sürede aldığı yol ve dönüşün etkisi (robot giderken mesafe değişir)
SONAR_MENZIL = 2.0          # m, bundan uzak ya da yankısız ölçüm "boş" sayılır (o koni temizlenir)
SONAR_KONI = 0.3            # rad, HC-SR04'ün haritaya işlenen koni açısı (~17 derece; geniş koni yere yakın sensörde zemini de kapsar)
YANKI_YOK = 9999


def aci_farki(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi


def hiz_pwm(v, w):
    """Nav2 hız komutu (v m/s ileri, w rad/s sola) -> (sol, sag) PWM"""
    vl, vr = v - w * IZ_ETKIN / 2, v + w * IZ_ETKIN / 2

    def p(x):
        if abs(x) < 0.01:
            return 0
        g = OTO_MIN_PWM + (255 - OTO_MIN_PWM) * min(1.0, abs(x) / VMAX)
        return int(math.copysign(g, x))
    sol, sag = p(vl), p(vr)
    if sol * sag < 0:                                   # yerinde dönüş
        g = max(abs(sol), abs(sag), OTO_DONUS_MIN_PWM)
        sol, sag = int(math.copysign(g, sol)), int(math.copysign(g, sag))
    return sol, sag


def sonar_karar(olcumler):
    """Ultrasonik süzgeci. olcumler: son SONAR_PENCERE saniyedeki [(zaman, cm, (x, y, yaw) ya da None)];
    cm = YANKI_YOK ise yankı yok ya da menzil dışı. Hatalı kısa okumalar (< SONAR_GECERSIZ_CM) buraya hiç girmez.
    Döner: yayınlanacak mesafe (cm; SONAR_MENZIL*100 = boş) ya da None (tutarsız, yayınlama).
    Örnek: 300, 295, 298 -> 298 (tutarlı).  40, 300, 42 -> None (sıçrama var)."""
    if len(olcumler) < SONAR_EN_AZ or olcumler[-1][0] - olcumler[0][0] < 0.5:
        return None
    degerler = [c for _, c, _ in olcumler]
    bos = [c >= YANKI_YOK for c in degerler]
    if all(bos):
        return SONAR_MENZIL * 100
    if any(bos):
        return None                                   # bir yankı var bir yok: kararsız
    yol = don = 0.0
    p0, p1 = olcumler[0][2], olcumler[-1][2]
    if p0 is not None and p1 is not None:
        yol = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        don = abs(aci_farki(p1[2], p0[2]))
    son = degerler[-1]
    pay = max(SONAR_SAPMA_CM, SONAR_SAPMA_ORAN * son) + 100 * yol + son * don
    return son if max(degerler) - min(degerler) <= pay else None


class RosKopru:
    """surucu_kol.py'nin ROS modundaki otonom kısmı.
    /cmd_vel -> M paketi. Hedefleri Nav2'ye (navigate_to_pose) bu sınıf verir:
      KESIF : RTAB-Map haritasında boş alan ile bilinmeyen alanın sınırına (keşif kenarı) gider, kenar kalmayınca biter
      DOLAS : haritadaki boş yerlerden rastgele hedef seçer, gider, yenisini seçer
      HEDEF : panelde dokunulan nokta ya da listeden seçilen isimli yer
      KONUM : kayıtlı haritada yerini arıyor (yerinde döner; bulunca bekleyen işe geçer)
    Gidilemeyen hedef kara listeye alınır, sıradakine geçilir.
    Ayrıca ultrasonikleri süzüp /sonar/on, /sonar/sol, /sonar/sag (sensor_msgs/Range) olarak Nav2'ye verir."""
    KESIF_MIN_KUME = 0.30       # m, bundan kısa keşif kenarı yok sayılır
    KESIF_MIN_UZAK = 0.70       # m, robota bundan yakın kenar seçilmez
    GUVENLI_MESAFE = 0.45       # m, hedef noktası engelden en az bu kadar uzak olmalı
    HEDEF_KONTROL_MESAFE = 0.35 # m, gidilirken hedef engele bundan yakına düşerse vazgeçilir, başka hedef seçilir
    DELIK_KAPAT = 0.20          # m, hedef seçerken engel kenarındaki bu genişliğe kadar delikler kapatılır
    DOLAS_MIN, DOLAS_MAX = 1.5, 6.0
    HEDEF_ZAMAN_ASIMI = 180.0   # s, bir hedefe bundan uzun sürerse bırak (atölye büyük, robot yavaş; takılma ayrıca denetleniyor)
    KARA_YARICAP = 0.7          # m

    def __init__(self, panel):
        import types
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
        from geometry_msgs.msg import Twist, TransformStamped
        from sensor_msgs.msg import Range
        from nav_msgs.msg import OccupancyGrid, Odometry
        from nav2_msgs.action import NavigateToPose, Spin
        from nav2_msgs.srv import ClearEntireCostmap
        import tf2_ros
        self._rclpy, self._NavigateToPose, self._Spin = rclpy, NavigateToPose, Spin
        self.panel = panel
        self.gez = types.SimpleNamespace(mod='BEKLE')
        self.tele = {}
        self.durum = {'zed': 'ROS', 'izleme': '-', 'mod': 'BEKLE', 'nav_durum': '-', 'nav_mesaj': '',
                      'kayit': '', 'on_zed': None, 'konum': None, 'garson': None}
        self.kilit = threading.Lock()
        self.cmd, self.cmd_t = (0.0, 0.0), 0.0
        self.kuyruk = []                 # ana döngüden gelen istekler (zamanlayıcıda işlenir)
        self.harita = None               # (dizi, info)
        self.hedef = None                # (x, y)
        self.hedef_kol = None            # Nav2 hedef tutamacı
        self.hedef_t = 0.0
        self.hedef_no = 0
        self.bekleme_bitis = 0.0
        self.kara = []                   # [(x, y, zaman)]
        self.basarisiz_seri = 0
        self.rng = np.random.default_rng()
        # yön denetimi: Nav2'nin istediği yön ile robotun gerçekten gittiği yön karşılaştırılır,
        # ters çıkarsa işaret kendiliğinden çevrilir ve dosyaya yazılır (bir sonraki açılışta da geçerli)
        # ileri işareti hep 1: Arduino'da M paketinin ileri yönü kumandanın F komutuyla aynı, kumandada ileri doğru gidiyor
        self.ileri_isaret, self.donus_isaret = 1, 1
        try:
            d = json.load(open(YON_DOSYASI))
            self.donus_isaret = int(d.get('donus', 1))
        except Exception:
            pass
        self.gecmis = []                 # [(zaman, v_istenen, w_istenen, x, y, yaw)]
        self.ileri_bas, self.tekme_bitis, self.tekme_bekle = None, 0.0, 0.0
        self.kacis = None                # kurtulma hareketi durumu
        self.kacis_say = 0               # bu hedef için yapılan kurtulma sayısı
        self.hedef_kontrol = 0.0         # hedefin hâlâ güvenli olduğunun son kontrol zamanı
        self.donme_son = 0.0             # son "dönüp duruyor" kararı (aynı dönüş iki kez sayılmasın)
        self.itme_bas = None             # ileri itip gidemediği anın başlangıcı
        self.son_hareket_cmd = 0.0       # Nav2'nin son hareket komutu (0 olmayan cmd_vel) zamanı
        self.tekrar_hedef = None         # kurtulmadan sonra tekrar gidilecek hedef
        self.ilerleme = None             # takılma denetiminin başladığı an
        self.odom_iz = []                # [(zaman, x, y, yaw)] son 15 sn, saniyede ~5
        self.yon_bekle = 0.0
        self.yon_say = {'donus': 0, 'ileri': 0}
        self.yon_dogru = {'donus': False, 'ileri': False}
        # kayıtlı haritada yer bulma
        self.ka = None                   # konum arama durumu {'asama', 'bas', 'tur', 'bas_t0', 'don_bitti'}
        self.bekleyen = None             # konum bulununca yapılacak istek, örn. ('mod', 'KESIF')
        self.garson = None               # garson turu: {'duraklar': [{ad,x,y,bekle}], 'i', 'asama': GIT/BEKLE/DONUS, 'bitis', 'donus', 'atlanan'}
        self.son_hedef = None            # son elle verilen hedef (x, y, ad): konum kaybolunca kaldığı yerden sürsün
        self.onceki_bulundu = None       # konum durumundaki son 'bulundu' (şüpheye düşmeyi yakalamak için)
        self.konum = hy.konum_durumu()
        self.son_baslangic = self.konum.get('baslangic', 0)
        # ultrasonik süzgeci
        self.sonar_buf = {ad: [] for ad in SONARLAR}
        self.sonar_son_t = None
        self._Range = Range
        rclpy.init()
        self.node = rclpy.create_node('altay_kopru')
        self.node.create_subscription(Twist, '/cmd_vel', self._cmd_geldi, 10)
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.node.create_subscription(OccupancyGrid, HARITA_KONUSU, self._harita_geldi, qos)
        self.node.create_subscription(Odometry, '/zed/zed_node/odom', self._odom_geldi, qos)
        # Nav2'nin yerel haritası: ZED'in ve sonarların ŞU AN gördüğü engeller (duvardan çıkarken yol kontrolü için)
        self.yerel = None
        self.node.create_subscription(OccupancyGrid, '/local_costmap/costmap', lambda m: setattr(self, 'yerel', m), qos)
        self.nav = ActionClient(self.node, NavigateToPose, 'navigate_to_pose')
        self.don = ActionClient(self.node, Spin, 'spin')
        self._Temizle = ClearEntireCostmap
        self.temizle = [self.node.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap'),
                        self.node.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')]
        self.tf_buf = tf2_ros.Buffer()
        self.tf_dinle = tf2_ros.TransformListener(self.tf_buf, self.node)
        self.node.create_timer(0.5, self._yonet)
        # ultrasonikler: Range yayıncıları ve base_link'e göre sabit konumları
        self.sonar_yayin = {ad: self.node.create_publisher(Range, f'/sonar/{ad}', 10) for ad in SONARLAR}
        self.tf_sabit = tf2_ros.StaticTransformBroadcaster(self.node)
        tfler = []
        for ad, (x, y, z, yaw) in SONARLAR.items():
            t = TransformStamped()
            t.header.stamp = self.node.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = 'base_link', f'sonar_{ad}'
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
            t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            tfler.append(t)
        self.tf_sabit.sendTransform(tfler)
        self.node.create_timer(0.1, self._sonar_isle)
        # 18 Aralık: dış mekan (GPS + ZED + kaldırım). GPS takılı değilse de kurulur, panelde "GPS yok" görünür
        self.dis = None
        try:
            import dis_mekan
            self.dis = dis_mekan.DisMekan(self.node, panel, self.durum, lambda: self.tele, ses)
        except Exception as e:
            panel.log(f"Dış mekan modu açılamadı: {e}", "uyari")
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        threading.Thread(target=self.ex.spin, daemon=True).start()
        a = hy.aktif()
        panel.log("ROS köprüsü hazır: ÜÇGEN keşif, KARE serbest dolaş, DAİRE dur, haritaya dokun: oraya git"
                  + (f"  (harita: {a['ad']}, {hy.KIP_ADI[a['mod']]})" if a else ""), "basari")

    # ---- ana döngünün kullandıkları (ana thread) ----
    def aktif(self):
        return self.gez.mod != 'BEKLE'

    def komut(self):
        if self.gez.mod == 'DIS':                    # dış mekan: hız komutunu dis_mekan.py hesaplar
            if self.dis is None:
                return None
            v, w = self.dis.komut()
            if abs(v) < 0.01 and abs(w) < 0.01:
                self.ileri_bas = None
                return 0, 0
            sol, sag = hiz_pwm(v * self.ileri_isaret, w * self.donus_isaret)
            return self._tekme(sol, sag)
        if self.kacis is not None:
            return self._kacis_komut()
        with self.kilit:
            v, w = self.cmd
            if time.time() - self.cmd_t > CMD_ZAMAN_ASIMI:
                return None
        sol, sag = hiz_pwm(v * self.ileri_isaret, w * self.donus_isaret)
        return self._tekme(sol, sag)

    # ---- kurtulma ----
    def _sonar(self, ad):
        """cm; -1 (yankı yok) = 300 cm boş; hatalı kısa okuma ya da eski veri = None"""
        t = self.tele
        if not t or time.time() - t.get('t', 0) > 1.5:
            return None
        d = t.get(ad, -1)
        if d is None:
            return None
        if d < 0:
            return 300
        return None if d < SONAR_GECERSIZ_CM else d

    def _yasak_cikis(self):
        """Robot sanal duvarın / yasak alanın / engelin içinde ya da dibinde görünüyorsa dışarıdaki en yakın açık
        nokta (harita koordinatı), değilse None. 8 Aralık: robot sanal duvarın üstünde kalınca Nav2 yol çizemiyor,
        kurtulma da sadece 15 cm geri gelip yine aynı yerde kalıyordu."""
        r = self._robot()
        if r is None or self.harita is None:
            return None
        try:
            g, info, res, bos, dolu, bilinmez, uzak = self._izgara_kapali()
            i, j = self._hucre(info, r[0], r[1])
            if not (0 <= i < g.shape[0] and 0 <= j < g.shape[1]) or uzak[i, j] >= CIKIS_PAY:
                return None
            rr = int(1.2 / res)
            i0, j0 = max(i - rr, 0), max(j - rr, 0)
            aday = bos[i0:i + rr + 1, j0:j + rr + 1] & (uzak[i0:i + rr + 1, j0:j + rr + 1] >= HEDEF_KAYDIR_PAY)
            ii, jj = np.nonzero(aday)
            if len(ii) == 0:
                return None
            # Hangi yönden çıkacak (8 Aralık): duvarı çiğneyerek girdiyse çiğneyerek çıkabilir; sanal duvar ve yasak
            # alan yok sayılır, sadece GERÇEK engellere bakılır: ZED'in ve sonarların şu an gördükleri (Nav2 yerel
            # haritası) ve haritadaki gerçek engeller. Önce önden, olmazsa geldiği yoldan (arkadan), olmazsa herhangi
            # yönden, yolu açık olan en yakın açık nokta.
            uz = np.hypot(ii + i0 - i, jj + j0 - j) * res
            yon = np.arctan2((ii + i0 - i), (jj + j0 - j))            # satır y, sütun x
            fark = np.abs((yon - r[2] + np.pi) % (2 * np.pi) - np.pi)
            denetci = self._cikis_denetcisi(g, info)
            for kosul in (fark < 0.5, fark > np.pi - 0.5, np.ones_like(fark, bool)):
                for k in np.argsort(np.where(kosul, uz, np.inf))[:40]:
                    if not kosul[k]:
                        break
                    nokta = tuple(float(v) for v in self._dunya(info, ii[k] + i0, jj[k] + j0))
                    if denetci is None or denetci(r, nokta):
                        if denetci is None and fark[k] < 0.5:
                            on = self._sonar('on')              # yerel harita yoksa: önden çıkmak için ön sonar boş olmalı
                            if on is not None and on <= 60:
                                continue
                        return nokta
            k = int(np.argmin(uz))
            return tuple(float(v) for v in self._dunya(info, ii[k] + i0, jj[k] + j0))
        except Exception:
            return None

    def _cikis_denetcisi(self, g, info):
        """robot -> nokta düz yolunda GERÇEK engel var mı diye bakan fonksiyon (yoksa True döner).
        Gerçek engel: Nav2 yerel haritasındaki ölümcül hücreler (ZED + sonar + kayıtlı harita) ama sanal duvar,
        yasak alan ve geçilemez nokta hücreleri hariç. Yerel harita ya da dönüşüm yoksa None."""
        m = self.yerel
        if m is None:
            return None
        try:
            t = self.tf_buf.lookup_transform('odom', 'map', self._rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        tx, ty, c, s_ = t.transform.translation.x, t.transform.translation.y, math.cos(yaw), math.sin(yaw)
        W, H, res = m.info.width, m.info.height, m.info.resolution
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        try:
            L = np.frombuffer(m.data, dtype=np.int8).reshape(H, W) >= 100
        except TypeError:
            L = np.asarray(m.data, dtype=np.int8).reshape(H, W) >= 100
        # sanal engeller (kayıtlı haritanın ızgarasında), biraz genişletilmiş: dönüşüm ve hücre kayması payı
        sanal = np.zeros(g.shape, np.uint8)
        hres, hox, hoy = info.resolution, info.origin.position.x, info.origin.position.y

        def hh(x, y):
            return int(round((x - hox) / hres)), int(round((y - hoy) / hres))
        try:
            d = hy.duvarlar()
            cizgi = d["duvarlar"] + [gg["k"] for gg in hy.gecici_liste()]
            for x1, y1, x2, y2 in cizgi:
                cv2.line(sanal, hh(x1, y1), hh(x2, y2), 1, max(1, int(round(0.30 / hres))))
            for x1, y1, x2, y2 in d["yasaklar"]:
                cv2.rectangle(sanal, hh(min(x1, x2) - 0.1, min(y1, y2) - 0.1), hh(max(x1, x2) + 0.1, max(y1, y2) + 0.1), 1, -1)
        except Exception:
            pass
        yaricap = int(round(0.20 / res))

        def acik(robot, nokta):
            boy = math.hypot(nokta[0] - robot[0], nokta[1] - robot[1])
            for n in range(1, max(2, int(boy / 0.05)) + 1):
                a = min(1.0, n * 0.05 / boy) if boy > 0 else 1.0
                mx, my = robot[0] + a * (nokta[0] - robot[0]), robot[1] + a * (nokta[1] - robot[1])
                xo, yo = c * mx - s_ * my + tx, s_ * mx + c * my + ty        # map -> odom
                cj, ci = int((xo - ox) / res), int((yo - oy) / res)
                pen = L[max(ci - yaricap, 0):ci + yaricap + 1, max(cj - yaricap, 0):cj + yaricap + 1]
                for di, dj in zip(*np.nonzero(pen)):
                    # bu ölümcül hücre sanal bir engel mi? (odom -> map)
                    xo2 = ox + (max(cj - yaricap, 0) + dj + 0.5) * res - tx
                    yo2 = oy + (max(ci - yaricap, 0) + di + 0.5) * res - ty
                    xm, ym = c * xo2 + s_ * yo2, -s_ * xo2 + c * yo2
                    hj, hi = int((xm - hox) / hres), int((ym - hoy) / hres)
                    if not (0 <= hi < sanal.shape[0] and 0 <= hj < sanal.shape[1] and sanal[hi, hj]):
                        return False
            return True
        return acik

    def _kacis_basla(self, h, neden, carpma=False):
        self._iptal()
        cikis = self._yasak_cikis()
        if cikis is not None:
            self.kacis = {'asama': 'CIK', 'bas': time.time(), 'nokta': cikis, 'hedef': h}
            self.kacis_say += 1
            self.panel.log(f"Takıldı ({neden}): robot sanal duvarın / engelin içinde görünüyor, en yakın açık yere "
                           f"çıkıyor [{self.kacis_say}/{KURTULMA_HAK}]", "uyari")
            return
        r = self._robot()
        on, sol, sag = self._sonar('on'), self._sonar('sol'), self._sonar('sag')
        hedef_aci = 0.0
        if r and h:
            hedef_aci = aci_farki(math.atan2(h[1] - r[1], h[0] - r[0]), r[2])
        on_dolu = on is not None and on < ON_DOLU_CM
        sol_yakin = sol is not None and sol < YAN_YAKIN_CM
        sag_yakin = sag is not None and sag < YAN_YAKIN_CM
        geri = 0.0
        if carpma:
            # 8 Aralık: göremediği engele dayandı. Önüne geçici engel kondu; sadece geri gel, dönme:
            # yol bulucu engeli bilerek yeni yol çizer (eskiden aynı yöne tekrar gidip yine takılıyordu).
            yon, aci, geri = 1, 0.0, KURTULMA_GERI
            aciklama = (f"önünde göremediği bir engel var (masa ayağı, boru?): {getattr(self, 'carpma_ne', 'geçici engel kondu')}, "
                        "geri gelip başka yoldan deniyor")
        elif sol_yakin or sag_yakin:
            # 25 Kasım: yan sonar engeli görüyorken (masa ayağındaki demir) robot önü boş diye hedefe dönüp
            # ileri gidiyor, köşesini tekrar tekrar demire sürtüyordu. Önce geri gel, sonra engelin tersine dön.
            if sol_yakin and sag_yakin:
                yon = 1 if sol >= sag else -1
            else:
                yon = -1 if sol_yakin else 1                       # sol dolu: sağa dön (sol = +)
            geri, aci = KURTULMA_GERI, KURTULMA_DONUS * 0.6
            taraf = 'solda' if sol_yakin and not sag_yakin else 'sağda' if sag_yakin and not sol_yakin else 'iki yanda'
            aciklama = (f"{taraf} yakın engel ({sol if sol_yakin else sag} cm): geri gelip "
                        f"{'sola' if yon > 0 else 'sağa'} dönüyor")
        elif on_dolu:
            if sol is not None and sag is not None:
                yon = 1 if sol > sag else -1                       # boş olan tarafa (sol = +)
            elif sol is not None:
                yon = 1 if sol > ON_DOLU_CM else -1
            elif sag is not None:
                yon = -1 if sag > ON_DOLU_CM else 1
            else:
                yon = 1 if hedef_aci >= 0 else -1
            aci = KURTULMA_DONUS
            geri = KURTULMA_GERI if on < 25 else 0.0               # çok yakınsa dönerken köşesi çarpmasın
            aciklama = f"önü dolu ({on} cm), {'geri gelip ' if geri else ''}{'sola' if yon > 0 else 'sağa'} dönüp çıkıyor"
        else:
            # 8 Aralık: önü ve yanları boş ama Nav2 robotu sürmüyor. Genelde robot bir engelin (duvar ucu, masa)
            # pahalı bölgesine fazla girmiştir. Eskiden körlemesine ileri gidiyordu; şimdi geldiği yoldan biraz
            # geri gelir, Nav2 yeniden planlar.
            yon, aci, geri, carpma = 1, 0.0, 0.15, True
            aciklama = "önü boş ama yol izleyici robotu sürmüyor (engele fazla yakın olabilir): biraz geri gelip yeniden deniyor"
        g = self.gecmis[-1] if self.gecmis else None
        self.kacis = {'asama': 'GERI' if geri > 0 else 'DON' if aci > 0 else 'ILERI', 'bas': time.time(),
                      'yon': yon, 'aci': aci, 'geri': geri, 'sadece_geri': carpma,
                      'yaw0': g[5] if g else None, 'x0': g[3] if g else None, 'y0': g[4] if g else None, 'hedef': h}
        self.kacis_say += 1
        self.panel.log(f"Takıldı ({neden}): {aciklama} [{self.kacis_say}/{KURTULMA_HAK}]", "uyari")

    def _kacis_komut(self):
        k = self.kacis
        simdi = time.time()
        g = self.gecmis[-1] if self.gecmis else None
        if k['asama'] == 'CIK':
            # dışarıdaki açık noktaya doğrudan git: önü ya da arkası ona bakıyorsa düz, değilse yerinde dön
            r = self._robot()
            if r is None or simdi - k['bas'] > 8.0:
                self.kacis = None; self.tekrar_hedef = k['hedef']
                return 0, 0
            dx, dy = k['nokta'][0] - r[0], k['nokta'][1] - r[1]
            if math.hypot(dx, dy) < 0.06:
                self.kacis = None; self.tekrar_hedef = k['hedef']
                return 0, 0
            aci = aci_farki(math.atan2(dy, dx), r[2])
            if abs(aci) <= 0.35:
                on = self._sonar('on')
                if on is not None and on < 25:
                    self.kacis = None; self.tekrar_hedef = k['hedef']
                    return 0, 0
                return self._tekme(*hiz_pwm(0.15 * self.ileri_isaret, 0.0))
            if abs(aci) >= math.pi - 0.35:
                return hiz_pwm(-0.15 * self.ileri_isaret, 0.0)
            hata = aci if abs(aci) < math.pi / 2 else aci_farki(aci, math.pi)   # öne mi arkaya mı hizalanmak kısa
            return hiz_pwm(0.0, math.copysign(0.7, hata) * self.donus_isaret)
        if k['asama'] == 'GERI':
            yol = math.hypot(g[3] - k['x0'], g[4] - k['y0']) if g and k['x0'] is not None else 0.0
            if yol >= k['geri'] or simdi - k['bas'] > 2.5:
                if k.get('sadece_geri'):                  # çarpma: geri geldi, hemen yeniden planla
                    self.kacis = None
                    self.tekrar_hedef = k['hedef']
                    return 0, 0
                k.update(asama='DON' if k['aci'] > 0 else 'ILERI', bas=simdi, yaw0=g[5] if g else None,
                         x0=g[3] if g else None, y0=g[4] if g else None)
                return 0, 0
            return hiz_pwm(-0.15 * self.ileri_isaret, 0.0)
        if k['asama'] == 'DON':
            don = abs(aci_farki(g[5], k['yaw0'])) if g and k['yaw0'] is not None else 0.0
            if don >= k['aci'] or simdi - k['bas'] > 5.0:
                k.update(asama='ILERI', bas=simdi, x0=g[3] if g else None, y0=g[4] if g else None)
                return 0, 0
            return hiz_pwm(0.0, 0.7 * k['yon'] * self.donus_isaret)
        if k['asama'] == 'ILERI':
            on = self._sonar('on')
            yol = math.hypot(g[3] - k['x0'], g[4] - k['y0']) if g and k['x0'] is not None else 0.0
            sol, sag = self._sonar('sol'), self._sonar('sag')
            yan = (sol is not None and sol < YAN_YAKIN_CM - 10) or (sag is not None and sag < YAN_YAKIN_CM - 10)
            if (on is not None and on < 35) or yan or yol >= KURTULMA_ILERI or simdi - k['bas'] > 3.0:
                self.kacis = None
                self.tekrar_hedef = k['hedef']
                return 0, 0
            return self._tekme(*hiz_pwm(0.18 * self.ileri_isaret, 0.0))
        self.kacis = None
        return 0, 0

    def _itiyor_gitmiyor(self, simdi):
        """Nav2 ileri gitmek istiyor ama robot ITME_SURE boyunca ilerlemedi ve dönmedi mi? (ZED odometrisine göre)"""
        with self.kilit:
            v = self.cmd[0] if simdi - self.cmd_t < CMD_ZAMAN_ASIMI else 0.0
        hiz = self._olculen_hiz()
        don, _ = self._son_donus(1.5)
        if v > 0.05 and hiz is not None and hiz < TAKILMA_HIZ and don < 0.3:
            if self.itme_bas is None:
                self.itme_bas = simdi
            return simdi - self.itme_bas > ITME_SURE
        self.itme_bas = None
        return False

    def _gecici_engel_yeri(self, r):
        """Dayandığı engelin yeri. Yakında bir sanal duvarın ucu varsa engel büyük ihtimalle o uçtan taşan masa
        ayağıdır: duvar 30 cm uzatılır (8 Aralık: engel robotun tam önüne konunca koridorun girişini kapatıyor,
        robot o koridora hiç giremiyordu). Yoksa robotun önüne küçük bir engel konur."""
        on = (r[0] + 0.25 * math.cos(r[2]), r[1] + 0.25 * math.sin(r[2]))
        en_iyi = None
        try:
            duvarlar = hy.duvarlar()["duvarlar"]
        except Exception:
            duvarlar = []
        for x1, y1, x2, y2 in duvarlar:
            for (ex, ey), (ox, oy) in (((x1, y1), (x2, y2)), ((x2, y2), (x1, y1))):
                d = math.hypot(ex - on[0], ey - on[1])
                if d < CARPMA_DUVAR_UCU and (en_iyi is None or d < en_iyi[0]):
                    en_iyi = (d, ex, ey, ox, oy)
        if en_iyi:
            _, ex, ey, ox, oy = en_iyi
            u = math.hypot(ex - ox, ey - oy) or 1.0
            return (ex, ey, ex + (ex - ox) / u * CARPMA_DUVAR_UZAT, ey + (ey - oy) / u * CARPMA_DUVAR_UZAT), "sanal duvarın ucu uzatıldı"
        x = r[0] + CARPMA_ENGEL_ILERI * math.cos(r[2])
        y = r[1] + CARPMA_ENGEL_ILERI * math.sin(r[2])
        dx, dy = -math.sin(r[2]) * CARPMA_ENGEL_GENIS / 2, math.cos(r[2]) * CARPMA_ENGEL_GENIS / 2
        return (x - dx, y - dy, x + dx, y + dy), "önüne geçici engel kondu"

    def _hedef_ulasilamaz(self, neden):
        """Hedeften vazgeç: KEŞİF/DOLAŞ başka hedef, GARSON sıradaki durak, elle hedefte dur"""
        mod = self.gez.mod
        self._iptal(); self.kacis = None
        if mod in ('KESIF', 'DOLAS'):
            self.panel.log(f"Hedef bırakıldı: {neden}. Başka yere gidiliyor", "uyari")
            self._kara_ekle(self.hedef); self.hedef = None
        elif mod == 'GARSON':
            self.hedef = None; self._garson_atla(neden)
        else:
            self.panel.log(f"Hedefe gidilemiyor: {neden}", "uyari"); ses('hata')
            self.hedef = None; self._istek('mod', 'BEKLE', 'hedefe ulaşılamadı')

    def _hedef_kaydir(self, h):
        """Hedef (panelde konan yer) engele / sanal duvara çok yakınsa en yakın açık noktaya kaydırır.
        8 Aralık: masa noktaları duvarın dibine konmuştu; yol bulucu oraya yol bulamayıp robotu hiç sürmüyordu."""
        if self.harita is None:
            return h
        try:
            g, info, res, bos, dolu, bilinmez, uzak = self._izgara_kapali()
            i, j = self._hucre(info, *h)
            if not (0 <= i < g.shape[0] and 0 <= j < g.shape[1]) or uzak[i, j] >= HEDEF_KAYDIR_PAY:
                return h
            r = int(HEDEF_KAYDIR_EN_COK / res)
            i0, j0 = max(i - r, 0), max(j - r, 0)
            aday = bos[i0:i + r + 1, j0:j + r + 1] & (uzak[i0:i + r + 1, j0:j + r + 1] >= HEDEF_KAYDIR_PAY)
            ii, jj = np.nonzero(aday)
            if len(ii) == 0:
                self.panel.log("Hedef engelin dibinde ve yakında açık yer yok: yine de deneniyor", "uyari")
                return h
            k = int(np.argmin(np.hypot(ii + i0 - i, jj + j0 - j)))
            yeni = tuple(float(v) for v in self._dunya(info, ii[k] + i0, jj[k] + j0))
            self.panel.log(f"Hedef engele çok yakındı: {math.hypot(yeni[0] - h[0], yeni[1] - h[1]) * 100:.0f} cm "
                           "açık tarafa kaydırıldı", "bilgi")
            return yeni
        except Exception:
            return h

    def _carpma(self, r):
        """Önünde göremediği bir şeye dayandı: geçici engel koy, geri gel, yol bulucu başka yol çizsin"""
        self.itme_bas = None
        k, ne = self._gecici_engel_yeri(r)
        try:
            hy.gecici_ekle(*k)
        except Exception as e:
            self.panel.log(f"Geçici engel yazılamadı: {e}", "uyari")
        self.carpma_ne = ne
        if self.kacis_say >= KURTULMA_HAK:
            self._hedef_ulasilamaz("önündeki engeli geçemiyor, kurtulma hakkı bitti")
            return
        self._kacis_basla(self.hedef, f"{ITME_SURE:.1f} sn ileri itti ama gidemedi", carpma=True)

    def _son_donus(self, sure):
        """(son 'sure' saniyede toplam dönüş rad, en uzak yer değiştirme m)"""
        simdi = time.time()
        iz = [a for a in self.odom_iz if simdi - a[0] <= sure]
        if len(iz) < 3:
            return 0.0, 0.0
        don = sum(abs(aci_farki(iz[k + 1][3], iz[k][3])) for k in range(len(iz) - 1))
        return don, max(math.hypot(a[1] - iz[0][1], a[2] - iz[0][2]) for a in iz)

    def _donup_duruyor(self, sure):
        """Son 'sure' saniyede bir turdan fazla döndü ama neredeyse hiç yer değiştirmedi mi?
        _kipirdamiyor dönmeyi hareket sayıyor; duvar önünde ya da yol sürekli yön değiştirirken robot
        dakikalarca yerinde dönüp kurtulma hiç başlamıyordu (26 Kasım)."""
        simdi = time.time()
        iz = [a for a in self.odom_iz if simdi - a[0] <= sure]
        if len(iz) < 10 or simdi - iz[-1][0] > 1.0 or iz[-1][0] - iz[0][0] < sure * 0.8:
            return False
        don = sum(abs(aci_farki(iz[k + 1][3], iz[k][3])) for k in range(len(iz) - 1))
        uzak = max(math.hypot(a[1] - iz[0][1], a[2] - iz[0][2]) for a in iz)
        return don > DONME_ACI and uzak < DONME_YOL

    def _kipirdamiyor(self, sure):
        """ZED odometrisine göre son 'sure' saniyede robot ne yol aldı ne döndü mü?
        (Haritadaki konuma bakılmaz: RTAB-Map takılırsa robot giderken bile duruyor görünürdü.)"""
        simdi = time.time()
        iz = [a for a in self.odom_iz if simdi - a[0] <= sure]
        if len(iz) < 5 or simdi - iz[-1][0] > 1.0:
            return False                                 # ZED verisi yoksa karar verme
        yol = sum(math.hypot(iz[k + 1][1] - iz[k][1], iz[k + 1][2] - iz[k][2]) for k in range(len(iz) - 1))
        don = sum(abs(aci_farki(iz[k + 1][3], iz[k][3])) for k in range(len(iz) - 1))
        return yol < TAKILMA_YOL and don < TAKILMA_ACI

    def _temizle(self):
        # 25 Kasım: bir sonar yakında engel görürken engel haritası silinmez (ZED'in göremediği alçak demir unutuluyordu)
        yakin = [d for d in (self._sonar('on'), self._sonar('sol'), self._sonar('sag')) if d is not None and d < TEMIZLEME_YASAK_CM]
        if yakin:
            return
        for c in self.temizle:
            if c.service_is_ready():
                c.call_async(self._Temizle.Request())

    def _olculen_hiz(self):
        g = self.gecmis[-12:]
        if len(g) < 4 or g[-1][0] - g[0][0] < 0.3:
            return None
        return math.hypot(g[-1][3] - g[0][3], g[-1][4] - g[0][4]) / (g[-1][0] - g[0][0])

    def _tekme(self, sol, sag):
        """Kalkışta ve takılınca (kablo, eşik, halı kenarı) kısa süre güç artırır; sol/sağ oranı korunur"""
        simdi = time.time()
        if sol > 0 and sag >= 0 or sol >= 0 and sag > 0:
            if self.ileri_bas is None:
                self.ileri_bas, self.tekme_bitis = simdi, simdi + ILERI_TEKME_SN       # kalkış tekmesi
            hiz = self._olculen_hiz()
            if (simdi - self.ileri_bas > 0.8 and hiz is not None and hiz < TAKILMA_HIZ
                    and simdi > self.tekme_bekle):
                self.tekme_bitis, self.tekme_bekle = simdi + 0.45, simdi + 1.5         # takıldı: tekrar it
            if simdi < self.tekme_bitis:
                k = ILERI_TEKME_PWM / max(sol, sag)
                if k > 1:
                    sol, sag = min(255, int(sol * k)), min(255, int(sag * k))
        else:
            self.ileri_bas = None
        return sol, sag

    def istek(self, *a):
        if a and a[0] == 'mod' and a[1] == 'BEKLE':
            if self.gez.mod == 'BEKLE' and self.hedef is None and self.hedef_kol is None:
                return                               # zaten durmuş
            self._mod('BEKLE')                       # durdurma beklemez: ana döngü hemen S yollar
        with self.kilit:
            self.kuyruk.append(a)

    def kapat(self):
        self._mod('BEKLE')
        if self.dis is not None:
            self.dis.durdur(); self.dis.gps.kapat()
        self._iptal()
        time.sleep(0.3)
        try:
            self.ex.shutdown(); self.node.destroy_node(); self._rclpy.try_shutdown()
        except Exception:
            pass

    # ---- ROS geri çağırmaları (yürütücü thread) ----
    def _cmd_geldi(self, m):
        with self.kilit:
            self.cmd, self.cmd_t = (m.linear.x, m.angular.z), time.time()
            if abs(m.linear.x) > 0.01 or abs(m.angular.z) > 0.05:
                self.son_hareket_cmd = self.cmd_t       # Nav2 robotu gerçekten sürmeye çalışıyor

    def _odom_geldi(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        simdi = time.time()
        with self.kilit:
            v, w = self.cmd if simdi - self.cmd_t < CMD_ZAMAN_ASIMI else (0.0, 0.0)
        self.gecmis.append((simdi, v, w, p.x, p.y, yaw))
        if not self.odom_iz or simdi - self.odom_iz[-1][0] > 0.2:
            self.odom_iz.append((simdi, p.x, p.y, yaw))
            while self.odom_iz and simdi - self.odom_iz[0][0] > 15.0:
                self.odom_iz.pop(0)
        while self.gecmis and simdi - self.gecmis[0][0] > 2.0:
            self.gecmis.pop(0)

    def _yon_denetle(self):
        """Son 2 sn: istenen dönüş / ileri hareket ile ölçülen karşılaştırılır"""
        g = self.gecmis
        if len(g) < 10 or time.time() < self.yon_bekle or g[-1][0] - g[0][0] < 1.5:
            return
        vs = np.array([a[1] for a in g]); ws = np.array([a[2] for a in g])
        dyaw = sum(aci_farki(g[k + 1][5], g[k][5]) for k in range(len(g) - 1))
        hx, hy = math.cos(g[0][5]), math.sin(g[0][5])
        ileri_yol = (g[-1][3] - g[0][3]) * hx + (g[-1][4] - g[0][4]) * hy
        # dönüş: sürekli tek yöne dönülmesi istenmiş, robot belirgin şekilde dönmüş
        if np.all(np.abs(ws) > 0.25) and np.all(np.sign(ws) == np.sign(ws[0])) and abs(dyaw) > 0.5:
            if math.copysign(1, dyaw) != math.copysign(1, ws[0]):
                self.yon_say['donus'] += 1
                if self.yon_say['donus'] >= 3:
                    self._yon_cevir('donus', "DÖNÜŞ YÖNÜ TERS çıktı (Nav2 sola dedi, robot sağa döndü). Düzeltildi")
            else:
                self.yon_say['donus'] = 0
                if not self.yon_dogru['donus']:
                    self.yon_dogru['donus'] = True
                    self.panel.log("Dönüş yönü doğru", "basari")
        # ileri: belirgin ileri istenmiş, dönüş az, robot yol almış
        if np.all(vs > 0.06) and np.all(np.abs(ws) < 0.3) and abs(ileri_yol) > 0.12:
            if ileri_yol < 0:
                # çevirmiyoruz (Arduino'da ileri yönü sabit), sadece bildiriyoruz: olursa haritada konum kayması vardır
                self.yon_say['ileri'] += 1
                if self.yon_say['ileri'] == 2:
                    self.panel.log("Uyarı: ileri istenirken ölçülen konum geriye gitti (konum kayması olabilir)", "uyari")
            else:
                self.yon_say['ileri'] = 0
                if not self.yon_dogru['ileri']:
                    self.yon_dogru['ileri'] = True
                    self.panel.log("İleri yönü doğru", "basari")

    def _yon_cevir(self, tur, mesaj):
        if tur == 'donus':
            self.donus_isaret *= -1
        else:
            self.ileri_isaret *= -1
        self.yon_say[tur] = 0
        self.gecmis = []
        self.yon_bekle = time.time() + 3.0
        self.panel.log(mesaj, "uyari"); ses('hata')
        try:
            json.dump({'donus': self.donus_isaret}, open(YON_DOSYASI, 'w'))
        except OSError:
            pass

    def _sonar_isle(self):
        """Arduino'dan her yeni ölçüm geldiğinde: süzgeçten geçen ultrasonik mesafeleri Nav2'ye yayınla"""
        try:
            t = self.tele
            if not t or t.get('t') == self.sonar_son_t:
                return
            self.sonar_son_t = zaman = t['t']
            od = self.odom_iz[-1][1:] if self.odom_iz else None
            for ad in SONARLAR:
                d = t.get(ad, -1)
                if d is None or 0 <= d < SONAR_GECERSIZ_CM:
                    continue                             # hatalı kısa okuma: hiç sayılmaz
                cm = YANKI_YOK if d < 0 or d >= SONAR_MENZIL * 100 else d
                buf = self.sonar_buf[ad]
                buf.append((zaman, cm, od))
                while buf and zaman - buf[0][0] > SONAR_PENCERE:
                    buf.pop(0)
                karar = sonar_karar(buf)
                if karar is None:
                    continue
                r = self._Range()
                r.header.stamp = self.node.get_clock().now().to_msg()
                r.header.frame_id = f'sonar_{ad}'
                r.radiation_type = self._Range.ULTRASOUND
                r.field_of_view = SONAR_KONI
                r.min_range, r.max_range = 0.03, SONAR_MENZIL
                r.range = min(karar / 100.0, SONAR_MENZIL)
                self.sonar_yayin[ad].publish(r)
        except Exception as e:
            self.panel.log(f"Ultrasonik yayın hatası: {e}", "hata")

    def _harita_geldi(self, m):
        self.harita = (np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width), m.info)

    def _mod(self, mod):
        self.gez.mod = mod; self.durum['mod'] = mod

    def _robot(self):
        try:
            t = self.tf_buf.lookup_transform('map', 'base_link', self._rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    # ---- yönetim (0.5 sn'de bir) ----
    def _yonet(self):
        try:
            with self.kilit:
                kuyruk, self.kuyruk = self.kuyruk, []
            for a in kuyruk:
                self._istek(*a)
            simdi = time.time()
            self._konum_takip()
            mod = self.gez.mod
            if mod not in ('BEKLE', 'KONUM', 'DIS'):
                self._yon_denetle()
            self.kara = [k for k in self.kara if simdi - k[2] < 300]
            r = self._robot()
            self.durum['konum'] = [round(r[0], 2), round(r[1], 2)] if r else None
            self.durum['nav_durum'] = ('KURTULUYOR' if self.kacis else
                                       'HEDEF YOK' if self.hedef is None else f"hedef {self.hedef[0]:.1f},{self.hedef[1]:.1f}")
            if mod == 'BEKLE':
                self.kacis = None; self.tekrar_hedef = None
                return
            if mod == 'DIS':
                d = self.durum.get('dis') or {}
                self.durum['nav_durum'] = f"DIŞ: {d.get('asama', '-')}"
                self.durum['nav_mesaj'] = d.get('mesaj', '')
                if self.dis is None or not self.dis.gidiyor():
                    self._mod('BEKLE')
                return
            if mod == 'KONUM':
                self._konum_ara_yonet(simdi)
                return
            if self.kacis is not None:
                return
            if self.tekrar_hedef is not None:                       # kurtulma bitti: aynı hedefi yeniden dene
                h, self.tekrar_hedef = self.tekrar_hedef, None
                self._temizle()
                self._git(h, tekrar=True)
                return
            if self.hedef is not None:                              # takılma denetimi (sadece robot gerçekten kıpırdamıyorsa)
                if self.ilerleme is None:
                    self.ilerleme = simdi
                elif simdi - self.ilerleme > ILERLEME_SURE and self._kipirdamiyor(ILERLEME_SURE):
                    # 8 Aralık: Nav2 robotu sürmeye çalışıyorsa takılmıştır (kurtul). Hiç sürmüyorsa yol bulamıyordur:
                    # eskiden 6 sn'de bir geri gelip hedefi yeniden yolluyorduk, Nav2'nin kendi yeniden denemesi
                    # hiç bitmiyor, robot önü bomboşken "takıldı, takıldı" deyip duruyordu.
                    if simdi - self.son_hareket_cmd < 3.0:
                        self.ilerleme = None
                        if self.kacis_say < KURTULMA_HAK:
                            self._kacis_basla(self.hedef, f"{ILERLEME_SURE:.0f} sn hiç kıpırdamadı")
                            return
                    elif simdi - max(self.son_hareket_cmd, self.hedef_t) > NAV_SESSIZ_SURE:
                        self.ilerleme = None
                        self._hedef_ulasilamaz(f"yol bulucu {NAV_SESSIZ_SURE:.0f} sn'dir yol bulamıyor "
                                               "(hedef engele çok yakın ya da yolu kapalı)")
                        return
            if self.hedef is not None and r is not None and self._itiyor_gitmiyor(simdi):
                self._carpma(r)
                return
            if self.hedef is not None and r is not None:
                # 26 Kasım: hedefe birkaç on cm kala robot kayarak hedefi biraz kaçırınca yol izleyici yerinde
                # dönmeye başlıyor, dönüşte yine kaçırıp dönüp duruyordu. Bu kadar yakınken dönmeye başlarsa vardı say.
                don, yol = self._son_donus(3.0)
                if (math.hypot(r[0] - self.hedef[0], r[1] - self.hedef[1]) < VARDI_MESAFE
                        and don > VARDI_DONUS and yol < 0.10):
                    self.panel.log("Hedefe çok yaklaştı ve yerinde dönmeye başladı: vardı sayıldı", "bilgi")
                    self._sonuc_isle(4, self.hedef_no)     # Nav2 başarıyla bitirmiş gibi (sıradaki iş başlar)
                    self._iptal()                          # Nav2 hedefini iptal et; numara artar, iptal sonucu yok sayılır
                    return
            if (self.hedef is not None and simdi - self.hedef_t > DONME_SURE
                    and simdi - self.donme_son > DONME_SURE and self._donup_duruyor(DONME_SURE)):
                self.donme_son = simdi
                if mod in ('KESIF', 'DOLAS'):
                    self.panel.log(f"Hedefe gidemiyor, {DONME_SURE:.0f} sn'dir yerinde dönüp duruyor: "
                                   "hedef bırakıldı, başka yere gidiliyor", "uyari")
                    self._kara_ekle(self.hedef); self._iptal(); self.hedef = None
                    self.bekleme_bitis = simdi + 2.0
                    return
                if self.kacis_say < KURTULMA_HAK:
                    self._kacis_basla(self.hedef, f"{DONME_SURE:.0f} sn'dir yerinde dönüp duruyor")
                    return
                if mod == 'GARSON':
                    self._iptal(); self.hedef = None
                    self._garson_atla("yerinde dönüp duruyor")
                    return
                self.panel.log("Hedefe gidemiyor (yerinde dönüp duruyor, kurtulma hakkı bitti): durdu", "uyari")
                self._iptal(); self.hedef = None
                self._istek('mod', 'BEKLE', 'hedefe ulaşılamadı')
                return
            if mod == 'GARSON':
                self._garson_yonet(simdi)
                return
            if mod not in ('KESIF', 'DOLAS'):
                return
            if self.hedef is not None:
                if simdi - self.hedef_t > self.HEDEF_ZAMAN_ASIMI:
                    self.panel.log("Hedefe çok uzun sürdü, bırakıldı", "uyari")
                    self._kara_ekle(self.hedef); self._iptal(); self.hedef = None
                elif mod == 'KESIF' and r and simdi - self.hedef_t > 3 and not self._hala_kenar(self.hedef):
                    self._iptal(); self.hedef = None              # gidilen kenar artık bilinen yer: sıradakine geç
                elif simdi - self.hedef_kontrol > 1.0:
                    self.hedef_kontrol = simdi
                    if not self._hedef_guvenli(self.hedef):        # yaklaşınca hedefin dibi engel çıktı: vazgeç
                        self.panel.log("Hedef engelin dibinde kaldı (yaklaşınca görüldü): bırakıldı, başka yere gidiliyor", "uyari")
                        self._kara_ekle(self.hedef); self._iptal(); self.hedef = None
                return
            if simdi < self.bekleme_bitis or self.harita is None or r is None:
                return
            h = self._kesif_hedefi(r) if mod == 'KESIF' else self._dolas_hedefi(r)
            if h is None:
                if mod == 'KESIF':
                    self.panel.log("KEŞİF BİTTİ: gidilecek yeni yer kalmadı", "basari"); ses('bitti')
                    self._mod('BEKLE')
                else:
                    self.bekleme_bitis = simdi + 3.0
                return
            self._git(h)
        except Exception as e:
            self.panel.log(f"ROS köprüsü hatası: {e}", "hata")

    def _istek(self, tur, *a):
        if tur == 'mod':
            mod = a[0]
            if self.dis is not None and self.dis.gidiyor():
                self.dis.durdur("durduruldu")
                self.panel.log("Dış mekan sürüşü durduruldu", "uyari")
            if mod == 'BEKLE':
                self._iptal(); self.hedef = None; self.ka = None; self.bekleyen = None
                if self.garson is not None:
                    self.panel.log("Garson turu durduruldu", "uyari")
                self.garson = None; self.durum['garson'] = None
                self.panel.log("Otonom durdu" + (f" ({a[1]})" if len(a) > 1 else "")); ses('dur')
            elif mod in ('KESIF', 'DOLAS'):
                if not self.nav.wait_for_server(timeout_sec=1.0):
                    self.panel.log("Nav2 çalışmıyor (navigate_to_pose yok)", "hata"); ses('hata'); return
                ha = hy.aktif()
                if ha and ha['mod'] == 'KONUM' and mod == 'KESIF':
                    # 25 Kasım: haritayı sadece KEŞİF (ve panelde Genişlet) değiştirir. SERBEST DOLAŞ, hedefe ve
                    # yerlere gitme onaylanmış haritaya dokunmaz: harita "sadece konum" kipinde kalır.
                    self.panel.log(f"KEŞİF haritayı büyüteceği için '{ha['ad']}' genişletme kipine alınıyor", "bilgi")
                    self._konum_ara_basla(('mod', mod), yeniden=True)
                    hy.sec(ha['id'], 'GENISLET', f"Harita genişletme kipinde açılıyor: {ha['ad']}")
                    return
                if self._yeniden_aciliyor():
                    self._konum_ara_basla(('mod', mod), yeniden=True); return
                if not self._konum_var():
                    self._konum_ara_basla(('mod', mod)); return
                self._iptal(); self.hedef = None
                self.basarisiz_seri = 0
                self._mod(mod)
                if mod == 'KESIF':
                    self.kara = []
                    self.panel.log("KEŞİF başladı: önce bir tur dönüp etrafa bakıyor", "basari"); ses('kesif')
                    self._etrafa_bak()
                else:
                    self.panel.log("SERBEST DOLAŞ başladı", "basari"); ses('dolas')
        elif tur == 'hedef':
            self._dokunulan_hedef(a[0], a[1])
        elif tur == 'git':                                  # isimli yer: ('git', x, y, ad)
            self._hedefe_git(a[0], a[1], a[2] if len(a) > 2 else None)
        elif tur == 'konum_bul':                            # panel: KONUM BUL ya da "konum yanlış"
            # 8 Aralık: robot "bulundu" sansa da her zaman yeniden arar; bulunca yaptığı işe devam eder
            self._konum_ara_basla(self._surdur_istegi(), zorla=True)
        elif tur == 'garson':                               # ('garson', duraklar, donus)
            self._garson_basla(a[0], a[1] if len(a) > 1 else None)
        elif tur == 'garson_surdur':
            self._garson_surdur()
        elif tur == 'garson_devam':                         # panel: beklemeyi bitir, sıradakine geç
            if self.garson is not None and self.garson['asama'] == 'BEKLE':
                self.garson['bitis'] = 0.0
        elif tur == 'dis_git':                              # ('dis_git', yer adı)
            if self.dis is None:
                self.panel.log("Dış mekan modu çalışmıyor (dis_mekan.py açılamadı)", "hata"); return
            if self.gez.mod not in ('BEKLE', 'DIS'):
                self._istek('mod', 'BEKLE', 'dış mekan hedefi')
            self._iptal(); self.hedef = None; self.kacis = None
            tamam, mesaj = self.dis.git(a[0])
            self.panel.log(mesaj, "basari" if tamam else "uyari")
            if tamam:
                self._mod('DIS')
            else:
                ses('hata')
        elif tur == 'dis_kayit':                            # ('dis_kayit', 'bas' | 'bitir' | 'iptal', ad, bas_ad, son_ad)
            if self.dis is None:
                self.panel.log("Dış mekan modu çalışmıyor (dis_mekan.py açılamadı)", "hata"); return
            islem = a[0]
            if islem == 'bas':
                tamam, mesaj = self.dis.kayit_basla(a[1] if len(a) > 1 else "", a[2] if len(a) > 2 else "")
            else:
                tamam, mesaj = self.dis.kayit_bitir(a[3] if len(a) > 3 else "", iptal=(islem == 'iptal'))
            self.panel.log(mesaj, "basari" if tamam else "uyari"); ses('kayit' if tamam else 'hata')
        elif tur == 'kaydet':
            if self.gez.mod != 'BEKLE':
                self._istek('mod', 'BEKLE', 'harita kaydediliyor')
            tamam, mesaj = hy.kaydet()
            self.panel.log(mesaj, "basari" if tamam else "uyari"); ses('kayit' if tamam else 'hata')
            if tamam:                                       # yeniden açılınca konum takibi (çökme sanılmasın)
                self.son_baslangic = -1

    # ---- kayıtlı haritada yer bulma ----
    def _yeniden_aciliyor(self):
        """Panelden başka harita / kip seçilmiş ama RTAB-Map henüz o haritayla açılmamış mı?"""
        k, ha = self.konum, hy.aktif()
        if k.get('eski') or not ha or not k.get('id'):
            return False
        return k.get('id') != ha['id'] or k.get('mod') != ha['mod']

    def _konum_var(self):
        k = self.konum
        return bool(k.get('bulundu') or k.get('eski'))      # durum dosyası yoksa engelleme

    def _konum_takip(self):
        """harita_panele.py'nin yazdığı konum durumunu oku; RTAB-Map yeniden açıldıysa (harita değişti ya da çöktü) tepki ver"""
        k = self.konum = hy.konum_durumu()
        self.durum['izleme'] = '-' if k.get('eski') else ('OK' if k.get('bulundu') else 'KONUM ARANIYOR')
        # 8 Aralık: bulunmuş konum şüpheye düştüyse (harita_panele.py) otonomu durdur, yeniden ara, sonra devam et
        bulundu = None if k.get('eski') else bool(k.get('bulundu'))
        if (self.onceki_bulundu and bulundu is False and self.gez.mod in ('KESIF', 'DOLAS', 'HEDEF', 'GARSON')
                and k.get('baslangic', 0) == self.son_baslangic):
            self.panel.log("Konum şüpheli (" + (k.get('neden') or 'bilinmiyor') + "): robot durdu, kendini yeniden arıyor", "uyari")
            self._konum_ara_basla(self._surdur_istegi())
        self.onceki_bulundu = bulundu
        bas = k.get('baslangic', 0)
        if not bas or bas == self.son_baslangic:
            return
        ilk = self.son_baslangic == 0
        self.son_baslangic = bas
        if ilk:
            return
        self.harita = None
        self.kara = []
        mod = self.gez.mod
        if mod in ('KESIF', 'DOLAS'):                       # çökme sonrası: kendini bulunca kaldığı işe devam
            self.panel.log("RTAB-Map yeniden açıldı: robot kendini bulunca " + MOD_ADI.get(mod, mod) + " devam edecek", "uyari")
            self._konum_ara_basla(('mod', mod), yeniden=True, bas_t0=bas - 1)
        elif mod == 'HEDEF':
            self._iptal(); self.hedef = None
            self._mod('BEKLE')
            self.panel.log("RTAB-Map yeniden açıldı, hedefe gidiş durdu", "uyari")
        elif mod == 'GARSON':
            self.panel.log("RTAB-Map yeniden açıldı: robot kendini bulunca garson turuna devam edecek", "uyari")
            self._konum_ara_basla(('garson_surdur',), yeniden=True, bas_t0=bas - 1)

    def _konum_ara_basla(self, sonra, yeniden=False, bas_t0=None, zorla=False):
        """sonra: konum bulununca yapılacak istek. yeniden: RTAB-Map'in yeniden açılmasını bekle.
        zorla: robot 'bulundu' sansa da ara; ancak bu andan SONRA yeniden bulunursa kabul et (KONUM BUL, yanlış konum)"""
        self._iptal(); self.hedef = None; self.kacis = None
        self.bekleyen = sonra
        self.ka = {'asama': 'YENIDEN' if yeniden else 'DON', 'bas': time.time(), 'tur': 0, 'don_bitti': False,
                   'bas_t0': self.konum.get('baslangic', 0) if bas_t0 is None else bas_t0, 'zorla': zorla}
        self._mod('KONUM')
        if yeniden:
            self.panel.log("Harita yeniden açılıyor, ardından robot yerinde dönüp kendini arayacak", "bilgi")
        elif zorla:
            self.panel.log("Konum yeniden aranıyor: robot yerinde yavaşça dönüyor", "bilgi"); ses('hedef')
            self._konum_don()
        elif self._konum_var() and sonra is None:
            self.panel.log("Robot zaten haritada kendini bulmuş durumda", "basari")
            self.ka = None; self._mod('BEKLE')
        else:
            self.panel.log("Robot kayıtlı haritada yerini arıyor: yerinde yavaşça dönüyor", "bilgi"); ses('hedef')
            self._konum_don()

    def _konum_don(self):
        ka = self.ka
        ka['tur'] += 1
        ka['don_bitti'] = False
        self._don(lambda: ka.update(don_bitti=True))

    def _konum_ara_yonet(self, simdi):
        ka = self.ka
        if ka is None:
            self._mod('BEKLE'); return
        k = self.konum
        if ka['asama'] == 'YENIDEN':
            self.son_baslangic = k.get('baslangic', 0) or self.son_baslangic     # kendi isteğimiz: çökme sayılmasın
            if k.get('baslangic', 0) > ka['bas_t0'] and simdi - k['baslangic'] > 8.0:   # RTAB-Map açıldı, harita yüklendi
                ka['asama'] = 'DON'
                if not k.get('bulundu'):
                    self.panel.log("Harita açıldı, robot yerinde dönüp kendini arıyor", "bilgi")
                    self._konum_don()
            elif simdi - ka['bas'] > KONUM_YENIDEN_SURE:
                self.panel.log("Harita yeniden açılmadı (RTAB-Map kaydına bak: ~/altay_loglar/rtabmap.log)", "hata"); ses('hata')
                self.ka = None; self.bekleyen = None; self._mod('BEKLE')
            return
        if k.get('bulundu') and (not ka.get('zorla') or k.get('bulma_t', 0) > ka['bas']):
            self._iptal()
            self.ka = None
            self._mod('BEKLE')
            self.panel.log("Konum bulundu ✓", "basari"); ses('tanindi')
            sonra, self.bekleyen = self.bekleyen, None
            if sonra:
                self._istek(*sonra)
            return
        if ka['don_bitti']:
            if ka['tur'] < KONUM_TUR:
                self._konum_don()
            else:
                self.panel.log("Konum bulunamadı: robotu kolla haritanın bilinen bir yerine (daha önce gezdiği, "
                               "iyi aydınlık bir yer) götürüp tekrar dene", "uyari"); ses('hata')
                self.ka = None; self.bekleyen = None; self._mod('BEKLE')

    def _etrafa_bak(self):
        """Keşfin başında yerinde bir tur (Nav2 spin): harita her yönde dolsun"""
        self.bekleme_bitis = time.time() + 40
        if not self._don(lambda: setattr(self, 'bekleme_bitis', 0.0)):
            self.bekleme_bitis = 0.0

    def _don(self, bitince):
        """Yerinde bir tur (Nav2 spin). Bitince (başarılı ya da değil) bitince() çağrılır."""
        if not self.don.wait_for_server(timeout_sec=1.0):
            bitince(); return False
        g = self._Spin.Goal(); g.target_yaw = 2 * math.pi * 0.95
        try:
            g.time_allowance.sec = 40
        except Exception:
            pass
        f = self.don.send_goal_async(g)

        def kabul(f):
            k = f.result()
            if k is None or not k.accepted:
                bitince(); return
            self.hedef_kol = k
            k.get_result_async().add_done_callback(lambda _: bitince())
        f.add_done_callback(kabul)
        return True

    # ---- hedef seçimi ----
    def _izgara(self):
        g, info = self.harita
        res = info.resolution
        bos = (g >= 0) & (g < 50)
        dolu = g >= 65
        bilinmez = g < 0
        uzak = cv2.distanceTransform((~dolu).astype(np.uint8), cv2.DIST_L2, 5) * res
        return g, info, res, bos, dolu, bilinmez, uzak

    def _izgara_kapali(self):
        """Hedef seçmek için: engel kenarındaki DELIK_KAPAT genişliğine kadar delikler kapatılmış ızgara.
        Koyu örtü, cam gibi yüzeylerde ZED engeli noktalı görüyor; deliklerden arkadaki bilinmeyen alan
        keşif kenarı sanılıyor, hedef engelin dibine konuyordu (25 Kasım). Haritanın kendisi değişmez."""
        g, info, res, bos, dolu, bilinmez, uzak = self._izgara()
        r = max(1, int(round(self.DELIK_KAPAT / res / 2)))
        cek = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
        dolu = cv2.morphologyEx(dolu.astype(np.uint8), cv2.MORPH_CLOSE, cek) > 0
        bos, bilinmez = bos & ~dolu, bilinmez & ~dolu
        uzak = cv2.distanceTransform((~dolu).astype(np.uint8), cv2.DIST_L2, 5) * res
        return g, info, res, bos, dolu, bilinmez, uzak

    def _hedef_guvenli(self, h):
        """Hedef hâlâ engelden yeterince uzak mı (kapalı ızgarada)"""
        if self.harita is None or h is None:
            return True
        g, info, res, bos, dolu, bilinmez, uzak = self._izgara_kapali()
        i, j = self._hucre(info, *h)
        if not (0 <= i < g.shape[0] and 0 <= j < g.shape[1]):
            return True
        return uzak[i, j] >= self.HEDEF_KONTROL_MESAFE and not dolu[i, j]

    def _hucre(self, info, x, y):
        return int((y - info.origin.position.y) / info.resolution), int((x - info.origin.position.x) / info.resolution)

    def _dunya(self, info, i, j):
        return (info.origin.position.x + (j + 0.5) * info.resolution, info.origin.position.y + (i + 0.5) * info.resolution)

    def _kara_mi(self, x, y):
        return any(math.hypot(x - kx, y - ky) < self.KARA_YARICAP for kx, ky, _ in self.kara)

    def _kara_ekle(self, h):
        if h is not None:
            self.kara.append((h[0], h[1], time.time()))

    def _hala_kenar(self, h):
        g, info, res, bos, dolu, bilinmez, uzak = self._izgara_kapali()
        i, j = self._hucre(info, *h)
        r = int(round(0.8 / res))                       # hedef kenardan en fazla 0.6 m uzakta seçiliyor
        i0, j0 = max(i - r, 0), max(j - r, 0)
        return bool(bilinmez[i0:i + r + 1, j0:j + r + 1].any())

    def _kesif_hedefi(self, robot):
        g, info, res, bos, dolu, bilinmez, uzak = self._izgara_kapali()
        cek = np.ones((3, 3), np.uint8)
        kenar = bos & (cv2.dilate(bilinmez.astype(np.uint8), cek) > 0)
        n, etiket, ist, _ = cv2.connectedComponentsWithStats(kenar.astype(np.uint8), connectivity=8)
        guvenli = bos & (uzak >= self.GUVENLI_MESAFE)
        ri, rj = self._hucre(info, robot[0], robot[1])
        en_iyi, en_skor = None, 1e9
        yakin_r = int(round(0.6 / res))
        cekirdek = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * yakin_r + 1, 2 * yakin_r + 1))
        for k in range(1, n):
            boy = ist[k, cv2.CC_STAT_AREA] * res
            if boy < self.KESIF_MIN_KUME:
                continue
            x0, y0, w, h = ist[k, 0], ist[k, 1], ist[k, 2], ist[k, 3]
            a0, a1 = max(y0 - yakin_r, 0), min(y0 + h + yakin_r, g.shape[0])
            b0, b1 = max(x0 - yakin_r, 0), min(x0 + w + yakin_r, g.shape[1])
            parca = (etiket[a0:a1, b0:b1] == k).astype(np.uint8)
            aday = (cv2.dilate(parca, cekirdek) > 0) & guvenli[a0:a1, b0:b1]
            ii, jj = np.nonzero(aday)
            if len(ii) == 0:
                continue
            d = np.hypot(ii + a0 - ri, jj + b0 - rj) * res
            xs = info.origin.position.x + (jj + b0 + 0.5) * res
            ys = info.origin.position.y + (ii + a0 + 0.5) * res
            gecerli = d >= self.KESIF_MIN_UZAK
            for kx, ky, _ in self.kara:                     # kara listedekilerin çevresini ele
                gecerli &= np.hypot(xs - kx, ys - ky) >= self.KARA_YARICAP
            if not gecerli.any():
                continue
            sira = int(np.argmin(np.where(gecerli, d, np.inf)))
            skor = d[sira] - 0.5 * min(boy, 3.0)
            if skor < en_skor:
                en_iyi, en_skor = (float(xs[sira]), float(ys[sira])), skor
        return en_iyi

    def _dolas_hedefi(self, robot):
        g, info, res, bos, dolu, bilinmez, uzak = self._izgara_kapali()
        aday = bos & (uzak >= 0.5)
        ii, jj = np.nonzero(aday)
        if len(ii) == 0:
            return None
        ri, rj = self._hucre(info, robot[0], robot[1])
        d = np.hypot(ii - ri, jj - rj) * res
        uygun = np.nonzero((d >= self.DOLAS_MIN) & (d <= self.DOLAS_MAX))[0]
        if len(uygun) == 0:
            uygun = np.nonzero(d >= 1.0)[0]
            if len(uygun) == 0:
                return None
        for _ in range(30):
            k = uygun[self.rng.integers(len(uygun))]
            x, y = self._dunya(info, ii[k], jj[k])
            if not self._kara_mi(x, y):
                return (x, y)
        return None

    # ---- Nav2 ----
    def _git(self, h, tekrar=False):
        if not tekrar:
            self.kacis_say = 0
            h = self._hedef_kaydir(h)
        self.ilerleme = None
        r = self._robot()
        yaw = math.atan2(h[1] - r[1], h[0] - r[0]) if r else 0.0
        hedef = self._NavigateToPose.Goal()
        hedef.pose.header.frame_id = 'map'
        hedef.pose.header.stamp = self.node.get_clock().now().to_msg()
        hedef.pose.pose.position.x, hedef.pose.pose.position.y = float(h[0]), float(h[1])
        hedef.pose.pose.orientation.z, hedef.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.hedef, self.hedef_t = h, time.time()
        self.hedef_no += 1
        no = self.hedef_no
        f = self.nav.send_goal_async(hedef)
        f.add_done_callback(lambda f: self._kabul(f, no))

    def _kabul(self, f, no):
        k = f.result()
        if no != self.hedef_no:
            return
        if k is None or not k.accepted:
            self.panel.log("Nav2 hedefi kabul etmedi", "uyari")
            self._sonuc_isle(6, no); return
        self.hedef_kol = k
        k.get_result_async().add_done_callback(lambda r: self._sonuc_isle(r.result().status, no))

    def _sonuc_isle(self, durum, no):
        if no != self.hedef_no:
            return                                        # eski hedefin sonucu
        h, mod = self.hedef, self.gez.mod
        self.hedef = None
        if durum not in (4, 5) and mod != 'BEKLE' and h is not None and self.kacis_say < KURTULMA_HAK:
            self.hedef = h                                       # vazgeçme: kurtulup aynı hedefi tekrar dene
            self._kacis_basla(h, "Nav2 yol bulamadı")
            return
        if mod == 'GARSON' and self.garson is not None:
            g = self.garson
            if durum == 4:
                if g['asama'] == 'DONUS':
                    self._garson_bitir(f"başlangıç yerine ({g['donus']['ad']}) dönüldü")
                    return
                d = g['duraklar'][g['i']]
                g['asama'], g['bitis'] = 'BEKLE', time.time() + d['bekle']
                self.panel.log(f"'{d['ad']}' yerine varıldı ({g['i'] + 1}/{len(g['duraklar'])}): "
                               f"{d['bekle']} sn bekliyor", "basari"); ses('bitti')
            elif durum != 5:
                self._garson_atla("yol bulunamadı ya da takıldı")
            return
        if mod == 'HEDEF':
            if durum == 4:
                self.panel.log("HEDEFE VARILDI", "basari"); ses('bitti')
            elif durum != 5:
                self.panel.log("Hedefe gidilemedi (yol bulunamadı ya da takıldı)", "uyari"); ses('hata')
            self._mod('BEKLE')
            return
        if durum == 4:
            self.basarisiz_seri = 0
            if mod == 'DOLAS':
                self.bekleme_bitis = time.time() + 1.0
        elif durum != 5:
            self._kara_ekle(h)
            self.basarisiz_seri += 1
            self.panel.log(f"Hedefe gidilemedi, başka yer seçiliyor ({self.basarisiz_seri})", "uyari")
            if self.basarisiz_seri >= 6:
                self.panel.log("Üst üste 6 hedefe gidilemedi, otonom durdu. Robot sıkışmış olabilir", "hata"); ses('hata')
                self._mod('BEKLE')

    def _iptal(self):
        self.hedef_no += 1                                # bekleyen sonuçlar yok sayılsın
        k, self.hedef_kol = self.hedef_kol, None
        if k is not None:
            try:
                k.cancel_goal_async()
            except Exception:
                pass
        with self.kilit:
            self.cmd_t = 0.0

    # ---- garson turu (8 Aralık) ----
    def _surdur_istegi(self):
        """Konum yeniden aranırken: bulununca hangi işe devam edilecek"""
        mod = self.gez.mod
        if mod in ('KESIF', 'DOLAS'):
            return ('mod', mod)
        if mod == 'GARSON' and self.garson is not None:
            return ('garson_surdur',)
        if mod == 'HEDEF' and self.son_hedef is not None:
            return ('git',) + tuple(self.son_hedef)
        if mod == 'KONUM':
            return self.bekleyen
        return None

    def _garson_basla(self, duraklar, donus=None):
        """duraklar: [{'ad', 'x', 'y', 'bekle'}] sırayla gidilir, her birinde 'bekle' sn beklenir. donus: {'ad','x','y'} ya da None"""
        if not duraklar:
            self.panel.log("Garson: gidilecek yer yok", "uyari"); return
        if not self.nav.wait_for_server(timeout_sec=1.0):
            self.panel.log("Nav2 çalışmıyor (navigate_to_pose yok)", "hata"); ses('hata'); return
        self.garson = {'duraklar': duraklar, 'i': 0, 'asama': 'GIT', 'bitis': 0.0, 'donus': donus, 'atlanan': []}
        if self._yeniden_aciliyor():
            self._konum_ara_basla(('garson_surdur',), yeniden=True); return
        if not self._konum_var():
            self._konum_ara_basla(('garson_surdur',)); return
        self.panel.log("GARSON turu başladı: " + " → ".join(f"{d['ad']} ({d['bekle']} sn)" for d in duraklar)
                       + (f" → dönüş: {donus['ad']}" if donus else ""), "basari"); ses('hedef')
        self._garson_surdur()

    def _garson_surdur(self):
        g = self.garson
        if g is None:
            self._mod('BEKLE'); return
        self._mod('GARSON')
        if g['asama'] == 'BEKLE':
            return                                          # beklerken konum aranmıştı: bekleme sürer
        self._garson_git()

    def _garson_git(self):
        g = self.garson
        self._iptal(); self.hedef = None; self.kacis = None; self.kacis_say = 0
        if g['asama'] == 'DONUS' or g['i'] >= len(g['duraklar']):
            if g['donus'] and g['asama'] != 'DONUS':
                g['asama'] = 'DONUS'
                self.panel.log(f"Duraklar bitti, '{g['donus']['ad']}' yerine dönülüyor", "bilgi")
                self._git((g['donus']['x'], g['donus']['y']))
            elif g['asama'] == 'DONUS':
                self._git((g['donus']['x'], g['donus']['y']))
            else:
                self._garson_bitir()
            return
        d = g['duraklar'][g['i']]
        g['asama'] = 'GIT'
        self.panel.log(f"Garson: '{d['ad']}' yerine gidiliyor ({g['i'] + 1}/{len(g['duraklar'])})", "bilgi")
        self._git((d['x'], d['y']))

    def _garson_atla(self, neden):
        g = self.garson
        if g is None:
            return
        if g['asama'] == 'DONUS':
            self._garson_bitir(f"dönüş yerine gidilemedi ({neden})"); return
        d = g['duraklar'][g['i']]
        g['atlanan'].append(d['ad'])
        self.panel.log(f"'{d['ad']}' yerine gidilemedi ({neden}): atlandı, sıradakine geçiliyor", "uyari"); ses('hata')
        g['i'] += 1
        self._garson_git()

    def _garson_bitir(self, ek=""):
        g = self.garson
        atlanan = g['atlanan'] if g else []
        self.panel.log("GARSON TURU BİTTİ" + (f": {ek}" if ek else "")
                       + (f" (gidilemeyen: {', '.join(atlanan)})" if atlanan else ""), "uyari" if atlanan else "basari")
        ses('bitti')
        self.garson = None; self.durum['garson'] = None
        self._iptal(); self.hedef = None
        self._mod('BEKLE')

    def _garson_yonet(self, simdi):
        g = self.garson
        if g is None:
            self._mod('BEKLE'); return
        if g['asama'] == 'BEKLE' and simdi >= g['bitis']:
            g['i'] += 1
            self._garson_git()
            g = self.garson
        if g is None:
            return
        d = g['duraklar'][g['i']] if g['i'] < len(g['duraklar']) else None
        self.durum['garson'] = {
            'duraklar': [x['ad'] for x in g['duraklar']], 'i': g['i'], 'asama': g['asama'],
            'kalan': max(0, round(g['bitis'] - simdi)) if g['asama'] == 'BEKLE' else None,
            'su_an': g['donus']['ad'] if g['asama'] == 'DONUS' and g['donus'] else (d['ad'] if d else None),
            'atlanan': g['atlanan']}

    def _dokunulan_hedef(self, u, v):
        p = hy.piksel_dunya(u, v)
        if p is None:
            self.panel.log("Hedef alınamadı: harita henüz yok", "uyari"); return
        self._hedefe_git(p[0], p[1])

    def _hedefe_git(self, x, y, ad=None):
        if not self.nav.wait_for_server(timeout_sec=1.0):
            self.panel.log("Nav2 çalışmıyor (navigate_to_pose yok)", "hata"); ses('hata'); return
        if self._yeniden_aciliyor():
            self._konum_ara_basla(('git', x, y, ad), yeniden=True); return
        if not self._konum_var():
            self._konum_ara_basla(('git', x, y, ad)); return
        self._iptal()
        self._mod('HEDEF')
        self.son_hedef = (x, y, ad)
        self.panel.log((f"'{ad}' yerine gidiliyor" if ad else "Hedefe gidiliyor") + f": x={x:.1f} m  y={y:.1f} m", "basari")
        ses('hedef')
        self._git((x, y))


# ---------------- 1. BLUETOOTH ----------------
print(f"[{BD_ADDR}] cihazına bağlanılıyor...")
try:
    s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    s.connect((BD_ADDR, PORT))
    s.settimeout(1.0)
    print("\n>>> BAĞLANTI BAŞARILI! Sürüşe hazır! <<<\n")
except Exception as e:
    print(f"\nBağlantı Hatası: {e}")
    sys.exit(1)

# ---------------- 2. KOL ----------------
pygame.init()
pygame.joystick.init()
if pygame.joystick.get_count() == 0:
    print("Oyun kolu bulunamadı! Bluetooth bağlantısını kontrol edin.")
    s.close()
    sys.exit(1)
joystick = pygame.joystick.Joystick(0)
joystick.init()
print(f"Bağlanan Kol: {joystick.get_name()}")
print("Sol çubuk: sürüş  X: kilit  L1/R1: hız  ÜÇGEN: keşif  KARE: dolaş  DAİRE: dur  OPTIONS: kaydet  SHARE 2 sn: çıkış\n")

panel = WebPanel()
panel.log("Sürücü başladı, Bluetooth bağlı (" + joystick.get_name() + ")", "basari")
if ROS_MODU:
    try:
        otonom = RosKopru(panel)
    except Exception as e:                       # ROS yoksa ya da kurulmamışsa elle sürüş yine çalışsın
        print("ROS köprüsü açılamadı:", e)
        panel.log(f"ROS köprüsü açılamadı ({e}), sadece elle sürüş", "hata")
        otonom = Otonom(panel)
else:
    otonom = Otonom(panel)

son_komut = 'S'
son_gonderim = 0.0
gelen = ""
sensor = {'on': -1, 'sol': -1, 'sag': -1, 'kapak': None, 'fren': 0}
son_veri = 0.0
baglanti_var = True
mevcut_hiz_kademesi = 3
kilit_mesaj_bitis = 0.0
acil_onceki = False
veri_onceki = False
onceki_tus = {}              # tüm tuşlar: açılışta basılı sayılır (launcher'ı açan ÜÇGEN hemen tetiklemesin)
cikis_bas = None


def butona_bak(no):
    return bool(joystick.get_button(no)) if no < joystick.get_numbuttons() else False


def yeni_basildi(no):
    b = butona_bak(no)
    onceki = onceki_tus.get(no, True)
    onceki_tus[no] = b
    return b and not onceki


time.sleep(0.1)
gonder(s, HIZ_HARFLERI[mevcut_hiz_kademesi]); time.sleep(0.05); gonder(s, HIZ_HARFLERI[mevcut_hiz_kademesi])

try:
    while True:
        pygame.event.pump()
        simdi = time.time()

        forward = -joystick.get_axis(1)
        turn = joystick.get_axis(0)
        elle = None
        if forward > ESIK: elle = 'F'
        elif forward < -ESIK: elle = 'B'
        elif turn > ESIK: elle = 'R'
        elif turn < -ESIK: elle = 'L'

        if TUS_GOSTER:
            for b in range(joystick.get_numbuttons()):
                if joystick.get_button(b):
                    print(f"\r[tuş {b} basılı]                              ", end='', flush=True)

        # --- tuşlar ---
        if yeni_basildi(KESIF_TUSU):
            otonom.istek('mod', 'BEKLE' if otonom.gez.mod == 'KESIF' else 'KESIF', 'kumanda')
        if yeni_basildi(DOLAS_TUSU):
            otonom.istek('mod', 'BEKLE' if otonom.gez.mod == 'DOLAS' else 'DOLAS', 'kumanda')
        if yeni_basildi(DUR_TUSU):
            otonom.istek('mod', 'BEKLE', 'kumanda')
        if yeni_basildi(KAYDET_TUSU):
            otonom.istek('kaydet')
        if butona_bak(CIKIS_TUSU) and not onceki_tus.get(CIKIS_TUSU, True):
            cikis_bas = cikis_bas or simdi
            if simdi - cikis_bas > CIKIS_SN:
                print("\nSHARE basılı tutuldu: sürücü kapanıyor...")
                panel.log("Sürücü kumandadan kapatıldı", "uyari")
                break
        else:
            cikis_bas = None
            onceki_tus[CIKIS_TUSU] = butona_bak(CIKIS_TUSU)

        # --- panelden gelen komutlar ---
        for k in panel.komutlari_al():
            tur = k.get('tur')
            if tur == 'mod':
                otonom.istek('mod', k.get('mod', 'BEKLE'), 'panel')
            elif tur == 'hedef':
                otonom.istek('hedef', float(k.get('u', 0)), float(k.get('v', 0)))
            elif tur == 'git':
                otonom.istek('git', float(k.get('x', 0)), float(k.get('y', 0)), str(k.get('ad', '')))
            elif tur in ('kaydet', 'yeni', 'konum_bul', 'garson_devam'):
                otonom.istek(tur)
            elif tur == 'garson':
                otonom.istek('garson', k.get('duraklar') or [], k.get('donus'))
            elif tur == 'dis_git':
                otonom.istek('dis_git', str(k.get('ad', '')))
            elif tur == 'dis_kayit':
                otonom.istek('dis_kayit', str(k.get('islem', '')), str(k.get('ad', '')),
                             str(k.get('bas_ad', '')), str(k.get('son_ad', '')))

        # --- acil dur ---
        acil = panel.acil_dur
        if acil != acil_onceki:
            print("\n!!! PANELDEN ACİL DURDURMA !!!\n" if acil else "\n>>> Acil durdurma kaldırıldı <<<\n")
            if acil:
                otonom.istek('mod', 'BEKLE', 'acil durdurma')
            acil_onceki = acil

        # --- kilit ---
        panel_kilit = panel.kilit_istegi_al()
        if yeni_basildi(KILIT_TUSU) or panel_kilit:
            if gonder(s, 'UUUUU'):
                kilit_mesaj_bitis = simdi + 2.0
                panel.log("KİLİT AÇILDI (" + ("panelden" if panel_kilit else "kol X tuşu") + ")", "basari")

        # --- hız kademesi (elle sürüş) ---
        if yeni_basildi(HIZ_ARTIR_TUS) and mevcut_hiz_kademesi < 5:
            mevcut_hiz_kademesi += 1; gonder(s, HIZ_HARFLERI[mevcut_hiz_kademesi])
        if yeni_basildi(HIZ_AZALT_TUS) and mevcut_hiz_kademesi > 1:
            mevcut_hiz_kademesi -= 1; gonder(s, HIZ_HARFLERI[mevcut_hiz_kademesi])

        # --- ne gönderilecek ---
        aralik = TEKRAR_SN
        if elle:
            if otonom.aktif():
                otonom.istek('mod', 'BEKLE', 'elle müdahale')
            komut = {'F': 'B', 'B': 'F'}.get(elle, elle) if ILERI_GERI_TERS else elle
            durum_yazi = KOMUT_METINLERI[elle].strip()
        elif acil:
            komut, durum_yazi = 'S', "ACİL DUR"
        elif otonom.aktif():
            k = otonom.komut()
            komut = nav.m_paketi(*k) if k else 'S'
            aralik = OTONOM_TEKRAR_SN
            durum_yazi = "OTONOM: " + MOD_ADI.get(otonom.gez.mod, otonom.gez.mod)
        else:
            komut, durum_yazi = 'S', "DUR"

        if komut != son_komut or simdi - son_gonderim >= aralik:
            if not gonder(s, komut):
                baglanti_var = False
                print("\n\n!!! Bluetooth bağlantısı koptu. Robot kendiliğinden duracak !!!")
                panel.log("Bluetooth bağlantısı koptu, robot kendiliğinden duracak", "hata")
                time.sleep(0.5)
                break
            son_komut, son_gonderim = komut, simdi

        # --- robottan telemetri ---
        hazir, _, _ = select.select([s], [], [], 0)
        if hazir:
            try:
                parca = s.recv(256)
            except OSError:
                parca = b""
            if parca:
                gelen += parca.decode('ascii', errors='ignore')
                while '\n' in gelen:
                    satir, gelen = gelen.split('\n', 1)
                    p = satir.strip().split(',')
                    if len(p) == 6 and p[0] == 'D':
                        try:
                            sensor.update(on=int(p[1]), sol=int(p[2]), sag=int(p[3]), kapak=int(p[4]), fren=int(p[5]))
                            son_veri = simdi
                            otonom.tele = dict(sensor, t=simdi)
                        except ValueError:
                            pass

        veri_var = bool(son_veri and simdi - son_veri < SENSOR_KOPMA_SN)
        if veri_var != veri_onceki and not veri_var:
            print("\n(robottan sensör verisi gelmiyor)")
            panel.log("Robottan (Arduino) veri gelmiyor: Arduino'nun gücü gitmiş ya da yeniden başlamış olabilir", "hata")
        if not veri_var and otonom.aktif():
            otonom.istek('mod', 'BEKLE', 'Arduino verisi yok, ön fren bilinmiyor')
        veri_onceki = veri_var

        d = otonom.durum
        panel.guncelle(on=sensor['on'], sol=sensor['sol'], sag=sensor['sag'], kapak=sensor['kapak'],
                       fren=sensor['fren'], hiz=mevcut_hiz_kademesi, durum=durum_yazi, sensor_var=veri_var,
                       zed=d['zed'], izleme=d['izleme'], mod=d['mod'], nav_durum=d['nav_durum'],
                       nav_mesaj=d['nav_mesaj'], kayit=d['kayit'], on_zed=d['on_zed'], konum=d['konum'],
                       garson=d.get('garson'), gps=d.get('gps'), dis=d.get('dis'))

        if not TUS_GOSTER:
            if veri_var:
                bilgi = f"Ön:{cm_yaz(sensor['on'])}  Sol:{cm_yaz(sensor['sol'])}  Sağ:{cm_yaz(sensor['sag'])}  Fren:{'VAR' if sensor['fren'] else 'yok'}"
            else:
                bilgi = "Sensör verisi bekleniyor...                    "
            kilit = "  KİLİT AÇIK" if simdi < kilit_mesaj_bitis else ""
            print(f"\r[{durum_yazi:22s}] Hız:{mevcut_hiz_kademesi}/5  ZED:{d['zed']} {d['izleme']}  {bilgi}{kilit}  "
                  f"Panel:{'✓' if panel.bagli else '–'}   ", end='', flush=True)

        time.sleep(0.02)

except KeyboardInterrupt:
    print("\nÇıkış yapılıyor...")
    panel.log("Sürücü programı kapatıldı", "uyari")

finally:
    if baglanti_var:
        gonder(s, 'S')
    print("\nHarita kaydediliyor, ZED kapatılıyor...")
    durdur = threading.Event()

    def s_yolla():                     # kayıt sürerken robot dursun (Arduino 0.7 sn'de durur ama yine de)
        while not durdur.is_set():
            gonder(s, 'S'); time.sleep(0.2)
    threading.Thread(target=s_yolla, daemon=True).start()
    otonom.kapat()
    durdur.set()
    time.sleep(0.5)                    # son loglar panele gitsin
    try:
        s.close()
    except Exception:
        pass
    pygame.quit()
    print("Bağlantılar güvenle kapatıldı.")
