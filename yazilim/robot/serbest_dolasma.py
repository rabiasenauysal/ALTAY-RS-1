# -*- coding: utf-8 -*-
"""
ALTAY RS-1  SERBEST DOLAŞMA (otonom, haritasız)

ZED 2 derinlik verisinden robotun önündeki boş alanı hesaplar, engellerden kaçarak dolaşır.
Arduino'daki ön ultrasonik fren ve 0.7 sn komut zaman aşımı aynen çalışmaya devam eder
(yani bu program çökse ya da Bluetooth kopsa robot kendiliğinden durur).

KULLANIM
  python3 serbest_dolasma.py
  Açılınca robot DURUR ve bekler. Görüntü penceresi seçiliyken:
     o  : otonomu başlat / durdur
     boşluk : hemen dur (otonom kapanır)
     k  : kamera yüksekliğini yeniden ölç (önü 2 m boşken)
     q  : çıkış
  Oyun kolu bağlıysa: sol analog oynatılınca otonom kapanır ve elle sürersin,
     üçgen (OTONOM_TUSU) otonomu açar/kapatır, çarpı kilidi açar.

GEREKENLER: ZED SDK + pyzed, numpy, opencv-python, pygame (oyun kolu için, zorunlu değil)
"""
import math, select, socket, sys, time, csv
import numpy as np

try:
    import pyzed.sl as sl
except ImportError:
    print("pyzed bulunamadı. ZED SDK'nın Python paketi kurulu olmalı."); sys.exit(1)
try:
    import cv2
except ImportError:
    cv2 = None
try:
    import pygame
except ImportError:
    pygame = None

# ======================= AYARLAR =======================
BD_ADDR = "00:18:91:D6:96:3A"
PORT = 1

KAMERA_YUKSEKLIK = 0.28     # m, zeminden kamera merkezine (modelden). Açılışta otomatik ölçülür.
KAMERA_ON_PAY = 0.08        # m, kameradan robotun en ön noktasına
YARIM_GENISLIK = 0.25       # m, robotun yarı genişliği (tekerler dahil)
YAN_PAY = 0.07              # m, yanlardan bırakılan güvenlik payı
ENGEL_MIN_H = 0.05          # m, bunun altı zemin sayılır
ENGEL_MAX_H = 0.45          # m, bunun üstü robotun üstünden geçer (masa tablası vb. dikkat!)
CUKUR_H = -0.08             # m, zeminin bu kadar altı (merdiven, çukur) engel sayılır
BAKIS = 3.0                 # m, en uzak bakılan mesafe

DUR_MESAFE = 0.45           # m, önde bu kadar yakın engel varsa dur ve dön
YAVAS_MESAFE = 0.90         # m, bu mesafede engel varsa boş tarafa doğru hafif kır
TEMIZ_MESAFE = 1.00         # m, dönerken önü bu kadar açılınca tekrar ilerle
YAN_SONAR_MIN = 18          # cm, yan ultrasonik bundan yakınsa o taraftan uzaklaş
DONUS_MAX_SN = 6.0          # bir yöne en fazla bu kadar dön, sonra diğer yönü dene
TAKILMA_SN = 2.5            # ileri komutu verildiği halde bu sürede 5 cm ilerlemediyse takıldı say
GERI_SN = 0.5               # takılınca bu kadar geri git (arkada sensör yok, kısa tutuldu)
DUZELTME_SN = 0.15          # hafif yön düzeltmesinde dönüş komutunun süresi
KOMUT_ARALIK = 0.10         # s, Arduino'ya komut tekrar aralığı (Arduino 0.7 sn'de durur)

OTONOM_TUSU = 2             # PS4 kolunda üçgen (Linux'ta genelde 2). Olmazsa TUS_GOSTER=True yap
KILIT_TUSU = 0              # çarpı
TUS_GOSTER = False
KOL_ESIK = 0.35
LOG_DOSYASI = "otonom_log.csv"
SEKTOR_SAYISI = 11          # -55 ile +55 derece arası dilim sayısı
# =======================================================


# ---------------- Bluetooth ----------------
class Robot:
    def __init__(self):
        self.s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
        self.s.connect((BD_ADDR, PORT))
        self.s.settimeout(1.0)
        self.buf = ""
        self.tele = {'on': -1, 'sol': -1, 'sag': -1, 'kapak': None, 'fren': 0, 't': 0.0}
        self.son_komut = None
        self.son_zaman = 0.0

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


# ---------------- Geometri ----------------
def quat_rot(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])

def egim_duzelt(q):
    """IMU yöneliminden yalnız eğim ve yatışı alır (sapma atılır): kamera noktaları yere paralel olur"""
    R = quat_rot(q)
    yaw = math.atan2(R[1, 0], R[0, 0])
    c, s = math.cos(-yaw), math.sin(-yaw)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return Rz @ R

def noktalar(xyz, R):
    """HxWx3 (kamera, X ileri Y sol Z yukarı, metre) -> geçerli noktalar Nx3 (yere paralel)"""
    p = xyz.reshape(-1, 3)
    p = p[np.isfinite(p).all(axis=1)]
    return p @ R.T

def kamera_yuksekligi_olc(p):
    """Önü boşken zemin noktalarından kamera yüksekliğini bulur"""
    m = (p[:, 0] > 0.6) & (p[:, 0] < 2.0) & (np.abs(p[:, 1]) < 0.5) & (p[:, 2] < -0.1)
    z = p[m, 2]
    if len(z) < 300:
        return None
    hist, kenar = np.histogram(z, bins=np.arange(-0.8, -0.09, 0.01))
    i = int(np.argmax(hist))
    return -float((kenar[i] + kenar[i + 1]) / 2)

def algila(p, cam_h):
    """Engelleri bulur: önündeki koridorun mesafesi + açısal dilimlerde serbest mesafe"""
    h = p[:, 2] + cam_h
    ileri = (p[:, 0] > 0.15) & (p[:, 0] < BAKIS)
    engel = ileri & (((h > ENGEL_MIN_H) & (h < ENGEL_MAX_H)) | ((h < CUKUR_H) & (p[:, 0] < 1.2)))
    e = p[engel]
    yarim = YARIM_GENISLIK + YAN_PAY
    kor = e[np.abs(e[:, 1]) < yarim]
    if len(kor) >= 15:
        on = float(np.sort(kor[:, 0])[14]) - KAMERA_ON_PAY      # en yakın 15. nokta: tek tük gürültüyü yok sayar
    else:
        on = BAKIS
    ac = np.degrees(np.arctan2(e[:, 1], e[:, 0]))
    r = np.hypot(e[:, 0], e[:, 1])
    kenarlar = np.linspace(-55, 55, SEKTOR_SAYISI + 1)
    sek = []
    for i in range(SEKTOR_SAYISI):
        m = (ac >= kenarlar[i]) & (ac < kenarlar[i + 1])
        rr = r[m]
        sek.append(float(np.sort(rr)[9]) if len(rr) >= 10 else BAKIS)
    sek = np.array(sek)                     # sek[0] en sağ (-55), sek[-1] en sol (+55)
    yari = SEKTOR_SAYISI // 2
    sag_bos = float(np.mean(sek[:yari])); sol_bos = float(np.mean(sek[yari + 1:]))
    return {'on': max(on, 0.0), 'sek': sek, 'sol': sol_bos, 'sag': sag_bos, 'n': int(len(p))}


# ---------------- Karar ----------------
class Pilot:
    """ILERI -> (engel) -> DON -> (önü açıldı) -> ILERI ; takılınca GERI -> DON"""
    def __init__(self):
        self.durum = 'ILERI'
        self.yon = 'L'
        self.t0 = time.time()
        self.temiz_sayac = 0
        self.duzeltme_bitis = 0.0
        self.duzeltme_yon = None
        self.ilerleme_ref = None

    def sifirla(self):
        self.__init__()

    def karar(self, a, tele, konum, simdi):
        fren = tele.get('fren', 0) == 1 and simdi - tele.get('t', 0) < 1.0
        sol_s, sag_s = tele.get('sol', -1), tele.get('sag', -1)

        if self.durum == 'GERI':
            if simdi - self.t0 < GERI_SN:
                return 'B'
            self._don_basla(a, simdi)

        if self.durum == 'DON':
            if a['on'] > TEMIZ_MESAFE and not fren:
                self.temiz_sayac += 1
            else:
                self.temiz_sayac = 0
            if self.temiz_sayac >= 3:
                self.durum, self.t0 = 'ILERI', simdi
                self.ilerleme_ref = (simdi, konum)
                return 'F'
            if simdi - self.t0 > DONUS_MAX_SN:                     # bu yönde açıklık bulunamadı
                self.yon = 'R' if self.yon == 'L' else 'L'
                self.t0 = simdi
            return self.yon

        # ---- ILERI ----
        if a['on'] < DUR_MESAFE or fren:
            self._don_basla(a, simdi)
            return 'S'
        # takılma kontrolü (ZED konum takibi ile)
        if konum is not None:
            if self.ilerleme_ref is None:
                self.ilerleme_ref = (simdi, konum)
            t_ref, k_ref = self.ilerleme_ref
            if np.linalg.norm(np.array(konum) - np.array(k_ref)) > 0.05:
                self.ilerleme_ref = (simdi, konum)
            elif simdi - t_ref > TAKILMA_SN:
                self.durum, self.t0 = 'GERI', simdi
                return 'B'
        # hafif yön düzeltmesi
        if simdi < self.duzeltme_bitis:
            return self.duzeltme_yon
        istek = None
        if 0 < sol_s < YAN_SONAR_MIN:
            istek = 'R'
        elif 0 < sag_s < YAN_SONAR_MIN:
            istek = 'L'
        elif a['on'] < YAVAS_MESAFE:
            if a['sol'] > a['sag'] + 0.3:
                istek = 'L'
            elif a['sag'] > a['sol'] + 0.3:
                istek = 'R'
        if istek and simdi > self.duzeltme_bitis + DUZELTME_SN:   # düzeltmeler arasında bir ileri adımı bırak
            self.duzeltme_yon, self.duzeltme_bitis = istek, simdi + DUZELTME_SN
            return istek
        return 'F'

    def _don_basla(self, a, simdi):
        self.durum, self.t0, self.temiz_sayac = 'DON', simdi, 0
        self.yon = 'L' if a['sol'] >= a['sag'] else 'R'


# ---------------- Görselleştirme ----------------
def ciz(frame, a, durum, komut, otonom, tele, cam_h):
    if cv2 is None:
        return None
    img = np.ascontiguousarray(frame[:, :, :3])
    H, W = img.shape[:2]
    n = len(a['sek'])
    for i, d in enumerate(a['sek'][::-1]):           # ekranda soldan sağa
        x0 = int(i * W / n); x1 = int((i + 1) * W / n) - 2
        boy = int(min(d, BAKIS) / BAKIS * (H * 0.35))
        renk = (0, 200, 0) if d > TEMIZ_MESAFE else ((0, 200, 255) if d > DUR_MESAFE else (0, 0, 255))
        cv2.rectangle(img, (x0, H - boy), (x1, H), renk, -1)
    yazi = [f"OTONOM: {'ACIK' if otonom else 'KAPALI'}   durum: {durum}   komut: {komut}",
            f"on (ZED): {a['on']:.2f} m   sol bos: {a['sol']:.2f}   sag bos: {a['sag']:.2f}   kamera h: {cam_h:.2f} m",
            f"sonar on/sol/sag: {tele['on']}/{tele['sol']}/{tele['sag']} cm   fren: {tele['fren']}",
            "o: otonom   bosluk: dur   k: yukseklik olc   q: cikis"]
    for i, t in enumerate(yazi):
        cv2.putText(img, t, (8, 20 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
        cv2.putText(img, t, (8, 20 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return img


# ---------------- Ana program ----------------
def zed_ac():
    zed = sl.Camera()
    init = sl.InitParameters()
    init.camera_resolution = sl.RESOLUTION.HD720
    init.camera_fps = 30
    for ad in ('PERFORMANCE', 'NEURAL_LIGHT', 'NEURAL'):       # SDK sürümüne göre hangisi varsa
        if hasattr(sl.DEPTH_MODE, ad):
            init.depth_mode = getattr(sl.DEPTH_MODE, ad); break
    init.coordinate_units = sl.UNIT.METER
    init.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD
    init.depth_minimum_distance = 0.3
    try:
        init.depth_maximum_distance = BAKIS + 1
    except AttributeError:
        pass
    err = zed.open(init)
    if err != sl.ERROR_CODE.SUCCESS:
        print("ZED açılamadı:", err); sys.exit(1)
    zed.enable_positional_tracking(sl.PositionalTrackingParameters())
    return zed


def main():
    print("ZED açılıyor..."); zed = zed_ac()
    print(f"Robota bağlanılıyor [{BD_ADDR}]...")
    try:
        robot = Robot()
    except Exception as e:
        print("Bluetooth bağlantı hatası:", e); zed.close(); sys.exit(1)
    robot.gonder('S', True)

    kol = None
    if pygame is not None:
        pygame.init(); pygame.joystick.init()
        if pygame.joystick.get_count() > 0:
            kol = pygame.joystick.Joystick(0); kol.init(); print("Oyun kolu:", kol.get_name())

    rt = sl.RuntimeParameters()
    res = sl.Resolution(320, 180)
    pc, im, poz, sd = sl.Mat(), sl.Mat(), sl.Pose(), sl.SensorsData()
    cam_h = KAMERA_YUKSEKLIK
    olc_istek = True
    otonom = False
    pilot = Pilot()
    onceki_tus = {}
    log = open(LOG_DOSYASI, 'a', newline=''); yaz = csv.writer(log)
    yaz.writerow(['zaman', 'otonom', 'durum', 'komut', 'on_zed', 'sol_bos', 'sag_bos', 'sonar_on', 'sonar_sol', 'sonar_sag', 'fren', 'x', 'y'])
    print("Hazır. Robot duruyor. Pencerede 'o' ile otonomu başlat.")
    if cv2 is None and kol is None:
        print("Pencere (opencv) ve oyun kolu yok: otonom 5 saniye sonra başlayacak, durdurmak için Ctrl+C.")
        time.sleep(5); otonom = True
    try:
        while True:
            if zed.grab(rt) != sl.ERROR_CODE.SUCCESS:
                robot.gonder('S'); continue
            simdi = time.time()
            robot.oku()
            zed.retrieve_measure(pc, sl.MEASURE.XYZ, sl.MEM.CPU, res)
            zed.retrieve_image(im, sl.VIEW.LEFT, sl.MEM.CPU, res)
            zed.get_sensors_data(sd, sl.TIME_REFERENCE.IMAGE)
            R = egim_duzelt(sd.get_imu_data().get_pose().get_orientation().get())
            p = noktalar(pc.get_data()[:, :, :3], R)
            if olc_istek:
                h = kamera_yuksekligi_olc(p)
                if h and 0.15 < h < 0.5:
                    cam_h = h; print(f"Kamera yüksekliği ölçüldü: {cam_h:.3f} m")
                else:
                    print(f"Zemin bulunamadı, model değeri kullanılıyor: {cam_h:.3f} m (önü 2 m boşken 'k' ile tekrar dene)")
                olc_istek = False
            konum = None
            if zed.get_position(poz, sl.REFERENCE_FRAME.WORLD) == sl.POSITIONAL_TRACKING_STATE.OK:
                t = poz.get_translation(sl.Translation()).get(); konum = (float(t[0]), float(t[1]))
            a = algila(p, cam_h)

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
                        if TUS_GOSTER: print(f"[tuş {b}]")
                        if b == OTONOM_TUSU:
                            otonom = not otonom; pilot.sifirla(); print("OTONOM", "AÇIK" if otonom else "KAPALI")
                        if b == KILIT_TUSU:
                            robot.gonder('UUUUU', True)
                    onceki_tus[b] = bas
                if elle and otonom:
                    otonom = False; print("Elle müdahale: OTONOM KAPALI")

            if otonom:
                komut = pilot.karar(a, robot.tele, konum, simdi)
            else:
                komut = elle or 'S'
            robot.gonder(komut)

            yaz.writerow([f"{simdi:.2f}", int(otonom), pilot.durum, komut, f"{a['on']:.2f}", f"{a['sol']:.2f}", f"{a['sag']:.2f}",
                          robot.tele['on'], robot.tele['sol'], robot.tele['sag'], robot.tele['fren'],
                          f"{konum[0]:.2f}" if konum else '', f"{konum[1]:.2f}" if konum else ''])

            img = ciz(im.get_data(), a, pilot.durum, komut, otonom, robot.tele, cam_h)
            if img is not None:
                cv2.imshow('ALTAY RS-1 serbest dolasma', img)
                k = cv2.waitKey(1) & 0xFF
                if k == ord('q'):
                    break
                if k == ord('o'):
                    otonom = not otonom; pilot.sifirla(); print("OTONOM", "AÇIK" if otonom else "KAPALI")
                if k == ord(' '):
                    otonom = False; robot.gonder('S', True); print("DUR")
                if k == ord('k'):
                    olc_istek = True
            else:
                print(f"\r{('OTONOM' if otonom else 'bekliyor')} {pilot.durum:5s} {komut}  on {a['on']:.2f} m  sol {a['sol']:.2f}  sag {a['sag']:.2f}   ", end='', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        robot.kapat(); zed.close(); log.close()
        if cv2 is not None:
            cv2.destroyAllWindows()
        print("\nKapatıldı.")


if __name__ == '__main__':
    main()
