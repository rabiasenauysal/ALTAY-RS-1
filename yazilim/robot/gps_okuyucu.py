# -*- coding: utf-8 -*-
"""ALTAY RS-1 GPS okuyucu (NEO-6M, CP2102 USB-TTL ile laptopa bağlı).

Tek başına deneme (ilk kurulumda, pencere kenarında ya da dışarıda):
    python3 gps_okuyucu.py
  Ekrana saniyede bir: uydu sayısı, fix, enlem, boylam, HDOP yazar. "Fix: 3B" görünene kadar bekle
  (soğuk açılışta açık havada 1 ile 5 dk sürebilir; bina içinde genelde hiç fix alamaz).

Port kendiliğinden bulunur: önce ALTAY_GPS_PORT ortam değişkeni, sonra /dev/serial/by-id/ içinde CP210x,
sonra /dev/ttyUSB*. Her portta 9600, 38400, 115200, 4800 hızları denenir; NMEA cümlesi gelen port seçilir.
"Permission denied" görürsen bir kez:  sudo usermod -aG dialout $USER   (sonra oturumu kapatıp aç)

Açılışta modüle saniyede 5 konum vermesi söylenir (UBX CFG-RATE). Modül kabul etmezse saniyede 1 ile devam eder.
"""
import glob
import math
import os
import threading
import time

try:
    import serial          # pip install pyserial
except ImportError:
    serial = None

HIZLAR = (9600, 38400, 115200, 4800)
FIX_ZAMAN_ASIMI = 3.0      # s, bu kadar süre geçerli konum gelmezse "fix yok" sayılır


def nmea_dogru(satir):
    """$....*CS satırının sağlama toplamı doğru mu"""
    if not satir.startswith('$') or '*' not in satir:
        return False
    govde, _, cs = satir[1:].partition('*')
    t = 0
    for c in govde:
        t ^= ord(c)
    try:
        return t == int(cs[:2], 16)
    except ValueError:
        return False


def _derece(deger, yon):
    """NMEA ddmm.mmmm -> ondalık derece"""
    if not deger:
        return None
    try:
        v = float(deger)
    except ValueError:
        return None
    d = int(v // 100)
    sonuc = d + (v - d * 100) / 60.0
    return -sonuc if yon in ('S', 'W') else sonuc


def nmea_coz(satir):
    """Tek NMEA satırını sözlüğe çevirir; tanınmayan / bozuk satır için None.
    GGA: konum, fix kalitesi, uydu, hdop, yükseklik   RMC: konum, hız, rota, geçerlilik   GSA: fix türü (2B/3B), hdop"""
    satir = satir.strip()
    if not nmea_dogru(satir):
        return None
    p = satir[1:satir.index('*')].split(',')
    tur = p[0][2:]
    try:
        if tur == 'GGA' and len(p) >= 10:
            return {'tur': 'GGA', 'lat': _derece(p[2], p[3]), 'lon': _derece(p[4], p[5]),
                    'kalite': int(p[6] or 0), 'uydu': int(p[7] or 0),
                    'hdop': float(p[8]) if p[8] else None, 'yukseklik': float(p[9]) if p[9] else None}
        if tur == 'RMC' and len(p) >= 9:
            return {'tur': 'RMC', 'gecerli': p[2] == 'A', 'lat': _derece(p[3], p[4]), 'lon': _derece(p[5], p[6]),
                    'hiz_ms': float(p[7]) * 0.514444 if p[7] else None,
                    'rota': float(p[8]) if p[8] else None}
        if tur == 'GSA' and len(p) >= 17:
            return {'tur': 'GSA', 'fix_turu': int(p[2] or 1), 'hdop': float(p[16]) if p[16] else None}
    except (ValueError, IndexError):
        return None
    return None


def ubx(sinif, kimlik, yuk):
    """UBX paketi (sağlama toplamı ile)"""
    govde = bytes([sinif, kimlik, len(yuk) & 0xFF, len(yuk) >> 8]) + bytes(yuk)
    a = b = 0
    for x in govde:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    return b'\xb5\x62' + govde + bytes([a, b])


# NEO-6M: ölçüm aralığı 200 ms (5 Hz), her ölçümde bir çözüm, GPS saati
UBX_5HZ = ubx(0x06, 0x08, [0xC8, 0x00, 0x01, 0x00, 0x01, 0x00])


def port_adaylari():
    elle = os.environ.get("ALTAY_GPS_PORT")
    if elle:
        return [elle]
    by_id = sorted(glob.glob('/dev/serial/by-id/*'))
    cp = [p for p in by_id if 'CP210' in p or 'cp210' in p or 'Silicon_Labs' in p]
    # Arduino Nano (CH340) USB'ye takılıysa ona hiç dokunulmaz: portu açmak Nano'yu yeniden başlatır
    arduino = {os.path.realpath(p) for p in by_id
               if any(k in p for k in ('CH34', '1a86', 'wch', 'Arduino', 'arduino'))}
    if cp:
        return cp
    sonuc = []
    for p in sorted(glob.glob('/dev/ttyUSB*')) + sorted(glob.glob('/dev/ttyACM*')):
        if os.path.realpath(p) not in arduino:
            sonuc.append(p)
    return sonuc


def _ac(port, hiz, zaman):
    """DTR / RTS oynatmadan aç (bağlı karta yeniden başlatma sinyali gitmesin)"""
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, hiz, zaman
    s.dtr = False
    s.rts = False
    s.open()
    return s


def port_bul(sure=2.5):
    """NMEA veren (port, hız) ya da (None, hata mesajı)"""
    if serial is None:
        return None, "pyserial kurulu değil:  pip3 install pyserial"
    adaylar = port_adaylari()
    if not adaylar:
        return None, "GPS takılı değil (USB seri port yok)"
    hata = ""
    for p in adaylar:
        for hiz in HIZLAR:
            try:
                with _ac(p, hiz, 0.3) as s:
                    bas = time.time()
                    tampon = b""
                    while time.time() - bas < sure:
                        tampon += s.read(256)
                        for satir in tampon.split(b'\n')[:-1]:
                            if nmea_dogru(satir.decode('ascii', 'ignore').strip()):
                                return (p, hiz), ""
                        tampon = tampon.split(b'\n')[-1]
            except Exception as e:
                hata = f"{p}: {e}"
                break
    return None, hata or "Portlarda NMEA cümlesi bulunamadı (GPS'in TX ucu CP2102'nin RX ucuna mı bağlı?)"


class GPS:
    """Arka planda okur. durum(): {'var', 'fix', 'lat', 'lon', 'uydu', 'hdop', 'hiz_ms', 'rota', 't', 'port', 'hata'}
    fix: 0 yok, 2 2B, 3 3B.  'var' = son FIX_ZAMAN_ASIMI saniyede geçerli konum geldi"""

    def __init__(self, gunluk=None):
        self.gunluk = gunluk or (lambda m, s="bilgi": None)
        self.kilit = threading.Lock()
        self.d = {'fix': 0, 'lat': None, 'lon': None, 'uydu': 0, 'hdop': None, 'hiz_ms': None, 'rota': None,
                  't': 0.0, 'port': None, 'hata': '', 'hz': 0.0}
        self.dinleyiciler = []          # her yeni konumda çağrılır: f(durum)
        self._sayac = []
        self.calisiyor = True
        threading.Thread(target=self._dongu, daemon=True).start()

    def durum(self):
        with self.kilit:
            d = dict(self.d)
        d['var'] = bool(d['lat'] is not None and d['fix'] >= 2 and time.time() - d['t'] < FIX_ZAMAN_ASIMI)
        return d

    def kapat(self):
        self.calisiyor = False

    def _dongu(self):
        son_hata = None
        while self.calisiyor:
            bulunan, hata = port_bul()
            if bulunan is None:
                with self.kilit:
                    self.d['hata'] = hata; self.d['port'] = None
                if hata != son_hata:
                    self.gunluk("GPS: " + hata, "uyari"); son_hata = hata
                time.sleep(3.0)
                continue
            port, hiz = bulunan
            son_hata = None
            self.gunluk(f"GPS bağlandı: {port} ({hiz} baud)", "basari")
            with self.kilit:
                self.d['port'], self.d['hata'] = port, ''
            try:
                self._oku(port, hiz)
            except Exception as e:
                self.gunluk(f"GPS bağlantısı koptu: {e}", "uyari")
                with self.kilit:
                    self.d['port'] = None; self.d['hata'] = str(e); self.d['fix'] = 0
            time.sleep(1.0)

    def _oku(self, port, hiz):
        with _ac(port, hiz, 0.5) as s:
            try:
                s.write(UBX_5HZ)
            except Exception:
                pass
            tampon = b""
            gga = None
            while self.calisiyor:
                parca = s.read(512)
                if not parca:
                    continue
                tampon += parca
                satirlar = tampon.split(b'\n')
                tampon = satirlar[-1][-300:]
                for ham in satirlar[:-1]:
                    c = nmea_coz(ham.decode('ascii', 'ignore'))
                    if c is None:
                        continue
                    simdi = time.time()
                    with self.kilit:
                        d = self.d
                        if c['tur'] == 'GGA':
                            d['uydu'] = c['uydu']
                            if c['hdop'] is not None:
                                d['hdop'] = c['hdop']
                            if c['kalite'] > 0 and c['lat'] is not None:
                                d['lat'], d['lon'] = c['lat'], c['lon']
                                d['t'] = simdi
                                if d['fix'] < 2:
                                    d['fix'] = 3
                                gga = dict(d)
                                self._sayac = [x for x in self._sayac if simdi - x < 2.0] + [simdi]
                                d['hz'] = len(self._sayac) / 2.0
                            else:
                                d['fix'] = 0
                        elif c['tur'] == 'RMC':
                            if c['gecerli']:
                                d['hiz_ms'], d['rota'] = c['hiz_ms'], c['rota']
                        elif c['tur'] == 'GSA':
                            d['fix'] = c['fix_turu'] if c['fix_turu'] >= 2 else 0
                            if c['hdop'] is not None:
                                d['hdop'] = c['hdop']
                    if gga is not None:
                        g, gga = gga, None
                        g['var'] = True
                        for f in list(self.dinleyiciler):
                            try:
                                f(g)
                            except Exception:
                                pass


if __name__ == "__main__":
    print("GPS aranıyor (Ctrl+C ile çık)...")
    g = GPS(lambda m, s="bilgi": print(f"[{s}] {m}"))
    try:
        while True:
            time.sleep(1.0)
            d = g.durum()
            if d['port'] is None:
                continue
            fix = {0: 'YOK', 2: '2B', 3: '3B'}.get(d['fix'], str(d['fix']))
            if d['var']:
                print(f"Fix: {fix}  uydu: {d['uydu']:2d}  HDOP: {d['hdop']}  {d['lat']:.6f}, {d['lon']:.6f}  "
                      f"({d['hz']:.0f} Hz)  harita: https://maps.google.com/?q={d['lat']:.6f},{d['lon']:.6f}")
            else:
                print(f"Fix: {fix}  uydu: {d['uydu']:2d}  (açık havada bekle)")
    except KeyboardInterrupt:
        pass
