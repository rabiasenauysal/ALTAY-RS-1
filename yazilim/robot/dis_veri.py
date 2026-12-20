# -*- coding: utf-8 -*-
"""ALTAY RS-1 dış mekan haritası: isimli yerler (A blok, D blok ...) ve yollar (kaldırımlar).

Dosya: ~/altay_dis/dis_harita.json
  yerler: [{"ad", "lat", "lon"}]
  yollar: [{"id", "ad", "noktalar": [[lat, lon], ...], "kaynak": "cizim" | "kayit", "t"}]

Yollar iki şekilde eklenir: panelde uydu görüntüsü üstüne dokunarak çizilir ya da robot kumandayla sürülürken
GPS izi kaydedilir. Rota bulma bütün yolları tek bir ağ gibi görür: yolların birbirine BAGLAN_M metreden yakın
noktaları kavşak sayılır. Robot en yakın yola girer, ağ üstünden en kısa yolu izler, hedef yere en yakın noktadan
yere gider.
"""
import heapq
import json
import math
import os
import threading
import time

KLASOR = os.path.expanduser("~/altay_dis")
DOSYA = os.path.join(KLASOR, "dis_harita.json")
R_DUNYA = 6378137.0
SIK_M = 2.0              # yollar rota bulmada bu aralıkla noktalara bölünür
BAGLAN_M = 4.0           # iki yolun noktaları bundan yakınsa kavşak (birbirine geçilebilir)
GIRIS_M = 40.0           # robot / hedef yer en yakın yola bundan uzaksa uyarı (yine de düz bağlanır)
DUZ_GIT_EN_COK = 300.0
GIRIS_ATLA_M = 8.0      # robot yola bundan yakınsa giriş parçası rotaya konmaz   # hiç yol çizilmemişse hedefe düz gidilebilecek en uzun mesafe
_kilit = threading.Lock()


# ---------------- koordinat ----------------
def enu(lat, lon, ref):
    """(lat, lon) -> ref noktasına göre (doğu, kuzey) metre. Kampüs ölçeğinde (birkaç km) hata cm düzeyinde"""
    lat0, lon0 = ref
    x = math.radians(lon - lon0) * R_DUNYA * math.cos(math.radians(lat0))
    y = math.radians(lat - lat0) * R_DUNYA
    return x, y


def latlon(x, y, ref):
    lat0, lon0 = ref
    lat = lat0 + math.degrees(y / R_DUNYA)
    lon = lon0 + math.degrees(x / (R_DUNYA * math.cos(math.radians(lat0))))
    return lat, lon


def mesafe(a, b):
    """iki (lat, lon) arası metre"""
    x, y = enu(b[0], b[1], a)
    return math.hypot(x, y)


# ---------------- dosya ----------------
def yukle():
    try:
        with open(DOSYA, encoding="utf-8") as f:
            d = json.load(f)
    except (OSError, ValueError):
        d = {}
    d.setdefault("yerler", [])
    d.setdefault("yollar", [])
    return d


def _yaz(d):
    os.makedirs(KLASOR, exist_ok=True)
    gecici = DOSYA + ".tmp"
    with open(gecici, "w", encoding="utf-8") as f:
        json.dump(d, f, ensure_ascii=False, indent=1)
    os.replace(gecici, DOSYA)


def imza():
    """dosya değişti mi (panel yeniden çeksin diye)"""
    try:
        return os.path.getmtime(DOSYA)
    except OSError:
        return 0


def _gecerli(lat, lon):
    try:
        lat, lon = float(lat), float(lon)
    except (TypeError, ValueError):
        return None
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        return None
    return lat, lon


def yer_ekle(ad, lat, lon):
    ad = str(ad or "").strip()[:40]
    p = _gecerli(lat, lon)
    if not ad:
        return False, "Yer adı boş olamaz"
    if p is None:
        return False, "Geçersiz konum"
    with _kilit:
        d = yukle()
        eski = [y for y in d["yerler"] if y["ad"].lower() == ad.lower()]
        d["yerler"] = [y for y in d["yerler"] if y["ad"].lower() != ad.lower()]
        d["yerler"].append({"ad": ad, "lat": round(p[0], 7), "lon": round(p[1], 7)})
        _yaz(d)
    return True, f"Yer {'güncellendi' if eski else 'eklendi'}: {ad}"


def yer_sil(ad):
    with _kilit:
        d = yukle()
        n = len(d["yerler"])
        d["yerler"] = [y for y in d["yerler"] if y["ad"] != ad]
        if len(d["yerler"]) == n:
            return False, f"Böyle bir yer yok: {ad}"
        _yaz(d)
    return True, f"Yer silindi: {ad}"


def yer_bul(ad):
    ad = str(ad or "").strip().lower()
    for y in yukle()["yerler"]:
        if y["ad"].lower() == ad:
            return y
    return None


def yol_ekle(noktalar, ad="", kaynak="cizim"):
    temiz = []
    for n in noktalar or []:
        p = _gecerli(*n[:2]) if isinstance(n, (list, tuple)) and len(n) >= 2 else None
        if p is None:
            return False, "Geçersiz nokta", None
        if not temiz or mesafe(temiz[-1], p) > 0.3:
            temiz.append(p)
    if len(temiz) < 2:
        return False, "Yol için en az iki nokta gerekli", None
    uzun = sum(mesafe(temiz[i], temiz[i + 1]) for i in range(len(temiz) - 1))
    with _kilit:
        d = yukle()
        no = max([y["id"] for y in d["yollar"]] + [0]) + 1
        ad = str(ad or "").strip()[:40] or f"Yol {no}"
        d["yollar"].append({"id": no, "ad": ad, "kaynak": kaynak, "t": time.time(),
                            "noktalar": [[round(a, 7), round(b, 7)] for a, b in temiz]})
        _yaz(d)
    return True, f"{ad} kaydedildi ({uzun:.0f} m, {len(temiz)} nokta)", no


def yol_sil(no):
    with _kilit:
        d = yukle()
        n = len(d["yollar"])
        d["yollar"] = [y for y in d["yollar"] if y["id"] != no]
        if len(d["yollar"]) == n:
            return False, "Böyle bir yol yok"
        _yaz(d)
    return True, "Yol silindi"


# ---------------- sadeleştirme ----------------
def sadelestir(noktalar, pay):
    """Douglas-Peucker; noktalar [(x, y)] metre"""
    if len(noktalar) < 3:
        return list(noktalar)
    (x1, y1), (x2, y2) = noktalar[0], noktalar[-1]
    dx, dy = x2 - x1, y2 - y1
    L = math.hypot(dx, dy)
    en_uzak, i_uzak = -1.0, 0
    for i in range(1, len(noktalar) - 1):
        px, py = noktalar[i]
        if L < 1e-9:
            d = math.hypot(px - x1, py - y1)
        else:
            d = abs(dy * px - dx * py + x2 * y1 - y2 * x1) / L
        if d > en_uzak:
            en_uzak, i_uzak = d, i
    if en_uzak <= pay:
        return [noktalar[0], noktalar[-1]]
    a = sadelestir(noktalar[:i_uzak + 1], pay)
    b = sadelestir(noktalar[i_uzak:], pay)
    return a[:-1] + b


def sik(noktalar, aralik):
    """[(x, y)] çizgisini en fazla 'aralik' metre ara ile noktalara böler"""
    sonuc = [noktalar[0]]
    for (x1, y1), (x2, y2) in zip(noktalar, noktalar[1:]):
        L = math.hypot(x2 - x1, y2 - y1)
        n = max(1, int(math.ceil(L / aralik)))
        for k in range(1, n + 1):
            sonuc.append((x1 + (x2 - x1) * k / n, y1 + (y2 - y1) * k / n))
    return sonuc


# ---------------- rota ----------------
def rota_bul(bas, hedef, veri=None):
    """bas, hedef: (lat, lon).  Döner: (rota [(lat, lon)], uzunluk m, açıklama)  ya da (None, 0, hata)
    Yol ağı üstünden en kısa yol (Dijkstra). Hiç yol yoksa ve hedef yakınsa düz çizgi."""
    veri = veri or yukle()
    ref = bas
    yollar = [[enu(a, b, ref) for a, b in y["noktalar"]] for y in veri["yollar"] if len(y["noktalar"]) >= 2]
    hx, hy = enu(hedef[0], hedef[1], ref)
    duz = math.hypot(hx, hy)
    if not yollar:
        if duz > DUZ_GIT_EN_COK:
            return None, 0, f"Hiç yol çizilmemiş ve hedef {duz:.0f} m uzakta: önce yol çiz ya da kaydet"
        return [bas, hedef], duz, "Yol çizilmemiş: hedefe düz gidiliyor"

    # düğümler: her yol SIK_M aralıkla bölünür, ardışık noktalar kenar
    dugum = []                          # [(x, y)]
    komsu = []                          # [[(j, maliyet)]]
    yol_no = []
    for k, y in enumerate(yollar):
        s = sik(y, SIK_M)
        bas_i = len(dugum)
        for p in s:
            dugum.append(p); komsu.append([]); yol_no.append(k)
        for i in range(bas_i, len(dugum) - 1):
            c = math.hypot(dugum[i + 1][0] - dugum[i][0], dugum[i + 1][1] - dugum[i][1])
            komsu[i].append((i + 1, c)); komsu[i + 1].append((i, c))
    # kavşaklar: farklı yollardan (ya da aynı yolun uzak kısımlarından) BAGLAN_M'den yakın noktalar
    n = len(dugum)
    hucre = {}
    for i, (x, y) in enumerate(dugum):
        hucre.setdefault((int(x // BAGLAN_M), int(y // BAGLAN_M)), []).append(i)
    for i, (x, y) in enumerate(dugum):
        cx, cy = int(x // BAGLAN_M), int(y // BAGLAN_M)
        for ax in (-1, 0, 1):
            for ay in (-1, 0, 1):
                for j in hucre.get((cx + ax, cy + ay), ()):
                    if j <= i or (yol_no[j] == yol_no[i] and abs(j - i) <= 3):
                        continue
                    c = math.hypot(dugum[j][0] - x, dugum[j][1] - y)
                    if c <= BAGLAN_M:
                        komsu[i].append((j, c)); komsu[j].append((i, c))

    def en_yakin(px, py, k=3):
        u = sorted(range(n), key=lambda i: (dugum[i][0] - px) ** 2 + (dugum[i][1] - py) ** 2)[:k]
        return [(i, math.hypot(dugum[i][0] - px, dugum[i][1] - py)) for i in u]

    giris = en_yakin(0.0, 0.0)
    cikis = en_yakin(hx, hy)
    notlar = []
    if giris[0][1] > GIRIS_M:
        notlar.append(f"robot en yakın yola {giris[0][1]:.0f} m uzakta")
    if cikis[0][1] > GIRIS_M:
        notlar.append(f"hedef en yakın yola {cikis[0][1]:.0f} m uzakta")
    # robota en yakın yol noktasına giriş biraz pahalı: robot yolu kestirmeden atlamasın diye 1.5 kat
    BAS, SON = n, n + 1
    komsu.append([(i, c * 1.5) for i, c in giris])
    komsu.append([])
    for i, c in cikis:
        komsu[i].append((SON, c * 1.5))
    dugum.append((0.0, 0.0)); dugum.append((hx, hy))
    # yol ağı üstünden gitmek düz gitmekten çok uzunsa (yollar hedefe uğramıyor) düz bağlantı da aday
    if duz <= DUZ_GIT_EN_COK:
        komsu[BAS].append((SON, duz * 3.0))

    uzak = [math.inf] * len(dugum)
    once = [-1] * len(dugum)
    uzak[BAS] = 0.0
    kuyruk = [(0.0, BAS)]
    while kuyruk:
        d, i = heapq.heappop(kuyruk)
        if d > uzak[i]:
            continue
        if i == SON:
            break
        for j, c in komsu[i]:
            if d + c < uzak[j]:
                uzak[j] = d + c; once[j] = i
                heapq.heappush(kuyruk, (d + c, j))
    if uzak[SON] == math.inf:
        return None, 0, "Hedefe giden yol bulunamadı"
    yol = []
    i = SON
    while i != -1:
        yol.append(dugum[i]); i = once[i]
    yol.reverse()
    yol = sadelestir(yol, 0.4)
    # robottan yola giriş kısa ise atlanır: robot zaten yolun üstünde sayılır (GPS hatası yüzünden yol birkaç m
    # yanda görünüyor olabilir; yoksa robot kaldırımdan çıkıp çizilen çizgiye doğru çapraz gitmeye kalkıyordu)
    if len(yol) > 2 and math.hypot(yol[1][0] - yol[0][0], yol[1][1] - yol[0][1]) < GIRIS_ATLA_M:
        yol = yol[1:]
    uzunluk = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(yol, yol[1:]))
    if once[SON] == BAS:
        notlar.append("yollar hedefe uğramıyor, düz gidiliyor")
    return [latlon(x, y, ref) for x, y in yol], uzunluk, "; ".join(notlar)


if __name__ == "__main__":
    import sys
    d = yukle()
    print(f"{DOSYA}\n{len(d['yerler'])} yer, {len(d['yollar'])} yol")
    for y in d["yerler"]:
        print(f"  yer: {y['ad']:20s} {y['lat']:.6f}, {y['lon']:.6f}")
    for y in d["yollar"]:
        uz = sum(mesafe(y['noktalar'][i], y['noktalar'][i + 1]) for i in range(len(y['noktalar']) - 1))
        print(f"  yol {y['id']}: {y['ad']:18s} {uz:6.0f} m  {len(y['noktalar'])} nokta  ({y['kaynak']})")
    if len(sys.argv) == 3:
        a, b = yer_bul(sys.argv[1]), yer_bul(sys.argv[2])
        if a and b:
            r, L, m = rota_bul((a['lat'], a['lon']), (b['lat'], b['lon']), d)
            print(f"Rota {sys.argv[1]} -> {sys.argv[2]}: {L:.0f} m, {len(r or [])} nokta  {m}")
