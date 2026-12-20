# -*- coding: utf-8 -*-
"""
ALTAY RS-1  HARİTA YÖNETİMİ (ortak modül)

web_panel.py, surucu_kol.py, harita_panele.py ve rtabmap_calistir.sh birlikte kullanır. ROS gerektirmez.

Haritalar ~/altay_haritalar/ altında, her biri ayrı klasörde:
    <id>/harita.db        RTAB-Map veritabanı (görüntüler, konumlar, harita; kayıtlı haritada yer bulmak için)
    <id>/bilgi.json       {"ad", "olusturma", "guncelleme"}
    <id>/yerler.json      [{"ad", "x", "y"}]                    isimlendirilmiş yerler (harita koordinatı, m)
    <id>/duvarlar.json    {"duvarlar": [[x1,y1,x2,y2]], "yasaklar": [[x1,y1,x2,y2]], "silinen": [[x1,y1,x2,y2]]}
                          sanal duvar, yasak alan, silinen engel (kayıtlı haritadaki hayalet engel: boş sayılır)
    <id>/onizleme.jpg     listede görünen küçük resim
    <id>/gecmis.json      {"geri": [...], "ileri": [...]}   düzenlemelerin geri al / yinele geçmişi (son 50)
    .cop/<id>__<zaman>/   silinen haritalar 7 gün burada durur, panelden geri yüklenebilir

Düzenlemeler (yer, sanal duvar, yasak alan, silinen engel) RTAB-Map veritabanına hiç yazılmaz: kayıtlı haritanın
üstüne ayrı katman olarak eklenir (harita_panele.py). Bu yüzden hepsi her zaman geri alınabilir.
    aktif.json            {"id", "mod", "sifirla", "zaman"}   şu an kullanılan harita ve kipi

Kipler:
    YENI      boş haritadan başla (ilk açılışta veritabanı silinir), harita büyür
    GENISLET  kayıtlı haritayı yükle, robot kendini bulunca yeni yerler eklenir
    KONUM     kayıtlı haritayı yükle, harita değişmez, robot sadece kendini bulur (garson kullanımı)

Komut satırı (betikler için):
    python3 harita_yonetim.py baslangic       açılışta: harita yoksa yeni, varsa son haritayı KONUM kipinde seç
    python3 harita_yonetim.py rtabmap_ayar    rtabmap_calistir.sh için DB / MOD / SIL değişkenlerini yazar
    python3 harita_yonetim.py liste           haritaları yazar
"""
import json
import math
import os
import shlex
import shutil
import subprocess
import sys
import time

KOK = os.path.expanduser("~/altay_haritalar")
COP = os.path.join(KOK, ".cop")
COP_GUN = 7                  # silinen harita bu kadar gün çöp kutusunda durur
GECMIS_SAYI = 50
TURLER = {"duvar": "duvarlar", "yasak": "yasaklar", "silinen": "silinen"}
TUR_ADI = {"duvar": "sanal duvar", "yasak": "yasak alan", "silinen": "silinen engel", "yer": "yer"}
AKTIF = os.path.join(KOK, "aktif.json")
DONUSUM_DOSYASI = "/tmp/altay_harita_donusum.json"     # harita_panele.py yazar: panel pikseli -> harita koordinatı
KONUM_DOSYASI = "/tmp/altay_konum.json"                # harita_panele.py yazar: robot kayıtlı haritada kendini buldu mu
KONUM_KOMUT_DOSYASI = "/tmp/altay_konum_komut.json"    # panel yazar, harita_panele.py okur: sifirla / yanlis / onayla
BASLANGIC_DOSYASI = "/tmp/altay_rtabmap_baslangic"      # rtabmap_calistir.sh her açılışta yazar
YENIDEN_BAYRAK = "/tmp/altay_rtabmap_yeniden"           # isteyerek yeniden başlatma (çökme sayılmasın)
DUR_BAYRAK = "/tmp/altay_rtabmap_dur"                   # altay_durdur.sh: döngü yeniden başlatmasın
KIPLER = ("YENI", "GENISLET", "KONUM")
KIP_ADI = {"YENI": "yeni harita", "GENISLET": "genişletme", "KONUM": "sadece konum"}


# ---------------- dosya yardımcıları ----------------
def _oku(yol, varsayilan):
    try:
        with open(yol, encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return varsayilan


def _yaz(yol, veri):
    os.makedirs(os.path.dirname(yol), exist_ok=True)
    gecici = yol + ".tmp"
    with open(gecici, "w", encoding="utf-8") as f:
        json.dump(veri, f, ensure_ascii=False, indent=1)
    os.replace(gecici, yol)


def klasor(hid):
    return os.path.join(KOK, hid)


def db_yolu(hid):
    return os.path.join(klasor(hid), "harita.db")


def var_mi(hid):
    return bool(hid) and not str(hid).startswith(".") and os.path.isdir(klasor(hid))


# ---------------- haritalar ----------------
def liste():
    os.makedirs(KOK, exist_ok=True)
    a = aktif()
    sonuc = []
    for hid in sorted(os.listdir(KOK)):
        if hid.startswith(".") or not os.path.isdir(klasor(hid)):
            continue
        b = _oku(os.path.join(klasor(hid), "bilgi.json"), {})
        db = db_yolu(hid)
        sonuc.append({
            "id": hid, "ad": b.get("ad", hid),
            "olusturma": b.get("olusturma", 0), "guncelleme": b.get("guncelleme", 0),
            "boyut_mb": round(os.path.getsize(db) / 1e6, 1) if os.path.exists(db) else 0.0,
            "yer_sayisi": len(_oku(os.path.join(klasor(hid), "yerler.json"), [])),
            "onizleme": os.path.exists(os.path.join(klasor(hid), "onizleme.jpg")),
            "aktif": a is not None and a.get("id") == hid,
        })
    sonuc.sort(key=lambda h: -(h["guncelleme"] or h["olusturma"]))
    return sonuc


def aktif():
    """{"id", "mod", "sifirla", "zaman", "ad"} ya da None"""
    a = _oku(AKTIF, None)
    if not a or not var_mi(a.get("id")):
        return None
    a["ad"] = _oku(os.path.join(klasor(a["id"]), "bilgi.json"), {}).get("ad", a["id"])
    return a


def _aktif_yaz(hid, mod, sifirla=False):
    _yaz(AKTIF, {"id": hid, "mod": mod, "sifirla": bool(sifirla), "zaman": time.time()})


def _bilgi_guncelle(hid, **k):
    yol = os.path.join(klasor(hid), "bilgi.json")
    b = _oku(yol, {})
    b.update(k)
    _yaz(yol, b)


def yeni(ad=None, yeniden_baslat=True):
    """Boş bir harita oluşturur ve onu YENI kipinde etkinleştirir. Döner: id"""
    os.makedirs(KOK, exist_ok=True)
    ad = (ad or "").strip() or f"Harita {len(liste()) + 1}"
    hid = time.strftime("h_%Y%m%d_%H%M%S")
    while var_mi(hid):
        hid += "_"
    os.makedirs(klasor(hid))
    _bilgi_guncelle(hid, ad=ad[:40], olusturma=time.time(), guncelleme=time.time())
    _yaz(os.path.join(klasor(hid), "yerler.json"), [])
    _yaz(os.path.join(klasor(hid), "duvarlar.json"), {"duvarlar": [], "yasaklar": [], "silinen": []})
    _aktif_yaz(hid, "YENI", sifirla=True)
    if yeniden_baslat:
        rtabmap_yeniden(f"Yeni harita başladı: {ad}")
    return hid


def sec(hid, mod, mesaj=None):
    if not var_mi(hid):
        raise ValueError("böyle bir harita yok")
    if mod not in KIPLER:
        raise ValueError("bilinmeyen kip")
    if mod == "YENI":                                    # var olan haritayı silip baştan başlamak
        _aktif_yaz(hid, "YENI", sifirla=True)
    else:
        if not os.path.exists(db_yolu(hid)):
            raise ValueError("bu haritanın kaydı yok (hiç gezilmemiş)")
        if mod == "KONUM" and os.path.getsize(db_yolu(hid)) < 3e6:
            # 24 Kasım: yeni açılan boş harita yanlışlıkla 'Aç' (sadece konum) ile açılınca RTAB-Map'in
            # tanıyacağı hiçbir yer olmuyor, panel "harita bekleniyor"da kalıyordu
            raise ValueError("bu harita henüz boş: önce KEŞİF ya da elle sürüşle biraz gez, KAYDET'e bas")
        _aktif_yaz(hid, mod)
    ad = _oku(os.path.join(klasor(hid), "bilgi.json"), {}).get("ad", hid)
    rtabmap_yeniden(mesaj or f"Harita seçildi: {ad} ({KIP_ADI[mod]})")


def kaydet():
    """Harita büyürken (YENI / GENISLET) RTAB-Map'i düzgünce kapatıp aynı haritayla açar: her şey diske yazılır.
    Döner: (tamam, mesaj)"""
    a = aktif()
    if a is None:
        return False, "Etkin harita yok"
    if a["mod"] == "KONUM":
        return False, "Sadece konum kipinde harita değişmiyor, kaydedilecek bir şey yok"
    _bilgi_guncelle(a["id"], guncelleme=time.time())
    _aktif_yaz(a["id"], "GENISLET")
    rtabmap_yeniden(f"Harita kaydedildi: {a['ad']}. Aynı haritayla yeniden açılıyor, robot kendini bulacak")
    return True, "Kaydediliyor (10 ile 20 sn)"


def adlandir(hid, ad):
    if not var_mi(hid):
        raise ValueError("böyle bir harita yok")
    ad = (ad or "").strip()[:40]
    if not ad:
        raise ValueError("ad boş")
    _bilgi_guncelle(hid, ad=ad)


def sil(hid):
    a = aktif()
    if a and a["id"] == hid:
        raise ValueError("kullanılan harita silinemez, önce başka bir harita seç ya da yeni harita aç")
    if not var_mi(hid) or os.path.dirname(os.path.abspath(klasor(hid))) != os.path.abspath(KOK):
        raise ValueError("böyle bir harita yok")
    os.makedirs(COP, exist_ok=True)
    shutil.move(klasor(hid), os.path.join(COP, f"{hid}__{int(time.time())}"))     # 7 gün çöp kutusunda
    cop_temizle()


# ---------------- çöp kutusu ----------------
def cop_liste():
    if not os.path.isdir(COP):
        return []
    l = []
    for ad in sorted(os.listdir(COP)):
        try:
            hid, t = ad.rsplit("__", 1)
            t = int(t)
        except ValueError:
            continue
        b = _oku(os.path.join(COP, ad, "bilgi.json"), {})
        db = os.path.join(COP, ad, "harita.db")
        l.append({"ad": ad, "harita_ad": b.get("ad", hid), "silinme": t,
                  "kalan_gun": max(0, COP_GUN - int((time.time() - t) // 86400)),
                  "boyut_mb": round(os.path.getsize(db) / 1e6, 1) if os.path.exists(db) else 0.0})
    return sorted(l, key=lambda c: -c["silinme"])


def cop_geri(ad):
    kaynak = os.path.join(COP, os.path.basename(ad))
    if not os.path.isdir(kaynak) or "__" not in ad:
        raise ValueError("çöp kutusunda böyle bir harita yok")
    hid = os.path.basename(ad).rsplit("__", 1)[0]
    while var_mi(hid):
        hid += "_"
    shutil.move(kaynak, klasor(hid))
    return hid


def cop_temizle():
    for c in cop_liste():
        if time.time() - c["silinme"] > COP_GUN * 86400:
            shutil.rmtree(os.path.join(COP, c["ad"]), ignore_errors=True)


# ---------------- yerler, duvarlar ----------------
def yerler(hid=None):
    hid = hid or (aktif() or {}).get("id")
    return _oku(os.path.join(klasor(hid), "yerler.json"), []) if hid else []


def duvarlar(hid=None):
    hid = hid or (aktif() or {}).get("id")
    d = _oku(os.path.join(klasor(hid), "duvarlar.json"), {}) if hid else {}
    return {"duvarlar": d.get("duvarlar", []), "yasaklar": d.get("yasaklar", []), "silinen": d.get("silinen", [])}


def _durum(hid):
    return {"yerler": yerler(hid), "duvarlar": duvarlar(hid)}


def _durum_yaz(hid, d):
    _yaz(os.path.join(klasor(hid), "yerler.json"), d["yerler"])
    _yaz(os.path.join(klasor(hid), "duvarlar.json"), d["duvarlar"])


def _gecmis_yolu(hid):
    return os.path.join(klasor(hid), "gecmis.json")


def _degistir(aciklama, degisiklik):
    """Her düzenleme buradan geçer: önceki hali geri al yığınına koyar, sonra değiştirir.
    degisiklik(d): d = {"yerler", "duvarlar"} sözlüğünü yerinde değiştirir. Döner: (hid, d)"""
    a = aktif()
    if a is None:
        raise ValueError("etkin harita yok")
    hid = a["id"]
    d = _durum(hid)
    once = json.loads(json.dumps(d))
    degisiklik(d)
    g = _oku(_gecmis_yolu(hid), {"geri": [], "ileri": []})
    g["geri"] = (g["geri"] + [{"aciklama": aciklama, "durum": once}])[-GECMIS_SAYI:]
    g["ileri"] = []
    _durum_yaz(hid, d)
    _yaz(_gecmis_yolu(hid), g)
    return hid, d


def gecmis_durumu(hid=None):
    hid = hid or (aktif() or {}).get("id")
    g = _oku(_gecmis_yolu(hid), {"geri": [], "ileri": []}) if hid else {"geri": [], "ileri": []}
    return {"geri": len(g["geri"]), "ileri": len(g["ileri"]),
            "geri_ne": g["geri"][-1]["aciklama"] if g["geri"] else "",
            "ileri_ne": g["ileri"][-1]["aciklama"] if g["ileri"] else ""}


def geri_al(ileri=False):
    """Son düzenlemeyi geri alır (ileri=True: geri alınanı yeniden yapar). Döner: açıklama ya da None"""
    a = aktif()
    if a is None:
        return None
    hid = a["id"]
    g = _oku(_gecmis_yolu(hid), {"geri": [], "ileri": []})
    kaynak, hedef = ("ileri", "geri") if ileri else ("geri", "ileri")
    if not g[kaynak]:
        return None
    k = g[kaynak].pop()
    g[hedef] = (g[hedef] + [{"aciklama": k["aciklama"], "durum": _durum(hid)}])[-GECMIS_SAYI:]
    _durum_yaz(hid, k["durum"])
    _yaz(_gecmis_yolu(hid), g)
    return k["aciklama"]


def yer_ekle(x, y, ad):
    ad = (ad or "").strip()[:30]
    if not ad:
        raise ValueError("ad boş")

    def f(d):
        d["yerler"] = [y_ for y_ in d["yerler"] if y_["ad"] != ad]        # aynı adlı varsa yenisiyle değiştir
        d["yerler"].append({"ad": ad, "x": round(float(x), 3), "y": round(float(y), 3)})
    _degistir(f"yer '{ad}' eklendi", f)


def yer_sil(sira):
    l = yerler()
    if not 0 <= sira < len(l):
        raise ValueError("böyle bir yer yok")
    _degistir(f"yer '{l[sira]['ad']}' silindi", lambda d: d["yerler"].pop(sira))


def duvar_ekle(tur, x1, y1, x2, y2):
    """tur: 'duvar' (çizgi), 'yasak' (dikdörtgen alan) ya da 'silinen' (bu dikdörtgendeki kayıtlı engeller boş sayılır)"""
    anahtar = TURLER[tur]
    _degistir(f"{TUR_ADI[tur]} eklendi",
              lambda d: d["duvarlar"][anahtar].append([round(float(v), 3) for v in (x1, y1, x2, y2)]))


def oge_sil(tur, sira):
    """Listeden silme. tur: yer / duvar / yasak / silinen"""
    if tur == "yer":
        return yer_sil(sira)
    anahtar = TURLER[tur]
    if not 0 <= sira < len(duvarlar()[anahtar]):
        raise ValueError("böyle bir öğe yok")
    _degistir(f"{TUR_ADI[tur]} silindi", lambda d: d["duvarlar"][anahtar].pop(sira))


def duzenlemeleri_sifirla():
    def f(d):
        d["duvarlar"] = {"duvarlar": [], "yasaklar": [], "silinen": []}
    _degistir("tüm duvar, yasak alan ve silinen engeller kaldırıldı", f)


# ---------------- geçilemez noktalar (8 Aralık) ----------------
# Robot ileri itip gidemeyince (ZED'in ve sonarın göremediği masa ayağı, boru) önüne kısa bir geçici engel
# konur; yol bulucu bir sonraki denemede başka yol seçer. 30 dk sonra kendiliğinden silinir. Panelden
# "kalıcı yap" denirse yasak alana dönüşür. Kayıtlı haritaya yazılmaz.
GECICI_SURE = 1800.0


def _gecici_yolu(hid=None):
    hid = hid or (aktif() or {}).get("id")
    return os.path.join(klasor(hid), "gecici.json") if hid else None


def gecici_liste():
    yol = _gecici_yolu()
    if not yol:
        return []
    simdi = time.time()
    return [g for g in _oku(yol, []) if simdi - g.get("t", 0) < GECICI_SURE]


def gecici_ekle(x1, y1, x2, y2):
    yol = _gecici_yolu()
    if not yol:
        return
    l = gecici_liste()
    l.append({"k": [round(float(v), 3) for v in (x1, y1, x2, y2)], "t": time.time()})
    _yaz(yol, l[-40:])


def gecici_sil(sira):
    l = gecici_liste()
    if not 0 <= sira < len(l):
        raise ValueError("böyle bir geçilemez nokta yok")
    g = l.pop(sira)
    _yaz(_gecici_yolu(), l)
    return g


def gecici_kalici(sira):
    """Geçici engeli çevresiyle birlikte kalıcı yasak alana çevirir (geri alınabilir)"""
    x1, y1, x2, y2 = gecici_liste()[sira]["k"]
    gecici_sil(sira)
    pay = 0.08
    duvar_ekle("yasak", min(x1, x2) - pay, min(y1, y2) - pay, max(x1, x2) + pay, max(y1, y2) + pay)


def _cizgi_uzaklik(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    t = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def en_yakin_sil(x, y, yaricap=0.5):
    """Dokunulan noktaya en yakın yer / duvar / yasak alan / silinen engel alanını siler. Döner: açıklama ya da None"""
    if aktif() is None:
        return None
    adaylar = []                       # (uzaklık, tür, sıra)
    for i, p in enumerate(yerler()):
        adaylar.append((math.hypot(x - p["x"], y - p["y"]), "yer", i))
    d = duvarlar()
    for i, (x1, y1, x2, y2) in enumerate(d["duvarlar"]):
        adaylar.append((_cizgi_uzaklik(x, y, x1, y1, x2, y2), "duvar", i))
    for tur in ("yasak", "silinen"):
        for i, (x1, y1, x2, y2) in enumerate(d[TURLER[tur]]):
            icinde = min(x1, x2) <= x <= max(x1, x2) and min(y1, y2) <= y <= max(y1, y2)
            kenar = min(_cizgi_uzaklik(x, y, *k) for k in ((x1, y1, x2, y1), (x2, y1, x2, y2), (x2, y2, x1, y2), (x1, y2, x1, y1)))
            adaylar.append((0.0 if icinde else kenar, tur, i))
    adaylar = [k for k in adaylar if k[0] <= yaricap]
    if not adaylar:
        return None
    _, tur, i = min(adaylar, key=lambda k: k[0])
    ad = yerler()[i]["ad"] if tur == "yer" else None
    oge_sil(tur, i)
    return f"yer '{ad}'" if ad else TUR_ADI[tur]


# ---------------- panel pikseli -> harita koordinatı ----------------
def piksel_dunya(u, v):
    """u, v: harita resminde 0..1 arası dokunma noktası. Döner: (x, y, donusum) ya da None"""
    d = _oku(DONUSUM_DOSYASI, None)
    if not d:
        return None
    j = (u * d['boyut'] - d['px0']) / d['olcek']
    i = d['Hc'] - (v * d['boyut'] - d['py0']) / d['olcek']
    return d['ox'] + (j + d['j0']) * d['res'], d['oy'] + (i + d['i0']) * d['res'], d


def dunya_piksel(x, y):
    """harita koordinatı -> panel resminde 0..1 arası (u, v); dönüşüm yoksa None"""
    d = _oku(DONUSUM_DOSYASI, None)
    if not d:
        return None
    j = (x - d['ox']) / d['res'] - d['j0']
    i = (y - d['oy']) / d['res'] - d['i0']
    return (d['px0'] + j * d['olcek']) / d['boyut'], (d['py0'] + (d['Hc'] - i) * d['olcek']) / d['boyut']


def konum_komut(komut):
    """komut: 'sifirla' (KONUM BUL: konumu unut, yeniden ara), 'yanlis' (bu konumu bir daha kabul etme), 'onayla'"""
    _yaz(KONUM_KOMUT_DOSYASI, {"komut": komut, "t": time.time()})


def konum_durumu():
    """harita_panele.py'nin yazdığı durum: {"bulundu", "mod", "id", "baslangic", "zaman"}"""
    k = _oku(KONUM_DOSYASI, {})
    if not k or time.time() - k.get("zaman", 0) > 5:
        return {"bulundu": False, "mod": None, "id": None, "baslangic": 0, "eski": True}
    return k


# ---------------- RTAB-Map'i yeniden başlatma ----------------
def rtabmap_yeniden(mesaj):
    """rtabmap_calistir.sh'nin döngüsü RTAB-Map'i aktif.json'a göre yeniden açar.
    SIGTERM: launch düzgün kapanış başlatır, RTAB-Map veritabanını diske yazıp kapanır.
    (SIGINT değil: altay_baslat.sh programları arka planda başlattığı için hepsi SIGINT'i yok sayıyor;
    17 Kasım'da panelden harita değiştirilince RTAB-Map hiç kapanmadı.)"""
    try:
        with open(YENIDEN_BAYRAK, "w", encoding="utf-8") as f:
            f.write(mesaj)
    except OSError:
        pass
    # 24 Kasım: sadece launch'a TERM yollanınca launch kapanıyor ama rtabmap düğümü açık kalıyordu (eski harita
    # yayınlanmaya devam ediyor, yeni haritayla sırayla görünüyordu). Önce düğümün kendisine TERM: veritabanını yazıp kapanır.
    subprocess.run(["pkill", "-TERM", "-f", "lib/rtabmap_slam/rtabmap"], check=False)
    subprocess.run(["pkill", "-TERM", "-f", "launch rtabmap_launch"], check=False)


def _rtabmap_ayar():
    """rtabmap_calistir.sh için kabuk değişkenleri yazar ve 'sifirla' bayrağını kapatır
    (çökme sonrası yeniden açılışta harita silinmesin)."""
    a = aktif()
    if a is None:
        yeni(yeniden_baslat=False)
        a = aktif()
    mod, sil_ = a["mod"], ""
    if mod == "YENI":
        if a.get("sifirla"):
            sil_ = "--delete_db_on_start"
        elif os.path.exists(db_yolu(a["id"])):
            mod = "GENISLET"                  # çökme sonrası: aynı haritaya devam (robot kendini bulunca birleşir)
        _aktif_yaz(a["id"], mod)
    if mod != "YENI" and not os.path.exists(db_yolu(a["id"])):
        mod, sil_ = "YENI", "--delete_db_on_start"
        _aktif_yaz(a["id"], mod)
    _bilgi_guncelle(a["id"], guncelleme=time.time())
    for ad, deger in (("DB", db_yolu(a["id"])), ("MOD", mod), ("SIL", sil_), ("HID", a["id"]), ("HAD", a["ad"])):
        print(f"{ad}={shlex.quote(str(deger))}")


def _baslangic():
    """Açılışta: hiç harita yoksa yeni; varsa son kullanılanı (yoksa en yeniyi) KONUM kipinde aç."""
    try:
        cop_temizle()
    except Exception:
        pass
    for b in (YENIDEN_BAYRAK, DUR_BAYRAK):
        try:
            os.remove(b)
        except OSError:
            pass
    a = aktif()
    l = liste()
    hid = a["id"] if a else (l[0]["id"] if l else None)
    if hid and os.path.exists(db_yolu(hid)) and os.path.getsize(db_yolu(hid)) >= 3e6:   # boş haritayı konum kipinde açma
        _aktif_yaz(hid, "KONUM")
    elif hid:
        _aktif_yaz(hid, "YENI", sifirla=True)
    else:
        hid = yeni(yeniden_baslat=False)
    a = aktif()
    print(f"{a['ad']} ({KIP_ADI[a['mod']]})")


if __name__ == "__main__":
    komut = sys.argv[1] if len(sys.argv) > 1 else "liste"
    if komut == "rtabmap_ayar":
        _rtabmap_ayar()
    elif komut == "baslangic":
        _baslangic()
    else:
        for h in liste():
            print(("* " if h["aktif"] else "  ") + f"{h['ad']:24s} {h['id']}  {h['boyut_mb']} MB  {h['yer_sayisi']} yer")
