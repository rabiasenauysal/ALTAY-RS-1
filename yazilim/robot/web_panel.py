"""ALTAY RS-1 web paneli (telefon / tablet icin).

Calistirma:  python3 web_panel.py      ->  telefondan  http://<laptop-ip>:8000

Onceki surume gore degisenler:
  * KAMERA: tek bir arka plan thread'i kamerayi okur, her izleyici ayni hazir JPEG'i alir.
    - Kamera tamponu 1 kare (eskiden kareler birikip saniyelerce gecikme olusuyordu)
    - ZED kucuk modda acilir (1344x376) ve sadece SOL goz alinir (eskiden iki goz yan yana basik geliyordu)
    - Kimse izlemiyorsa kamera birakilir; serbest_dolasma.py ZED'i rahatca acabilsin
    - Dis kaynak: baska bir program /api/kare adresine JPEG yollarsa panel onu gosterir
  * TERMINAL: seviyeli (bilgi / basari / uyari / hata), sadece yeni satirlar gonderilir,
    fren, kapak, hiz, surucu baglantisi gibi olaylar otomatik loglanir, panel_log.txt dosyasina da yazilir
  * ACIL DUR: artik kalici. "Serbest birak" denene kadar surucu_kol.py surekli S yollar.
  * HARITA / OTONOM: harita_panele.py kamera karesini /api/kare'ye, harita resmini /api/harita'ya yollar.
    Paneldeki KESIF / DOLAS / DUR / KONUM BUL dugmeleri, haritaya dokunarak hedef ve isimli yere gitme surucu_kol.py'ye iletilir.
  * HARITA YONETIMI (harita_yonetim.py): harita listesi, sec (konum / genislet), yeni, kaydet, ad, sil;
    isimli yerler; sanal duvar ve yasak alan (haritaya dokunarak).
  * 24 Kasım: kamera karesi, harita resmi ve harita listesi artık TEK websocket bağlantısından sunucu tarafından
    itiliyor (eskiden telefon her kareyi ayrı HTTP isteğiyle istiyordu; robot yükteyken istekler birikip panel
    donuyordu). Yavaş telefon daha az kare alır ama hiçbir şey birikmez. ROS modunda (ALTAY_ROS=1) panel
    /dev/video'yu hiç açmaz: ZED'e sadece ROS sürücüsü dokunur. Kaynak durunca terminale yazılır.
"""
import asyncio
import json
import secrets
import os
import threading
import time

import cv2
import numpy as np
import uvicorn
from fastapi import Body, FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse, Response, StreamingResponse

# ---------------- AYARLAR ----------------
PORT = 8000
KAMERA_INDEX = None         # None: /dev/video* otomatik taranir, ZED (genis cift goz) tercih edilir. Elle: 0, 2, 4 ...
KAMERA_GENISLIK = 1344      # ZED kucuk mod: iki goz yan yana 1344x376 (tek goz 672x376)
KAMERA_YUKSEKLIK = 376
KAMERA_FPS = 15
ZED_SOL_GOZ = True          # kare genisligi yuksekligin 3 katindan fazlaysa sol yarisi alinir
YAYIN_GENISLIK = 640        # telefona giden goruntunun genisligi
JPEG_KALITE = 60            # 40-75 arasi mantikli; dusurdukce akis hizlanir
KAMERA_BIRAK_SN = 5         # izleyici kalmadiktan kac saniye sonra kamera kapatilsin
SURUCU_ZAMAN_ASIMI = 1.5    # surucu_kol.py bu kadar sn veri yollamazsa "surucu yok" sayilir
LOG_DOSYASI = "panel_log.txt"
LOG_SAYISI = 300
# ROS modunda ZED'i ROS sürücüsü kullanıyor; panel kamerayı kendisi açmaya kalkarsa ZED sürücüsüyle çakışıyordu
# (harita_panele 2 sn kare yollamayınca panel /dev/video'ları tek tek açıp deniyordu)
KENDI_KAMERA = os.environ.get("ALTAY_ROS") != "1"
TELEFON_GENISLIK = 480      # telefona giden kare genişliği (istemci kendi ister)

BURASI = os.path.dirname(os.path.abspath(__file__))
import sys                                   # noqa: E402
sys.path.insert(0, BURASI)
import harita_yonetim as hy                  # noqa: E402  (harita listesi, yerler, sanal duvarlar)
import dis_veri as dv                        # noqa: E402  (dış mekan yerleri ve yolları)
from contextlib import asynccontextmanager


@asynccontextmanager
async def omur(app):
    gorevler = [asyncio.create_task(surucu_bekcisi()), asyncio.create_task(liste_bekcisi()),
                asyncio.create_task(pil_bekcisi())]
    yield
    for g in gorevler:
        g.cancel()


app = FastAPI(lifespan=omur)

# ---------------- DURUM ----------------
robot_state = {
    "on_cm": -1, "sol_cm": -1, "sag_cm": -1,
    "kapak": "BİLİNMİYOR", "fren": False, "hiz_kademesi": 3,
    "durum": "DUR", "acil_dur": False,
    "surucu_bagli": False, "sensor_var": False,
    "kamera": "KAPALI", "kamera_fps": 0.0,
    # otonom (surucu_kol.py'den)
    "zed": "-", "izleme": "-", "mod": "BEKLE", "nav_durum": "-", "nav_mesaj": "", "kayit": "",
    "on_zed": None, "konum": None, "garson": None,
    "pil": None,       # laptop pili: {"yuzde", "sarj" (prize takılı mı), "kalan_dk"} ya da None (pil yok)
    "gps": None, "dis": None,     # dış mekan (surucu_kol.py -> dis_mekan.py)
    "teslimat": {"no": 0, "yer": "", "durum": "yok"},   # son teslimat (jetonsuz); telegram_kilit.py izler
}
komut_kuyrugu = {"kilit_ac": False, "komutlar": []}
# 19 Aralık: teslim alma bağlantısı. Her teslimatta tek kullanımlık bir jeton; alıcı /teslim/<jeton> sayfasında
# "Paketimi teslim alıyorum" düğmesine basınca kilit açılır. Yeni teslimat eskisinin jetonunu geçersiz kılar.
TESLIM_SURE = 600
teslim = {"no": 0, "yer": "", "jeton": None, "t": 0.0, "durum": "yok", "neden": "", "kapak_acildi": False}


def teslimat_olustur(yer, neden):
    teslim.update(no=teslim["no"] + 1, yer=(yer or "teslimat yeri")[:40], jeton=secrets.token_urlsafe(9), t=time.time(),
                  durum="bekliyor", neden=neden, kapak_acildi=False)
    robot_state["teslimat"] = {"no": teslim["no"], "yer": teslim["yer"], "durum": "bekliyor"}
    add_log(f"Teslim bağlantısı hazırlandı: {teslim['yer']} ({neden}), Telegram ile alıcıya gidiyor")


def _teslim_durum_yaz(durum):
    teslim["durum"] = durum
    robot_state["teslimat"] = {"no": teslim["no"], "yer": teslim["yer"], "durum": durum}
harita_jpeg = {"veri": None, "zaman": 0.0}
son_telemetri = 0.0

loglar = []          # {"id", "t", "s" (seviye), "m" (mesaj)}
log_sayac = 0
log_kilit = threading.Lock()


def add_log(mesaj: str, seviye: str = "bilgi"):
    """seviye: bilgi / basari / uyari / hata"""
    global log_sayac
    with log_kilit:
        log_sayac += 1
        satir = {"id": log_sayac, "t": time.strftime("%H:%M:%S"), "s": seviye, "m": str(mesaj)}
        loglar.append(satir)
        if len(loglar) > LOG_SAYISI:
            del loglar[0]
    try:
        with open(os.path.join(BURASI, LOG_DOSYASI), "a", encoding="utf-8") as f:
            f.write(f"{time.strftime('%Y-%m-%d')} {satir['t']} [{seviye.upper()}] {mesaj}\n")
    except OSError:
        pass


def loglar_sonra(son_id: int):
    with log_kilit:
        return [l for l in loglar if l["id"] > son_id]


# ---------------- KAMERA ----------------
class Kamera:
    """Kamerayi tek thread okur; en son kare tek sefer JPEG'e cevrilir ve tum izleyicilere dagitilir."""

    def __init__(self):
        self.jpeg = None
        self.kare_no = 0
        self.izleyici = 0
        self.son_izleyici = 0.0
        self.dis_kare_zamani = 0.0
        self.son_kare_zamani = 0.0        # herhangi bir kaynaktan son kare (panelde "kaynak durdu" uyarısı için)
        self.dis_say, self.dis_bas = 0, time.time()
        self.kilit = threading.Lock()
        self._kucuk = {}                  # {genislik: (kare_no, jpeg)}
        self._kucuk_kilit = threading.Lock()
        self.bekleme = self._yazili_kare("Kamera bekleniyor...")
        threading.Thread(target=self._dongu, daemon=True).start()

    def _yazili_kare(self, yazi):
        k = np.zeros((360, 640, 3), dtype=np.uint8)
        cv2.putText(k, "ALTAY RS-1", (250, 150), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 230, 118), 2)
        cv2.putText(k, yazi, (40, 210), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
        return cv2.imencode(".jpg", k)[1].tobytes()

    def _yayinla(self, jpeg):
        with self.kilit:
            self.jpeg = jpeg
            self.kare_no += 1
            self.son_kare_zamani = time.time()

    def boyutlu(self, w):
        """(kare_no, jpeg): istenen genişlikte son kare. Her kare her genişlik için bir kez küçültülür."""
        with self.kilit:
            no, jpeg = self.kare_no, self.jpeg
        if jpeg is None:
            return no, self.bekleme
        if not 160 <= w < YAYIN_GENISLIK:
            return no, jpeg
        with self._kucuk_kilit:
            hazir = self._kucuk.get(w)
            if hazir and hazir[0] == no:
                return hazir
        k = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if k is not None and k.shape[1] > w:
            k = cv2.resize(k, (w, int(k.shape[0] * w / k.shape[1])), interpolation=cv2.INTER_AREA)
            jpeg = cv2.imencode(".jpg", k, [cv2.IMWRITE_JPEG_QUALITY, 55])[1].tobytes()
        with self._kucuk_kilit:
            self._kucuk[w] = (no, jpeg)
        return no, jpeg

    def birak(self, sn=10.0):
        """ZED SDK acilacak: kamerayi birak ve sn saniye acma"""
        self.dis_kare_zamani = time.time() + sn

    def dis_kare(self, jpeg: bytes):
        """Baska bir program (ornegin serbest_dolasma.py) kare yolladi."""
        self.dis_kare_zamani = time.time()
        self.dis_say += 1
        self._yayinla(jpeg)

    def _adaylar(self):
        if KAMERA_INDEX is not None:
            return [KAMERA_INDEX]
        import glob, re
        nolar = sorted(int(re.findall(r"\d+", p)[-1]) for p in glob.glob("/dev/video*"))
        if getattr(self, "bulunan", None) in nolar:          # daha once calisan kamerayi once dene
            nolar.remove(self.bulunan); nolar.insert(0, self.bulunan)
        return nolar

    def _ac(self):
        adaylar = self._adaylar()
        if not adaylar:
            add_log("Hiç kamera bulunamadı (/dev/video yok). ZED takılı mı? USB 3 (mavi) porta tak", "hata")
            return None
        yedek = None
        for no in adaylar:
            cap = self._ac_index(no)
            if cap is None:
                continue
            w = cap.get(cv2.CAP_PROP_FRAME_WIDTH); h = cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
            if w >= 3 * h:                                     # iki goz yan yana: bu ZED
                if yedek is not None: yedek[1].release()
                self.bulunan = no
                add_log(f"ZED bulundu: /dev/video{no}", "basari")
                return cap
            if yedek is None: yedek = (no, cap)
            else: cap.release()
        if yedek is not None:
            self.bulunan = yedek[0]
            add_log(f"ZED bulunamadı, /dev/video{yedek[0]} kamerası kullanılıyor", "uyari")
            return yedek[1]
        add_log("Kameralar açılamadı (" + ", ".join(f"video{n}" for n in adaylar) + "). Başka program kullanıyor olabilir", "hata")
        return None

    def _ac_index(self, no):
        # once ZED kucuk modu dene; kare gelmezse kamerayi hic ayar yapmadan ac
        for ayarli in (True, False):
            cap = cv2.VideoCapture(no, cv2.CAP_V4L2) if os.name == "posix" else cv2.VideoCapture(no)
            if not cap.isOpened():
                cap.release()
                return None
            if ayarli:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, KAMERA_GENISLIK)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, KAMERA_YUKSEKLIK)
                cap.set(cv2.CAP_PROP_FPS, KAMERA_FPS)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)    # kare biriktirme: gecikmenin asil sebebi
            ok, _ = cap.read()
            if ok:
                return cap
            cap.release()
        return None

    def _dongu(self):
        cap = None
        son_deneme = 0.0
        fps_say, fps_bas = 0, time.time()
        while True:
            simdi = time.time()
            if not KENDI_KAMERA:                      # ROS modu: kare sadece harita_panele.py'den gelir
                if simdi - self.dis_bas >= 2:
                    robot_state["kamera_fps"] = round(self.dis_say / (simdi - self.dis_bas), 1)
                    self.dis_say, self.dis_bas = 0, simdi
                robot_state["kamera"] = "CANLI" if simdi - self.dis_kare_zamani < 2.0 else "BEKLENİYOR"
                time.sleep(0.2)
                continue
            izlenen = self.izleyici > 0 or simdi - self.son_izleyici < KAMERA_BIRAK_SN
            dis_aktif = simdi - self.dis_kare_zamani < 2.0

            # izleyici yoksa ya da dis kaynak varsa kamerayi birak (ZED baska programa bos kalsin)
            if cap is not None and (not izlenen or dis_aktif):
                cap.release(); cap = None
                robot_state["kamera"] = "DIŞ KAYNAK" if dis_aktif else "KAPALI"
                add_log("Kamera bırakıldı (" + ("dış kaynak var" if dis_aktif else "izleyen yok") + ")")
            if not izlenen or dis_aktif:
                robot_state["kamera"] = "DIŞ KAYNAK" if dis_aktif else "BEKLEMEDE"
                time.sleep(0.2)
                continue

            if cap is None:
                if simdi - son_deneme < 5:
                    time.sleep(0.2); continue
                son_deneme = simdi
                cap = self._ac()
                if cap is None:
                    robot_state["kamera"] = "YOK"
                    self._yayinla(self._yazili_kare("Kamera acilamadi (baska program kullaniyor olabilir)"))
                    continue
                g = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)); y = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                robot_state["kamera"] = "CANLI"
                add_log(f"Kamera açıldı: {g}x{y}", "basari")

            ok, kare = cap.read()
            if not ok or kare is None:
                cap.release(); cap = None
                robot_state["kamera"] = "YOK"
                add_log("Kameradan görüntü gelmedi, yeniden denenecek", "uyari")
                continue

            h, w = kare.shape[:2]
            if ZED_SOL_GOZ and w >= 3 * h:          # ZED: iki goz yan yana, soldakini al
                kare = kare[:, : w // 2]
                h, w = kare.shape[:2]
            if w != YAYIN_GENISLIK:
                kare = cv2.resize(kare, (YAYIN_GENISLIK, int(h * YAYIN_GENISLIK / w)), interpolation=cv2.INTER_AREA)
            self._yayinla(cv2.imencode(".jpg", kare, [cv2.IMWRITE_JPEG_QUALITY, JPEG_KALITE])[1].tobytes())

            fps_say += 1
            if simdi - fps_bas >= 2:
                robot_state["kamera_fps"] = round(fps_say / (simdi - fps_bas), 1)
                fps_say, fps_bas = 0, simdi


kamera = Kamera()


@app.get("/video_feed")
async def video_feed(request: Request):
    async def akis():
        kamera.izleyici += 1
        son_no = -1
        son_gonderim = 0.0
        try:
            while not await request.is_disconnected():
                with kamera.kilit:
                    no, jpeg = kamera.kare_no, kamera.jpeg
                simdi = time.time()
                if jpeg is None:                       # kamera henuz kare vermedi: bekleme karesi saniyede 1
                    jpeg = kamera.bekleme
                    no = son_no + 1 if simdi - son_gonderim > 1.0 else son_no
                if no != son_no:
                    son_no = no
                    son_gonderim = simdi
                    yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                           + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                await asyncio.sleep(0.02)
        finally:
            kamera.izleyici -= 1
            kamera.son_izleyici = time.time()

    return StreamingResponse(akis(), media_type="multipart/x-mixed-replace; boundary=frame",
                             headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"})


@app.get("/kamera.jpg")
def kamera_kare(w: int = 0):
    """Tek kare (panel bunu kullanır). Sürekli akış (/video_feed) telefonda sayfa yenilenince açık kalıp
    tarayıcının bağlantı hakkını dolduruyordu ve sayfa bir daha açılmıyordu (17 Kasım). Tek tek kare istenince
    yavaş Wi-Fi'de de kendiliğinden yavaşlar, bağlantı birikmez."""
    kamera.son_izleyici = time.time()
    _, jpeg = kamera.boyutlu(w)
    return Response(jpeg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})


@app.post("/api/kare")
async def dis_kare(request: Request):
    """Ham JPEG baytlarini alir (Content-Type: image/jpeg). serbest_dolasma.py ileride buraya yollayacak."""
    veri = await request.body()
    if veri[:2] == b"\xff\xd8":
        kamera.dis_kare(veri)
        return {"status": "ok"}
    return {"status": "jpeg degil"}


@app.post("/api/kamera_birak")
def kamera_birak():
    """surucu_kol.py ZED'i acmadan once cagirir: panel kamerayi birakir"""
    kamera.birak()
    add_log("Kamera ZED SDK için bırakılıyor")
    return {"status": "ok"}


@app.post("/api/harita")
async def harita_al(request: Request):
    veri = await request.body()
    if veri[:2] == b"\xff\xd8":
        harita_jpeg["veri"], harita_jpeg["zaman"] = veri, time.time()
        return {"status": "ok"}
    return {"status": "jpeg degil"}


def _bos_harita():
    k = np.full((480, 480, 3), 40, dtype=np.uint8)
    cv2.putText(k, "Harita yok", (170, 230), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 1)
    cv2.putText(k, "(ZED acilinca gelir)", (145, 262), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (150, 150, 150), 1)
    return cv2.imencode(".jpg", k)[1].tobytes()


BOS_HARITA = _bos_harita()


def guncel_harita():
    """(anahtar, jpeg): 10 sn'den eski harita gösterilmez"""
    if harita_jpeg["veri"] is not None and time.time() - harita_jpeg["zaman"] < 10:
        return harita_jpeg["zaman"], harita_jpeg["veri"]
    return "bos", BOS_HARITA


@app.get("/harita.jpg")
def harita_ver():
    return Response(guncel_harita()[1], media_type="image/jpeg", headers={"Cache-Control": "no-store"})


# ---------------- SAYFA / WEBSOCKET ----------------
@app.get("/statik/{ad:path}")
def statik(ad: str):
    yol = os.path.join(BURASI, "templates", "statik", os.path.basename(ad))
    if not os.path.isfile(yol):
        return Response(status_code=404)
    return FileResponse(yol)


@app.get("/", response_class=HTMLResponse)
def get_dashboard():
    with open(os.path.join(BURASI, "templates", "index.html"), "r", encoding="utf-8") as f:
        return f.read()


@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    """Tek bağlantı: durum (metin, 5 Hz), kamera karesi (ikili, 'K' + jpeg), harita resmi ('H' + jpeg),
    harita listesi (metin, değişince). Akış denetimi: telefon her resmi aldığını {"ack":1} ile bildirir, sunucu
    bir sonraki resmi ancak o zaman yollar. Yolda hep en fazla bir resim olur: Wi-Fi yavaşsa kare sayısı düşer,
    gecikme birikmez, durum bilgisi (sensörler, terminal) resimlerin arkasında beklemez."""
    await websocket.accept()
    istemci = {"w": 0, "kamera": True, "acik": True, "bekleyen": 0.0}

    async def dinle():                      # telefon: {"w": 480, "kamera": true/false (sekme görünür mü)}
        try:
            while True:
                m = json.loads(await websocket.receive_text())
                if isinstance(m, dict):
                    istemci.update({k: m[k] for k in ("w", "kamera") if k in m})
                    if m.get("ack"):
                        istemci["bekleyen"] = 0.0
        except Exception:
            pass
        istemci["acik"] = False

    async def gonder(veri):
        if isinstance(veri, bytes):
            await asyncio.wait_for(websocket.send_bytes(veri), WS_GONDERIM_SN)
        else:
            await asyncio.wait_for(websocket.send_text(veri), WS_GONDERIM_SN)

    alici = asyncio.create_task(dinle())
    son_id, son_durum, son_kare, son_harita, son_liste = 0, 0.0, -1, None, None
    kamera.izleyici += 1
    try:
        while istemci["acik"]:
            simdi = time.time()
            if simdi - son_durum >= 0.2:
                son_durum = simdi
                yeni = loglar_sonra(son_id)
                if yeni:
                    son_id = yeni[-1]["id"]
                paket = dict(robot_state)
                paket.update(tur="durum", loglar=yeni, saat=time.strftime("%H:%M:%S"),
                             kare_yas=round(simdi - kamera.son_kare_zamani, 1) if kamera.son_kare_zamani else None,
                             harita_yas=round(simdi - harita_jpeg["zaman"], 1) if harita_jpeg["zaman"] else None)
                await gonder(json.dumps(paket, ensure_ascii=False))
            if liste_durumu["imza"] is not None and liste_durumu["imza"] != son_liste:
                son_liste = liste_durumu["imza"]
                await gonder(liste_durumu["metin"])
            resim_serbest = not istemci["bekleyen"] or simdi - istemci["bekleyen"] > 3.0   # telefon öncekini aldı mı
            anahtar, hjpeg = guncel_harita()
            if resim_serbest and anahtar != son_harita:               # harita önce (saniyede bir değişir)
                son_harita = anahtar
                istemci["bekleyen"] = simdi
                await gonder(b"H" + hjpeg)
            elif resim_serbest and istemci["kamera"] and kamera.kare_no != son_kare:
                kamera.son_izleyici = simdi
                no, jpeg = await asyncio.to_thread(kamera.boyutlu, int(istemci["w"] or 0))
                son_kare = no
                istemci["bekleyen"] = simdi
                await gonder(b"K" + jpeg)
            await asyncio.sleep(0.03)
    except Exception:          # bağlantı koptu ya da telefon 5 sn'de bir kareyi bile alamadı: kapat, telefon yeniden bağlanır
        pass
    finally:
        kamera.izleyici -= 1
        kamera.son_izleyici = time.time()
        alici.cancel()
        try:
            await websocket.close()
        except Exception:
            pass


# ---------------- LAPTOP PİLİ (8 Aralık: ZED pili hızlı bitiriyor, panelde görünsün) ----------------
def _pil_oku():
    import glob
    for yol in sorted(glob.glob("/sys/class/power_supply/BAT*")):
        def oku(ad, varsayilan=None):
            try:
                with open(os.path.join(yol, ad)) as f:
                    return f.read().strip()
            except OSError:
                return varsayilan
        yuzde = oku("capacity")
        if yuzde is None:
            continue
        durum = oku("status", "")
        kalan = None
        # kalan süre: enerji / güç (µWh / µW) ya da yük / akım (µAh / µA)
        for e, g in (("energy_now", "power_now"), ("charge_now", "current_now")):
            try:
                ev, gv = float(oku(e)), float(oku(g))
            except (TypeError, ValueError):
                continue
            if gv > 0 and durum == "Discharging":
                kalan = int(ev / gv * 60)
            break
        return {"yuzde": int(yuzde), "sarj": durum in ("Charging", "Full", "Not charging"), "kalan_dk": kalan}
    return None


async def pil_bekcisi():
    """10 sn'de bir pili okur; prizden çekilmişken %20 ve %10'a düşünce terminale uyarı yazar."""
    uyarilan = 100
    while True:
        try:
            p = await asyncio.to_thread(_pil_oku)
        except Exception:
            p = None
        robot_state["pil"] = p
        if p and not p["sarj"]:
            for esik, seviye in ((10, "hata"), (20, "uyari")):
                if p["yuzde"] <= esik < uyarilan:
                    uyarilan = esik
                    add_log(f"Laptop pili %{p['yuzde']}" + (f" (yaklaşık {p['kalan_dk']} dk kaldı)" if p["kalan_dk"] else "")
                            + ": şarja tak ya da haritayı kaydet", seviye)
                    break
        elif p and p["sarj"]:
            uyarilan = 100
        await asyncio.sleep(10)


# ---------------- HARİTA LİSTESİ (arka planda; değişince panellere itilir) ----------------
WS_GONDERIM_SN = 5.0
liste_durumu = {"imza": None, "metin": "", "kirli": True, "zaman": 0.0}


def liste_paketi():
    a = hy.aktif()
    return {"liste": hy.liste(), "aktif": a, "konum": hy.konum_durumu(),
            "yerler": hy.yerler() if a else [],
            "duvarlar": hy.duvarlar() if a else {"duvarlar": [], "yasaklar": [], "silinen": []},
            "gecmis": hy.gecmis_durumu() if a else {"geri": 0, "ileri": 0}, "cop": hy.cop_liste(),
            "gecici": [{"k": g["k"], "kalan_dk": max(1, int((hy.GECICI_SURE - (time.time() - g["t"])) // 60))}
                       for g in hy.gecici_liste()] if a else []}


async def liste_bekcisi():
    """Harita listesi, yerler ve konum durumunu saniyede bir okur (bir işlem yapılınca hemen)."""
    while True:
        await asyncio.sleep(0.2)
        if not liste_durumu["kirli"] and time.time() - liste_durumu["zaman"] < 1.0:
            continue
        liste_durumu["kirli"] = False
        liste_durumu["zaman"] = time.time()
        try:
            c = await asyncio.to_thread(liste_paketi)
        except Exception:
            continue
        metin = json.dumps(dict(c, tur="liste"), ensure_ascii=False)
        if metin != liste_durumu["metin"]:
            liste_durumu["metin"] = metin
            liste_durumu["imza"] = (liste_durumu["imza"] or 0) + 1


# ---------------- SURUCU_KOL.PY ILE HABERLESME ----------------
@app.post("/api/telemetri")
def update_telemetri(data: dict = Body(...)):
    global son_telemetri
    eski = dict(robot_state)
    if not robot_state["surucu_bagli"]:
        add_log("Sürücü programı bağlandı", "basari")
    son_telemetri = time.time()
    robot_state["surucu_bagli"] = True

    sensor_var = bool(data.get("sensor_var", True))
    robot_state["on_cm"] = data.get("on", -1)
    robot_state["sol_cm"] = data.get("sol", -1)
    robot_state["sag_cm"] = data.get("sag", -1)
    k = data.get("kapak")
    robot_state["kapak"] = "KAPALI" if k == 1 else ("AÇIK" if k == 0 else "BİLİNMİYOR")
    robot_state["fren"] = bool(data.get("fren", 0))
    robot_state["hiz_kademesi"] = data.get("hiz", 3)
    robot_state["durum"] = data.get("durum", "DUR")
    for ad in ("zed", "izleme", "mod", "nav_durum", "nav_mesaj", "kayit", "on_zed", "konum", "garson", "gps", "dis"):
        if ad in data:
            robot_state[ad] = data[ad]

    # --- olaylari otomatik logla ---
    if sensor_var != eski["sensor_var"]:
        add_log("Robottan sensör verisi geliyor" if sensor_var else "Robottan sensör verisi kesildi",
                "basari" if sensor_var else "uyari")
    robot_state["sensor_var"] = sensor_var
    if sensor_var:
        if robot_state["fren"] and not eski["fren"]:
            add_log(f"ÖN ENGEL: {robot_state['on_cm']} cm, ileri kesildi", "uyari")
        elif eski["fren"] and not robot_state["fren"]:
            add_log("Ön engel kalktı")
        if robot_state["kapak"] != eski["kapak"] and eski["kapak"] != "BİLİNMİYOR":
            add_log("Kargo kapağı " + robot_state["kapak"], "uyari" if robot_state["kapak"] == "AÇIK" else "bilgi")
    if robot_state["hiz_kademesi"] != eski["hiz_kademesi"]:
        add_log(f"Hız kademesi {robot_state['hiz_kademesi']}/5")

    # teslimat: dış mekanda varış ya da garson durağında bekleme başlayınca teslim bağlantısı hazırlanır
    dy, de = robot_state.get("dis") or {}, eski.get("dis") or {}
    if dy.get("asama") == "VARDI" and de.get("asama") not in (None, "VARDI"):
        teslimat_olustur(dy.get("hedef"), "dış mekan varış")
    gy, ge = robot_state.get("garson"), eski.get("garson")
    if gy and gy.get("asama") == "BEKLE" and not (ge and ge.get("asama") == "BEKLE" and ge.get("i") == gy.get("i")):
        teslimat_olustur(gy.get("su_an"), "garson durağı")
    if teslim["durum"] == "acildi" and sensor_var:
        if robot_state["kapak"] == "AÇIK":
            teslim["kapak_acildi"] = True
        elif robot_state["kapak"] == "KAPALI" and teslim["kapak_acildi"]:
            _teslim_durum_yaz("tamamlandi")
            add_log(f"Teslimat tamamlandı: {teslim['yer']} (kapak açılıp kapandı)", "basari")

    # surucu_kol.py'nin yolladigi mesajlar (tek mesaj ya da liste)
    for m in data.get("loglar") or []:
        add_log(m.get("m", ""), m.get("s", "bilgi")) if isinstance(m, dict) else add_log(m)
    if data.get("log_mesaj"):
        add_log(data["log_mesaj"])

    yanit = {"acil_dur": robot_state["acil_dur"], "kilit_ac": komut_kuyrugu["kilit_ac"],
             "komutlar": komut_kuyrugu["komutlar"]}
    komut_kuyrugu["kilit_ac"] = False
    komut_kuyrugu["komutlar"] = []
    return yanit


async def surucu_bekcisi():
    """surucu_kol.py veri yollamayi birakirsa paneli bilgilendir. ZED goruntusu ya da harita gelmezse terminale yazar
    (panel donuyor mu, kaynak mi durdu: ayirmak icin)."""
    kaynak = {"kare": None, "harita": None}
    while True:
        await asyncio.sleep(0.5)
        simdi = time.time()
        for ad, t, yazi in (("kare", kamera.son_kare_zamani, "ZED görüntüsü"), ("harita", harita_jpeg["zaman"], "RTAB-Map haritası")):
            if not t:
                continue
            var = simdi - t < 3.0
            if kaynak[ad] is not None and var != kaynak[ad]:
                if var:
                    add_log(f"{yazi} yeniden geliyor", "basari")
                else:
                    add_log(f"{yazi} 3 sn'dir panele gelmiyor: kaynak durdu (harita_panele.py / ZED / RTAB-Map), telefon değil", "uyari")
            kaynak[ad] = var
        if robot_state["surucu_bagli"] and time.time() - son_telemetri > SURUCU_ZAMAN_ASIMI:
            robot_state["surucu_bagli"] = False
            robot_state["sensor_var"] = False
            robot_state["durum"] = "BAĞLANTI YOK"
            robot_state["zed"] = "-"; robot_state["mod"] = "BEKLE"; robot_state["izleme"] = "-"
            add_log("Sürücü programından veri gelmiyor (kapandı ya da donmuş olabilir)", "hata")




# ---------------- BUTONLAR ----------------
@app.post("/api/dur")
def acil_dur():
    robot_state["acil_dur"] = True
    add_log("ACİL DURDUR basıldı. Robot serbest bırakılana kadar hareket etmeyecek", "hata")
    return {"status": "ok"}


@app.post("/api/devam")
def serbest_birak():
    if robot_state["acil_dur"]:
        robot_state["acil_dur"] = False
        add_log("Acil durdurma kaldırıldı, sürüş serbest", "basari")
    return {"status": "ok"}


@app.post("/api/kilit")
def kilit_ac():
    if not robot_state["surucu_bagli"]:
        add_log("Kilit açılamadı: sürücü programı bağlı değil", "uyari")
        return {"status": "surucu yok"}
    komut_kuyrugu["kilit_ac"] = True
    add_log("Kilit açma komutu gönderildi")
    return {"status": "ok"}


def _otonom_komut(komut: dict, mesaj: str):
    if not robot_state["surucu_bagli"]:
        add_log("Komut iletilemedi: sürücü programı bağlı değil (kumandada ÜÇGEN ile başlat)", "uyari")
        return {"status": "surucu yok"}
    komut_kuyrugu["komutlar"].append(komut)
    add_log(mesaj)
    return {"status": "ok"}


@app.post("/api/teslimat_bildir")
def teslimat_bildir(veri: dict = Body(default={})):
    """Paneldeki 'Telegram bağlantısı gönder' düğmesi: yeni teslim bağlantısı (telegram_kilit.py alıcıya yollar)"""
    teslimat_olustur(str(veri.get("yer", "") or "teslimat yeri"), "panelden")
    return {"status": "ok"}


@app.get("/api/teslimat_son")
def teslimat_son(request: Request):
    """Sadece bu bilgisayardan (telegram_kilit.py): jeton dahil son teslimat"""
    if request.client is None or request.client.host not in ("127.0.0.1", "::1"):
        return Response(status_code=403)
    return dict(teslim)


def _teslim_dogrula(jeton):
    """Döner: (geçerli mi, mesaj)"""
    if not teslim["jeton"] or not secrets.compare_digest(str(jeton), teslim["jeton"]):
        return False, "Bu bağlantı geçersiz: eski bir teslimata ait ya da hatalı"
    if teslim["durum"] in ("acildi", "tamamlandi"):
        return False, "Bu bağlantı zaten kullanıldı, kilit açıldı"
    if time.time() - teslim["t"] > TESLIM_SURE:
        return False, "Bu bağlantının süresi doldu (10 dakika)"
    return True, ""


@app.get("/teslim/{jeton}", response_class=HTMLResponse)
def teslim_sayfasi(jeton: str):
    with open(os.path.join(BURASI, "templates", "teslim.html"), encoding="utf-8") as f:
        return f.read()


@app.get("/api/teslim/{jeton}")
def teslim_bilgi(jeton: str):
    gecerli, mesaj = _teslim_dogrula(jeton)
    ayni = bool(teslim["jeton"]) and secrets.compare_digest(str(jeton), teslim["jeton"])
    return {"gecerli": gecerli, "mesaj": mesaj, "yer": teslim["yer"] if ayni else "",
            "durum": teslim["durum"] if ayni else "gecersiz",
            "kalan_sn": max(0, int(TESLIM_SURE - (time.time() - teslim["t"]))) if ayni else 0}


@app.post("/api/teslim/{jeton}/ac")
def teslim_ac(jeton: str):
    gecerli, mesaj = _teslim_dogrula(jeton)
    if not gecerli:
        add_log(f"Teslim sayfasından kilit açma reddedildi: {mesaj}", "uyari")
        return {"status": "red", "mesaj": mesaj}
    if not robot_state["surucu_bagli"]:
        return {"status": "hata", "mesaj": "Robota şu an ulaşılamıyor, birkaç saniye sonra yeniden dene"}
    komut_kuyrugu["kilit_ac"] = True
    _teslim_durum_yaz("acildi")
    add_log(f"Kilit teslim sayfasından açıldı: {teslim['yer']} (alıcı paketi teslim alıyor)", "basari")
    return {"status": "ok", "mesaj": "Kilit açıldı"}


@app.post("/api/otonom")
def otonom(veri: dict = Body(...)):
    mod = str(veri.get("mod", "BEKLE")).upper()
    if mod not in ("KESIF", "DOLAS", "BEKLE"):
        return {"status": "bilinmeyen mod"}
    if mod != "BEKLE" and robot_state["acil_dur"]:
        add_log("Otonom açılamaz: acil durdurma aktif", "uyari")
        return {"status": "acil"}
    return _otonom_komut({"tur": "mod", "mod": mod}, f"Panelden otonom komutu: {mod}")


@app.post("/api/hedef")
def hedef(veri: dict = Body(...)):
    if robot_state["acil_dur"]:
        add_log("Hedef verilemez: acil durdurma aktif", "uyari")
        return {"status": "acil"}
    u, v = float(veri.get("u", -1)), float(veri.get("v", -1))
    if not (0 <= u <= 1 and 0 <= v <= 1):
        return {"status": "gecersiz"}
    return _otonom_komut({"tur": "hedef", "u": u, "v": v}, "Panelden haritada hedef seçildi")


# ---------------- HARİTA YÖNETİMİ ----------------
def _sonuc(tamam, mesaj, seviye=None):
    liste_durumu["kirli"] = True          # panellerdeki harita listesi hemen yenilensin
    add_log(mesaj, seviye or ("basari" if tamam else "uyari"))
    return {"status": "ok" if tamam else "hata", "mesaj": mesaj}


def _otonomu_durdur():
    if robot_state["surucu_bagli"]:
        komut_kuyrugu["komutlar"].append({"tur": "mod", "mod": "BEKLE"})


def _dunya(u, v):
    """Panelde dokunulan nokta -> harita koordinatı. Robot kendini bulmadıysa ya da harita değiştiyse None"""
    try:
        u, v = float(u), float(v)
    except (TypeError, ValueError):
        return None, "Geçersiz nokta"
    if not (0 <= u <= 1 and 0 <= v <= 1):
        return None, "Geçersiz nokta"
    p = hy.piksel_dunya(u, v)
    a = hy.aktif()
    if p is None or a is None:
        return None, "Harita henüz yok"
    if p[2].get("harita_id") not in (None, a["id"]) or not p[2].get("bulundu", True):
        return None, "Robot haritada kendini bulmadan yer / duvar eklenemez (önce KONUM BUL)"
    return (p[0], p[1]), ""


@app.get("/api/haritalar")
def haritalar():
    return liste_paketi()


@app.get("/api/onizleme/{hid}")
def onizleme(hid: str):
    if not any(h["id"] == hid for h in hy.liste()):
        return Response(status_code=404)
    yol = os.path.join(hy.klasor(hid), "onizleme.jpg")
    if not os.path.exists(yol):
        return Response(status_code=404)
    return FileResponse(yol, media_type="image/jpeg", headers={"Cache-Control": "no-store"})


@app.post("/api/harita_sec")
def harita_sec(veri: dict = Body(...)):
    mod = str(veri.get("mod", "KONUM")).upper()
    _otonomu_durdur()
    try:
        hy.sec(str(veri.get("id", "")), mod)
    except ValueError as e:
        return _sonuc(False, f"Harita açılamadı: {e}")
    return _sonuc(True, "Harita açılıyor (10 ile 20 sn). Sonra robot kendini arar: otonom başlatınca ya da KONUM BUL ile", "bilgi")


@app.post("/api/harita_yeni")
def harita_yeni(veri: dict = Body(default={})):
    _otonomu_durdur()
    hid = hy.yeni((veri or {}).get("ad"))
    return _sonuc(True, f"Yeni harita açılıyor: {hy.aktif()['ad'] if hy.aktif() else hid}. Eski haritalar listede duruyor", "bilgi")


@app.post("/api/harita_kaydet")
def harita_kaydet():
    if robot_state["surucu_bagli"]:          # sürücü otonomu durdurup kaydetsin
        return _otonom_komut({"tur": "kaydet"}, "Panelden harita kaydetme istendi")
    tamam, mesaj = hy.kaydet()
    return _sonuc(tamam, mesaj)


@app.post("/api/harita_adlandir")
def harita_adlandir(veri: dict = Body(...)):
    try:
        hy.adlandir(str(veri.get("id", "")), veri.get("ad"))
    except ValueError as e:
        return _sonuc(False, f"Ad değiştirilemedi: {e}")
    return _sonuc(True, f"Harita adı: {veri.get('ad')}")


@app.post("/api/harita_sil")
def harita_sil(veri: dict = Body(...)):
    hid = str(veri.get("id", ""))
    ad = next((h["ad"] for h in hy.liste() if h["id"] == hid), hid)
    try:
        hy.sil(hid)
    except ValueError as e:
        return _sonuc(False, f"Silinemedi: {e}")
    return _sonuc(True, f"Harita silindi: {ad}. 7 gün çöp kutusunda duruyor, HARİTALAR altından geri yüklenebilir", "uyari")


@app.post("/api/cop_geri")
def cop_geri(veri: dict = Body(...)):
    try:
        hy.cop_geri(str(veri.get("ad", "")))
    except ValueError as e:
        return _sonuc(False, f"Geri yüklenemedi: {e}")
    return _sonuc(True, "Harita çöp kutusundan geri yüklendi")


@app.post("/api/yer_ekle")
def yer_ekle(veri: dict = Body(...)):
    nokta, hata = _dunya(veri.get("u"), veri.get("v"))
    ad = str(veri.get("ad", "")).strip()
    if nokta is None or not ad:
        return _sonuc(False, hata or "Yer adı boş")
    try:
        hy.yer_ekle(nokta[0], nokta[1], ad)
    except ValueError as e:
        return _sonuc(False, f"Yer eklenemedi: {e}")
    return _sonuc(True, f"Yer eklendi: {ad} ({nokta[0]:.1f}, {nokta[1]:.1f})")


@app.post("/api/yer_sil")
def yer_sil(veri: dict = Body(...)):
    l = hy.yerler()
    i = int(veri.get("i", -1))
    if not 0 <= i < len(l):
        return _sonuc(False, "Böyle bir yer yok")
    hy.yer_sil(i)
    return _sonuc(True, f"Yer silindi: {l[i]['ad']} (geri alınabilir)", "uyari")


@app.post("/api/yere_git")
def yere_git(veri: dict = Body(...)):
    if robot_state["acil_dur"]:
        return _sonuc(False, "Gidilemez: acil durdurma aktif")
    l = hy.yerler()
    i = int(veri.get("i", -1))
    if not 0 <= i < len(l):
        return _sonuc(False, "Böyle bir yer yok")
    y = l[i]
    r = _otonom_komut({"tur": "git", "x": y["x"], "y": y["y"], "ad": y["ad"]}, f"Panelden yere gidiş: {y['ad']}")
    return {"status": r["status"], "mesaj": "" if r["status"] == "ok" else "Sürücü bağlı değil (kumandada ÜÇGEN)"}


@app.post("/api/duvar_ekle")
def duvar_ekle(veri: dict = Body(...)):
    tur = str(veri.get("tur", ""))
    if tur not in ("duvar", "yasak", "silinen"):
        return _sonuc(False, "Bilinmeyen tür")
    p1, hata1 = _dunya(veri.get("u1"), veri.get("v1"))
    p2, hata2 = _dunya(veri.get("u2"), veri.get("v2"))
    if p1 is None or p2 is None:
        return _sonuc(False, hata1 or hata2)
    if abs(p1[0] - p2[0]) + abs(p1[1] - p2[1]) < 0.1:
        return _sonuc(False, "İki nokta çok yakın (ikinci noktaya da dokun)")
    hy.duvar_ekle(tur, p1[0], p1[1], p2[0], p2[1])
    return _sonuc(True, {"duvar": "Sanal duvar eklendi: robot buradan geçmeyecek",
                         "yasak": "Yasak alan eklendi: robot buraya girmeyecek",
                         "silinen": "Engel silindi: bu alandaki kayıtlı engeller boş sayılacak (kayıtlı harita değişmedi)"}[tur])


@app.post("/api/oge_sil")
def oge_sil(veri: dict = Body(...)):
    nokta, hata = _dunya(veri.get("u"), veri.get("v"))
    if nokta is None:
        return _sonuc(False, hata)
    ne = hy.en_yakin_sil(nokta[0], nokta[1])
    if ne is None:
        return _sonuc(False, "Dokunduğun yerin 50 cm yakınında silinecek bir şey yok")
    return _sonuc(True, f"Silindi: {ne} (geri alınabilir)", "uyari")


# ---- geri al / yinele / listeden silme ----
@app.post("/api/geri_al")
def geri_al():
    ne = hy.geri_al()
    return _sonuc(ne is not None, f"Geri alındı: {ne}" if ne else "Geri alınacak bir şey yok", "bilgi" if ne else None)


@app.post("/api/yinele")
def yinele():
    ne = hy.geri_al(ileri=True)
    return _sonuc(ne is not None, f"Yinelendi: {ne}" if ne else "Yinelenecek bir şey yok", "bilgi" if ne else None)


@app.post("/api/duzenleme_sil")
def duzenleme_sil(veri: dict = Body(...)):
    try:
        hy.oge_sil(str(veri.get("tur", "")), int(veri.get("i", -1)))
    except (ValueError, KeyError) as e:
        return _sonuc(False, f"Silinemedi: {e}")
    return _sonuc(True, f"Silindi: {hy.TUR_ADI.get(veri.get('tur'), '')} (geri alınabilir)", "uyari")


@app.post("/api/gecici_sil")
def gecici_sil(veri: dict = Body(...)):
    try:
        hy.gecici_sil(int(veri.get("i", -1)))
    except ValueError as e:
        return _sonuc(False, str(e))
    return _sonuc(True, "Geçilemez nokta silindi", "bilgi")


@app.post("/api/gecici_kalici")
def gecici_kalici(veri: dict = Body(...)):
    try:
        hy.gecici_kalici(int(veri.get("i", -1)))
    except (ValueError, IndexError) as e:
        return _sonuc(False, f"Kalıcı yapılamadı: {e}")
    return _sonuc(True, "Geçilemez nokta kalıcı yasak alana çevrildi (geri alınabilir)")


@app.post("/api/duzenleme_sifirla")
def duzenleme_sifirla():
    try:
        hy.duzenlemeleri_sifirla()
    except ValueError as e:
        return _sonuc(False, str(e))
    return _sonuc(True, "Tüm duvar, yasak alan ve silinen engeller kaldırıldı (geri alınabilir)", "uyari")


@app.post("/api/vurgula")
def vurgula(veri: dict = Body(...)):
    """Listedeki bir öğenin haritadaki yeri (panel resminde 0..1): {"kutu": [u1, v1, u2, v2]}"""
    tur, i = str(veri.get("tur", "")), int(veri.get("i", -1))
    try:
        if tur == "yer":
            y = hy.yerler()[i]
            x1 = x2 = y["x"]; y1 = y2 = y["y"]
        elif tur == "gecici":
            x1, y1, x2, y2 = hy.gecici_liste()[i]["k"]
        else:
            x1, y1, x2, y2 = hy.duvarlar()[hy.TURLER[tur]][i]
    except (IndexError, KeyError):
        return {"status": "hata"}
    a, b = hy.dunya_piksel(x1, y1), hy.dunya_piksel(x2, y2)
    if a is None or b is None:
        return {"status": "hata"}
    return {"status": "ok", "tur": tur, "kutu": [a[0], a[1], b[0], b[1]]}


# ---- konum: KONUM BUL / doğru / yanlış (8 Aralık) ----
# harita_panele.py konumu unutur (ya da onaylar); sürücü bağlıysa robot yerinde dönerek yeniden arar ve
# bulunca yaptığı işe devam eder. İşaretlemezsen hiçbir şey değişmez: sistem kendi denetimiyle çalışır.
def _konum_yeniden(komut, mesaj):
    hy.konum_komut(komut)
    if robot_state["acil_dur"]:
        add_log(mesaj + ". Acil durdurma aktif: robot dönmeyecek", "uyari")
        return {"status": "ok", "mesaj": ""}
    if not robot_state["surucu_bagli"]:
        add_log(mesaj + ". Sürücü bağlı değil: robotu elle (kolla) biraz döndürürsen kendini bulur", "uyari")
        return {"status": "ok", "mesaj": ""}
    _otonom_komut({"tur": "konum_bul"}, mesaj)
    return {"status": "ok", "mesaj": ""}


@app.post("/api/konum_bul")
def konum_bul():
    return _konum_yeniden("sifirla", "Panelden KONUM BUL: konum unutuldu, yeniden aranıyor")


@app.post("/api/konum_yanlis")
def konum_yanlis():
    return _konum_yeniden("yanlis", "Panelden konum YANLIŞ işaretlendi: bu konum bir daha kabul edilmeyecek, yeniden aranıyor")


@app.post("/api/konum_dogru")
def konum_dogru():
    hy.konum_komut("onayla")
    add_log("Panelden konum DOĞRU işaretlendi", "basari")
    return {"status": "ok"}


# ---- garson (8 Aralık) ----
SAYI_SOZ = {"bir": "1", "iki": "2", "üç": "3", "uc": "3", "dört": "4", "dort": "4", "beş": "5", "bes": "5",
            "altı": "6", "alti": "6", "yedi": "7", "sekiz": "8", "dokuz": "9", "on": "10", "on bir": "11",
            "on iki": "12", "yirmi": "20", "otuz": "30", "kırk": "40", "elli": "50", "altmış": "60"}


def _norm(m):
    m = str(m).replace("I", "ı").replace("İ", "i").lower()
    for a, b in (("ç", "c"), ("ğ", "g"), ("ı", "i"), ("ö", "o"), ("ş", "s"), ("ü", "u")):
        m = m.replace(a, b)
    import re
    m = re.sub(r"[^a-z0-9 ]+", " ", m)
    kelimeler = m.split()
    norm_soz = {_n: v for _n, v in ((k.replace("ç", "c").replace("ğ", "g").replace("ı", "i").replace("ö", "o")
                                    .replace("ş", "s").replace("ü", "u"), v) for k, v in SAYI_SOZ.items())}
    cikti, i = [], 0
    while i < len(kelimeler):                         # "on iki" gibi iki kelimelik sayılar önce
        iki = " ".join(kelimeler[i:i + 2])
        if iki in norm_soz:
            cikti.append(norm_soz[iki]); i += 2; continue
        cikti.append(norm_soz.get(kelimeler[i], kelimeler[i])); i += 1
    return " ".join(cikti)


def garson_cozumle(metin):
    """'Masa 3, mutfak 20 sn, masa üç sonra kasa 1 dakika' -> [{'ad', 'bekle' (sn ya da None)}], bilinmeyenler"""
    import difflib
    import re
    yerler = hy.yerler()
    adlar = {_norm(y["ad"]): y["ad"] for y in yerler}
    parcalar = []                                      # önce virgül / satır, sonra "sonra", "ve" gibi bağlaçlar
    for ham in re.split(r"[,;\n.]+", str(metin)):
        parcalar += re.split(r"\bdaha sonra\b|\bsonra\b|\bardindan\b|\bve\b", _norm(ham))
    sonuc, bilinmeyen = [], []
    for p in parcalar:
        p = re.sub(r"\b(git|gidin|gidelim|once|ilk|olarak|bekle|bekleyin|beklesin|kadar|lutfen|robot)\b", " ", p)
        p = " ".join(p.split())
        if not p:
            continue
        bekle = None
        mm = re.search(r"(\d+)\s*(sn|saniye|s|dk|dakika|dakka)\b", p)
        if mm:
            bekle = int(mm.group(1)) * (60 if mm.group(2) in ("dk", "dakika", "dakka") else 1)
            p = (p[:mm.start()] + p[mm.end():]).strip()
        # en uzun eşleşen yer adı (adın içindeki sayı da adın parçası: "masa 3")
        aday = sorted((a for a in adlar if p == a or p.startswith(a + " ") or (" " + a + " ") in (" " + p + " ")),
                      key=len, reverse=True)
        if aday:
            ad = aday[0]
            kalan = (" " + p + " ").replace(" " + ad + " ", " ", 1).split()
            if bekle is None and len(kalan) == 1 and kalan[0].isdigit():   # "masa 3 20" -> 20 sn
                bekle = int(kalan[0])
        else:
            yakin = difflib.get_close_matches(p, list(adlar), n=1, cutoff=0.6)
            if not yakin:
                bilinmeyen.append(p); continue
            ad = yakin[0]
        sonuc.append({"ad": adlar[ad], "bekle": bekle})
    return sonuc, bilinmeyen


@app.post("/api/garson_cozumle")
def garson_cozumle_api(veri: dict = Body(...)):
    duraklar, bilinmeyen = garson_cozumle(str(veri.get("metin", "")))
    return {"status": "ok", "duraklar": duraklar, "bilinmeyen": bilinmeyen,
            "yerler": [y["ad"] for y in hy.yerler()]}


@app.post("/api/garson")
def garson_baslat(veri: dict = Body(...)):
    if robot_state["acil_dur"]:
        return _sonuc(False, "Garson başlatılamaz: acil durdurma aktif")
    yerler = {y["ad"]: y for y in hy.yerler()}
    duraklar = []
    for d in veri.get("duraklar") or []:
        y = yerler.get(str(d.get("ad", "")))
        if y is None:
            return _sonuc(False, f"Böyle bir yer yok: {d.get('ad')}")
        try:
            bekle = max(0, min(3600, int(float(d.get("bekle", 0)))))
        except (TypeError, ValueError):
            bekle = 0
        duraklar.append({"ad": y["ad"], "x": y["x"], "y": y["y"], "bekle": bekle})
    if not duraklar:
        return _sonuc(False, "Gidilecek yer seçilmedi")
    donus = yerler.get(str(veri.get("donus") or ""))
    donus = {"ad": donus["ad"], "x": donus["x"], "y": donus["y"]} if donus else None
    r = _otonom_komut({"tur": "garson", "duraklar": duraklar, "donus": donus},
                      f"Panelden garson turu: {len(duraklar)} durak")
    return {"status": r["status"], "mesaj": "" if r["status"] == "ok" else "Sürücü bağlı değil (kumandada ÜÇGEN)"}


@app.post("/api/garson_devam")
def garson_devam():
    r = _otonom_komut({"tur": "garson_devam"}, "Panelden: beklemeyi bitir, sıradaki yere geç")
    return {"status": r["status"]}


# ---------------- DIŞ MEKAN (18 Aralık) ----------------
@app.get("/api/dis/veri")
def dis_veri_al():
    d = dv.yukle()
    d["imza"] = dv.imza()
    return d


@app.get("/api/dis/rota")
def dis_rota():
    """robotun gittiği rota, son izi ve sürmekte olan kayıt (dis_mekan.py /tmp'ye yazar)"""
    try:
        with open("/tmp/altay_dis_rota.json") as f:
            return json.load(f)
    except (OSError, ValueError):
        return {"no": 0, "rota": None, "iz": [], "kayit": None}


@app.post("/api/dis/yer_ekle")
def dis_yer_ekle(veri: dict = Body(...)):
    tamam, mesaj = dv.yer_ekle(veri.get("ad"), veri.get("lat"), veri.get("lon"))
    return _sonuc(tamam, mesaj)


@app.post("/api/dis/yer_sil")
def dis_yer_sil(veri: dict = Body(...)):
    tamam, mesaj = dv.yer_sil(str(veri.get("ad", "")))
    return _sonuc(tamam, mesaj)


@app.post("/api/dis/yol_ekle")
def dis_yol_ekle(veri: dict = Body(...)):
    tamam, mesaj, _ = dv.yol_ekle(veri.get("noktalar"), veri.get("ad", ""), "cizim")
    return _sonuc(tamam, mesaj)


@app.post("/api/dis/yol_sil")
def dis_yol_sil(veri: dict = Body(...)):
    try:
        no = int(veri.get("id"))
    except (TypeError, ValueError):
        return _sonuc(False, "Geçersiz yol")
    tamam, mesaj = dv.yol_sil(no)
    return _sonuc(tamam, mesaj)


@app.post("/api/dis/git")
def dis_git(veri: dict = Body(...)):
    if robot_state["acil_dur"]:
        return _sonuc(False, "Gidilemez: acil durdurma aktif")
    ad = str(veri.get("ad", ""))
    if dv.yer_bul(ad) is None:
        return _sonuc(False, f"Böyle bir yer yok: {ad}")
    r = _otonom_komut({"tur": "dis_git", "ad": ad}, f"Panelden dış mekan hedefi: {ad}")
    return {"status": r["status"], "mesaj": "" if r["status"] == "ok" else "Sürücü bağlı değil (kumandada ÜÇGEN)"}


@app.post("/api/dis/kayit")
def dis_kayit(veri: dict = Body(...)):
    islem = str(veri.get("islem", ""))
    if islem not in ("bas", "bitir", "iptal"):
        return _sonuc(False, "Geçersiz işlem")
    r = _otonom_komut({"tur": "dis_kayit", "islem": islem, "ad": str(veri.get("ad", ""))[:40],
                       "bas_ad": str(veri.get("bas_ad", ""))[:40], "son_ad": str(veri.get("son_ad", ""))[:40]},
                      {"bas": "Yol kaydı başlatılıyor", "bitir": "Yol kaydı bitiriliyor", "iptal": "Yol kaydı iptal"}[islem])
    return {"status": r["status"], "mesaj": "" if r["status"] == "ok" else "Sürücü bağlı değil (kumandada ÜÇGEN)"}


@app.get("/api/durum")
def durum():
    """Hizli test: tarayicida http://<ip>:8000/api/durum acilirsa sunucu calisiyor demektir."""
    return robot_state


@app.post("/api/log")
def dis_log(veri: dict = Body(...)):
    """Başka programların (launcher gibi) panele mesaj yazması için: {"m": "...", "s": "bilgi|basari|uyari|hata"}"""
    seviye = veri.get("s", "bilgi")
    add_log(str(veri.get("m", ""))[:400], seviye if seviye in ("bilgi", "basari", "uyari", "hata") else "bilgi")
    return {"status": "ok"}


@app.post("/api/log_temizle")
def log_temizle():
    with log_kilit:
        loglar.clear()
    return {"status": "ok"}


HTTPS_PORT = 8443


def _sertifika():
    """~/.altay_ssl içinde kendinden imzalı sertifika (yoksa openssl ile bir kez üretilir). Döner: (cert, key) ya da None"""
    import subprocess
    k = os.path.expanduser("~/.altay_ssl")
    cert, key = os.path.join(k, "cert.pem"), os.path.join(k, "key.pem")
    if not (os.path.exists(cert) and os.path.exists(key)):
        try:
            os.makedirs(k, exist_ok=True)
            subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "3650",
                            "-subj", "/CN=altay-rs1", "-keyout", key, "-out", cert],
                           check=True, capture_output=True, timeout=60)
        except Exception as e:
            print("HTTPS sertifikası üretilemedi (sesli komut sadece klavye mikrofonuyla):", e)
            return None
    return cert, key


if __name__ == "__main__":
    add_log("ALTAY RS-1 web paneli başlatıldı", "basari")
    if not os.path.exists(os.path.join(BURASI, "templates", "index.html")):
        print("!!! templates/index.html bulunamadi:", os.path.join(BURASI, "templates"), "klasorune koy !!!")
    import subprocess
    try:
        ipler = subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split()
    except Exception:
        ipler = []
    print("\n==============================================")
    print(" Panel calisiyor. Telefondan su adreslerden birini ac:")
    for ip in ipler:
        if ":" not in ip:
            print(f"   http://{ip}:{PORT}")
    print(" Laptoptan: http://localhost:" + str(PORT))
    print("==============================================\n")
    # 8 Aralık: telefonda sesli komut için tarayıcı mikrofonu sadece HTTPS'te açıyor. Aynı panel 8443'te
    # kendinden imzalı sertifikayla da sunulur (telefonda bir kez "Gelişmiş > yine de devam et" denir).
    sertifika = _sertifika()
    sunucular = [uvicorn.Server(uvicorn.Config(app, host="0.0.0.0", port=PORT, log_level="info", access_log=False,
                                               ws_ping_interval=5, ws_ping_timeout=10))]
    if sertifika:
        print(" Sesli komut için (HTTPS): " + "  ".join(f"https://{ip}:{HTTPS_PORT}" for ip in ipler if ":" not in ip))
        sunucular.append(uvicorn.Server(uvicorn.Config(app, host="0.0.0.0", port=HTTPS_PORT, log_level="warning",
                                                       access_log=False, lifespan="off", ws_ping_interval=5,
                                                       ws_ping_timeout=10, ssl_certfile=sertifika[0],
                                                       ssl_keyfile=sertifika[1])))

    async def calistir():
        await asyncio.gather(*(s.serve() for s in sunucular))
    asyncio.run(calistir())
