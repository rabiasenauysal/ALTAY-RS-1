# -*- coding: utf-8 -*-
"""ALTAY RS-1 kaldırım algılama (dış mekan).

Model: SegFormer (NVIDIA), Cityscapes veri setiyle eğitilmiş anlamsal bölütleme. Her pikseli 19 sınıftan birine
ayırır: yol (road), kaldırım (sidewalk), bina, bitki örtüsü, arazi (çim / toprak), gökyüzü, insan, araba, bisiklet...
Varsayılan: nvidia/segformer-b0-finetuned-cityscapes-1024-1024 (en küçüğü, 3.7 milyon parametre, ~15 MB).
Daha doğru ama yavaş:  ALTAY_KALDIRIM_MODELI=nvidia/segformer-b2-finetuned-cityscapes-1024-1024
Model ilk çalıştırmada internetten bir kez indirilir (~/.cache/huggingface), sonra internet gerekmez:
    python3 kaldirim_algila.py --indir

Ne yapar (ROS düğümü, altay_baslat.sh dis ile açılır):
  ZED'in sol kamera görüntüsünü bölütler, ZED derinliğiyle her kaldırım pikselinin robota göre yerini (ileri, sol)
  metre olarak bulur. 1 ile 5 m önündeki her yarım metrelik dilimde kaldırımın sol ve sağ kenarı, ortası çıkarılır,
  ortalardan bir doğru geçirilir:
    kayma : kaldırım ortası robotun kaç m solunda (1.5 m ileride). Eksi = sağında
    aci   : kaldırımın robotun baktığı yöne göre açısı (rad, sola +)
    genislik, guven (0..1)
  Aynı derinlikten robotun önündeki koridorda (robot genişliği + pay) yerden yükselen engelin mesafesi (engel_m),
  sol ve sağ taraftaki boşluk (sol_bos_m, sag_bos_m) bulunur.
  Sonuç /altay/kaldirim konusuna JSON (std_msgs/String) olarak yayınlanır; boyanmış görüntü panele gider
  (yeşil kaldırım, gri yol, kırmızı insan / araç, sarı çizgi kaldırım ortası).

Bilgisayarda fotoğrafla deneme (ROS gerekmez; telefonla robot yüksekliğinden, ~30 cm, çekilmiş kaldırım fotoğrafı):
    python3 kaldirim_algila.py --resim kaldirim.jpg
  kaldirim_sonuc.jpg yazılır. Derinlik olmadığı için zeminin düz olduğu varsayılır.

Kurulum (bir kez):  pip3 install torch transformers
"""
import json
import math
import os
import sys
import threading
import time
import urllib.request

import numpy as np

try:
    import cv2
except ImportError:
    cv2 = None

MODEL = os.environ.get("ALTAY_KALDIRIM_MODELI", "nvidia/segformer-b0-finetuned-cityscapes-1024-1024")
# Yürünebilir sayılan sınıflar. Kampüs içi araç yolunda da gidilecekse:  ALTAY_YURUNEBILIR=sidewalk,road
# 18 Aralık: robot kaldırıma inip çıkamıyor, bu yüzden varsayılan olarak ARAÇ YOLUNUN SAĞ KENARINDAN gider:
# yürünebilir alan = yol (road); robot yolun sağ kenarına (bordüre) KENAR_PAY metre uzaklıkta tutulur.
#   ALTAY_KENAR=sag   yolun sağ kenarı (varsayılan, Türkiye'de trafik sağdan)
#   ALTAY_KENAR=sol   yolun sol kenarı
#   ALTAY_KENAR=orta  yürünebilir alanın ortası (kaldırımın ortasından gitmek için ALTAY_YURUNEBILIR=sidewalk ile)
KENAR = os.environ.get("ALTAY_KENAR", "sag").strip().lower()
KENAR_PAY = float(os.environ.get("ALTAY_KENAR_PAY", "0.7"))     # m, robot merkezi ile yol kenarı arası
YURUNEBILIR = tuple(s.strip() for s in os.environ.get(
    "ALTAY_YURUNEBILIR", "road" if KENAR in ("sag", "sol") else "sidewalk").split(",") if s.strip())
GIRIS_GEN, GIRIS_YUK = 512, 288        # modele giren görüntü (32'nin katı)
GEO_GEN, GEO_YUK = 256, 144            # geometri bu çözünürlükte hesaplanır
KAMERA_YUKSEKLIK = 0.30                # m, ZED'in ortası yerden (altay_baslat.sh: GOVDE_Z)
KAMERA_EGIM = 0.0                      # derece, ZED aşağı bakıyorsa + (ZED kulesi düz)
ROBOT_YARI_GEN = 0.22                  # m, gövde yarı genişliği
KORIDOR_PAY = 0.10                     # m, iki yana pay
ENGEL_YUKSEK = (0.10, 1.10)            # m, yerden bu yükseklik aralığındaki noktalar engel
ZEMIN_EN_COK = 0.10                    # m, kaldırım pikseli yerden en fazla bu kadar yüksek olabilir
DILIMLER = np.arange(1.0, 5.01, 0.5)   # m, kaldırım kenarlarının ölçüldüğü ileri mesafeler
DILIM_EN_AZ = 12                       # bir dilimde en az bu kadar kaldırım pikseli
KAYMA_MESAFE = 1.5                     # m, kayma bu mesafede ölçülür
YAYIN_HZ = 5.0
PANEL = "http://localhost:8000"

# Cityscapes sınıf renkleri (BGR) panel görüntüsü için
RENK = {'sidewalk': (80, 220, 60), 'road': (150, 130, 120), 'terrain': (40, 110, 150), 'person': (40, 40, 230),
        'rider': (40, 40, 230), 'car': (60, 60, 200), 'truck': (60, 60, 200), 'bus': (60, 60, 200),
        'bicycle': (80, 80, 255), 'motorcycle': (80, 80, 255)}


# ---------------- geometri (saf numpy, test edilebilir) ----------------
def piksel_robot(derinlik, K, yukseklik=KAMERA_YUKSEKLIK, egim_derece=KAMERA_EGIM):
    """derinlik (H, W) m, K = (fx, fy, cx, cy) bu çözünürlükte.
    Döner: ileri, sol, yukari (H, W) robota göre metre (yukari: yerden yükseklik). Geçersiz derinlik NaN."""
    H, W = derinlik.shape
    fx, fy, cx, cy = K
    u = np.arange(W, dtype=np.float32)[None, :]
    v = np.arange(H, dtype=np.float32)[:, None]
    z = derinlik.astype(np.float32)
    z = np.where(np.isfinite(z) & (z > 0.25) & (z < 10.0), z, np.nan)
    x = (u - cx) / fx * z                     # sağa
    y = (v - cy) / fy * z                     # aşağı
    p = math.radians(egim_derece)
    y_duz = y * math.cos(p) + z * math.sin(p)
    z_duz = -y * math.sin(p) + z * math.cos(p)
    return z_duz, -x, yukseklik - y_duz


def duz_zemin_derinligi(H, W, K, yukseklik=KAMERA_YUKSEKLIK, egim_derece=KAMERA_EGIM):
    """Derinlik yoksa (fotoğrafla deneme): ufkun altındaki her piksel düz zemine çarpıyor varsayılır"""
    fx, fy, cx, cy = K
    v = np.arange(H, dtype=np.float32)[:, None]
    aci = np.arctan((v - cy) / fy) + math.radians(egim_derece)        # yatayın altına açı
    with np.errstate(divide='ignore', invalid='ignore'):
        mesafe = np.where(aci > 0.01, yukseklik / np.sin(aci), np.nan)   # ışın boyu
        z = mesafe * np.cos(np.arctan((v - cy) / fy))
    return np.repeat(z, W, axis=1)


def kaldirim_geometri(maske, ileri, sol, yukari, gecerli_zemin=True, kenar=None, pay=None):
    """maske: (H, W) bool yürünebilir piksel. ileri/sol/yukari: piksel_robot çıktısı.
    kenar: 'orta' alanın ortası, 'sag' / 'sol' o kenardan 'pay' m içerisi (varsayılan: KENAR, KENAR_PAY).
    Döner: {'kayma', 'aci', 'genislik', 'guven', 'onu', 'dilimler': [(ileri, sag_kenar, sol_kenar)]}
    kayma: robotun gitmesi gereken çizgi robotun kaç m solunda (1.5 m ileride), aci: o çizginin yönü"""
    kenar = KENAR if kenar is None else kenar
    pay = KENAR_PAY if pay is None else pay
    m = maske & np.isfinite(ileri)
    if gecerli_zemin:
        m &= np.abs(yukari) < ZEMIN_EN_COK + 0.15
    f, l = ileri[m], sol[m]
    W = maske.shape[1]
    sutun = np.broadcast_to(np.arange(W)[None, :], maske.shape)[m]
    ham = []
    for d in DILIMLER:
        s = (f >= d - 0.25) & (f < d + 0.25)
        if s.sum() < DILIM_EN_AZ:
            continue
        ls, us = l[s], sutun[s]
        sag, solk = float(np.percentile(ls, 1)), float(np.percentile(ls, 99))
        # kaldırım görüntünün sağ / sol kenarına dayanıyorsa o taraftaki gerçek kenar görünmüyor: bilinmiyor
        sag_kesik = bool((us >= W - 3).sum() >= 2)
        sol_kesik = bool((us <= 2).sum() >= 2)
        ham.append((float(d), None if sag_kesik else sag, None if sol_kesik else solk, int(s.sum()), sag, solk))
    tam = [x[2] - x[1] for x in ham if x[1] is not None and x[2] is not None and 0.5 <= x[2] - x[1] <= 10.0]
    tipik = float(np.median(tam)) if tam else 2.0
    dilimler = []
    for d, sag, solk, n, sag0, sol0 in ham:
        if sag is not None and solk is not None:
            if 0.5 <= solk - sag <= 10.0:
                dilimler.append((d, sag, solk, n))
        elif sag is not None and sol0 - sag >= min(tipik, 1.0):          # sadece sağ kenar görünüyor
            dilimler.append((d, sag, sag + tipik, n // 2))
        elif solk is not None and solk - sag0 >= min(tipik, 1.0):         # sadece sol kenar görünüyor
            dilimler.append((d, solk - tipik, solk, n // 2))
    sonuc = {'kayma': None, 'aci': None, 'genislik': None, 'guven': 0.0,
             'dilimler': [(round(d, 2), round(a, 2), round(b, 2)) for d, a, b, _ in dilimler]}
    # robotun hemen önündeki (0.8 ile 2 m) koridorun ne kadarı kaldırım
    kor = np.isfinite(ileri) & (ileri > 0.8) & (ileri < 2.0) & (np.abs(sol) < ROBOT_YARI_GEN) & (np.abs(yukari) < 0.25)
    sonuc['onu'] = round(float((maske & kor).sum() / max(1, kor.sum())), 2) if kor.sum() > 10 else None
    if kenar in ('sag', 'sol'):
        # kenar takibi: sadece o kenarın gerçekten göründüğü dilimler (görüntü kenarına dayanmayan)
        hedef = []
        for d, sag, solk, n, _, _ in ham:
            if kenar == 'sag' and sag is not None:
                hedef.append((d, sag + pay, n, (solk - sag) if solk is not None else tipik))
            elif kenar == 'sol' and solk is not None:
                hedef.append((d, solk - pay, n, (solk - sag) if sag is not None else tipik))
        if len(hedef) < 2:
            return sonuc
        D = np.array([x[0] for x in hedef])
        C = np.array([x[1] for x in hedef])
        G = np.array([x[3] for x in hedef])
        w = np.sqrt(np.array([x[2] for x in hedef], dtype=float)) / D
        dilimler = hedef
    else:
        if len(dilimler) < 2:
            return sonuc
        D = np.array([x[0] for x in dilimler])
        C = np.array([(x[1] + x[2]) / 2 for x in dilimler])
        G = np.array([x[2] - x[1] for x in dilimler])
        w = np.sqrt(np.array([x[3] for x in dilimler], dtype=float)) / D        # yakın dilim daha güvenilir
    A = np.vstack([np.ones_like(D), D]).T * w[:, None]
    a, b = np.linalg.lstsq(A, C * w, rcond=None)[0]
    artik = float(np.sqrt(np.average((C - (a + b * D)) ** 2, weights=w)))
    sonuc['kayma'] = round(float(a + b * KAYMA_MESAFE), 3)
    sonuc['aci'] = round(float(math.atan(b)), 3)
    sonuc['genislik'] = round(float(np.average(G, weights=w)), 2)
    kapsam = len(dilimler) / len(DILIMLER)
    duzgun = max(0.0, 1.0 - artik / 0.5)                  # kenarlar tutarlı mı (ortalar doğruya oturuyor mu)
    sonuc['guven'] = round(float(min(1.0, 0.3 + kapsam) * duzgun), 2)
    return sonuc


def engel_bul(ileri, sol, yukari):
    """Döner: engel_m (önündeki koridorda en yakın engel, yoksa None), sol_bos_m, sag_bos_m"""
    gec = np.isfinite(ileri) & (yukari > ENGEL_YUKSEK[0]) & (yukari < ENGEL_YUKSEK[1]) & (ileri > 0.15)

    def en_yakin(s):
        f = np.sort(ileri[gec & s])
        if len(f) < 25:
            return None
        return round(float(f[min(len(f) - 1, 20)]), 2)       # en yakın 20 noktayı gürültü say
    yari = ROBOT_YARI_GEN + KORIDOR_PAY
    return (en_yakin(np.abs(sol) < yari),
            en_yakin((sol >= yari) & (sol < yari + 1.0)),
            en_yakin((sol <= -yari) & (sol > -yari - 1.0)))


# ---------------- model ----------------
class Bolutleyici:
    def __init__(self, model_adi=MODEL):
        import torch
        from transformers import SegformerForSemanticSegmentation
        self.torch = torch
        self.cihaz = "cuda" if torch.cuda.is_available() else "cpu"
        self.model = SegformerForSemanticSegmentation.from_pretrained(model_adi).to(self.cihaz).eval()
        if self.cihaz == "cuda":
            self.model = self.model.half()
        self.etiket = {int(k): v for k, v in self.model.config.id2label.items()}
        self.no = {v: k for k, v in self.etiket.items()}
        eksik = [s for s in YURUNEBILIR if s not in self.no]
        if eksik:
            raise ValueError(f"Modelde bu sınıflar yok: {eksik} (sınıflar: {list(self.no)})")
        self.yuru = [self.no[s] for s in YURUNEBILIR]
        self.ort = torch.tensor([0.485, 0.456, 0.406], device=self.cihaz).view(1, 3, 1, 1)
        self.sap = torch.tensor([0.229, 0.224, 0.225], device=self.cihaz).view(1, 3, 1, 1)

    def __call__(self, bgr):
        """bgr (H, W, 3) uint8 -> sınıf haritası (GEO_YUK, GEO_GEN) int"""
        torch = self.torch
        k = cv2.resize(bgr, (GIRIS_GEN, GIRIS_YUK), interpolation=cv2.INTER_AREA)
        x = torch.from_numpy(k[:, :, ::-1].copy()).to(self.cihaz).permute(2, 0, 1)[None].float() / 255.0
        x = (x - self.ort) / self.sap
        if self.cihaz == "cuda":
            x = x.half()
        with torch.no_grad():
            lo = self.model(pixel_values=x).logits
            lo = torch.nn.functional.interpolate(lo.float(), size=(GEO_YUK, GEO_GEN), mode="bilinear", align_corners=False)
            return lo.argmax(1)[0].to("cpu").numpy().astype(np.int16)


def boya(bgr, siniflar, etiket, sonuc, K, yukseklik=KAMERA_YUKSEKLIK, genislik=640):
    """Panel için: sınıfları renklendir, kaldırım ortasını ve engeli yaz"""
    H0, W0 = bgr.shape[:2]
    gy = int(round(genislik * H0 / W0))
    resim = cv2.resize(bgr, (genislik, gy), interpolation=cv2.INTER_AREA)
    renk = np.zeros((GEO_YUK, GEO_GEN, 3), np.uint8)
    for no, ad in etiket.items():
        if ad in RENK:
            renk[siniflar == no] = RENK[ad]
    renk = cv2.resize(renk, (genislik, gy), interpolation=cv2.INTER_NEAREST)
    boyali = renk.any(axis=2)
    karisik = cv2.addWeighted(resim, 0.55, renk, 0.45, 0)
    resim[boyali] = karisik[boyali]
    # kaldırım ortası (sarı) ve kenarları: düz zemin varsayımıyla görüntüye geri izdüşüm
    fx, fy, cx, cy = K
    sx, sy = genislik / GEO_GEN, gy / GEO_YUK

    def nokta(ileri, sol):
        return (int((cx - sol * fx / ileri) * sx), int((cy + yukseklik * fy / ileri) * sy))
    dil = sonuc.get('dilimler') or []
    for d, sag, solk in dil:
        cv2.circle(resim, nokta(d, sag), 3, (255, 255, 255), -1)
        cv2.circle(resim, nokta(d, solk), 3, (255, 255, 255), -1)
    if sonuc.get('kayma') is not None:
        a = sonuc['kayma'] - math.tan(sonuc['aci']) * KAYMA_MESAFE
        b = math.tan(sonuc['aci'])
        pts = [nokta(d, a + b * d) for d in np.arange(1.0, 5.01, 0.25)]
        cv2.polylines(resim, [np.array(pts, np.int32)], False, (0, 230, 255), 3)
    yazi = (f"{'yol kenari' if KENAR in ('sag', 'sol') else 'kaldirim'}: {'yok' if sonuc.get('kayma') is None else '%+.2f m  %+.0f derece' % (sonuc['kayma'], math.degrees(sonuc['aci']))}"
            f"  guven {sonuc.get('guven', 0):.1f}")
    e = sonuc.get('engel_m')
    cv2.rectangle(resim, (0, 0), (genislik, 22), (0, 0, 0), -1)
    cv2.putText(resim, yazi, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1, cv2.LINE_AA)
    if e is not None and e < 2.5:
        cv2.putText(resim, f"ENGEL {e:.1f} m", (genislik - 150, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (60, 60, 255) if e < 1.0 else (0, 180, 255), 2, cv2.LINE_AA)
    return resim


def coz(siniflar, yuru, derinlik, K):
    """sınıf haritası + derinlik (GEO çözünürlükte) -> sonuç sözlüğü"""
    ileri, sol, yukari = piksel_robot(derinlik, K)
    maske = np.isin(siniflar, yuru)
    s = kaldirim_geometri(maske, ileri, sol, yukari)
    s['engel_m'], s['sol_bos_m'], s['sag_bos_m'] = engel_bul(ileri, sol, yukari)
    alt = maske[GEO_YUK // 2:]
    s['oran'] = round(float(alt.mean()), 2)          # görüntünün alt yarısının ne kadarı kaldırım
    return s


# ---------------- ROS düğümü ----------------
def ros_calistir():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, CameraInfo
    from std_msgs.msg import String

    print("Model yükleniyor:", MODEL, flush=True)
    bol = Bolutleyici()
    print(f"Model hazır ({bol.cihaz}). Yürünebilir: {YURUNEBILIR}", flush=True)
    _panel_log(f"Kaldırım modeli hazır ({'ekran kartı' if bol.cihaz == 'cuda' else 'işlemci, yavaş'})", "basari")
    rclpy.init()
    node = rclpy.create_node('altay_kaldirim')
    yayin = node.create_publisher(String, '/altay/kaldirim', 10)
    son = {'rgb': None, 'der': None, 'K': None, 'der_t': 0.0}
    kilit = threading.Lock()

    def rgb_geldi(m):
        kanal = 4 if m.encoding in ('bgra8', 'rgba8') else 3
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step // 1)[:, :m.width * kanal].reshape(m.height, m.width, kanal)
        if m.encoding.startswith('rgb'):
            a = a[:, :, [2, 1, 0]]
        with kilit:
            son['rgb'] = np.ascontiguousarray(a[:, :, :3])

    def der_geldi(m):
        if m.encoding != '32FC1':
            return
        a = np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[:, :m.width]
        with kilit:
            son['der'], son['der_t'] = a.copy(), time.time()

    def bilgi_geldi(m):
        son['K'] = (m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height)

    # ZED sürücüsünün yeni sürümü (rtabmap_calistir.sh ile aynı) ve eski sürümünün konu adları; hangisi yayınlıyorsa
    for konu in ('/zed/zed_node/rgb/color/rect/image', '/zed/zed_node/rgb/image_rect_color'):
        node.create_subscription(Image, konu, rgb_geldi, qos_profile_sensor_data)
    for konu in ('/zed/zed_node/rgb/color/rect/camera_info', '/zed/zed_node/rgb/camera_info', '/zed/zed_node/depth/camera_info'):
        node.create_subscription(CameraInfo, konu, bilgi_geldi, qos_profile_sensor_data)
    node.create_subscription(Image, '/zed/zed_node/depth/depth_registered', der_geldi, qos_profile_sensor_data)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    gonderici = _PanelGonderici()
    son_uyari = 0.0
    try:
        while rclpy.ok():
            bas = time.time()
            with kilit:
                rgb, der, K0 = son['rgb'], son['der'], son['K']
                son['rgb'] = None
            if rgb is None or K0 is None:
                time.sleep(0.05)
                if time.time() - son_uyari > 10:
                    son_uyari = time.time(); print("ZED görüntüsü bekleniyor...", flush=True)
                continue
            fx, fy, cx, cy, w0, h0 = K0
            K = (fx * GEO_GEN / w0, fy * GEO_YUK / h0, cx * GEO_GEN / w0, cy * GEO_YUK / h0)
            siniflar = bol(rgb)
            if der is not None and time.time() - son['der_t'] < 0.5:
                d = cv2.resize(der, (GEO_GEN, GEO_YUK), interpolation=cv2.INTER_NEAREST)
                derinlik_var = True
            else:
                d = duz_zemin_derinligi(GEO_YUK, GEO_GEN, K); derinlik_var = False
            s = coz(siniflar, bol.yuru, d, K)
            s['t'] = time.time(); s['derinlik'] = derinlik_var
            s['ms'] = int((time.time() - bas) * 1000)
            yayin.publish(String(data=json.dumps(s)))
            gonderici.ver(boya(rgb, siniflar, bol.etiket, s, K))
            time.sleep(max(0.0, 1.0 / YAYIN_HZ - (time.time() - bas)))
    except KeyboardInterrupt:
        pass


def _panel_log(m, s="bilgi"):
    try:
        req = urllib.request.Request(PANEL + "/api/log", data=json.dumps({"m": m, "s": s}).encode(),
                                     headers={"Content-Type": "application/json"})
        urllib.request.urlopen(req, timeout=0.5).read()
    except Exception:
        pass


class _PanelGonderici:
    """Boyanmış kareyi panele yollar (beklemeden, en son kare)"""
    def __init__(self):
        self.kare = None
        self.kosul = threading.Condition()
        threading.Thread(target=self._dongu, daemon=True).start()

    def ver(self, resim):
        ok, j = cv2.imencode('.jpg', resim, [cv2.IMWRITE_JPEG_QUALITY, 65])
        if ok:
            with self.kosul:
                self.kare = j.tobytes(); self.kosul.notify()

    def _dongu(self):
        while True:
            with self.kosul:
                while self.kare is None:
                    self.kosul.wait()
                k, self.kare = self.kare, None
            try:
                req = urllib.request.Request(PANEL + "/api/kare", data=k, headers={"Content-Type": "image/jpeg"})
                urllib.request.urlopen(req, timeout=0.5).read()
            except Exception:
                time.sleep(0.5)


# ---------------- fotoğrafla deneme ----------------
def resim_dene(yol, yatay_aci=100.0):
    bgr = cv2.imread(yol)
    if bgr is None:
        print("Resim açılamadı:", yol); return
    bol = Bolutleyici()
    t = time.time()
    siniflar = bol(bgr)
    print(f"Bölütleme: {(time.time() - t) * 1000:.0f} ms ({bol.cihaz})")
    fx = (GEO_GEN / 2) / math.tan(math.radians(yatay_aci / 2))
    K = (fx, fx, GEO_GEN / 2, GEO_YUK / 2)
    s = coz(siniflar, bol.yuru, duz_zemin_derinligi(GEO_YUK, GEO_GEN, K), K)
    say = np.bincount(siniflar.ravel(), minlength=len(bol.etiket)) / siniflar.size
    print("Sınıflar:", ", ".join(f"{bol.etiket[i]} %{100 * v:.0f}" for i, v in sorted(enumerate(say), key=lambda x: -x[1]) if v > 0.01))
    print("Sonuç:", {k: v for k, v in s.items() if k != 'dilimler'})
    cikti = os.path.splitext(yol)[0] + "_sonuc.jpg"
    cv2.imwrite(cikti, boya(bgr, siniflar, bol.etiket, s, K, genislik=960))
    print("Yazıldı:", cikti)


if __name__ == "__main__":
    if "--indir" in sys.argv:
        from transformers import SegformerForSemanticSegmentation
        SegformerForSemanticSegmentation.from_pretrained(MODEL)
        print("Model indirildi:", MODEL)
    elif "--resim" in sys.argv:
        resim_dene(sys.argv[sys.argv.index("--resim") + 1])
    else:
        ros_calistir()
