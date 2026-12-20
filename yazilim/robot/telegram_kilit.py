# -*- coding: utf-8 -*-
"""ALTAY RS-1 Telegram ile uzaktan kilit açma (İş Paketi 5).

Robot bir teslimat yerine varınca alıcının Telegram'ına teslim sayfasının bağlantısı gider. Alıcı sayfada
"Paketimi teslim alıyorum, kilidi aç" düğmesine basınca kilit açılır (web_panel.py /teslim/<jeton>). Her bağlantı
tek kullanımlıktır: yeni teslimatta eskisi geçersiz olur, kullanılınca ya da 10 dakika geçince de geçersiz olur.
Kilit açılınca ve kapak açılıp kapanınca alıcıya mesaj gider. Alıcının telefonu laptopla aynı ağda olmalı
(aynı Wi-Fi ya da laptopun bağlı olduğu telefon hotspot'u).

KURULUM (bir kez, internet varken):
  1. Telegram'da @BotFather ile konuş: /newbot yaz, bota bir ad ver. Verdiği anahtarı (token) kopyala.
  2. Laptopta:   python3 telegram_kilit.py kur 123456789:ABC...      (anahtarı yapıştır)
  3. Program 3 dakika bekler: alıcı olacak telefon(lar)dan bota /start yaz. Her /start yazan alıcı olarak kaydedilir.
     Ayarlar: ~/.altay_telegram.json
  Deneme:      python3 telegram_kilit.py dene      (alıcılara deneme mesajı, düğmesiz)

ÇALIŞMA: altay_baslat.sh bunu kendisi açar. Ne zaman mesaj gider:
  * dış mekanda robot hedef yere varınca (VARDI),
  * garson turunda robot bir durakta beklemeye başlayınca,
  * panelde "Telegram bağlantısı gönder" düğmesine basılınca (iç mekan teslimatı ya da elle).
Telegram'da /durum yazınca robotun durumu gelir. Laptop internete bağlı olmalı (telefon hotspot'u yeterli).
"""
import json
import os
import sys
import time
import urllib.parse
import urllib.request

AYAR = os.path.expanduser("~/.altay_telegram.json")
PANEL = "http://localhost:8000"
GECERLILIK_SN = 600          # bağlantı 10 dk geçerli
DURUM_ARALIK = 1.0


# ---------------- ayar ----------------
def ayar_oku():
    try:
        with open(AYAR, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def ayar_yaz(a):
    gecici = AYAR + ".tmp"
    with open(gecici, "w", encoding="utf-8") as f:
        json.dump(a, f, ensure_ascii=False, indent=1)
    os.chmod(gecici, 0o600)                     # anahtar başkası tarafından okunmasın
    os.replace(gecici, AYAR)


# ---------------- Telegram ve panel ----------------
class Telegram:
    def __init__(self, token):
        self.url = f"https://api.telegram.org/bot{token}/"

    def cagir(self, yontem, zaman=10, **veri):
        govde = json.dumps(veri).encode("utf-8")
        req = urllib.request.Request(self.url + yontem, data=govde, headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=zaman + 5) as r:
            c = json.loads(r.read().decode("utf-8"))
        if not c.get("ok"):
            raise RuntimeError(c.get("description", "Telegram hatası"))
        return c["result"]


def panel(yol, veri=None, zaman=2.0):
    if veri is None:
        with urllib.request.urlopen(PANEL + yol, timeout=zaman) as r:
            return json.loads(r.read().decode("utf-8"))
    req = urllib.request.Request(PANEL + yol, data=json.dumps(veri).encode("utf-8"),
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=zaman) as r:
        return json.loads(r.read().decode("utf-8"))


def panel_log(m, s="bilgi"):
    try:
        panel("/api/log", {"m": "Telegram: " + m, "s": s})
    except Exception:
        pass


# ---------------- adres ----------------
def adres():
    """Teslim sayfasının adresi. Alıcının telefonu laptopla aynı ağda (Wi-Fi ya da telefon hotspot'u) olmalı.
    Başka bir adres (örneğin tünel) için:  ALTAY_GENEL_ADRES=https://... """
    elle = os.environ.get("ALTAY_GENEL_ADRES")
    if elle:
        return elle.rstrip("/")
    import subprocess
    try:
        ipler = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=3).stdout.split()
    except Exception:
        ipler = []
    ipler = [ip for ip in ipler if ":" not in ip and not ip.startswith(("172.17.", "127."))]
    return f"http://{ipler[0] if ipler else 'localhost'}:8000"


# ---------------- servis ----------------
class Servis:
    """Panelin son teslimatını izler: yeni teslimatta alıcıya teslim sayfasının bağlantısını yollar,
    kilit açılınca ve teslimat bitince haber verir. Kilidi teslim sayfası açar (web_panel.py, jeton denetimi orada)."""

    def __init__(self, tg, ayar, panel_fn=panel, log_fn=panel_log, adres_fn=adres):
        self.tg, self.ayar, self.panel, self.log, self.adres = tg, ayar, panel_fn, log_fn, adres_fn
        self.offset = None
        self.son_no = None
        self.son_durum = None
        self.mesajlar = []            # [(chat, mesaj_id)] son teslimatın mesajları
        self.robot = {}

    @property
    def alicilar(self):
        return [int(x) for x in self.ayar.get("alicilar", [])]

    def gonder(self, t):
        if not self.alicilar:
            self.log("alıcı kayıtlı değil (python3 telegram_kilit.py kur ...)", "uyari"); return
        bag = f"{self.adres()}/teslim/{t['jeton']}"
        metin = (f"🤖 ALTAY RS-1 '{t['yer']}' yerine geldi.\n"
                 f"Paketini almak için teslim sayfasını aç ve \"Paketimi teslim alıyorum\" düğmesine bas:\n{bag}\n"
                 f"Bağlantı 10 dakika geçerli ve tek kullanımlık.")
        dugme = {"inline_keyboard": [[{"text": "📦 Teslim alma sayfasını aç", "url": bag}]]}
        self.mesajlar = []
        for chat in self.alicilar:
            try:
                try:
                    m = self.tg.cagir("sendMessage", chat_id=chat, text=metin, reply_markup=dugme)
                except Exception:          # bazı adresleri Telegram düğmede kabul etmiyor: düz metinle yolla
                    m = self.tg.cagir("sendMessage", chat_id=chat, text=metin)
                self.mesajlar.append((chat, m["message_id"]))
            except Exception as e:
                self.log(f"mesaj gönderilemedi ({e})", "hata")
        if self.mesajlar:
            self.log(f"'{t['yer']}' teslim bağlantısı {len(self.mesajlar)} alıcıya gönderildi", "basari")

    def duyur(self, metin):
        for chat in self.alicilar:
            try:
                self.tg.cagir("sendMessage", chat_id=chat, text=metin)
            except Exception:
                pass

    def teslimat_izle(self, t):
        no, durum = t.get("no"), t.get("durum")
        if self.son_no is None:                       # açılışta eski teslimatı yeniden yollama
            self.son_no, self.son_durum = no, durum
            return
        if no != self.son_no and t.get("jeton"):
            self.son_no, self.son_durum = no, durum
            self.gonder(t)
            return
        if durum != self.son_durum:
            if durum == "acildi":
                self.duyur(f"🔓 '{t['yer']}' kilidi açıldı ({time.strftime('%H:%M')}). Paketini alıp kapağı kapat.")
            elif durum == "tamamlandi":
                self.duyur(f"✅ '{t['yer']}' teslimatı tamamlandı, kapak kapandı. Afiyet olsun!")
            self.son_durum = durum

    def mesaj(self, m):
        chat = m["chat"]["id"]
        metin = (m.get("text") or "").strip().lower()
        if metin.startswith("/durum"):
            d = self.robot
            dis = d.get("dis") or {}
            satir = [f"Mod: {d.get('mod', '-')}", f"Hareket: {d.get('durum', '-')}", f"Kapak: {d.get('kapak', '-')}"]
            if dis.get("hedef"):
                satir.append(f"Dış mekan: {dis.get('asama')} → {dis['hedef']}, kalan {dis.get('kalan_m')} m")
            if dis.get("konum"):
                satir.append(f"Konum: https://maps.google.com/?q={dis['konum'][0]},{dis['konum'][1]}")
            self.tg.cagir("sendMessage", chat_id=chat, text="\n".join(satir))
        elif metin.startswith("/start"):
            kayitli = chat in self.alicilar
            self.tg.cagir("sendMessage", chat_id=chat, text="ALTAY RS-1: " + (
                "alıcı olarak kayıtlısın, robot gelince teslim bağlantısı buraya gelecek." if kayitli else
                "kayıtlı alıcı değilsin. Robotun laptopunda: python3 telegram_kilit.py kur <anahtar> çalıştırıp tekrar /start yaz."))

    def calistir(self):
        self.log(f"hazır, {len(self.alicilar)} alıcı kayıtlı, teslim sayfası {self.adres()}/teslim/...", "basari")
        son_t = 0.0
        while True:
            if time.time() - son_t >= DURUM_ARALIK:
                son_t = time.time()
                try:
                    self.teslimat_izle(self.panel("/api/teslimat_son"))
                    self.robot = self.panel("/api/durum")
                except Exception:
                    pass
            try:
                guncel = self.tg.cagir("getUpdates", zaman=1, timeout=1, offset=self.offset, allowed_updates=["message", "callback_query"])
            except Exception as e:
                print("Telegram'a ulaşılamadı:", e, flush=True)
                time.sleep(5); continue
            for u in guncel:
                self.offset = u["update_id"] + 1
                try:
                    if "callback_query" in u:           # eski sürümün düğmeleri
                        self.tg.cagir("answerCallbackQuery", callback_query_id=u["callback_query"]["id"],
                                      text="Bu düğme artık kullanılmıyor, yeni mesajdaki teslim sayfasını aç")
                    elif "message" in u:
                        self.mesaj(u["message"])
                except Exception as e:
                    print("Güncelleme işlenemedi:", e, flush=True)


def kur(token):
    tg = Telegram(token)
    ben = tg.cagir("getMe")
    a = ayar_oku()
    a["token"] = token
    a.setdefault("alicilar", [])
    ayar_yaz(a)
    print(f"Bot: @{ben['username']}. Şimdi alıcı telefon(lar)dan bu bota /start yaz (3 dk bekleniyor, Ctrl+C ile bitir)...")
    offset, bas = None, time.time()
    try:
        while time.time() - bas < 180:
            for u in tg.cagir("getUpdates", zaman=20, timeout=20, offset=offset):
                offset = u["update_id"] + 1
                m = u.get("message") or {}
                if (m.get("text") or "").startswith("/start"):
                    chat, ad = m["chat"]["id"], m["chat"].get("first_name", "")
                    if chat not in a["alicilar"]:
                        a["alicilar"].append(chat); ayar_yaz(a)
                    tg.cagir("sendMessage", chat_id=chat, text="ALTAY RS-1: alıcı olarak kaydedildin. Robot gelince kilit bağlantısı buraya gelecek.")
                    print(f"  alıcı kaydedildi: {ad} ({chat})")
    except KeyboardInterrupt:
        pass
    # başka program bu güncellemeleri tekrar işlemesin
    if offset:
        tg.cagir("getUpdates", offset=offset, timeout=0)
    print(f"Bitti. {len(a['alicilar'])} alıcı kayıtlı: {AYAR}")


if __name__ == "__main__":
    if len(sys.argv) >= 3 and sys.argv[1] == "kur":
        kur(sys.argv[2].strip())
    elif len(sys.argv) >= 2 and sys.argv[1] == "dene":
        a = ayar_oku()
        tg = Telegram(a["token"])
        for chat in a.get("alicilar", []):
            tg.cagir("sendMessage", chat_id=chat, text="ALTAY RS-1 deneme mesajı: Telegram bağlantısı çalışıyor.")
        print("Gönderildi:", a.get("alicilar"))
    else:
        while True:                      # ayar yoksa ya da internet yoksa bekleyip yeniden dene
            a = ayar_oku()
            if not a.get("token"):
                print("Telegram ayarı yok (python3 telegram_kilit.py kur <anahtar>), 60 sn sonra yeniden bakılacak", flush=True)
                time.sleep(60); continue
            try:
                Servis(Telegram(a["token"]), a).calistir()
            except Exception as e:
                print("Telegram servisi durdu:", e, flush=True)
                time.sleep(5)
