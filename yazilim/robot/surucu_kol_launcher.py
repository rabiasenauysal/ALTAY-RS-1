import json
import os
import sys
import time
import subprocess
import urllib.request
from collections import deque
import numpy as np
import sounddevice as sd
import pygame

# --- AYARLAR ---
UCGEN_TUSU = 3
BURASI = os.path.dirname(os.path.abspath(__file__))
SURUCU = os.path.join(BURASI, "surucu_kol.py")
PANEL = "http://localhost:8000"


def panel_log(mesaj, seviye="bilgi"):
    """Launcher'ın mesajlarını web panelin terminaline de yazar (panel kapalıysa sessizce geçer)"""
    try:
        req = urllib.request.Request(PANEL + "/api/log", data=json.dumps({"m": "[başlatıcı] " + mesaj, "s": seviye}).encode("utf-8"),
                                     headers={"Content-Type": "application/json"})
        urllib.request.urlopen(req, timeout=0.5).read()
    except Exception:
        pass


def ses_uret(frekans, sure_sn, sample_rate=44100, genlik=0.3):
    t = np.linspace(0, sure_sn, int(sample_rate * sure_sn), False)
    dalga = genlik * np.sin(2 * np.pi * frekans * t)
    return np.column_stack((dalga, dalga)).astype(np.float32)


def cal(tonlar, bosluk, device_index=None):
    sr = 44100
    sessizlik = np.zeros((int(sr * bosluk), 2), dtype=np.float32)
    parcalar = []
    for f, sure in tonlar:
        parcalar += [ses_uret(f, sure, sr), sessizlik]
    try:
        sd.play(np.vstack(parcalar), samplerate=sr, device=device_index)
        sd.wait()
    except Exception as e:          # ses kartı yoksa launcher çökmesin
        print(f"(ses çalınamadı: {e})")


def cal_basari_sesi():
    cal([(523.25, 0.15), (659.25, 0.25)], 0.05)      # C5 -> E5


def cal_hata_sesi():
    cal([(220.0, 0.2), (180.0, 0.3)], 0.08)


def cal_bitis_sesi():
    cal([(659.25, 0.12), (440.0, 0.2)], 0.04)        # E5 -> A4: sürücü kapandı


def surucuyu_calistir():
    """surucu_kol.py'yi başlatır, çıktısını terminale AYNEN aktarır.

    Eskiden çıktı satır satır okunuyordu. surucu_kol.py durum satırını '\\r' ile aynı satıra yazdığı için
    satır sonu hiç gelmiyor ve sürüş boyunca terminalde hiçbir şey görünmüyordu.
    Artık bağlantı kurulduktan sonra çıktı geldiği gibi (parça parça) aktarılıyor.
    """
    process = subprocess.Popen(
        [sys.executable, "-u", SURUCU],
        cwd=BURASI,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        env=dict(os.environ, PYTHONUNBUFFERED="1"),
    )
    cikis = sys.stdout.buffer
    son_satirlar = deque(maxlen=15)
    panel_log("Sürücü başlatılıyor, robotun Bluetooth'una bağlanılıyor...")

    # 1) Bağlantı sonucunu bekle (bu kısımda satırlar '\n' ile bitiyor)
    baglanti_basarili = False
    while True:
        satir = process.stdout.readline()
        if not satir and process.poll() is not None:
            break
        if satir:
            cikis.write(satir); cikis.flush()
            metin = satir.decode("utf-8", errors="ignore")
            son_satirlar.append(metin.rstrip())
            if "BAĞLANTI BAŞARILI" in metin:
                baglanti_basarili = True
                break
            if "Bağlantı Hatası" in metin or "Errno" in metin:
                panel_log(metin.strip() + "  (robotun gücü açık mı, HC-06'nın ışığı yanıp sönüyor mu?)", "hata")
                break
            if "Traceback" in metin or "Error" in metin:
                panel_log("sürücü: " + metin.strip(), "hata")

    if baglanti_basarili:
        print("\n[BAŞARILI] Bluetooth bağlantısı sağlandı! Onay sesi çalınıyor...\n", flush=True)
        cal_basari_sesi()
    else:
        print("\n[HATA] Bluetooth bağlantısı kurulamadı! Hata sesi çalınıyor...\n", flush=True)
        cal_hata_sesi()

    # 2) Kalan çıktıyı geldiği gibi aktar ('\r' ile güncellenen durum satırı dahil)
    artik = ""
    try:
        while True:
            parca = process.stdout.read1(512)
            if not parca:
                break
            cikis.write(parca); cikis.flush()
            artik += parca.decode("utf-8", errors="ignore").replace("\r", "\n")
            *tam, artik = artik.split("\n")
            for t in tam:
                t = t.strip()
                if t and not t.startswith("["):              # durum satırlarını değil, gerçek mesajları sakla
                    son_satirlar.append(t)
                    if "Traceback" in t or "Error" in t or "Exception" in t:
                        panel_log("sürücü: " + t, "hata")
    except KeyboardInterrupt:
        pass
    process.wait()
    if process.returncode not in (0, None) and process.returncode > 0:
        panel_log(f"Sürücü hatayla kapandı (çıkış kodu {process.returncode}). Son satırlar:", "hata")
        for t in list(son_satirlar)[-10:]:
            panel_log("   " + t, "hata")
    else:
        panel_log("Sürücü kapandı. Tekrar başlatmak için ÜÇGEN", "uyari")
    if baglanti_basarili:
        cal_bitis_sesi()
    return process.returncode


def kol_bagla():
    pygame.joystick.init()
    if pygame.joystick.get_count() == 0:
        return None
    j = pygame.joystick.Joystick(0)
    j.init()
    return j


def main():
    pygame.init()
    joystick = kol_bagla()
    if joystick is None:
        print("\n[!] Oyun kolu bulunamadı, bağlanması bekleniyor (PS tuşuna bas)...", flush=True)
        time.sleep(3); panel_log("Oyun kolu bulunamadı: kolun PS tuşuna bas, laptopa Bluetooth ile bağlanmasını bekle", "uyari")
    while joystick is None:                 # kapak kapalıyken çalıştığı için çıkmaz, kolu bekler
        pygame.joystick.quit()
        time.sleep(1)
        joystick = kol_bagla()

    print(f"\nBağlanan Oyun Kolu: {joystick.get_name()}")
    panel_log(f"Oyun kolu bağlı ({joystick.get_name()}). Sürücüyü başlatmak için ÜÇGEN", "basari")
    print("--------------------------------------------------")
    print(f"ÜÇGEN (Tuş {UCGEN_TUSU}) -> surucu_kol.py Başlat (elle sürüş + harita + otonom)")
    print("Sürücü açıkken: ÜÇGEN keşif, KARE serbest dolaş, DAİRE otonomu durdur, OPTIONS kaydet")
    print("Sürücüden çıkmak için: SHARE 2 sn basılı ya da Ctrl+C (launcher açık kalır)")
    print("--------------------------------------------------\n")

    ucgen_onceki_durum = True       # açılışta basılıysa hemen başlatma

    try:
        while True:
            pygame.event.pump()
            ucgen_basili = bool(joystick.get_button(UCGEN_TUSU)) if UCGEN_TUSU < joystick.get_numbuttons() else False

            if ucgen_basili and not ucgen_onceki_durum:
                print("\n[!] Üçgen tuşuna basıldı! 'surucu_kol.py' çalıştırılıyor...", flush=True)
                panel_log("ÜÇGEN basıldı", "bilgi")
                pygame.joystick.quit()                  # kolu sürücü programa bırak
                try:
                    surucuyu_calistir()
                except KeyboardInterrupt:
                    pass
                print("\n\n[launcher] Sürücü kapandı. Tekrar başlatmak için ÜÇGEN'e bas. Launcher'dan çıkmak için Ctrl+C.\n", flush=True)
                time.sleep(0.5)

                joystick = None
                while joystick is None:                 # kol geri gelene kadar bekle
                    joystick = kol_bagla()
                    if joystick is None:
                        pygame.joystick.quit()
                        time.sleep(1)
                ucgen_basili = True                     # çıkıştan hemen sonra tekrar tetiklenmesin

            ucgen_onceki_durum = ucgen_basili
            time.sleep(0.05)

    except KeyboardInterrupt:
        print("\nÇıkış yapılıyor...")
    finally:
        pygame.quit()


if __name__ == "__main__":
    main()
