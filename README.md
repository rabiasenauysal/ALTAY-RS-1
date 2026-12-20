<h1 align="center">ALTAY RS-1</h1>

<p align="center">
  <b>Stereo kamera ile iç mekanda haritalama ve navigasyon, dış mekanda GPS ve yapay zeka destekli yol takibi yapan otonom servis ve teslimat robotu</b>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/Arduino-Nano-00979D?logo=arduino&logoColor=white" alt="Arduino">
  <img src="https://img.shields.io/badge/Kamera-ZED%202-555" alt="ZED 2">
  <img src="https://img.shields.io/badge/Lisans-MIT-green" alt="MIT">
</p>

<p align="center">
  <img src="docs/gorseller/robot.jpg" height="330" alt="ALTAY RS-1">
  &nbsp;
  <img src="docs/gorseller/robot_3b_katmanli.png" height="330" alt="Katmanlarına ayrılmış 3B model">
</p>

<p align="center">
  <b>Rabia Sena UYSAL</b> · Danışman: <b>Prof. Dr. Mehmet BAKIR</b><br>
  Yozgat Bozok Üniversitesi · Mühendislik Mimarlık Fakültesi · Bilgisayar Mühendisliği Bölümü<br>
  BMH481 Bitirme Projesi · 2026
</p>

<p align="center">
  <a href="docs/tez/ALTAY_RS1_Bitirme_Tezi.pdf"><b>📄 Bitirme tezi</b></a> ·
  <a href="docs/poster/ALTAY_RS1_Poster.pdf"><b>🖼 Poster</b></a> ·
  <a href="donanim/goruntuleyici/altay_goruntuleyici.html"><b>🧊 3B görüntüleyici</b></a>
</p>

---

## İçindekiler

1. [Proje hakkında](#proje-hakkında)
2. [Neler yapabiliyor](#neler-yapabiliyor)
3. [Sistem nasıl çalışıyor](#sistem-nasıl-çalışıyor)
4. [Donanım](#donanım)
5. [Gövde ve 3B modeller](#gövde-ve-3b-modeller)
6. [Kurulum](#kurulum)
7. [Kullanım](#kullanım)
8. [Telefon paneli](#telefon-paneli)
9. [Sorun giderme](#sorun-giderme)
10. [Test sonuçları](#test-sonuçları)
11. [Depo yapısı](#depo-yapısı)
12. [Lisans ve teşekkür](#lisans-ve-teşekkür)

---

## Proje hakkında

ALTAY RS-1, aynı donanımla üç işi yapan dört tekerlekli bir mobil robottur:

| Görev | Ortam | Kısaca |
|---|---|---|
| 🍽 **Garson** | Restoran, yemekhane, sınıf | Seçilen masalara sırayla gider, her birinde bekler |
| 📦 **İç mekan teslimat** | Bina içi | Kayıtlı haritada seçilen yere gider, kilidi alıcı açar |
| 🛰 **Dış mekan teslimat** | Kampüs | GPS ve kamerayla uydu haritasında seçilen binaya yol kenarından gider |

Robotta **LiDAR yoktur.** Bütün algılama bir **ZED 2 stereo kamera** ve **üç ultrasonik sensörle** yapılır. Bütün yazılım, robotun içinde kapağı kapalı taşınan bir dizüstü bilgisayarda çalışır. Motorları bir Arduino Nano sürer, bilgisayarla Bluetooth üzerinden haberleşir. Robot telefondaki web panelinden izlenir ve yönetilir. Hedefe varınca alıcıya Telegram ile tek kullanımlık bir bağlantı gider; alıcı açılan sayfadaki düğmeye basınca kargo kilidi açılır.

---

## Neler yapabiliyor

### 🗺 İç mekanda kendi haritasını çıkarır

Robot **KEŞİF** modunda ortamı kendisi gezer ve RTAB-Map ile haritasını çıkarır. Harita kaydedilir; robot bir sonraki açılışta kendini bu haritada bulur.

<p align="center">
  <img src="docs/gorseller/haritalama.jpg" width="48%" alt="Keşif sırasında panel">
  <img src="docs/gorseller/harita_kesif.jpg" width="40%" alt="Keşifle çıkan harita">
</p>
<p align="center"><i>Sol: keşif sırasında telefondaki panel ve kayıtlı haritada konum bulma · Sağ: keşifle çıkarılan harita ve robotun izi</i></p>

### 🎯 Haritada istenen yere gider, garsonluk yapar

Haritaya dokunulan noktaya ya da isimli bir yere (Masa 3, Mutfak) Nav2 ile gider. Sanal duvarlar ve yasak alanlar çizilebilir. Garson modunda masalar yazılarak ya da sesle verilir ("14, 18, 16"), robot sırayla gidip her masada bekler.

<p align="center">
  <img src="docs/gorseller/sinif_harita.jpg" width="49%" alt="Sınıf haritası">
  <img src="docs/gorseller/sinif_kamera.jpg" width="49%" alt="Garson görevi kamera görüntüsü">
</p>
<p align="center"><i>Sol: sınıf haritası; sanal duvarlar kırmızı, masalar turuncu, robotun yolu mavi · Sağ: garson görevi sırasında robotun kamerası</i></p>

### 🛰 Dış mekanda GPS ve yapay zeka ile yol kenarını izler

GPS konumu, kameranın görsel odometrisiyle birleştirilir. SegFormer bölütleme modeli görüntüde yürünebilir alanı (yol ve kaldırım) bulur, stereo derinlik bu alanın kenarını metre cinsinden çıkarır. Robot bordüre çıkamadığı için kaldırımın yanından, kenarı 0,7 m mesafeden izleyerek gider. Yerler ve yollar uydu haritası üzerinde çizilir ya da robot sürülerek kaydedilir.

<p align="center">
  <img src="docs/gorseller/dis_saha.jpg" width="90%" alt="Dış mekan kartı">
</p>
<p align="center"><i>Kamera görüntüsünde bölütleme, kenar noktaları (beyaz) ve gidilecek çizgi (sarı); uydu haritasında robot, GPS konumu, rota ve iz</i></p>

<p align="center">
  <img src="docs/gorseller/gps_saha.jpg" width="60%" alt="Kampüste GPS denemesi">
</p>
<p align="center"><i>Kampüste saha denemesi: (a) GPS konumu var, yön henüz bulunmamış · (b) yaklaşık 10 m sonra yön bulunmuş, robot rotaya geçmiş</i></p>

### 🔐 Telegram ile teslim

Robot hedefe varınca ya da panelden **TELEGRAM BAĞLANTISI GÖNDER** düğmesine basılınca, kayıtlı alıcıya Telegram'dan bir bağlantı gelir. Bağlantı 10 dakika geçerlidir ve yalnızca bir kez kullanılabilir. Alıcı **"Paketimi teslim alıyorum, kilidi aç"** düğmesine basınca solenoid kilit açılır; kapak açılıp kapandığında teslimat tamamlanmış sayılır.

<p align="center">
  <img src="docs/gorseller/telegram_teslim.jpg" width="62%" alt="Telegram mesajı ve teslim sayfası">
  <img src="docs/gorseller/panel_kilit_log.jpg" width="33%" alt="Panel kilit düğmeleri ve olay kaydı">
</p>
<p align="center"><i>Sol: Telegram mesajı ve açılan teslim sayfası · Sağ: paneldeki kilit ve Telegram düğmeleri, olay kaydı</i></p>

<p align="center">
  <img src="docs/gorseller/teslim_sayfasi_durumlar.jpg" width="85%" alt="Teslim sayfası durumları">
</p>
<p align="center"><i>Teslim sayfasının durumları: bekliyor, kilit açıldı, teslim tamamlandı, geçersiz bağlantı</i></p>

### 🛡 Üç katmanlı güvenlik

| Katman | Nerede | Ne yapar |
|---|---|---|
| 1 | Nav2 | ZED derinliğinden engel haritası; engelin etrafından yol bulur |
| 2 | Bilgisayar | Ultrasonik sensörler Nav2'nin engel haritasına eklenir (camı, ince ayakları kamera göremeyebilir) |
| 3 | Arduino | Yazılımdan bağımsız: önde 25 cm'den yakın engel varsa ileri gitmez; 700 ms komut gelmezse durur |

Robot her an oyun kolundan (DAİRE) ya da paneldeki **ACİL DURDUR** düğmesinden durdurulabilir.

---

## Sistem nasıl çalışıyor

```mermaid
flowchart LR
    subgraph Algılayıcılar
        ZED[ZED 2 stereo kamera<br/>derinlik + görüntü + IMU]
        GPS[NEO-6M GPS<br/>CP2102 ile USB]
        SON[3 x HC-SR04<br/>ultrasonik]
    end
    subgraph Dizüstü bilgisayar
        RTAB[RTAB-Map<br/>harita ve konum]
        NAV[Nav2<br/>yol planlama]
        SEG[SegFormer B0<br/>yürünebilir alan]
        DIS[Dış mekan modülü<br/>GPS + odometri]
        KOP[surucu_kol.py<br/>köprü ve görevler]
        PAN[web_panel.py<br/>FastAPI panel]
        TG[telegram_kilit.py]
    end
    subgraph Robot
        ARD[Arduino Nano<br/>fren, zaman aşımı]
        MOT[2 x IBT-2<br/>4 DC motor]
        KIL[Röle + solenoid<br/>kapı sensörü]
    end
    TEL[📱 Telefon<br/>panel ve Telegram]

    ZED --> RTAB --> NAV --> KOP
    ZED --> SEG --> DIS --> KOP
    GPS --> DIS
    SON --> ARD
    KOP <-->|Bluetooth| ARD
    ARD --> MOT
    ARD --> KIL
    KOP <--> PAN <--> TEL
    PAN --> TG --> TEL
```

**İç mekan:** ZED 2 → RTAB-Map (harita ve konum) → Nav2 (yol) → hız komutu → Bluetooth → Arduino → motorlar.

**Dış mekan:** ZED 2 + GPS → konum ve yön birleştirme → SegFormer ile yol kenarı → rota üzerinde sürüş → Arduino → motorlar.

<p align="center">
  <img src="docs/gorseller/dis_akis.png" width="85%" alt="Dış mekan modülü veri akışı">
</p>
<p align="center"><i>Dış mekan modülünün bileşenleri ve veri akışı</i></p>

---

## Donanım

<p align="center">
  <img src="docs/gorseller/devre.jpg" width="48%" alt="Alt kat elektronik">
  <img src="docs/gorseller/altay_katmanli.png" width="48%" alt="Katmanlar">
</p>

| Bileşen | Adet | Görevi |
|---|---|---|
| Stereolabs ZED 2 | 1 | Derinlik, renkli görüntü, görsel ataletsel odometri |
| HC-SR04 ultrasonik sensör | 3 | Ön ve yan mesafe, ön fren |
| u-blox NEO-6M GPS + CP2102 USB dönüştürücü | 1 | Dış mekanda konum |
| Arduino Nano | 1 | Motor sürüşü, sensörler, kilit, telemetri |
| IBT-2 (BTS7960) motor sürücü | 2 | Sol ve sağ taraf motorları |
| 12 V 107 RPM redüktörlü DC motor | 4 | Kızaklı sürüş (sol ve sağ taraf paralel) |
| HC-06 Bluetooth modülü | 1 | Bilgisayar ile Arduino arası komut |
| 12 V solenoid kilit + 5 V röle + 1N4007 diyot | 1 | Kargo kilidi |
| Manyetik kapı sensörü | 1 | Kapak açık mı kapalı mı |
| 12 V 9 Ah kurşun asit akü | 1 | Güç |
| 12 V → 5 V USB çıkışlı buck çevirici | 1 | Arduino ve lojik besleme |
| Açma kapama anahtarı | 1 | Ana güç ve acil kesme |
| PS4 oyun kolu | 1 | Elle sürüş ve mod seçimi |
| Dizüstü bilgisayar (RTX 3050, Ubuntu 22.04) | 1 | Bütün yazılım |

### Bağlantı şeması

<p align="center">
  <img src="docs/gorseller/baglanti_semasi.png" width="95%" alt="Bağlantı şeması">
</p>

### Arduino Nano pin ataması

| Pin | Bağlantı | Pin | Bağlantı |
|---|---|---|---|
| D2 | Sol IBT-2 R_EN | D10 | HC-06 TXD (Nano alır) |
| D3 | Sol IBT-2 RPWM | D11 | HC-06 RXD (Nano gönderir) |
| D4 | Sol IBT-2 L_EN | D12 | Ön HC-SR04 TRIG |
| D5 | Sağ IBT-2 RPWM | D13 | Sol HC-SR04 TRIG |
| D6 | Sağ IBT-2 LPWM | A0 | Sağ HC-SR04 TRIG |
| D7 | Sağ IBT-2 R_EN | A1, A2, A3 | Ön, sol, sağ HC-SR04 ECHO |
| D8 | Sağ IBT-2 L_EN | A4 | Röle IN (LOW: kilit açılır) |
| D9 | Sol IBT-2 LPWM | A5 | Kapı sensörü (LOW: kapak kapalı) |

Solenoid ve röle ayrıntısı: [docs/gorseller/solenoid_baglanti_semasi.png](docs/gorseller/solenoid_baglanti_semasi.png)

### Bilgisayar ile Arduino arasındaki komutlar

| Komut | Anlamı |
|---|---|
| `F`, `B`, `L`, `R`, `S` | İleri, geri, sola dön, sağa dön, dur |
| `V1` ile `V5` | Hız kademesi (düz: 140, 170, 200, 225, 255 PWM) |
| `M+120-080` gibi | Otonom sürüşte sol ve sağ taraf gücü ayrı ayrı |
| `UUUUU` | Kilidi aç (150 ms içinde en az iki `U` gelirse kilit 2 sn açılır; harf bozulmasına karşı) |
| `D,ön,sol,sağ,kapak,fren` | Arduino'dan saniyede 4 kez gelen telemetri satırı |

---

## Gövde ve 3B modeller

<p align="center">
  <img src="docs/gorseller/altay_genel.png" width="48%" alt="Gövde genel görünüm">
  <img src="docs/gorseller/altay_kilit_bolmesi.png" width="48%" alt="Kargo ve kilit bölmesi">
</p>

Gövde CadQuery ile parametrik olarak modellenmiş, PLA ile basılmış ve kontrplak katlarla birleştirilmiştir. Hiçbir parça 300 mm'yi geçmez; bütün bağlantılar M3 cıvata ve somun yuvalarıyla yapılır.

| Dosya | İçerik |
|---|---|
| [**3B görüntüleyici**](donanim/goruntuleyici/altay_goruntuleyici.html) | Tarayıcıda açılan etkileşimli model: katları ayrı gösterme, katmanlara ayırma, kapağı açma. İndirip açın, internet gerekmez. |
| [altay.py](donanim/govde_modeli/altay.py) | CadQuery modeli; bütün ölçüler buradaki değişkenlerden üretilir |
| [govde_modeli/README.md](donanim/govde_modeli/README.md) | Parça listesi, parça kodları ve baskı yönleri |
| [baski_3mf/](donanim/baski_3mf) | OrcaSlicer için baskıya hazır 3MF dosyaları (300 x 300 mm tabla) |
| [stl_baski_yonunde/](donanim/govde_modeli/stl_baski_yonunde) | Baskı yönüne çevrilmiş STL'ler |
| [ALTAY_RS-1_montaj.step](donanim/ALTAY_RS-1_montaj.step) | Bütün gövde, tek STEP dosyası |
| [kontrplak/](donanim/govde_modeli/kontrplak) | Kontrplak katlar: DXF, 1:1 A4 şablonlar, delik koordinatları |

<p align="center">
  <img src="docs/gorseller/sasi_genel.png" width="60%" alt="Şasi">
  <img src="docs/gorseller/v9_guncel.png" width="38%" alt="Motor yuvası">
</p>

---

## Kurulum

> Aşağıdaki adımlar **Ubuntu 22.04** ve **NVIDIA ekran kartlı** bir dizüstü bilgisayar içindir. ZED SDK CUDA gerektirir.

### 1. ROS 2 Humble

```bash
sudo apt install software-properties-common curl -y
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update
sudo apt install ros-humble-desktop ros-dev-tools -y
```

Ayrıntı: [ROS 2 Humble kurulum belgesi](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)

### 2. RTAB-Map ve Nav2

```bash
sudo apt install ros-humble-rtabmap-ros ros-humble-navigation2 ros-humble-nav2-bringup -y
```

### 3. ZED SDK ve ZED ROS 2 paketi

1. [Stereolabs indirme sayfasından](https://www.stereolabs.com/developers/release) Ubuntu 22.04 ve kendi CUDA sürümünüze uygun ZED SDK'yı indirip kurun:
   ```bash
   chmod +x ZED_SDK_Ubuntu22_*.run
   ./ZED_SDK_Ubuntu22_*.run
   ```
2. [zed-ros2-wrapper](https://github.com/stereolabs/zed-ros2-wrapper) paketini `~/ros2_ws` içinde derleyin (başlatma betikleri bu klasörü kullanır):
   ```bash
   mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
   git clone https://github.com/stereolabs/zed-ros2-wrapper.git
   cd ~/ros2_ws
   source /opt/ros/humble/setup.bash
   sudo rosdep init 2>/dev/null; rosdep update
   rosdep install --from-paths src --ignore-src -r -y
   colcon build --symlink-install --cmake-args=-DCMAKE_BUILD_TYPE=Release
   ```
3. Kamerayı deneyin: `ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2`

### 4. Bu depo ve Python paketleri

```bash
git clone https://github.com/<kullanici-adi>/ALTAY-RS-1.git
cd ALTAY-RS-1/yazilim/robot
pip3 install -r gereksinimler.txt
```

`gereksinimler.txt`: fastapi, uvicorn, numpy, opencv-python, pillow, pygame, sounddevice, pyserial, torch, transformers.

### 5. Yol bölütleme modeli (bir kez, internet varken)

```bash
python3 kaldirim_algila.py --indir
```

[nvidia/segformer-b0-finetuned-cityscapes-1024-1024](https://huggingface.co/nvidia/segformer-b0-finetuned-cityscapes-1024-1024) modeli indirilip bilgisayara kaydedilir; sahada internet gerekmez.

### 6. GPS için seri port izni

```bash
sudo usermod -aG dialout $USER                 # sonra oturumu kapatıp açın
sudo systemctl disable --now ModemManager       # GPS portunu meşgul etmesin
python3 gps_okuyucu.py                          # açık havada uydu sayısı ve konum görünmeli
```

GPS bilgisayar açıldıktan sonra da takılabilir; yazılım portu her 3 saniyede bir yeniden arar.

### 7. Arduino

1. [yazilim/arduino/altay_nano/altay_nano.ino](yazilim/arduino/altay_nano/altay_nano.ino) dosyasını Arduino IDE ile açın.
2. Kart: **Arduino Nano**, işlemci: kartınıza göre **ATmega328P** ya da **ATmega328P (Old Bootloader)**. Ek kütüphane gerekmez.
3. Yükleyin. Yüklerken akünün kapalı olması önerilir.
4. Motor, sensör ve kilit denemesi için: [yazilim/arduino/altay_test](yazilim/arduino/altay_test)

### 8. Bluetooth (HC-06) ve oyun kolu

```bash
bluetoothctl
  power on
  scan on                  # HC-06'nın adresini bulun (ör. 00:18:91:D6:96:3A)
  pair 00:18:91:D6:96:3A   # şifre genellikle 1234
  trust 00:18:91:D6:96:3A
  exit
```

Bulduğunuz adresi `yazilim/robot/surucu_kol.py` dosyasındaki `BD_ADDR` satırına yazın. PS4 oyun kolunu da Bluetooth ile bağlayın (SHARE ve PS tuşlarına birlikte basılı tutun).

### 9. Telegram botu (isteğe bağlı)

1. Telegram'da **@BotFather**'a `/newbot` yazıp bir bot açın, verilen anahtarı kopyalayın.
2. Laptopta:
   ```bash
   python3 telegram_kilit.py kur 123456789:ABC...   # anahtarı yapıştırın
   ```
3. Komut 3 dakika bekler; bu sürede alıcı telefondan bota `/start` yazar ve kaydedilir.
4. Deneme: `python3 telegram_kilit.py dene`

Anahtar yalnızca `~/.altay_telegram.json` dosyasında (izinleri 600) tutulur ve depoya girmez. Anahtarı kimseyle paylaşmayın; sızarsa @BotFather'da `/revoke` ile yenileyin.

---

## Kullanım

### Başlatma sırası

1. Laptop masadayken terminalde başlatın:
   ```bash
   cd ALTAY-RS-1/yazilim/robot
   ./altay_baslat.sh        # iç mekan: ZED + RTAB-Map + Nav2 + panel + Telegram
   ./altay_baslat.sh dis    # dış mekan: ZED + GPS + yol algılama + panel + Telegram
   ```
2. ZED açılırken 12 saniye robota dokunmayın. Terminalde panel adresi yazar: `http://<laptop-ip>:8000`
3. Laptopun kapağını kapatıp robotun içine yerleştirin, aküyü açın.
4. Telefonda panel adresini açın (telefon ve laptop aynı ağda olmalı; dışarıda telefonun hotspot'u kullanılır).
5. Oyun kolunda **ÜÇGEN**'e basın: sürücü başlar, Bluetooth bağlanır.
6. Kapatmak için: `./altay_durdur.sh` (önce haritayı kaydeder, sonra her şeyi kapatır).

Sesli komut için panel `https://<laptop-ip>:8443` adresinde de açılır (tarayıcı mikrofonu yalnızca HTTPS'te açtığı için). İlk seferde "Gelişmiş > devam et" deyin.

### Oyun kolu

| Tuş | Görevi |
|---|---|
| Sol çubuk | Elle sürüş (ileri, geri, dönüş); otonom modu keser |
| **ÜÇGEN** | Sürücüyü başlat; sürücü açıkken: KEŞİF (haritayı kendisi çıkarır) |
| **DAİRE** | Dur |
| **KARE** | Serbest dolaşma (yalnızca iç mekan) |
| **X** | Kilidi aç |
| **L1 / R1** | Hız kademesini azalt / artır (1 ile 5) |
| **OPTIONS** | Haritayı kaydet |
| **SHARE** (2 sn basılı) | Sürücüden çık |

### İç mekan: harita çıkarma ve hedefe gitme

1. `./altay_baslat.sh` ile başlatın. Harita yoksa yenisi açılır; varsa en son harita konum bulma kipinde açılır.
2. Yeni ortamda **KEŞİF**'e basın ya da robotu oyun koluyla gezdirin; harita panelde büyür.
3. **YERLER** kartından o anki konuma isim verin (Masa 1, Mutfak, Kapı).
4. **DÜZENLEMELER** kartından gitmemesi gereken yerlere duvar ya da yasak alan çizin.
5. Haritaya dokunun ya da bir yer seçip **Git**'e basın; robot Nav2 ile oraya gider.
6. Kayıtlı haritada robotun yeri bulunamazsa **KONUM BUL**'a basın, bulunan yer doğruysa **Konum doğru**'yu onaylayın.

### Garson görevi

1. **GARSON** kartında masaları sırayla seçin, yazın ya da **🎤 Sesle söyle** ile söyleyin ("14, 18, 16").
2. **GARSONU BAŞLAT**'a basın. Robot her masada bekler; **BEKLEMEYİ BİTİR** ile bir sonrakine geçer.

### Dış mekan teslimat

1. Laptopu telefonun hotspot'una bağlayın, `./altay_baslat.sh dis` ile başlatın, GPS'i takın.
2. Robotu açık havaya çıkarın. Panelin **DIŞ MEKAN** kartında GPS yeşile dönene kadar bekleyin (soğuk açılışta 1 ile 5 dakika).
3. Uydu haritasında **📍 Yer ekle** ile binaları (A Blok, D Blok), **〰 Yol çiz** ile gidilebilecek yolları ekleyin. Ya da **● Sürerek yol kaydet**'e basıp robotu oyun koluyla sürün.
4. Hedefi seçip **▶ GİT**'e basın. Robot ilk 10 metrede yönünü bulur, sonra rotaya geçer ve yol kenarını izler.
5. Hedefe varınca alıcıya Telegram bağlantısı kendiliğinden gider.

> Dış mekan modunda RTAB-Map ve Nav2 açılmaz; panelde ÜÇGEN ile KEŞİF ve KARE ile serbest dolaşma kullanılmaz.

### Teslim (iç ve dış mekan)

1. Robot hedefe vardığında ya da panelde **📨 TELEGRAM BAĞLANTISI GÖNDER**'e basıldığında alıcıya bağlantı gider.
2. Alıcı bağlantıyı açar ve **📦 Paketimi teslim alıyorum, kilidi aç**'a basar; kilit açılır.
3. Kapak açılıp kapandığında teslimat tamamlanır. Kullanılmış, süresi dolmuş ya da yerine yenisi gönderilmiş bağlantılar reddedilir.

---

## Telefon paneli

<p align="center">
  <img src="docs/gorseller/panel.jpg" width="30%" alt="Garson görevi sırasında panel">
  <img src="docs/gorseller/dis_gps.jpg" width="30%" alt="Dış mekan kartı">
  <img src="docs/gorseller/dis_panel.jpg" width="30%" alt="Dış mekan sürüşü">
</p>

| Kart | İçerik |
|---|---|
| **OTONOM** | Canlı kamera görüntüsü, mod, KEŞİF, SERBEST DOLAŞ, DUR, ACİL DURDUR |
| **HARİTALAR** | Kayıtlı haritalar, yeni harita, konum bulma ve doğrulama |
| **YERLER** | İsimli yerler; ekle, sil, git |
| **DÜZENLEMELER** | Duvar, yasak alan, engel silme; geri al ve yinele |
| **GARSON** | Masa listesi, sesle girme, görevi başlatma |
| **DIŞ MEKAN** | Uydu haritası, GPS durumu, yer ve yol çizimi, sürerek kayıt, GİT |
| **SENSÖR MESAFELERİ** | Ön, sol ve sağ ultrasonik ölçümler |
| **KUMANDA** | Kilidi aç, Telegram bağlantısı gönder, tuş listesi |
| **TERMİNAL** | Olay kaydı; uyarılara göre süzme ve indirme |

---

## Sorun giderme

Önce bütün durumu tek dosyada toplayın:

```bash
bash altay_kontrol.sh        # sonuç: ~/altay_kontrol.txt
```

Her programın kaydı `~/altay_loglar/` içindedir (`zed.log`, `rtabmap.log`, `nav2.log`, `launcher.log`, `kaldirim.log`, `telegram.log`).

| Belirti | Olası neden ve çözüm |
|---|---|
| Panelde "ZED görüntüsü gelmiyor" | Kamera USB 3.0 girişine takılı mı? `zed.log`'a bakın; `./altay_durdur.sh` ve yeniden başlatın. |
| "Bağlantı Hatası" (Bluetooth) | HC-06'ya güç geliyor mu, `BD_ADDR` doğru mu, `bluetoothctl` ile eşleşmiş mi? |
| "Oyun kolu bulunamadı" | Kolu Bluetooth ile yeniden bağlayın, sonra ÜÇGEN. |
| "Portlarda NMEA cümlesi bulunamadı" | GPS takılı mı, `dialout` grubunda mısınız, ModemManager kapalı mı? `python3 gps_okuyucu.py` ile deneyin. |
| GPS var ama yön bulunmuyor | Robot en az 10 m düz ilerlemeli; açık havada 6'dan fazla uydu ve HDOP 2'nin altı beklenir. |
| Dış mekanda "Nav2 çalışmıyor" | Dış mekan modunda Nav2 açılmaz; ÜÇGEN ve KARE'ye basmayın, panelden GİT kullanın. |
| Ağ değişince harita ve hareket durdu | Betikler `ROS_LOCALHOST_ONLY=1` ile çalışır; elle `ros2` komutu yazarken aynı satırı terminalde çalıştırın. |
| Robot önü boşken duruyor | Ön sensör 25 cm'den yakın bir şey görüyor olabilir; SENSÖR MESAFELERİ kartına bakın. |
| Telegram mesajı gelmiyor | `python3 telegram_kilit.py dene`; alıcı bota `/start` yazmış mı? |

---

## Test sonuçları

Bütün testlerin yöntemi, tekrar sayısı ve kabul ölçütü tezde ayrıntılı olarak verilmiştir. Özet:

**İç mekan kabul testleri** (tez Bölüm 4.7)

| Test | Sonuç |
|---|---|
| Derinlik doğruluğu | 1 m'de 2,1 ± 0,6 cm, 3 m'de 6,4 ± 1,8 cm hata |
| Otonom durma (0,25 m/s) | Çarpma yok, engelin ortalama 28,4 cm önünde durdu |
| Kayıtlı haritada konum bulma | 10 denemenin 9'u |
| Hedefe gidiş (0,25 m tolerans) | 15 denemenin 13'ü |
| Garson senaryosu (4 masa) | 3 tekrarın 3'ü, çarpmasız |

**Teslim ve güvenlik** (tez Bölüm 4.9)

| Test | Sonuç |
|---|---|
| Telegram ile kilit açma | 20 denemenin 20'si, ortalama 1,4 s |
| Geçersiz bağlantı | 10 denemenin hiçbirinde kilit açılmadı |
| Bağlantı kesilmesi, konum kaybı | Her senaryoda robot durdu, kilit kapalı kaldı |

**Dış mekan** (tez Bölüm 4.8)

| Test | Sonuç |
|---|---|
| Benzetim (140 m rota, 3 m çizim hatası) | 9 koşunun 9'unda hedefe GPS hatası düzeyinde varış |
| Sabit noktada GPS (30 dk) | Ortalama 1,8 m, örneklerin %95'i 3,4 m içinde |
| Kampüs saha denemesi | Yön GPS ile 2,12 m uyumla bulundu; parke taşı yolda modelin güveni düşük kaldı |

<p align="center">
  <img src="docs/gorseller/benzetim.png" width="50%" alt="Dış mekan benzetimi">
</p>

---

## Depo yapısı

```
ALTAY-RS-1/
├── yazilim/
│   ├── arduino/
│   │   ├── altay_nano/altay_nano.ino     motor sürüşü, ön fren, kilit, telemetri
│   │   └── altay_test/                   donanım deneme kodu
│   └── robot/
│       ├── altay_baslat.sh               her şeyi başlatır (iç mekan ya da "dis")
│       ├── altay_durdur.sh               haritayı kaydedip kapatır
│       ├── altay_kontrol.sh              durum raporu
│       ├── surucu_kol.py                 oyun kolu, Bluetooth, Nav2 köprüsü, görevler
│       ├── surucu_kol_launcher.py        ÜÇGEN ile sürücüyü başlatan program
│       ├── rtabmap_calistir.sh           RTAB-Map ayarları
│       ├── nav2_ayar_uret.py, altay_bt.xml   Nav2 ayarları ve davranış ağacı
│       ├── harita_panele.py              panele harita, Nav2'ye duvarlı harita
│       ├── harita_yonetim.py             haritalar, isimli yerler, konum doğrulama
│       ├── web_panel.py                  telefon paneli ve teslim sayfası (FastAPI)
│       ├── templates/                    panel, teslim sayfası, Leaflet
│       ├── gps_okuyucu.py                NEO-6M okuma (NMEA, 5 Hz)
│       ├── dis_mekan.py, dis_veri.py     dış mekan sürüşü, konum birleştirme, rota
│       ├── kaldirim_algila.py            SegFormer ile yürünebilir alan, kenar ve engel
│       ├── telegram_kilit.py             Telegram ile teslim bağlantısı
│       ├── dis_benzetim.py, test_dis_mekan.py   dış mekan benzetimi ve testi
│       └── gereksinimler.txt
├── donanim/
│   ├── goruntuleyici/altay_goruntuleyici.html   3B görüntüleyici
│   ├── govde_modeli/                     CadQuery modeli, STL, kontrplak şablonları
│   ├── baski_3mf/                        baskıya hazır dosyalar
│   └── ALTAY_RS-1_montaj.step
└── docs/
    ├── gorseller/                        bu sayfadaki görseller
    ├── tez/ALTAY_RS1_Bitirme_Tezi.pdf
    └── poster/ALTAY_RS1_Poster.pdf
```

---

## Lisans ve teşekkür

Bu depodaki kod ve tasarım dosyaları [MIT lisansı](LICENSE) ile paylaşılmıştır.

Kullanılan açık kaynak bileşenler: [ROS 2](https://docs.ros.org/en/humble/), [RTAB-Map](https://introlab.github.io/rtabmap/), [Nav2](https://navigation.ros.org/), [ZED ROS 2 wrapper](https://github.com/stereolabs/zed-ros2-wrapper), [FastAPI](https://fastapi.tiangolo.com/), [Leaflet](https://leafletjs.com) (BSD 2), [CadQuery](https://cadquery.readthedocs.io/). SegFormer B0 modeli ([nvidia/segformer-b0-finetuned-cityscapes-1024-1024](https://huggingface.co/nvidia/segformer-b0-finetuned-cityscapes-1024-1024)) depoda bulunmaz, ilk çalıştırmada indirilir ve kendi lisansına tabidir. Uydu görüntüsü: Esri World Imagery.

Destekleri için danışmanım **Prof. Dr. Mehmet BAKIR**'a teşekkür ederim.
