# ALTAY RS-1 · Gövde v7 (400 x 340, basılı motor yuvaları, mandallı, ZED düz)

Teslimat ve servis robotu gövdesi. Parametrik model: `altay.py` (CadQuery). Tüm ölçüler mm.
Koordinatlar: X sağa, Y arkaya (ön yüz Y=0), Z yukarı, taban suntasının üst yüzü Z=0, sol ön köşesi X=0, Y=0.

## 1. Katlar

| Kat | Z aralığı | İçerik |
|---|---|---|
| Taban | -6..0 | 400 x 340 x 6 kontrplak (yeni), köşelerde basılı motor yuvaları (A10) ve JGB37-520 motorlar |
| Alt kat | 0..112 | 4 köşe motor kaputu, 4 direk, ön etek (ön HC-SR04), arka etek, iki yan kapak (yan HC-SR04). Dört panelin ortasında Ø21 anahtar deliği. Elektronik ve akü içeride serbest. |
| Güverte | 112..118 | 400 x 340 x 6 kontrplak, tabanın tam üstünde |
| Laptop katı | 118..162 | ASUS ROG Strix G15 G513IC (354 x 259 x 27.2), raylar, ön durdurucu, arkada çevirme mandallı kapak, iki yanda 2 x 118 mm port ve hava pencereleri |
| Omuz | 162..168 | 400 x 340 x 6 kontrplak. Üstünde ZED kulesi, kargo kutusu, GPS kubbesi. |
| Kargo kutusu | 168..318 | 296 x 264, plakanın tam ortasında (yanlarda 52, önde ve arkada 38 mm pay). Ön bölmede ZED 2 (kulesi kutudan bağımsız), solenoid kilit, kapak sensörü. |
| Tepsi kapak | 318..339 | menteşeli, ~97° açılıp durdurucuya yaslanır |

## 2. Yapılan kontroller

- 60 basılı parçanın hepsi geçerli katı ve 300 x 300 baskı alanına sığıyor.
- Parçalar arası ve parça ile bileşenler (motorlar, laptop, ZED 2, solenoid, reed) arası çakışma: 0.
- Plakalardaki delikler birbirine ve kenara çok yakın değil.
- Kapak 0° ile 96° arası hiçbir şeye sürtmüyor, ~97° de menteşe dişlerine dayanıyor.
- ZED beşiğiyle birlikte öne çekilince kuleye, kutuya ve vizöre değmeden ön pencereden çıkıyor; mandal dikken çıkmıyor.
- Kargo kutusu, kule ve mandal yerindeyken yukarıdan indirilebiliyor.
- Arka kapak mandalları dönerken hiçbir şeye değmiyor; dik konumda kapağı kilitliyor, yatay konumda bırakıyor.

## 3. Parçalar

Resimli sıra ve ayarlar için "ALTAY RS-1 Baskı Sırası" sayfasına bakın. `stl_baski_yonunde` klasöründeki dosyalar tablaya yatırılmış haldedir.

| Kod | Parça | Adet | Renk |
|---|---|---|---|
| A03 | Motor kaputu (4 köşe ayrı dosya) | 4 | Siyah |
| A10 | Motor yuvası (4 köşe, kaput altı eşikli) | 4 | Siyah |
| A11 | Motor kelepçesi | 4 | herhangi |
| A04 | Ön etek (210 mm), ön sensörlü | 1 | Siyah |
| A05 | Arka etek (210 mm) | 1 | Siyah |
| A06 | Yan kapak sol / sağ (190 mm), yan sensörlü | 2 | Siyah |
| A07 | Kapak pim yuvası (dosyada 2 blok) | 2 | herhangi |
| A08 | Kapak vida kulağı (dosyada 2 blok) | 2 | herhangi |
| A09 | Direk (4 dosya, hepsi aynı) | 4 | herhangi |
| T00 | Taban, 400 x 340 x 6 kontrplak | 1 | basılmaz |
| B00 | Güverte, 400 x 340 x 6 kontrplak | 1 | basılmaz |
| C01 | Laptop katı köşe duvarı | 4 | Krem |
| C02 | Laptop rayı | 4 | herhangi |
| C03 | Laptop ön durdurucu | 2 | herhangi |
| C04 | Laptop arka kapağı | 2 | Siyah |
| C05 | Arka kapak kanalı | 2 | herhangi |
| C06 | Kapak dayama çıtası (omuz altına) | 2 | herhangi |
| C07 | Arka kapak mandalı (kelebek) | 4 | Siyah |
| C08 | Mandal kamı | 4 | herhangi |
| D00 | Omuz, 400 x 340 x 6 kontrplak | 1 | basılmaz |
| E01 | Kargo kutusu (köşelerde kesilecek tutma pulları, tabla üstünde 303 x 271) | 1 | Pembe |
| E02 | Ön bölme ayırıcı paneli | 1 | herhangi |
| E03 | ZED vizörü | 1 | Siyah |
| E04 | ZED kulesi (omuza vidalanır) | 1 | herhangi |
| E05 | Solenoid rafı | 1 | herhangi |
| E06 | Reed rafı | 1 | herhangi |
| E07 | ZED beşiği (kamera tırnaklarla oturur) | 1 | herhangi |
| E08 | ZED mandalı | 1 | herhangi |
| F01 | Tepsi kapak | 1 | Krem |
| F02 | Kilit dili | 1 | herhangi |
| F03 | Mıknatıs tutucu | 1 | herhangi |
| G01 | GPS kubbesi | 1 | Pembe |

Tahmini filament: yaklaşık 3.3 kg (siyah ~1.0 [kaputlar ve alt paneller basıldı], pembe ~0.7 [kutu 2 duvar], krem ~0.7, diğerleri ~0.9).

## 4. Bağlantı elemanları

M3 vidalar basılı parçalardaki somunlara girer. Kontrplak plakalara bağlanan her şey 3.5x10 havşa başlı sunta vidasıyla vidalanır.

| Vida | Adet | Nerede |
|---|---|---|
| M3x12 havşa başlı | 48 | güverte → alt kat 20 (kaputlar 4, etekler 4, direkler 4, kapak kulakları 8), omuz → laptop katı 22, kilit dili 2, mıknatıs tutucu 1, solenoid rafı 2, reed rafı 1 |
| M3x8 | 4 | solenoid (raf altından) |
| M3x15 | 4 | yan kapaklar |
| M3x40 + fiberli somun | 2 | menteşe pimi |
| M3x20 alyan | 13 | motor kelepçeleri 8, arka kapak mandalları 4, ZED mandalı 1 (fiberli somun) |
| M3 somun | 64 | |
| 3.5x10 havşa sunta vidası | 92 | alt kat → taban 48 (motor yuvaları 16, kaputlar 12, etekler 4, direkler 8, pim yuvaları 8), laptop katı → güverte 28, kargo kutusu 6, ZED kulesi 2, GPS 2, kapak çıtaları 4, yedek 2 |
Mıknatıs, pul ve kamera vidası gerekmez.

## 5. Kontrplak plakalar

- Üç adet 400 x 340 mm, 6 mm kontrplak: taban, güverte, omuz. Güverte ve omuz köşeleri R12 (zımparayla, yuvarlatılmasa da olur). Taban köşeleri R30 ya da 18 mm pah: kaput köşeleri yuvarlak olduğu için kare köşe dışarı taşar.
- Taban şablonunda kesikli dikdörtgenler motor tutucuların yeridir, sadece mavi (2.5 mm) delikler var.
- `kontrplak/*_sablon_A4_1e1.pdf`: birebir ölçekli delik şablonu, plaka başına 6 A4 sayfa. %100 (gerçek boyut) yazdırın, sayfadaki 100 mm çizgisini cetvelle kontrol edin, sayfaları ızgara çizgilerinden birleştirip plakaya bantlayın.
- Kırmızı artılar: 3.5 mm matkap, sonra üst yüzden 7 mm uçla elle havşa. Mavi artılar: 2.5 mm matkap.
- Büyük delikler (Ø24, Ø14) için kaşık uç ya da çember boyunca küçük delikler ve törpü.
- Omuzdaki yeşil havalandırma yarıkları isteğe bağlıdır. Kablo yarığı yerine yan yana iki 10 mm delik olur.
- `kontrplak/*.dxf` ve `delik_koordinatlari.csv`: CNC ya da lazerle kestirilecekse.

## 6. Montaj sırası

1. **Taban ve motorlar:** A10 motor yuvaları şablondaki yerlere 4 er sunta vidasıyla. Motor beşiğe yatırılır, göbeği ön deliğe itilir (mil aşağıda), A11 kelepçe 2 x M3x20 ile sıkılır. Motorun arka yüzü iki yan tırnağa dayanır (motor boyu 45 mm, `MOT_LEN`). Tekerlekler takılır.
2. **Kaputlar:** motorun ve yuvanın üstüne kapatılır, dış köşesi yuvanın eşiğine oturur. İçteki 3 tırnaktan sunta vidası (tornavida kaput üstündeki Ø9 deliklerden girer).
3. **Etekler, direkler, pim yuvaları:** direkler X 33 ve 367, Y 170; ortada X 200, Y 120 ve 220 (taban şablonunda işaretli). Direklerin üst yuvasına somun konur.
4. **Elektronik:** alt katta istenen yere bantlanır.
5. **Güverte:** A08 kulakları plakanın altına vidalanır, plaka alt kata oturtulur, 12 x M3x12 havşa ile kaput, etek ve direklere bağlanır.
6. **Laptop katı:** C01, C02, C03, C05 üstten sunta vidasıyla güverteye. Üst flanşlardaki 22 somun yuvasına somun yapıştırılır.
7. **Omuz:** C06 çıtaları plakanın altına alttan vidalanır. Omuz laptop katının üstüne konur, 22 x M3x12 havşa.
8. **ZED kulesi:** omuza 2 sunta vidasıyla, mandal önüne M3x20 ile. ZED beşiğe üstten bastırılır, beşik önden yatağa itilir, mandal dik çevrilir. Kargo kutusu basılmadan kamera bu haliyle kullanılır.
9. **Kargo kutusu:** kamera çıkarılır, kutu kulenin üstünden geçirilip omuza oturtulur, tabandan 6 sunta vidası. Sonra E05, E06 rafları, E03 vizör, E02 panel.
10. **Kapak:** F02 ve F03 kapağa, kapak M3x40 pimlerle menteşeye.
11. **Laptop ve arka kapaklar, yan kapaklar.**

## 7. ZED 2 beşiği ve mandallar

- Kule düzdür, kamera tam karşıya bakar (eğim `ZED_TILT` ile değişir).
- ZED beşiğe vidasız oturur: üstten bastırılır, iki uçtaki tırnaklar üstüne kapanır. Çıkarmak için bir uç duvarı dışarı esnetilir. Beşiğin iç ölçüsü 175.8 x 30.6 x 33.3 mm.
- Beşik önden yatağa itilir, kulakları yan dudakların altına girer, arka dili bloğa dayanır. Öndeki mandal dik çevrilince beşik kilitlenir, yana yatırılınca öne çekilip çıkar (kutu takılıyken ön pencereden).
- Arka laptop kapağı: her kapakta 2 çevirme mandalı. Kelebek yatayken kilitli, dikken serbest.

## 8. Kilit sistemi

- Solenoid (Adafruit 1512) tabanı rafa gelecek şekilde E05 rafına yatırılır, dili sağa bakar, eğik yüzü yukarıdadır. Raf altından 4 x M3x8 ile solenoidin alt deliklerine vidalanır.
- Kapaktaki F02 dilinin penceresi solenoid diline denk gelir. Açmak için solenoide 12 V verilir. Dilin en az 6.4 mm geri çekilmesi yeterlidir.
- Ayar: X yönü raftaki yarıklarda ±3 mm, Z yönü raf ile kolon arasına pul.
- Reed sensörü E06 rafına, mıknatısı F03 cebine.

## 9. Kablo yolları

| Kablo | Yol |
|---|---|
| Solenoid, reed | raf → kutu ön bölme taban yarığı → omuz yarığı → laptopun ön kenarının üstü → durdurucudaki çentik → ön bölge → güverte Ø24 → alt kat |
| ZED 2 USB | kutu yarığı → omuz yarığı → çentik → ön bölge → yan şerit → laptop |
| Nano USB | laptop → yan şerit → ön bölge → güverte Ø24 → alt kat |
| GPS | kubbe → omuz Ø14 → laptop katı arka bölge → CP2102 → laptop |
| HC-SR04 ön / sol / sağ | sensör kutusu → alt kat |
| Motorlar | kaput iç açıklığı → alt kat |

Laptopun portları arkada (USB-C, USB-A, HDMI, LAN, güç) ve solda (2 x USB-A, kulaklık). Arkada 41 mm boşluk var. Yanlarda laptop kenarı ile dış yüz arası 22 mm: ray ve dış duvardaki pencereler aynı hizada, fiş pencereden dışarıdan takılır ve gövdeden biraz dışarı çıkar. İçeride kalsın isterseniz 90° dirsekli USB adaptörü kullanın.

## 10. Basmadan önce ölçün

1. **Taban:** 400 x 340 (`BX`, `BY`). Etekler (210) ve yan kapaklar (190) bu ölçüye bağlı.
2. **Motor:** JGB37-520 (gövde Ø37, göbek Ø12, mil 7 mm kaçık). Önce tek yuva basıp motor ve kaputla deneyin. Motor ekseni köşeden 42.8 mm (`MOT_Y`), mil ekseni tabandan 14.5 mm, motor ön yüzü kenardan 3 mm içeride.
3. **Solenoid stroku:** en az 6.4 mm.
4. **Reed gövdesi:** 28 x 14 x 10 (`REED`).
5. **Anahtar:** panel deliği Ø21 (`SW_D`).
6. **Kontrplak kalınlığı:** 6 mm (`DECK_T`, `SH_T`).

## 11. Dosyalar

- `stl/` : 43 baskı parçası, robottaki konumlarında
- `stl_baski_yonunde/` : aynı parçalar tablaya yatırılmış
- `kontrplak/` : A4 şablonlar, ölçülü resim, DXF, delik tablosu
- `referans/` : taban, motor tutucular, laptop, ZED 2, solenoid, reed (basılmaz)
- `doc/` : görseller
- `ALTAY_RS-1_montaj.step` : tüm montaj
- `altay.py`, `check.py` : model ve çakışma kontrolü
