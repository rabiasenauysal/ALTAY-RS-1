// ALTAY RS-1 - Arduino Nano ana kodu
// Surme (Bluetooth komutlari, PWM hiz kontrolu, yumusak kalkis, donus tekmesi) + 3 HC-SR04 + on engel freni + solenoid kilit + kapak sensoru
//
// KOMUTLAR (HC-06 uzerinden, tek karakter, eskisiyle ayni):
//   F ileri   B geri   L sola don   R saga don   S dur
//   H korna (buzzer cikarildi, yok sayilir)
//   U kilidi ac (solenoid 2 saniye cekilir, sonra kendiligindan kapanir)
//   M+SSS+GGGCC  otonom surus paketi: sol ve sag guc (-255..255), CC = ilk 8 karakterin toplami mod 256 (onaltilik, kucuk harf)
//               ornek: M+120-08083  (bozuk ya da eksik paket yok sayilir, ileri hareketi on fren yine keser)
//
// LAPTOPA GIDEN VERI (USB seri port, 115200 baud, saniyede 10 satir):
//   on=45 cm  sol=120 cm  sag=--- cm  kapak=kapali  fren=yok
//   --- = yanki yok (4 m icinde engel yok); fren=VAR: on engel ileriyi kesiyor
//
// BLUETOOTH UZERINDEN PYTHON'A (saniyede 4 satir): D,on,sol,sag,kapak,fren
//   ornek: D,45,120,-1,1,0   (-1 = yanki yok, kapak 1 = kapali, fren 1 = var)

#include <SoftwareSerial.h>

// ---------------- PINLER (tez Tablo 3.2 + yeni eklenenler) ----------------
const int SOL_R_EN = 2, SOL_RPWM = 3, SOL_LPWM = 9, SOL_L_EN = 4;   // PWM icin: sol LPWM D9'a, sol L_EN D4'e tasindi
const int SAG_RPWM = 5, SAG_LPWM = 6, SAG_R_EN = 7, SAG_L_EN = 8;
const int BT_RX = 10, BT_TX = 11;                 // HC-06 TXD -> D10, HC-06 RXD -> D11
const int TRIG[3] = {12, 13, A0};                 // on, sol, sag
const int ECHO[3] = {A1, A2, A3};
const int ROLE = A4;                              // solenoid rolesi
const int KAPAK = A5;                             // reed: diger ucu GND'de

// ---------------- AYARLAR ----------------
const bool SOL_TERS = true;        // test: F komutunda sol taraf geri donuyordu (motor kablolari ters)
const bool SAG_TERS = true;        // test: F komutunda sag taraf geri donuyordu (motor kablolari ters)
const bool DONUS_TERS = false;     // kolu saga itince robot sola donuyorsa true yap
const long BT_BAUD = 9600;         // HC-06 varsayilani
const int  FREN_CM = 25;           // on sensor bundan yakini gorurse ileri gitmez
const int  FREN_BIRAK_CM = 32;     // engel bu kadar uzaklasinca ileri yine serbest
const byte FREN_ONAY = 3;          // fren icin ust uste bu kadar yakin olcum gerekir (tek tuk hatali yanki freni tetiklemesin)
const int  SONAR_MIN_CM = 3;       // bundan kisa olcum gecersiz (sensorun kendi cinlamasi)
const bool ROLE_LOW_TETIK = true;  // role modulu LOW ile cekiyorsa true (semada LOW tetik)
// ---- HIZ KONTROLU (PWM, 0..255) ----
// Hiz kademeleri: Python'dan "V1".."V5" ile secilir (kolda R1 / L1). Acilista 3. kademe.
const int  KADEME_DUZ[5]   = {140, 170, 200, 225, 255};   // ileri / geri gucu
const int  KADEME_DONUS[5] = {180, 200, 220, 240, 255};   // yerinde donus gucu (dusuk degerlerde lastik yerden kopmuyor)
// ---- DONUS DESTEGI ----
// Tank donusunde lastikler yere yanlamasina surtunur. Duran lastigi koparmak, kaymaya baslamis lastigi
// surdurmekten cok daha zor. Bu yuzden donus baslarken kisa sure TAM GUC verilir (tekme), sonra kademe gucune inilir.
// Donus tutulduysa belirli araliklarla kisa tam guc darbesi tekrarlanir: robot takilip kaldiysa yeniden koparir.
const unsigned long DONUS_TEKME_MS  = 400;   // donus basinda tam guc suresi
const unsigned long DONUS_DARBE_ARA = 900;   // donus surerken her bu kadar ms'de bir...
const unsigned long DONUS_DARBE_MS  = 200;   // ...bu kadar ms tam guc
int  kademe = 3;
int  HIZ_DUZ = 200, HIZ_DONUS = 220;
const int  MIN_PWM   = 70;         // motorlarin hareket etmeye basladigi en dusuk guc (altinda sadece vinlar)
const unsigned long HIZLANMA_MS = 400;   // 0'dan tam guce cikma suresi (yumusak kalkis)
const unsigned long YAVASLAMA_MS = 150;  // tam gucten durmaya inme suresi (fren ve kopma durumunda aninda durur)
const unsigned long KILIT_MS = 2000;     // solenoid acik kalma suresi (uzun tutma, isinir)
const unsigned long KOMUT_ZAMAN_ASIMI_MS = 700;  // Python her 0.2 sn'de komutu tekrar yolluyor.
                                                 // Bluetooth koparsa robot 0.7 sn icinde durur (0 = kapali)

SoftwareSerial bt(BT_RX, BT_TX);

int  yon = 0;                 // 0 dur, 1 ileri, 2 geri, 3 sol, 4 sag, 5 otonom (M paketi)
int  mSol = 0, mSag = 0;      // M paketinden gelen guc
char mBuf[11]; byte mLen = 0; bool mAktif = false; unsigned long mZaman = 0;
long mesafe[3] = {-1, -1, -1};
bool fren = false;
byte frenSay = 0;                         // ust uste gelen yakin on olcum sayisi
byte uSayac = 0;                          // son 150 ms icinde gelen 'U' sayisi (kilit icin en az 2)
unsigned long ilkU = 0;
unsigned long vZaman = 0;                 // 'V' harfinin geldigi an (hiz kademesi komutu)
unsigned long kilitBitis = 0, sonKomut = 0, sonOlcum = 0, sonRapor = 0, sonBt = 0;
int  sensorSira = 0;

// ---------------- MOTOR ----------------
float solSimdi = 0, sagSimdi = 0;          // su anki guc (-255..255), hedefe dogru yavasca degisir
unsigned long sonRampa = 0;
int  oncekiYon = 0;                        // donusun yeni basladigini anlamak icin
unsigned long donusBas = 0;

void taraf(int rpwm, int lpwm, int v, bool ters) {   // v: -255..255 (arti ileri)
  if (ters) v = -v;
  if (v > 0)      { analogWrite(lpwm, 0); analogWrite(rpwm, v); }
  else if (v < 0) { analogWrite(rpwm, 0); analogWrite(lpwm, -v); }
  else            { analogWrite(rpwm, 0); analogWrite(lpwm, 0); }
}

float yaklas(float simdi, int hedef, float dt) {
  // ayni yonde hizlanirken yavas, yavaslarken / yon degisirken hizli
  bool hizlaniyor = (hedef != 0) && ((simdi >= 0 && hedef > simdi) || (simdi <= 0 && hedef < simdi));
  float adim = 255.0 * dt / (hizlaniyor ? HIZLANMA_MS : YAVASLAMA_MS);
  if (hizlaniyor && abs(simdi) < MIN_PWM) simdi = (hedef > 0) ? MIN_PWM : -MIN_PWM;   // olu bolgeyi atla
  if (simdi < hedef) simdi = min(simdi + adim, (float)hedef);
  else if (simdi > hedef) simdi = max(simdi - adim, (float)hedef);
  if (hedef == 0 && abs(simdi) < MIN_PWM) simdi = 0;
  return simdi;
}

void uygula() {
  unsigned long simdi = millis();
  bool mYerinde = (yon == 5 && ((mSol > 0 && mSag < 0) || (mSol < 0 && mSag > 0)));   // M ile yerinde donus
  bool donus = (yon == 3 || yon == 4 || mYerinde);
  int donusKod = !donus ? 0 : (yon == 5 ? (mSol > 0 ? 6 : 7) : yon);   // hangi yone donuluyor
  if (donus && donusKod != oncekiYon) donusBas = simdi;   // donus yeni basladi (ya da yon degisti)
  oncekiYon = donusKod;

  int gDonus = HIZ_DONUS;
  if (donus) {
    unsigned long gecen = simdi - donusBas;
    if (gecen < DONUS_TEKME_MS) gDonus = 255;                                         // baslangic tekmesi
    else if ((gecen - DONUS_TEKME_MS) % DONUS_DARBE_ARA >= DONUS_DARBE_ARA - DONUS_DARBE_MS) gDonus = 255;   // tekrar darbesi
  }

  int solH = 0, sagH = 0;
  switch (yon) {
    case 1: solH =  HIZ_DUZ; sagH =  HIZ_DUZ; break;
    case 2: solH = -HIZ_DUZ; sagH = -HIZ_DUZ; break;
    case 3: solH = DONUS_TERS ?  gDonus : -gDonus; sagH = -solH; break;   // L: yerinde sola
    case 4: solH = DONUS_TERS ? -gDonus :  gDonus; sagH = -solH; break;   // R: yerinde saga
    case 5: solH = mSol; sagH = mSag;
            if (mYerinde && gDonus == 255) { solH = mSol > 0 ? 255 : -255; sagH = -solH; }   // M donusunde de tekme
            break;
  }
  bool mIleri = (yon == 5 && solH >= 0 && sagH >= 0 && solH + sagH > 0);
  float dt = (sonRampa == 0) ? 0 : (float)(simdi - sonRampa);
  sonRampa = simdi;
  if ((yon == 1 || mIleri) && fren) {                    // on engel: ileri aninda kesilir (rampa yok), geri ve donus serbest
    solSimdi = 0; sagSimdi = 0;
  } else if (donus) {                        // donuste rampa yok: guc aninda verilir (yavas rampa lastigi koparamiyor)
    solSimdi = solH; sagSimdi = sagH;
  } else {
    solSimdi = yaklas(solSimdi, solH, dt);
    sagSimdi = yaklas(sagSimdi, sagH, dt);
  }
  taraf(SOL_RPWM, SOL_LPWM, (int)solSimdi, SOL_TERS);
  taraf(SAG_RPWM, SAG_LPWM, (int)sagSimdi, SAG_TERS);
}

void sur(int sol, int sag) {               // acilista motorlari durdurmak icin
  solSimdi = sol; sagSimdi = sag;
  taraf(SOL_RPWM, SOL_LPWM, sol, SOL_TERS);
  taraf(SAG_RPWM, SAG_LPWM, sag, SAG_TERS);
}

// ---------------- SENSOR ----------------
long olc(int t, int e) {
  digitalWrite(t, LOW);  delayMicroseconds(3);
  digitalWrite(t, HIGH); delayMicroseconds(10);
  digitalWrite(t, LOW);
  unsigned long sure = pulseIn(e, HIGH, 20000UL);   // en fazla 20 ms bekler (~3.4 m)
  if (sure == 0) return -1;
  return sure / 58;
}

// ---------------- KILIT ----------------
void role(bool cek) {
  bool seviye = ROLE_LOW_TETIK ? !cek : cek;
  digitalWrite(ROLE, seviye ? HIGH : LOW);
}

void setup() {
  // role acilista cekmesin diye once pasif seviyeye cek, sonra cikis yap
  role(false);
  pinMode(ROLE, OUTPUT);
  role(false);

  int pinler[] = {SOL_R_EN, SOL_RPWM, SOL_LPWM, SOL_L_EN, SAG_RPWM, SAG_LPWM, SAG_R_EN, SAG_L_EN};
  for (int p : pinler) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  digitalWrite(SOL_R_EN, HIGH); digitalWrite(SOL_L_EN, HIGH);
  digitalWrite(SAG_R_EN, HIGH); digitalWrite(SAG_L_EN, HIGH);

  for (int i = 0; i < 3; i++) {
    pinMode(TRIG[i], OUTPUT); digitalWrite(TRIG[i], LOW);
    pinMode(ECHO[i], INPUT);
  }
  pinMode(KAPAK, INPUT_PULLUP);

  Serial.begin(115200);       // laptopa veri (USB)
  bt.begin(BT_BAUD);          // komutlar (Bluetooth)
  sur(0, 0);
}

void loop() {
  unsigned long simdi = millis();

  // 1) Bluetooth komutlari
  while (bt.available()) {
    char c = bt.read();
    // OTONOM PAKET: 'M' sonrasi 10 karakter 60 ms icinde gelmeli, sekli ve toplami tutmali
    if (mAktif) {
      if (simdi - mZaman > 60) mAktif = false;
      else if (c == 'M') { mLen = 0; mZaman = simdi; continue; }   // yarim kalan paketi birak, yenisine basla
      else {
        mBuf[mLen++] = c;
        if (mLen < 10) continue;
        mAktif = false; mBuf[10] = 0;
        bool tamam = (mBuf[0] == '+' || mBuf[0] == '-') && (mBuf[4] == '+' || mBuf[4] == '-');
        int top = 0;
        for (byte i = 0; i < 8; i++) {
          if (i != 0 && i != 4 && (mBuf[i] < '0' || mBuf[i] > '9')) tamam = false;
          top += mBuf[i];
        }
        char cs[3] = {mBuf[8], mBuf[9], 0};
        char *son; long gelen = strtol(cs, &son, 16);
        if (!tamam || *son != 0 || gelen != (top & 0xFF)) continue;
        int a = (mBuf[1]-'0')*100 + (mBuf[2]-'0')*10 + (mBuf[3]-'0');
        int b = (mBuf[5]-'0')*100 + (mBuf[6]-'0')*10 + (mBuf[7]-'0');
        mSol = constrain(mBuf[0] == '-' ? -a : a, -255, 255);
        mSag = constrain(mBuf[4] == '-' ? -b : b, -255, 255);
        yon = (mSol == 0 && mSag == 0) ? 0 : 5;
        sonKomut = simdi;
        continue;
      }
    }
    if (c == 'M') { mAktif = true; mLen = 0; mZaman = simdi; vZaman = 0; continue; }
    // KILIT: Python X'e basinca 5 tane 'U' yollar. 150 ms icinde en az 2 'U' gelirse kilit acilir.
    // Tek bir bozuk harf ('S' -> 'U' gibi) kilidi acamaz, 1-2 harf bozulsa da gercek komut yine calisir.
    if (c == 'U') {
      if (uSayac == 0 || simdi - ilkU > 150) { uSayac = 0; ilkU = simdi; }
      if (++uSayac >= 2) {
        uSayac = 0;
        if (!kilitBitis) Serial.println(F("KILIT ACILDI"));
        role(true); kilitBitis = simdi + KILIT_MS;
      }
      continue;
    }
    // HIZ KADEMESI: 'V' ve hemen ardindan 1..5 rakami (tek bozuk harf hizi degistiremesin)
    if (c == 'V') { vZaman = simdi; continue; }
    if (c >= '1' && c <= '5') {
      if (vZaman && simdi - vZaman < 60) {
        kademe = c - '0'; HIZ_DUZ = KADEME_DUZ[kademe - 1]; HIZ_DONUS = KADEME_DONUS[kademe - 1];
        Serial.print(F("HIZ KADEMESI ")); Serial.print(kademe); Serial.print(F("  duz=")); Serial.print(HIZ_DUZ);
        Serial.print(F(" donus=")); Serial.println(HIZ_DONUS);
      }
      vZaman = 0; continue;
    }
    vZaman = 0;
    switch (c) {
      case 'F': yon = 1; break;
      case 'B': yon = 2; break;
      case 'L': yon = 3; break;
      case 'R': yon = 4; break;
      case 'S': yon = 0; break;
      default: continue;      // H ve tanimsiz karakterler (satir sonu vb.) yok sayilir
    }
    sonKomut = simdi;
  }

  // 2) Bluetooth koparsa dur (ayar acikken)
  if (KOMUT_ZAMAN_ASIMI_MS > 0 && yon != 0 && simdi - sonKomut > KOMUT_ZAMAN_ASIMI_MS) yon = 0;

  // 3) Sensorler: her 30 ms'de bir sensor, sirayla (birbirinin sesini duymasin)
  if (simdi - sonOlcum >= 30) {
    sonOlcum = simdi;
    mesafe[sensorSira] = olc(TRIG[sensorSira], ECHO[sensorSira]);
    if (sensorSira == 0) {
      long on = mesafe[0];
      // motorlar calisirken (ozellikle donus tekmesinde) sensor arada bir yanlis kisa deger veriyor.
      // Fren ancak ust uste FREN_ONAY olcum (~0.3 sn) yakin gorurse devreye girer.
      if (on >= SONAR_MIN_CM && on < FREN_CM) { if (frenSay < 255) frenSay++; }
      else if (on < 0 || on > FREN_BIRAK_CM || on < SONAR_MIN_CM) frenSay = 0;
      fren = (frenSay >= FREN_ONAY);
    }
    sensorSira = (sensorSira + 1) % 3;
  }

  // 4) Kilit suresi doldu mu
  if (kilitBitis && (long)(simdi - kilitBitis) >= 0) kilitBitis = 0;
  role(kilitBitis != 0);      // her turda yeniden yazilir: sure bitince ya da bir parazitte role kesin birakilir

  // 5) Motorlari guncelle
  uygula();

  // 6) Laptopa durum
  if (simdi - sonRapor >= 100) {
    sonRapor = simdi;
    const char* AD[3] = {"on", "sol", "sag"};
    for (int k = 0; k < 3; k++) {
      Serial.print(AD[k]); Serial.print('=');
      if (mesafe[k] < 0) Serial.print("---"); else Serial.print(mesafe[k]);
      Serial.print(" cm  ");
    }
    Serial.print("kapak="); Serial.print(digitalRead(KAPAK) == LOW ? "kapali" : "acik");
    Serial.print("  fren="); Serial.println(fren ? "VAR" : "yok");
  }

  // 7) Bluetooth ile Python'a kisa durum satiri (250 ms'de bir)
  if (simdi - sonBt >= 250) {
    sonBt = simdi;
    bt.print("D,");
    for (int k = 0; k < 3; k++) { bt.print(mesafe[k]); bt.print(','); }
    bt.print(digitalRead(KAPAK) == LOW ? 1 : 0); bt.print(',');
    bt.print(fren ? 1 : 0); bt.print('\n');
  }
}
