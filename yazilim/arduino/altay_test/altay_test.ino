// ALTAY RS-1  DEVRE TEST PROGRAMI
// Robottaki her parçayı tek tek dener ve sonucu Serial Monitor'e yazar.
// KULLANIM: Bu kodu Nano'ya yükle, Arduino IDE'de Serial Monitor'ü aç, sağ alttan 115200 baud seç.
//           Menüden bir rakam yaz ve Enter'a bas. Motor testlerinde TEKERLER HAVADA olsun.
// Test bitince asıl programı (altay_nano.ino) tekrar yüklemeyi unutma.

#include <SoftwareSerial.h>

// ---- pinler (altay_nano.ino ile aynı) ----
const int SOL_R_EN = 2, SOL_RPWM = 3, SOL_LPWM = 9, SOL_L_EN = 4;
const int SAG_RPWM = 5, SAG_LPWM = 6, SAG_R_EN = 7, SAG_L_EN = 8;
const int BT_RX = 10, BT_TX = 11;
const int TRIG[3] = {12, 13, A0};
const int ECHO[3] = {A1, A2, A3};
const int ROLE = A4;
const int KAPAK = A5;
const bool SOL_TERS = true, SAG_TERS = true;      // altay_nano.ino'daki ayarların aynısı
const bool ROLE_LOW_TETIK = true;

SoftwareSerial bt(BT_RX, BT_TX);
int pwm = 150;
const char* AD[3] = {"ON", "SOL", "SAG"};

// ---------------- yardımcılar ----------------
void taraf(int rp, int lp, int v, bool ters) {
  if (ters) v = -v;
  if (v > 0) { analogWrite(lp, 0); analogWrite(rp, v); }
  else if (v < 0) { analogWrite(rp, 0); analogWrite(lp, -v); }
  else { analogWrite(rp, 0); analogWrite(lp, 0); }
}
void sur(int sol, int sag) { taraf(SOL_RPWM, SOL_LPWM, sol, SOL_TERS); taraf(SAG_RPWM, SAG_LPWM, sag, SAG_TERS); }
void role(bool cek) { digitalWrite(ROLE, (ROLE_LOW_TETIK ? !cek : cek) ? HIGH : LOW); }

char oku() {                       // bir harf bekler (satır sonlarını atlar)
  while (true) {
    while (!Serial.available()) {}
    char c = Serial.read();
    if (c != '\n' && c != '\r' && c != ' ') return c;
  }
}
void temizle() { delay(30); while (Serial.available()) Serial.read(); }
bool evet() { Serial.print(F("  -> (e/h): ")); char c = oku(); temizle(); Serial.println(c); return c == 'e' || c == 'E'; }
void enter() { Serial.println(F("  Hazır olunca herhangi bir harf yazıp Enter'a bas...")); oku(); temizle(); }

long olc(int t, int e) {
  digitalWrite(t, LOW); delayMicroseconds(3);
  digitalWrite(t, HIGH); delayMicroseconds(10);
  digitalWrite(t, LOW);
  unsigned long s = pulseIn(e, HIGH, 25000UL);
  return s == 0 ? -1 : (long)(s / 58);
}

void menu() {
  Serial.println();
  Serial.println(F("========== ALTAY RS-1 DEVRE TESTİ =========="));
  Serial.println(F(" 1 : Motor yön testi (tekerler havada!)"));
  Serial.println(F(" 2 : Ultrasonik sensörler"));
  Serial.println(F(" 3 : Kapı sensörü (reed)"));
  Serial.println(F(" 4 : Solenoid kilit"));
  Serial.println(F(" 5 : Bluetooth (HC-06)"));
  Serial.println(F(" 6 : Hız ayarı ve en düşük güç bulma (tekerler havada!)"));
  Serial.println(F(" 0 : 1'den 5'e hepsini sırayla yap"));
  Serial.print(F("Seçim: "));
}

// ---------------- 1) motor yönleri ----------------
bool motorAdim(const __FlashStringHelper* ne, int sol, int sag) {
  Serial.print(F("  ")); Serial.println(ne);
  delay(800); sur(sol, sag); delay(2000); sur(0, 0);
  return evet();
}
void testMotor() {
  Serial.print(F("\n[1] MOTOR YÖN TESTİ  (güç ")); Serial.print(pwm); Serial.println(F(")"));
  Serial.println(F("  Robotu tekerler havada kalacak şekilde bir kutunun üstüne koy."));
  enter();
  bool a = motorAdim(F("SOL taraftaki iki teker İLERİ dönüyor mu? (sürücü gözüyle sol)"), pwm, 0);
  bool b = motorAdim(F("SAĞ taraftaki iki teker İLERİ dönüyor mu?"), 0, pwm);
  bool c = motorAdim(F("Dört teker birlikte İLERİ dönüyor mu?"), pwm, pwm);
  bool d = motorAdim(F("Dört teker birlikte GERİ dönüyor mu?"), -pwm, -pwm);
  bool e = motorAdim(F("Robot yerinde SOLA dönecek şekilde mi? (sol tekerler geri, sağ tekerler ileri)"), -pwm, pwm);
  Serial.println(F("  --- SONUÇ ---"));
  if (a && b && c && d && e) Serial.println(F("  TAMAM: Motor yönleri doğru."));
  else {
    if (!a) Serial.println(F("  SOL taraf yanlış: Sol teker hiç dönmediyse sol IBT-2'nin RPWM (D3), LPWM (D9), R_EN (D2), L_EN (D4) kablolarını kontrol et. Ters döndüyse altay_nano.ino'da SOL_TERS'i değiştir."));
    if (!b) Serial.println(F("  SAĞ taraf yanlış: Sağ teker hiç dönmediyse sağ IBT-2'nin RPWM (D5), LPWM (D6), R_EN (D7), L_EN (D8) kablolarını kontrol et. Ters döndüyse SAG_TERS'i değiştir."));
    if (a && b && !e) Serial.println(F("  Sola dönüş ters: Sol ve sağ IBT-2 yer değiştirmiş olabilir. altay_nano.ino'da DONUS_TERS'i true yap."));
    if (a && b && (!c || !d)) Serial.println(F("  Tek tek doğru ama birlikte yanlış: Bir taraftaki iki motordan biri ters bağlı olabilir, o motorun iki kablosunu yer değiştir."));
  }
}

// ---------------- 2) ultrasonik ----------------
void testSensor() {
  Serial.println(F("\n[2] ULTRASONİK SENSÖRLER"));
  Serial.println(F("  Önce 4 saniye hepsinin okuduğu değerler yazılacak (--- = yankı yok)."));
  for (int t = 0; t < 12; t++) {
    for (int i = 0; i < 3; i++) {
      long d = olc(TRIG[i], ECHO[i]);
      Serial.print(F("  ")); Serial.print(AD[i]); Serial.print('=');
      if (d < 0) Serial.print(F("---")); else { Serial.print(d); Serial.print(F(" cm")); }
      delay(35);
    }
    Serial.println(); delay(200);
  }
  bool hepsi = true;
  for (int i = 0; i < 3; i++) {
    Serial.print(F("  Elini ")); Serial.print(AD[i]); Serial.println(F(" sensörün tam önüne, yaklaşık 15 cm uzağa tut."));
    enter();
    int iyi = 0; long top = 0;
    for (int k = 0; k < 10; k++) { long d = olc(TRIG[i], ECHO[i]); if (d > 5 && d < 35) { iyi++; top += d; } delay(60); }
    if (iyi >= 6) { Serial.print(F("  TAMAM: ")); Serial.print(AD[i]); Serial.print(F(" sensör ortalama ")); Serial.print(top / iyi); Serial.println(F(" cm okudu.")); }
    else {
      hepsi = false;
      Serial.print(F("  SORUN: ")); Serial.print(AD[i]);
      Serial.println(F(" sensör elini görmedi. VCC (5V), GND, TRIG ve ECHO kablolarını kontrol et. Sensörün gözleri kutunun deliğine tam oturmalı, kenara değmemeli."));
    }
  }
  if (hepsi) Serial.println(F("  Üç sensör de çalışıyor."));
}

// ---------------- 3) reed ----------------
void testReed() {
  Serial.println(F("\n[3] KAPI SENSÖRÜ"));
  Serial.println(F("  Mıknatısı sensörden UZAKLAŞTIR (kapak açık gibi)."));
  enter();
  bool acik = digitalRead(KAPAK) == HIGH;
  Serial.print(F("  Okunan: ")); Serial.println(acik ? F("AÇIK") : F("KAPALI"));
  Serial.println(F("  Şimdi mıknatısı sensöre YAKLAŞTIR (1 cm'den az, kapak kapalı gibi)."));
  enter();
  bool kapali = digitalRead(KAPAK) == LOW;
  Serial.print(F("  Okunan: ")); Serial.println(kapali ? F("KAPALI") : F("AÇIK"));
  if (acik && kapali) Serial.println(F("  TAMAM: Kapı sensörü doğru çalışıyor."));
  else if (!acik && !kapali) Serial.println(F("  TERS: Sensör ters çalışıyor (normalde kapalı tip). altay_nano.ino'da kapak okumasını tersine çevirmek gerekir, bana yaz."));
  else if (!acik) Serial.println(F("  SORUN: Mıknatıs uzaktayken de KAPALI okuyor. Sensörün iki kablosu birbirine ya da GND'ye değiyor olabilir."));
  else Serial.println(F("  SORUN: Mıknatıs yakınken de AÇIK okuyor. Kabloların A5 ve GND'de olduğunu, mıknatısın doğru yüze yaklaştığını kontrol et."));
}

// ---------------- 4) kilit ----------------
void testKilit() {
  Serial.println(F("\n[4] SOLENOİD KİLİT"));
  Serial.println(F("  Röle 1 saniye çekecek: röledeki ışık yanmalı, solenoidin dili içeri çekilmeli."));
  enter();
  role(true); delay(1000); role(false);
  Serial.println(F("  Röle tık sesi geldi ve ışığı yandı mı?"));
  bool r = evet();
  Serial.println(F("  Solenoidin dili içeri çekildi mi?"));
  bool s = evet();
  if (r && s) Serial.println(F("  TAMAM: Kilit devresi çalışıyor."));
  else if (!r) Serial.println(F("  SORUN: Röle çekmiyor. Röle IN kablosu A4'te mi, VCC 5V'ta, GND ortak GND'de mi kontrol et. Kartta H/L seçici varsa L'de olmalı."));
  else Serial.println(F("  SORUN: Röle çekiyor ama solenoid çekmiyor. Akünün + ucu rölenin COM ucunda, solenoidin kırmızısı NO ucunda, solenoidin siyahı akünün - ucunda mı kontrol et. Akü anahtarı açık olmalı."));
}

// ---------------- 5) bluetooth ----------------
void testBt() {
  Serial.println(F("\n[5] BLUETOOTH"));
  Serial.println(F("  Laptopta surucu_kol.py'yi çalıştır. 15 saniye boyunca kolu oynat."));
  Serial.println(F("  Python ekranında Ön: 11 cm, Sol: 22 cm, Sağ: 33 cm görürsen Nano'dan laptopa yön de çalışıyor demektir."));
  enter();
  unsigned long t0 = millis(), son = 0; int n = 0; bool gordu[5] = {0, 0, 0, 0, 0};
  const char harf[5] = {'F', 'B', 'L', 'R', 'S'};
  while (millis() - t0 < 15000) {
    while (bt.available()) {
      char c = bt.read(); n++;
      for (int k = 0; k < 5; k++) if (c == harf[k]) gordu[k] = true;
      if (c != 'S') { Serial.print(c); }
    }
    if (millis() - son > 250) { son = millis(); bt.print("D,11,22,33,1,0\n"); }
  }
  Serial.println();
  Serial.print(F("  Gelen harf sayısı: ")); Serial.println(n);
  Serial.print(F("  Görülen komutlar: "));
  for (int k = 0; k < 5; k++) if (gordu[k]) { Serial.print(harf[k]); Serial.print(' '); }
  Serial.println();
  if (n == 0) Serial.println(F("  SORUN: Hiç harf gelmedi. HC-06'nın TXD'si D10'da, RXD'si D11'de, VCC 5V'ta mı? Python 'BAĞLANTI BAŞARILI' yazdı mı?"));
  else if (gordu[0] && gordu[2] && gordu[3] && gordu[4]) Serial.println(F("  TAMAM: Laptoptan Nano'ya komutlar geliyor."));
  else Serial.println(F("  Harf geliyor ama bazı yönler görülmedi: kolu dört yöne de ittiğinden emin ol."));
  Serial.println(F("  Python ekranında 11 / 22 / 33 sayılarını gördün mü?"));
  if (evet()) Serial.println(F("  TAMAM: Nano'dan laptopa da veri gidiyor."));
  else Serial.println(F("  SORUN: Laptop Nano'yu duymuyor. HC-06'nın RXD kablosu D11'de mi kontrol et."));
}

// ---------------- 6) hız ayarı ----------------
void testHiz() {
  Serial.println(F("\n[6] HIZ AYARI  (tekerler havada!)"));
  Serial.println(F("  Komutlar (yazıp Enter):  w ileri  s geri  a sol  d sağ  x dur  + güç artır  - güç azalt"));
  Serial.println(F("                          m en düşük gücü bul   q menüye dön"));
  Serial.println(F("  Hareket 3 saniye sürer ve kendiliğinden durur."));
  while (true) {
    Serial.print(F("  güç=")); Serial.print(pwm); Serial.print(F(" (%")); Serial.print(pwm * 100L / 255); Serial.print(F(")  komut: "));
    char c = oku(); temizle(); Serial.println(c);
    int sl = 0, sg = 0;
    if (c == 'q') { sur(0, 0); return; }
    if (c == '+') { pwm = min(255, pwm + 10); continue; }
    if (c == '-') { pwm = max(0, pwm - 10); continue; }
    if (c == 'x') { sur(0, 0); continue; }
    if (c == 'm') {
      Serial.println(F("  Güç 0'dan yavaşça artacak. Dört teker de dönmeye BAŞLAYINCA herhangi bir harf yazıp Enter'a bas."));
      int v = 0;
      while (v <= 255 && !Serial.available()) { sur(v, v); Serial.print(F("  ")); Serial.println(v); v += 5; delay(400); }
      sur(0, 0); temizle();
      Serial.print(F("  Tekerler yaklaşık ")); Serial.print(v); Serial.println(F(" gücünde dönmeye başladı."));
      Serial.print(F("  altay_nano.ino'da MIN_PWM = ")); Serial.print(v + 10); Serial.println(F(" yapabilirsin (biraz pay bırakıldı)."));
      continue;
    }
    if (c == 'w') { sl = pwm; sg = pwm; }
    else if (c == 's') { sl = -pwm; sg = -pwm; }
    else if (c == 'a') { sl = -pwm; sg = pwm; }
    else if (c == 'd') { sl = pwm; sg = -pwm; }
    else continue;
    sur(sl, sg);
    unsigned long t0 = millis();
    while (millis() - t0 < 3000 && !Serial.available()) {}
    sur(0, 0); temizle();
  }
}

void setup() {
  role(false); pinMode(ROLE, OUTPUT); role(false);
  int p[] = {SOL_R_EN, SOL_RPWM, SOL_LPWM, SOL_L_EN, SAG_RPWM, SAG_LPWM, SAG_R_EN, SAG_L_EN};
  for (int x : p) { pinMode(x, OUTPUT); digitalWrite(x, LOW); }
  digitalWrite(SOL_R_EN, HIGH); digitalWrite(SOL_L_EN, HIGH); digitalWrite(SAG_R_EN, HIGH); digitalWrite(SAG_L_EN, HIGH);
  for (int i = 0; i < 3; i++) { pinMode(TRIG[i], OUTPUT); digitalWrite(TRIG[i], LOW); pinMode(ECHO[i], INPUT); }
  pinMode(KAPAK, INPUT_PULLUP);
  Serial.begin(115200);
  bt.begin(9600);
  sur(0, 0);
  delay(300);
  menu();
}

void loop() {
  char c = oku(); temizle(); Serial.println(c);
  switch (c) {
    case '1': testMotor(); break;
    case '2': testSensor(); break;
    case '3': testReed(); break;
    case '4': testKilit(); break;
    case '5': testBt(); break;
    case '6': testHiz(); break;
    case '0': testMotor(); testSensor(); testReed(); testKilit(); testBt(); break;
  }
  sur(0, 0); role(false);
  menu();
}
