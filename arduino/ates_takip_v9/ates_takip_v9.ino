#include <Servo.h>

// ================== PINLER ==================
const int ENA = 5, IN1 = 4, IN2 = 7;   // sağ motor
const int IN3 = 8, IN4 = 12, ENB = 6;  // sol motor
const int TRIG = 2, ECHO = 3;
const int ALEV_PIN = 11;         // alev sensörü DO çıkışı
const int SERVO_PIN = 9, POMPA_PIN = 10;

// ================== HIZLAR ==================
const int MOTOR_HIZI    = 200;  // düz giderken
const int DONUS_HIZI    = 180;  // palet dönüşü (arama ve engelden kaçış)
const int DUZELTME_HIZI = 170;  // ateşi ortalarken yapılan küçük dönüşler

// ================== RASPBERRY PI ==================
// Pi (fire_detector_v3.py) her karede bir satır gönderir:
//   A,<x>   ateş var. x = ateşin yatay konumu: -1 en sol, 0 orta, +1 en sağ (örnek: A,-0.35)
//   Y       ateş yok
// Pi ateşin büyüklüğünü göndermiyor. Ateşe varıldığını ultrasonik mesafe ile anlıyoruz:
// ateş ortadayken önde bir şey ATES_MESAFESI kadar yakınsa, o şey ateştir.
const long  BAUD              = 9600;   // fire_detector_v3.py --baud varsayılanı ile aynı olmalı
const float ORTALAMA_TOLERANS = 0.25;   // |x| bundan küçükse ateş ortada sayılır
const float YOLDA_TOLERANS    = 0.40;   // giderken ateş bu kadar kayarsa durup yeniden ortalar
const bool  X_TERS            = false;  // araç ateşin TERS yönüne dönüyorsa true yapın
const int   ATES_MESAFESI     = 20;     // cm, ateş ortadayken önde bu kadar yakın bir şey varsa durur ve su sıkar
const int   DUZELTME_MIN_MS   = 80;     // ateş merkeze yakınken ortalama dönüşü süresi
const int   DUZELTME_MAX_MS   = 180;    // ateş kenardayken ortalama dönüşü süresi
const int   YERLESME_MS       = 400;    // araç durduktan sonra kameranın oturması için bekleme
const unsigned long ATES_BEKLEME_MS = 5000;  // durunca ateş için en fazla bu kadar bakar, sonra sağa döner
const unsigned long ATES_KAYIP_MS   = 500;   // bu kadar A gelmezse ateş yok sayılır
const unsigned long PI_YOK_MS       = 2000;  // bu kadar hiç mesaj gelmezse Pi yok sayılır, araç bekler
const unsigned long TELEMETRI_MS    = 1000;  // Pi'ye "T,..." durum satırı gönderme aralığı (web arayüzünde görünür)

// ================== ARAMA ==================
const int ARAMA_DONUS_SURESI = 250;    // ms, her arama adımındaki sağa dönüş (kameranın görüş açısından küçük olsun)

// ================== ENGEL ==================
const int ENGEL_MESAFESI      = 30;    // cm, araç engele bu kadar kala durur (geç duruyorsa artırın)
const int ACIL_DURMA_MESAFESI = 10;    // cm, 30 cm ilerlerken bu kadar yaklaşırsa durur
const int DONUS_SURESI        = 400;   // ms, engelden kaçarken boş tarafa dönüş
const int ILERI_30CM_SURESI   = 1000;  // ms, aracın 30 cm gittiği süreye göre ayarlayın

// ================== SERVO ==================
const int SERVO_ORTA    = 45;
const int SERVO_SAG     = 15;   // 30 derece sağ
const int SERVO_SOL     = 75;   // 30 derece sol
const int SERVO_ADIM_MS = 15;   // her derece arası bekleme, büyüdükçe servo yavaşlar
const int BEKLEME       = 800;  // adımlar arası duraklama (ms)

// ================== ALEV SENSÖRÜ ==================
// Bu modül alev görünce DO = 0 (LOW) verir. Tersiyse HIGH yapın.
const int ALEV_VAR_DEGERI = LOW;

// ================== POMPA ==================
// D10 Servo kütüphanesi yüzünden PWM veremez, pompa sadece açık/kapalı çalışır.
const unsigned long POMPA_MAX_MS  = 8000;  // pompa en fazla bu kadar çalışır
const unsigned long SONME_ONAY_MS = 1500;  // ateş bu kadar görünmezse söndü sayılır

// Bilgi mesajları Pi'nin ekranında "[arduino] ..." olarak görünür.
const bool DEBUG = true;

// ================== DEĞİŞKENLER ==================
Servo servo;
int servoAci = SERVO_ORTA;
int yakinOkumaSayaci = 0;
long sonMesafe = 0;
bool pompaAcik = false;
bool alevYakalandi = false;  // alev sensörü algıladı: araç durur, sıradaki adım SONDUR
int sonDuzeltmeYonu = 0;     // son ortalama dönüşü: 1 sağ, -1 sol, 0 yok
float duzeltmeOlcek = 1.0;   // taşma olunca küçülür

enum Durum { ARA, ORTALA, ILERI, ENGEL, SONDUR, BITTI };
Durum durum = ARA;
const char *DURUM_ADI[] = { "ARA", "ORTALA", "ILERI", "ENGEL", "SONDUR", "BITTI" };

char satir[32];
byte satirUzunluk = 0;
bool satirAt = false;
bool atesVar = false;
float atesX = 0;           // -1 sol, 0 orta, +1 sağ
unsigned long sonAtesZamani = 0;
unsigned long sonMesajZamani = 0;
unsigned long sonTelemetri = 0;

bool alevSensoru();
void dur();

void bilgi(const char *yazi) {
  if (DEBUG) Serial.println(yazi);
}

// ================== RASPBERRY PI İLE HABERLEŞME ==================
void satirIsle() {
  satir[satirUzunluk] = '\0';
  if (satir[0] == 'Y' && satirUzunluk == 1) {
    atesVar = false;
    sonMesajZamani = millis();
  } else if (satir[0] == 'A' && satir[1] == ',') {
    float x = atof(satir + 2);
    if (x < -1.0 || x > 1.0) return;   // mantıksız değer
    atesX = X_TERS ? -x : x;
    atesVar = true;
    sonAtesZamani = sonMesajZamani = millis();
  }
}

// Gelen karakterleri okur, satır tamamlanınca işler. Bekletmez.
void seriOku() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (!satirAt && satirUzunluk > 0) satirIsle();
      satirUzunluk = 0;
      satirAt = false;
    } else if (satirUzunluk < sizeof(satir) - 1) {
      satir[satirUzunluk++] = c;
    } else {
      satirAt = true;  // çok uzun satır, sonuna kadar at
    }
  }
}

// Pi'ye her saniye durum satırı (Pi bunu web arayüzünde "Arduino" olarak gösterir): T,<durum>,<mesafe cm>,<pompa 0/1>
void telemetri() {
  if (millis() - sonTelemetri < TELEMETRI_MS) return;
  sonTelemetri = millis();
  Serial.print("T,");
  Serial.print(DURUM_ADI[durum]);
  Serial.print(',');
  Serial.print(sonMesafe);
  Serial.print(',');
  Serial.println(pompaAcik ? 1 : 0);
}

// delay() yerine kullanılır: beklerken Pi'yi dinlemeye ve telemetriye devam eder.
void bekle(unsigned long ms) {
  unsigned long basla = millis();
  do {
    seriOku();
    telemetri();
    // Alev sensörü hangi aşamada olursa olsun alevi görürse araç hemen durur.
    if (durum != SONDUR && !alevYakalandi && alevSensoru()) {
      alevYakalandi = true;
      dur();
    }
  } while (millis() - basla < ms);
}

bool piVar() { return millis() - sonMesajZamani < PI_YOK_MS; }
bool alevSensoru() { return digitalRead(ALEV_PIN) == ALEV_VAR_DEGERI; }
bool atesGoruluyor() { return atesVar && millis() - sonAtesZamani < ATES_KAYIP_MS; }

// Araç dururken kameraya bakar. Kamera oturduktan sonra gelen bir A varsa true.
bool atesiKontrolEt() {
  bekle(YERLESME_MS);
  unsigned long basla = millis();
  atesVar = false;  // hareket sırasındaki eski bilgiyi kullanma
  while (millis() - basla < ATES_BEKLEME_MS) {
    bekle(10);
    if (atesVar) return true;
  }
  return false;
}

// ================== MOTORLAR ==================
void motorlar(int sagYon, int solYon, int hiz) {
  if (alevYakalandi) { sagYon = 0; solYon = 0; hiz = 0; }  // alev bulundu: hareket yok
  // yön: 1 ileri, -1 geri, 0 dur
  digitalWrite(IN1, sagYon == -1); digitalWrite(IN2, sagYon == 1);
  digitalWrite(IN3, solYon == -1); digitalWrite(IN4, solYon == 1);
  analogWrite(ENA, sagYon ? hiz : 0);
  analogWrite(ENB, solYon ? hiz : 0);
}

void ileriGit() { motorlar(1, 1, MOTOR_HIZI); }
void dur()      { motorlar(0, 0, 0); }
void sagaDon()  { motorlar(1, -1, DONUS_HIZI); }  // test 05.12: yonler ters ciktigi icin degistirildi
void solaDon()  { motorlar(-1, 1, DONUS_HIZI); }

void pompa(bool acik) {
  pompaAcik = acik;
  digitalWrite(POMPA_PIN, acik ? HIGH : LOW);
}

// ================== MESAFE VE SERVO ==================
long mesafeOlc() {
  digitalWrite(TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long sure = pulseIn(ECHO, HIGH, 30000UL);
  if (sure == 0) sonMesafe = 500;  // yankı yok = önü çok açık
  else sonMesafe = sure / 58;
  return sonMesafe;
}

void servoYavas(int hedef) {
  while (servoAci != hedef) {
    servoAci += (hedef > servoAci) ? 1 : -1;
    servo.write(servoAci);
    bekle(SERVO_ADIM_MS);
  }
}

long bakVeOlc(int aci) {
  servoYavas(aci);
  bekle(BEKLEME);
  return mesafeOlc();
}

// ================== DURUMLAR ==================

// Ateş arar: önce olduğu yere bakar, göremezse sağa palet dönüşü yapar.
void araAdimi() {
  dur();
  if (!piVar()) {           // Pi henüz açılmadı veya kablo çıktı: dönmeden bekle
    bekle(200);
    return;
  }
  if (atesiKontrolEt()) {
    bilgi("Ates bulundu, ortalaniyor");
    sonDuzeltmeYonu = 0; duzeltmeOlcek = 1.0;
    durum = ORTALA;
    return;
  }
  bilgi("Ates yok, saga donuluyor");
  sagaDon();
  bekle(ARAMA_DONUS_SURESI);
  dur();
}

// Ateşi görüntünün ortasına getirir.
void ortalaAdimi() {
  dur();
  if (!atesiKontrolEt()) {
    bilgi("Ates kayboldu, tekrar araniyor");
    durum = ARA;
    return;
  }
  if (fabs(atesX) <= ORTALAMA_TOLERANS) {
    bilgi("Ates ortada, ileri");
    sonDuzeltmeYonu = 0; duzeltmeOlcek = 1.0;
    yakinOkumaSayaci = 0;
    durum = ILERI;
    return;
  }
  // Ateş geçen adıma göre öbür tarafa geçtiyse fazla dönmüşüz: dönüşü yarıya indir.
  int yon = (atesX > 0) ? 1 : -1;
  if (sonDuzeltmeYonu != 0 && yon != sonDuzeltmeYonu) {
    duzeltmeOlcek = max(0.3, duzeltmeOlcek * 0.5);
  }
  sonDuzeltmeYonu = yon;
  int sure = (DUZELTME_MIN_MS + fabs(atesX) * (DUZELTME_MAX_MS - DUZELTME_MIN_MS)) * duzeltmeOlcek;
  if (sure < DUZELTME_MIN_MS) sure = DUZELTME_MIN_MS;
  if (yon > 0) motorlar(1, -1, DUZELTME_HIZI);  // ateş sağda, sağa dön
  else         motorlar(-1, 1, DUZELTME_HIZI);  // ateş solda, sola dön
  bekle(sure);
  dur();
  bekle(150);  // aracın kayması bitsin
}

// Ateşe doğru düz gider. Önde bir şey çıkarsa ateş mi engel mi karar verir.
void ileriAdimi() {
  if (!atesGoruluyor()) {
    dur();
    bilgi("Giderken ates kayboldu");
    durum = ARA;
    return;
  }
  if (fabs(atesX) > YOLDA_TOLERANS) {   // ateş yana kaydı: durup yeniden ortala
    dur();
    durum = ORTALA;
    return;
  }

  long mesafe = mesafeOlc();
  if (mesafe <= ENGEL_MESAFESI) yakinOkumaSayaci++;
  else yakinOkumaSayaci = 0;

  if (yakinOkumaSayaci >= 2) {
    if (fabs(atesX) <= ORTALAMA_TOLERANS) {
      // Ateş hâlâ görünüyor ve tam önde: öndeki şey ateşin kendisi (veya altlığı).
      // Engel olsaydı ateşi kapatırdı. ATES_MESAFESI'ne kadar yaklaş, sonra sık.
      if (mesafe <= ATES_MESAFESI) {
        dur();
        yakinOkumaSayaci = 0;
        bilgi("Atese varildi");
        durum = SONDUR;
        return;
      }
    } else {
      dur();
      yakinOkumaSayaci = 0;
      durum = ENGEL;
      return;
    }
  }

  ileriGit();
  bekle(40);
}

// Engelden kaçar: sağa sola bakar, boş tarafa döner, ~30 cm gider, sonra tekrar ateş arar.
void engelAdimi() {
  dur();
  bilgi("Engel var");
  bekle(BEKLEME);
  long sag = bakVeOlc(SERVO_SAG);
  long sol = bakVeOlc(SERVO_SOL);
  servoYavas(SERVO_ORTA);
  bekle(BEKLEME);

  if (sag <= ENGEL_MESAFESI && sol <= ENGEL_MESAFESI) {
    // İki taraf da kapalı: ilerlemeden sağa dönüp yeniden ara
    sagaDon();
    bekle(DONUS_SURESI * 2);
    dur();
    durum = ARA;
    return;
  }

  if (sag >= sol) sagaDon();
  else solaDon();
  bekle(DONUS_SURESI);
  dur();
  bekle(BEKLEME);

  // Yaklaşık 30 cm ilerle, yolda engel çıkarsa erken dur
  unsigned long basla = millis();
  ileriGit();
  while (millis() - basla < ILERI_30CM_SURESI) {
    if (mesafeOlc() <= ACIL_DURMA_MESAFESI) break;
    bekle(40);
  }
  dur();
  durum = ARA;
}

// Pompayı çalıştırır, ateş sönene kadar (veya en fazla POMPA_MAX_MS) sıkar.
void sondurAdimi() {
  alevYakalandi = false;
  dur();
  bilgi("Pompa acik");
  pompa(true);
  unsigned long basla = millis();
  unsigned long sonAlev = millis();
  while (millis() - basla < POMPA_MAX_MS) {
    bekle(10);
    if (alevSensoru()) sonAlev = millis();
    // hem alev sensörü hem kamera ateşi SONME_ONAY_MS boyunca görmediyse söndü
    if (millis() - sonAlev > SONME_ONAY_MS && millis() - sonAtesZamani > SONME_ONAY_MS) break;
  }
  pompa(false);
  bilgi("Pompa kapali");

  bekle(1000);
  if (alevSensoru() || atesiKontrolEt()) durum = ORTALA;  // hâlâ yanıyorsa tekrar ortala ve sık
  else durum = BITTI;
}

// ================== ANA PROGRAM ==================
void setup() {
  Serial.begin(BAUD);
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(TRIG, OUTPUT); pinMode(ECHO, INPUT);
  pinMode(ALEV_PIN, INPUT);
  pinMode(POMPA_PIN, OUTPUT); pompa(false);  // pompa kapalı

  dur();
  servo.attach(SERVO_PIN);
  servo.write(SERVO_ORTA);
  bekle(3000);
}

void loop() {
  seriOku();
  telemetri();
  if (alevYakalandi || (durum != SONDUR && alevSensoru())) {
    alevYakalandi = true;
    dur();
    bilgi("Alev sensoru alev gordu, sulaniyor");
    durum = SONDUR;
  }
  switch (durum) {
    case ARA:    araAdimi();    break;
    case ORTALA: ortalaAdimi(); break;
    case ILERI:  ileriAdimi();  break;
    case ENGEL:  engelAdimi();  break;
    case SONDUR: sondurAdimi(); break;
    case BITTI:  dur(); bekle(100); break;  // görev tamam, araç bekler
  }
}
