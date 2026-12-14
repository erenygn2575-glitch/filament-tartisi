/*
  Filament Tartisi - Firmware
  ESP32 DevKit (Arduino IDE kart secimi: "ESP32 Dev Module")

  Donanim:
    HX711   (yuk hucresi ADC)  - kendi pinleri, SPI degil
    RC522   (RFID okuyucu)     - donanim SPI (VSPI)
    SSD1306 128x64 OLED        - ayni donanim SPI hatti, kendi CS/DC/RST'i
    TARE butonu                - INPUT_PULLUP, kenar algilama

  Akis:
    1. Acilis: SPI -> OLED -> LittleFS -> HX711 -> RC522 -> WiFi -> kalibrasyon -> tare
    2. RFID etiketi bekle
    3. Etiket okununca UID al, agirlik kararli olana kadar olc
    4. Negatif olcum -> hata ekrani, buluta yazma yok
    5. GET makaralar/<UID>:
         dokuman varsa -> brutGram + sonTartim PATCH (updateMask ile)
         dokuman yoksa -> ogretme modu, yeni dokuman acilir (siraNo = max+1)
    6. WiFi/Firestore yoksa olcum LittleFS'e yedeklenir, baglanti gelince gonderilir
    7. Ayni etiket cekilene kadar yeni olcum yapilmaz

  Gerekli kutuphaneler:
    HX711 (bogde), MFRC522, Adafruit GFX Library, Adafruit SSD1306

  CRASH TESPITI:
    - OLED nesnesi artik global degil; setup() icinde, Serial ve SPI hazir
      olduktan SONRA heap'te olusturuluyor (Adafruit_SSD1306* ekran).
    - Her kurulum adimindan once seri porta "[ADIM] n/9 ..." satiri basiliyor
      ve Serial.flush() ile bosaltiliyor. Cihaz core dump atarsa seri monitorde
      gorunen SON [ADIM] satiri, cokmenin hangi adimda oldugunu birebir gosterir.
    - Acilista esp_reset_reason() basiliyor: 1=guc verildi, 3=yazilim reset,
      4=panic/exception, 5=interrupt WDT, 6=task WDT, 7=diger WDT, 8=deep sleep,
      9=brownout. Bir onceki cokme turunu bu sayi soyler.
*/

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <LittleFS.h>
#include <SPI.h>
#include <MFRC522.h>
#include "HX711.h"
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <esp_system.h>
#include <time.h>
#include <new>

// ============================================================
// AYARLAR - kendi bilgilerini gir
// ============================================================
const char* WIFI_SSID  = "WIFI_ADINIZ";
const char* WIFI_SIFRE = "WIFI_SIFRENIZ";

const char* FIREBASE_PROJE   = "PROJE_ID";
const char* FIREBASE_API_KEY = "FIREBASE_API_KEY_BURAYA";

// Firestore'a "sonAlan" olarak yazilir
const char* SON_ALAN = "Eren";

// Firestore'daki ayarlar/sistem dokumani okunamazsa bu deger kullanilir.
// panel.html > KALIBRASYON_VARSAYILAN ile ayni olmali.
const float KALIBRASYON = 437.0;

// WiFi verici cikis gucu. Varsayilan 19.5 dBm tepe akimi ~350-500 mA'e cikarir
// ve zayif beslemede brownout resetine yol acar. Dusuk guc bu tepeyi kirpar.
// Sinyal yetmezse kademeli yukselt: 13dBm -> 15dBm -> 17dBm -> 19_5dBm.
const wifi_power_t WIFI_TX_GUC = WIFI_POWER_11dBm;

// ============================================================
// PIN HARITASI - ESP32 DevKit (GPIO numarasi)
// ============================================================

// HX711 (yazilim protokolu, SPI hattina dahil degil)
const int HX711_DT  = 16;
const int HX711_SCK = 17;

// Ortak donanim SPI hatti (VSPI) - RC522 ve OLED birlikte kullaniyor
#define SPI_SCK   18
#define SPI_MISO  19
#define SPI_MOSI  23

// RC522'ye ozel pinler
#define RC522_SS   5
#define RC522_RST  27     // DIKKAT: OLED RST (25) ile karistirma

// OLED'e ozel pinler (CLK ve MOSI RC522 ile ortak)
#define OLED_CS   15
#define OLED_DC   26
#define OLED_RST  25      // DIKKAT: RC522 RST (27) ile karistirma

// TARE butonu - eski kartta GPIO15 idi, orasi artik OLED CS oldugu icin tasindi
#define TARE_BUTON 4

// ============================================================
// SABITLER
// ============================================================
const int EKRAN_GENISLIK  = 128;
const int EKRAN_YUKSEKLIK = 64;

// Cift renkli panel: ust 16 piksel sari (baslik), alt 48 piksel mavi (detay)
const int BASLIK_Y  = 4;    // sari bandin ortasi
const int DETAY_Y   = 20;   // mavi bandin ilk satiri
const int SATIR_YUK = 11;   // mavi banda 4 satir sigar: y = 20 / 31 / 42 / 53

const byte  TARE_ORNEK       = 20;     // acilis tare ortalama ornek sayisi
const byte  OLCUM_ORNEK      = 3;      // her okumada HX711 ortalama ornek sayisi
const float KARARLILIK_ESIGI = 2.0;    // art arda 3 okumanin max-min farki (g)
const float NEGATIF_ESIK     = -5.0;   // bunun altindaki olcum gecersiz sayilir

const unsigned long OLCUM_TIMEOUT_MS = 5000;   // kararlilik icin max bekleme
const unsigned long HX711_TIMEOUT_MS = 2000;   // acilista HX711 cevap bekleme
const unsigned long DONGU_BEKLEME_MS = 100;    // ana dongu nabiz araligi
const unsigned long OLCUM_EKRAN_MS   = 3000;   // olcum ekraninin kalma suresi
const unsigned long WIFI_BEKLEME_MS  = 15000;  // acilista WiFi bekleme
const unsigned long WIFI_KONTROL_MS  = 10000;  // baglanti kontrol araligi
const unsigned long HTTP_TIMEOUT_MS  = 8000;

const unsigned long AGIRLIK_TAZELEME_MS = 500;  // bekleme ekranindaki canli gram araligi

// --- Otomatik sifirlama (auto-zero tracking) ---
// Tarti bosken sicaklik/surunme yuzunden okuma yavasca kayiyor. Bu kayma
// SIFIR BANDI icinde kaldigi ve yeterince uzun sure KARARLI durdugu surece
// sifir noktasi sessizce tazeleniyor; boylece makara kaldirilinca ekran
// kendiliginden 0 g'a donuyor.
//
// Bant dar tutuldu: en hafif bos makara bile ~215 g (CLAUDE.md > dara).
// 30 g'lik bant hicbir makarayi kapsamaz, yani uzerinde makara dururken
// yanlislikla sifirlama olmaz.
const float OTO_SIFIR_BANDI       = 30.0;   // |okuma| bu degerin altindaysa aday
const float OTO_SIFIR_KARARLILIK  = 2.0;    // bu kadar oynarsa "kararli degil"
const unsigned long OTO_SIFIR_SURE_MS = 3000;  // bu kadar kararli kalirsa sifirla

const byte CEKILME_ONAY_SAYISI = 5;    // bu kadar ardisik "kart yok" -> etiket cekildi

const char* YEDEK_DOSYA     = "/yedek.txt";
const int   YEDEK_TUR_LIMIT = 20;      // tek turda gonderilecek max yedek satiri

const float FILAMENT_CAP_CM = 0.175;   // 1.75 mm

// ============================================================
// NESNELER
// ============================================================
HX711 olcek;
MFRC522 rfid(RC522_SS, RC522_RST);

// OLED artik GLOBAL NESNE DEGIL, heap'te tutulan bir pointer.
//
// Boylece acilis oncesi C++ statik kurulumu tamamen zararsiz hale geliyor:
// nesne ancak setup() icinde, Serial hazir olduktan ve SPI.begin() calistiktan
// SONRA olusuyor. Ayrilan bellek (1 KB cerceve tamponu) begin() icinde
// isteniyor ve basarisiz olursa nesne silinip cihaz ekransiz devam ediyor.
//
// Donanim SPI kullaniliyor (RC522 ile ayni hat). Yazilim SPI constructor'i bu
// kurulumda calismaz: kutuphane o modda CLK/MOSI'yi pinMode() ile duz GPIO'ya
// cevirir, ESP32'de bu islem pini SPI cevre biriminden koparir ve RC522 olur.
Adafruit_SSD1306* ekran = nullptr;

// ============================================================
// DURUM
// ============================================================
// oledHazir sadece "ekran != nullptr VE begin() basarili" durumunda true olur.
// Tum oled* fonksiyonlari once buna bakiyor, bu yuzden ekran yoksa hicbir
// yerde null pointer'a dokunulmuyor.
bool  oledHazir = false;
float aktifKalibrasyon = KALIBRASYON;

bool  etiketBekleniyor = false;   // true: onceki etiketin cekilmesi bekleniyor
byte  kartYokSayaci = 0;

unsigned long oledOlcumZamani = 0;   // 0 degilse olcum/hata ekrani gosteriliyor
unsigned long sonWifiKontrol  = 0;
bool  wifiOncekiDurum = false;

bool  butonOncekiSeviye = HIGH;

// Bekleme ekraninda gosterilen canli agirlik (etiket okutmadan, terazi gibi)
float anlikAgirlik = 0.0;
unsigned long sonAgirlikOkuma = 0;

// Otomatik sifirlamanin biriktirdigi duzeltme. Kutuphanenin kendi offset'ine
// dokunmak yerine burada tutuluyor: tum okumalar agirlikOku() uzerinden
// gectigi icin duzeltme her yerde tutarli uygulaniyor, ve TARE ile sifirlaniyor.
float sifirDuzeltme = 0.0;
float otoSifirReferans = 0.0;          // kararlilik penceresinin referans degeri
unsigned long otoSifirBaslangic = 0;   // ne zamandir kararli

// Bir onceki resetin sebebi. setup() basinda okunuyor, hem seri porta hem
// OLED'e yaziliyor - seri monitore bakilamayan durumda tek teshis kaynagi.
esp_reset_reason_t acilisSebebi = ESP_RST_UNKNOWN;

// Ekrana sigacak kisa metin (mavi bantta bir satir ~21 karakter).
const char* acilisSebebiKisa() {
  switch (acilisSebebi) {
    case ESP_RST_POWERON:  return "Guc verildi";
    case ESP_RST_SW:       return "Yazilim reset";
    case ESP_RST_PANIC:    return "COKME (panic)";
    case ESP_RST_INT_WDT:  return "WDT (int)";
    case ESP_RST_TASK_WDT: return "WDT (task)";
    case ESP_RST_WDT:      return "Watchdog";
    case ESP_RST_BROWNOUT: return "BROWNOUT!";
    case ESP_RST_EXT:      return "Harici reset";
    default:               return "Bilinmiyor";
  }
}

// Normal disi reset mi? (kullanicinin ekranda okumasi gereken durum)
bool acilisSebebiSorunlu() {
  return acilisSebebi == ESP_RST_PANIC    || acilisSebebi == ESP_RST_INT_WDT ||
         acilisSebebi == ESP_RST_TASK_WDT || acilisSebebi == ESP_RST_WDT     ||
         acilisSebebi == ESP_RST_BROWNOUT;
}

// ============================================================
// OLED YARDIMCILARI
// Kismi guncelleme yerine her ekranda clearDisplay + bastan yazim yapiliyor:
// satirlar farkli uzunlukta oldugu icin onceki ekrandan artik karakter kalmasin.
// ============================================================

// Ekrani temizler ve sari banda basligi yazar.
void oledBaslik(const String& baslik) {
  if (!oledHazir || !ekran) return;
  ekran->clearDisplay();
  ekran->setTextSize(1);
  ekran->setTextColor(SSD1306_WHITE);
  ekran->setCursor(0, BASLIK_Y);
  ekran->print(baslik);
}

// Mavi banda satir yazar (indeks 0-3).
void oledSatir(byte indeks, const String& metin) {
  if (!oledHazir || !ekran) return;
  ekran->setCursor(0, DETAY_Y + indeks * SATIR_YUK);
  ekran->print(metin);
}

void oledGoster() {
  if (!oledHazir || !ekran) return;
  ekran->display();
}

// Bekleme ekraninin alt satiri: WiFi durumu / sinyal seviyesi.
String wifiSatiri() {
  if (WiFi.status() == WL_CONNECTED) {
    return "WiFi: " + String(WiFi.RSSI()) + " dBm";
  }
  return "WiFi: YOK";
}

// Bekleme ekrani. Tartinin uzerindeki agirligi canli gosteriyor - etiket
// okutmadan da normal terazi gibi kullanilabilsin diye. Gram buyuk puntoda
// (setTextSize 2) cunku ekranin uzak mesafeden okunmasi gereken tek bilgisi bu.
void oledBekleme() {
  if (!oledHazir || !ekran) return;

  oledBaslik("HAZIR");

  ekran->setTextSize(2);
  ekran->setCursor(0, DETAY_Y);
  ekran->print(anlikAgirlik, 0);
  ekran->print(" g");
  ekran->setTextSize(1);          // sonraki satirlar normal punto

  oledSatir(2, "Etiketi okut...");
  oledSatir(3, wifiSatiri());
  oledGoster();
}

void oledOlcum(const String& uid, float gram, float metre,
               const String& malzeme, const String& renk, const String& durum) {
  oledBaslik(uid);

  String satir = String(gram, 0) + " g";
  if (metre >= 0) satir += "  " + String(metre, 1) + " m";
  oledSatir(0, satir);

  String bilgi = malzeme;
  if (renk.length() > 0) {
    if (bilgi.length() > 0) bilgi += " ";
    bilgi += renk;
  }
  if (bilgi.length() == 0) bilgi = "Bilgi okunamadi";
  oledSatir(1, bilgi);

  oledSatir(2, durum);
  oledGoster();
}

// Ogretme modu ekrani. Olculen gram da gosteriliyor: kullanici tartinin
// gercekten olctugunu gormeli, aksi halde "tartmadi mi?" diye tereddut ediyor.
// Dara henuz bilinmedigi icin bu BRUT agirlik; net ve kalan metre panelde
// dara girildikten sonra hesaplaniyor.
void oledYeniMakara(const String& uid, int siraNo, float gram) {
  oledBaslik("YENI MAKARA");
  oledSatir(0, "Sira No: " + String(siraNo));
  oledSatir(1, String(gram, 0) + " g (brut)");
  oledSatir(2, "Panelden duzenle");
  oledSatir(3, uid);
  oledGoster();
}

void oledNegatifHata() {
  oledBaslik("HATA: Negatif");
  oledSatir(0, "TARE gerekli");
  oledSatir(1, "Platformu bosalt");
  oledGoster();
}

void oledMesaj(const String& baslik, const String& satir0, const String& satir1) {
  oledBaslik(baslik);
  oledSatir(0, satir0);
  if (satir1.length() > 0) oledSatir(1, satir1);
  oledGoster();
}

// Kurulum ekrani. Acilis ekraninin uzerine o anki adimi ve bir onceki
// resetin sebebini yazar. Cihaz bir adimda donarsa ekranda o adimin adi kalir,
// boylece seri monitor olmadan da nerede takildigi gorulur.
void oledKurulum(const char* adimMetni) {
  oledBaslik("FILAMENT TARTISI");
  oledSatir(0, "Baslaniyor...");
  oledSatir(1, adimMetni);
  oledSatir(3, String("Onceki: ") + acilisSebebiKisa());
  oledGoster();
}

// ============================================================
// KURULUM IZI (teshis)
// Her riskli adimdan ONCE cagriliyor; hem seri porta hem OLED'e yaziyor.
// Cihaz cokerse/donarsa son [ADIM] satiri ve ekrandaki adim adi,
// sorunun hangi adimda oldugunu gosterir.
// ============================================================
void adim(const char* mesaj) {
  Serial.print("[ADIM] ");
  Serial.print(mesaj);
  Serial.print("   (bos heap: ");
  Serial.print(ESP.getFreeHeap());
  Serial.println(" bayt)");
  Serial.flush();
  oledKurulum(mesaj);   // OLED henuz yoksa sessizce atlanir
  delay(20);
}

// OLED'i heap'te olusturur ve baslatir.
// SPI.begin() bu fonksiyondan ONCE cagrilmis olmali.
// Basarisiz olursa oledHazir false kalir, nesne silinir, cihaz ekransiz devam eder.
void oledBaslat() {
  oledHazir = false;

  ekran = new (std::nothrow) Adafruit_SSD1306(EKRAN_GENISLIK, EKRAN_YUKSEKLIK,
                                              &SPI, OLED_DC, OLED_RST, OLED_CS);
  if (!ekran) {
    Serial.println("OLED: nesne olusturulamadi (heap yetersiz) - ekransiz devam");
    return;
  }

  // 1 KB'lik cerceve tamponu burada malloc ediliyor; yetmezse begin() false doner.
  if (!ekran->begin(SSD1306_SWITCHCAPVCC, 0, true, false)) {
    Serial.println("OLED: begin() basarisiz - ekransiz devam");
    delete ekran;
    ekran = nullptr;
    return;
  }

  oledHazir = true;
  Serial.println("OLED: TAMAM");
}

// ============================================================
// GENEL YARDIMCILAR
// ============================================================

// Kurtarilamaz donanim hatasi: mesaji tekrarlayarak dur.
// Kurtarilamaz donanim hatasi: ekranda kalici uyari, seri porta tekrarli mesaj.
// ekranIpucu 21 karakteri gecmemeli - seri monitore bakilamayan durumda
// kullanicinin elindeki tek bilgi bu satir.
void hataDur(const char* baslik, const char* ekranIpucu, const char* seriMesaj) {
  oledMesaj("HATA", baslik, ekranIpucu);
  while (true) {
    Serial.print("HATA: ");
    Serial.print(baslik);
    Serial.print(" - ");
    Serial.println(seriMesaj);
    delay(3000);
  }
}

// Okunan kartin UID'sini buyuk harf hex metne cevirir (orn. 8EF9F105).
String uidMetni() {
  String s = "";
  for (byte i = 0; i < rfid.uid.size; i++) {
    if (rfid.uid.uidByte[i] < 0x10) s += "0";
    s += String(rfid.uid.uidByte[i], HEX);
  }
  s.toUpperCase();
  return s;
}

// Okuyucunun uzerinde kart var mi?
// HaltA sonrasi kart REQA'ya cevap vermez, bu yuzden REQA tabanli
// PICC_IsNewCardPresent() ile "duruyor" / "cekildi" ayirt edilemez.
// WUPA (PICC_WakeupA) halt durumundaki karti da uyandirdigi icin varlik
// kontrolu bununla yapiliyor; kart hemen tekrar uyutuluyor.
bool kartVarMi() {
  byte atqa[2];
  byte boyut = sizeof(atqa);
  MFRC522::StatusCode durum = rfid.PICC_WakeupA(atqa, &boyut);
  if (durum == MFRC522::STATUS_OK || durum == MFRC522::STATUS_COLLISION) {
    rfid.PICC_HaltA();
    return true;
  }
  return false;
}

// Etiket cekildi mi? Tek bir bos okuma yaniltici olabildigi icin
// CEKILME_ONAY_SAYISI kadar ardisik "kart yok" araniyor.
bool etiketCekildiMi() {
  if (kartVarMi()) {
    kartYokSayaci = 0;
    return false;
  }
  kartYokSayaci++;
  if (kartYokSayaci >= CEKILME_ONAY_SAYISI) {
    kartYokSayaci = 0;
    return true;
  }
  return false;
}

// Tum agirlik okumalari buradan gecer: ham degerden oto-sifirlama
// duzeltmesi cikarilir. Boylece hem ekrandaki canli gram hem tartima
// kaydedilen deger ayni sifir noktasini kullanir.
float agirlikOku(byte ornek) {
  return olcek.get_units(ornek) - sifirDuzeltme;
}

// Otomatik sifirlama takibi. Bekleme ekranindaki her tazelemede cagriliyor.
//
// Okuma sifir bandinda VE art arda kararli kaldiysa, OTO_SIFIR_SURE_MS
// sonunda sifir noktasi o anki degere tasiniyor - yani ekran 0 g'a donuyor.
// Bant disindaysa (tartida makara var) sayac surekli sifirlaniyor, dolayisiyla
// makara uzerindeyken sifirlama tetiklenemez.
void otoSifirlamaTakibi() {
  if (fabs(anlikAgirlik) >= OTO_SIFIR_BANDI) {
    // Tartida bir sey var - pencereyi sifirla
    otoSifirReferans = anlikAgirlik;
    otoSifirBaslangic = millis();
    return;
  }

  if (fabs(anlikAgirlik - otoSifirReferans) > OTO_SIFIR_KARARLILIK) {
    // Deger hala oynuyor - kararlilik penceresini bastan baslat
    otoSifirReferans = anlikAgirlik;
    otoSifirBaslangic = millis();
    return;
  }

  if (millis() - otoSifirBaslangic >= OTO_SIFIR_SURE_MS) {
    // Yeterince uzun sure sifira yakin ve kararli: sifir noktasini tazele
    sifirDuzeltme += anlikAgirlik;
    anlikAgirlik = 0.0;
    otoSifirReferans = 0.0;
    otoSifirBaslangic = millis();
  }
}

// Agirlik kararli olana kadar olcer.
// Kararli = son 3 okumanin (max - min) farki KARARLILIK_ESIGI icinde.
// Kararli ise 3 okumanin ortalamasini yazar ve true doner.
// OLCUM_TIMEOUT_MS dolarsa son okumayi yazar ve false doner.
bool kararliAgirlikOlc(float &sonuc) {
  float pencere[3];
  byte dolu = 0;
  unsigned long baslangic = millis();
  sonuc = 0.0;

  while (millis() - baslangic < OLCUM_TIMEOUT_MS) {
    float okuma = agirlikOku(OLCUM_ORNEK);
    sonuc = okuma;

    // Kayan 3'luk pencere
    if (dolu < 3) {
      pencere[dolu++] = okuma;
    } else {
      pencere[0] = pencere[1];
      pencere[1] = pencere[2];
      pencere[2] = okuma;
    }

    if (dolu == 3) {
      float enKucuk = pencere[0], enBuyuk = pencere[0];
      for (byte i = 1; i < 3; i++) {
        if (pencere[i] < enKucuk) enKucuk = pencere[i];
        if (pencere[i] > enBuyuk) enBuyuk = pencere[i];
      }
      if (enBuyuk - enKucuk <= KARARLILIK_ESIGI) {
        sonuc = (pencere[0] + pencere[1] + pencere[2]) / 3.0;
        return true;
      }
    }
  }
  return false;  // zaman asimi, olcum kararsiz
}

// Kalan filament uzunlugu (metre). Malzeme bilinmiyorsa -1 doner.
// SENKRON TUTULACAK: panel.html > YOGUNLUK ve firestore.rules malzeme listesi.
float kalanMetreHesapla(const String& malzeme, float netGram) {
  float yogunluk = 0;
  if      (malzeme == "PLA")  yogunluk = 1.24;
  else if (malzeme == "PETG") yogunluk = 1.27;
  else if (malzeme == "ABS")  yogunluk = 1.04;
  else if (malzeme == "TPU")  yogunluk = 1.21;
  else return -1;

  if (netGram <= 0) return 0;

  float hacimCm3 = netGram / yogunluk;
  float kesitCm2 = PI * (FILAMENT_CAP_CM / 2.0) * (FILAMENT_CAP_CM / 2.0);
  return (hacimCm3 / kesitCm2) / 100.0;
}

// ============================================================
// WIFI + ZAMAN
// ============================================================

void wifiBaglan(bool ilkAcilis) {
  WiFi.mode(WIFI_STA);

  // BROWNOUT HAFIFLETMESI - asil cozum donanimda (bkz. CLAUDE.md > Guc)
  //
  // Varsayilan 19.5 dBm cikis gucunde WiFi verici tepe akimi ~350-500 mA'e
  // cikiyor. Zayif besleme veya tampon kondansator yoksa 3.3V rayi brownout
  // esiginin altina duser ve ESP32 tam bu anda resetlenir.
  // WIFI_TX_GUC bu tepeyi dusurur; menzil azalir ama atolye ici mesafe icin
  // fazlasiyla yeterli. Sinyal zayif kalirsa kademeli yukselt:
  // WIFI_POWER_13dBm -> 15dBm -> 17dBm.
  //
  // setTxPower() surucu baslatildiktan sonra cagrilmali, yani WiFi.mode()
  // ile WiFi.begin() arasinda.
  WiFi.setTxPower(WIFI_TX_GUC);

  WiFi.begin(WIFI_SSID, WIFI_SIFRE);

  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_BEKLEME_MS) {
    delay(250);
    if (ilkAcilis) Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("\nWiFi: TAMAM  IP=");
    Serial.println(WiFi.localIP());
    // Firestore timestampValue icin gercek saat gerekiyor
    configTime(0, 0, "pool.ntp.org", "time.nist.gov");
  } else {
    Serial.println("\nWiFi: YOK (cevrimdisi calisilacak)");
  }
  wifiOncekiDurum = (WiFi.status() == WL_CONNECTED);
}

// Baglanti koptuysa yeniden dener. Durum degistiyse bekleme ekranini tazeler.
void wifiKontrol() {
  if (millis() - sonWifiKontrol < WIFI_KONTROL_MS) return;
  sonWifiKontrol = millis();

  bool bagli = (WiFi.status() == WL_CONNECTED);

  if (!bagli) {
    Serial.println("WiFi koptu, yeniden baglaniliyor...");
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_SIFRE);
    delay(500);
    bagli = (WiFi.status() == WL_CONNECTED);
    if (bagli) configTime(0, 0, "pool.ntp.org", "time.nist.gov");
  }

  if (bagli != wifiOncekiDurum) {
    wifiOncekiDurum = bagli;
    Serial.println(bagli ? "WiFi: geri geldi" : "WiFi: yok");
    // Olcum ekrani duruyorsa bozma, sadece bekleme ekranindaysak tazele
    if (oledOlcumZamani == 0) oledBekleme();
  }
}

// Saat NTP'den ayarlandi mi? (2020 sonrasi = senkron olmus)
bool zamanHazirMi() {
  return time(nullptr) > 1600000000;
}

// Firestore timestampValue formatinda zaman (UTC).
String isoZaman(time_t an) {
  if (an <= 0) an = time(nullptr);
  struct tm t;
  gmtime_r(&an, &t);
  char tampon[25];
  strftime(tampon, sizeof(tampon), "%Y-%m-%dT%H:%M:%SZ", &t);
  return String(tampon);
}

// ============================================================
// BASIT JSON OKUYUCU
// Firestore REST cevaplari sabit sekilli oldugu icin ArduinoJson yerine
// hafif metin arama yeterli: "alan":{"stringValue":"..."} kaliplari.
// ============================================================

// "alan":{"stringValue":"DEGER"} -> DEGER  (bulunamazsa varsayilan)
String jsonMetin(const String& govde, const String& alan, const String& varsayilan) {
  int i = govde.indexOf("\"" + alan + "\"");
  if (i < 0) return varsayilan;
  int j = govde.indexOf("\"stringValue\"", i);
  if (j < 0) return varsayilan;
  int b = govde.indexOf('"', j + 14);   // degerin acilis tirnagi
  if (b < 0) return varsayilan;
  int s = govde.indexOf('"', b + 1);
  if (s < 0) return varsayilan;
  return govde.substring(b + 1, s);
}

// "alan":{"integerValue":"12"} veya "alan":{"doubleValue":12.5} -> sayi
double jsonSayi(const String& govde, const String& alan, double varsayilan) {
  int i = govde.indexOf("\"" + alan + "\"");
  if (i < 0) return varsayilan;

  int tamsayi = govde.indexOf("\"integerValue\"", i);
  int ondalik = govde.indexOf("\"doubleValue\"", i);

  int j;
  if (tamsayi >= 0 && (ondalik < 0 || tamsayi < ondalik)) j = tamsayi + 14;
  else if (ondalik >= 0)                                  j = ondalik + 13;
  else return varsayilan;

  // Degeri bir sonraki , veya } isaretine kadar al, sonra suslemeyi temizle
  int son = j;
  while (son < (int)govde.length() && govde[son] != ',' && govde[son] != '}') son++;
  String parca = govde.substring(j, son);
  parca.replace("\"", "");
  parca.replace(":", "");
  parca.trim();
  if (parca.length() == 0) return varsayilan;
  return parca.toDouble();
}

// ============================================================
// FIRESTORE REST
// ============================================================

String firestoreTaban() {
  return "https://firestore.googleapis.com/v1/projects/" + String(FIREBASE_PROJE) +
         "/databases/(default)/documents";
}

// Ortak istek yardimcisi. cevap doldurulur, HTTP kodu doner (negatif = baglanti hatasi).
int firestoreIstek(const char* yontem, const String& url, const String& govde, String& cevap) {
  cevap = "";
  if (WiFi.status() != WL_CONNECTED) return -1;

  WiFiClientSecure istemci;
  istemci.setInsecure();          // kok sertifika tutulmuyor
  HTTPClient http;
  http.setTimeout(HTTP_TIMEOUT_MS);

  if (!http.begin(istemci, url)) return -2;
  http.addHeader("Content-Type", "application/json");

  int kod;
  if (govde.length() > 0) {
    kod = http.sendRequest(yontem, (uint8_t*)govde.c_str(), govde.length());
  } else {
    kod = http.sendRequest(yontem);
  }

  if (kod > 0) cevap = http.getString();
  http.end();
  return kod;
}

// Acilista kalibrasyon katsayisini okur. Basarisizsa firmware sabiti yururlukte kalir.
void kalibrasyonOku() {
  aktifKalibrasyon = KALIBRASYON;

  String url = firestoreTaban() + "/ayarlar/sistem?key=" + String(FIREBASE_API_KEY);
  String cevap;
  int kod = firestoreIstek("GET", url, "", cevap);

  if (kod == 200) {
    double k = jsonSayi(cevap, "kalibrasyonKatsayisi", 0);
    if (k > 0) {
      aktifKalibrasyon = (float)k;
      olcek.set_scale(aktifKalibrasyon);
      Serial.print("Kalibrasyon (Firestore): ");
      Serial.println(aktifKalibrasyon, 2);
      return;
    }
  }

  olcek.set_scale(aktifKalibrasyon);
  Serial.print("Kalibrasyon (firmware varsayilani, Firestore okunamadi kod=");
  Serial.print(kod);
  Serial.print("): ");
  Serial.println(aktifKalibrasyon, 2);
}

// Makara dokumanini okur.
// donus:  1 = dokuman var (malzeme/renk/dara dolduruldu)
//         0 = dokuman yok (ogretme modu gerekiyor)
//        -1 = okunamadi (offline / hata)
int makaraOku(const String& uid, String& malzeme, String& renk, float& daraGram) {
  malzeme = "";
  renk = "";
  daraGram = 0;

  // Ekranda gosterilecek bilgi ayni istekten geliyor, ek GET yok.
  String url = firestoreTaban() + "/makaralar/" + uid +
               "?key=" + String(FIREBASE_API_KEY) +
               "&mask.fieldPaths=malzeme&mask.fieldPaths=renk&mask.fieldPaths=daraGram";
  String cevap;
  int kod = firestoreIstek("GET", url, "", cevap);

  if (kod == 200) {
    malzeme  = jsonMetin(cevap, "malzeme", "");
    renk     = jsonMetin(cevap, "renk", "");
    daraGram = (float)jsonSayi(cevap, "daraGram", 0);
    return 1;
  }
  if (kod == 404) return 0;
  return -1;
}

// Koleksiyondaki en buyuk siraNo + 1.
// Listeleme basarisizsa 0 doner; cagiran taraf dokuman ACMAZ, deneme tekrarlanir
// (siraNo'suz dokuman olusmasin diye).
int sonrakiSiraNo() {
  String url = firestoreTaban() + "/makaralar?key=" + String(FIREBASE_API_KEY) +
               "&pageSize=300&mask.fieldPaths=siraNo";
  String cevap;
  int kod = firestoreIstek("GET", url, "", cevap);
  if (kod != 200) return 0;

  // mask sadece siraNo istedigi icin cevaptaki her integerValue bir siraNo'dur
  int enBuyuk = 0;
  int i = 0;
  while (true) {
    i = cevap.indexOf("\"integerValue\"", i);
    if (i < 0) break;
    int b = cevap.indexOf('"', i + 15);
    if (b < 0) break;
    int s = cevap.indexOf('"', b + 1);
    if (s < 0) break;
    int deger = cevap.substring(b + 1, s).toInt();
    if (deger > enBuyuk) enBuyuk = deger;
    i = s;
  }
  return enBuyuk + 1;
}

// Ogretme modu: yeni dokuman acar. Panelden doldurulacak alanlar bos gider.
// firestore.rules 9 alanin tamamini ve tiplerini denetliyor.
bool makaraOlustur(const String& uid, long gram, const String& zaman, int siraNo) {
  String url = firestoreTaban() + "/makaralar?key=" + String(FIREBASE_API_KEY) +
               "&documentId=" + uid;

  String govde = String("{\"fields\":{") +
    "\"uid\":{\"stringValue\":\"" + uid + "\"}," +
    "\"brutGram\":{\"integerValue\":\"" + String(gram) + "\"}," +
    "\"sonTartim\":{\"timestampValue\":\"" + zaman + "\"}," +
    "\"sonAlan\":{\"stringValue\":\"" + String(SON_ALAN) + "\"}," +
    "\"siraNo\":{\"integerValue\":\"" + String(siraNo) + "\"}," +
    "\"daraGram\":{\"integerValue\":\"0\"}," +
    "\"malzeme\":{\"stringValue\":\"\"}," +
    "\"renk\":{\"stringValue\":\"\"}," +
    "\"marka\":{\"stringValue\":\"\"}" +
    "}}";

  String cevap;
  int kod = firestoreIstek("POST", url, govde, cevap);
  if (kod == 200) return true;

  Serial.print("Yeni makara acilamadi, kod=");
  Serial.println(kod);
  return false;
}

// Tartim guncellemesi.
// KRITIK: updateMask olmadan atilan PATCH tum dokumani ezer; panelden girilen
// malzeme/renk/marka/daraGram/siraNo ilk tartimda ucar. Maskeyi asla kaldirma.
bool tartimYaz(const String& uid, long gram, const String& zaman) {
  String url = firestoreTaban() + "/makaralar/" + uid +
               "?key=" + String(FIREBASE_API_KEY) +
               "&updateMask.fieldPaths=uid" +
               "&updateMask.fieldPaths=brutGram" +
               "&updateMask.fieldPaths=sonTartim" +
               "&updateMask.fieldPaths=sonAlan";

  String govde = String("{\"fields\":{") +
    "\"uid\":{\"stringValue\":\"" + uid + "\"}," +
    "\"brutGram\":{\"integerValue\":\"" + String(gram) + "\"}," +
    "\"sonTartim\":{\"timestampValue\":\"" + zaman + "\"}," +
    "\"sonAlan\":{\"stringValue\":\"" + String(SON_ALAN) + "\"}" +
    "}}";

  String cevap;
  int kod = firestoreIstek("PATCH", url, govde, cevap);
  if (kod == 200) return true;

  Serial.print("Tartim yazilamadi, kod=");
  Serial.println(kod);
  return false;
}

// Bir olcumu buluta gonderir: dokuman varsa PATCH, yoksa ogretme modu.
// Yedek kuyrugu bosaltilirken de bu fonksiyon kullaniliyor.
bool firestoreyeGonder(const String& uid, long gram, const String& zaman,
                       bool& yeniMakara, int& yeniSiraNo) {
  yeniMakara = false;
  yeniSiraNo = 0;

  String malzeme, renk;
  float dara;
  int durum = makaraOku(uid, malzeme, renk, dara);

  if (durum < 0) return false;                       // offline / istek hatasi
  if (durum == 1) return tartimYaz(uid, gram, zaman);

  // Ogretme modu - siraNo alinamazsa dokuman ACILMAZ
  int sira = sonrakiSiraNo();
  if (sira <= 0) {
    Serial.println("siraNo alinamadi, yeni makara acilmadi (tekrar denenecek)");
    return false;
  }
  if (!makaraOlustur(uid, gram, zaman, sira)) return false;

  yeniMakara = true;
  yeniSiraNo = sira;
  return true;
}

// ============================================================
// LITTLEFS YEREL YEDEK
// Satir formati: UID;gram;epoch
// epoch 0 ise olcum aninda saat senkron degildi; gonderirken o anki saat kullanilir.
// ============================================================

void yedegeYaz(const String& uid, long gram, time_t an) {
  File f = LittleFS.open(YEDEK_DOSYA, FILE_APPEND);
  if (!f) {
    Serial.println("Yedek dosyasi acilamadi - olcum kayboldu!");
    return;
  }
  f.printf("%s;%ld;%ld\n", uid.c_str(), gram, (long)an);
  f.close();
  Serial.println("Olcum yerel yedege alindi.");
}

bool yedekVarMi() {
  if (!LittleFS.exists(YEDEK_DOSYA)) return false;
  File f = LittleFS.open(YEDEK_DOSYA, FILE_READ);
  if (!f) return false;
  bool doluMu = (f.size() > 0);
  f.close();
  return doluMu;
}

// Bekleyen yedekleri gonderir. Bir satir gonderilemezse o satir ve kalanlar
// dosyada birakilir, sonraki turda tekrar denenir.
void yedegiGonder() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (!zamanHazirMi()) return;      // gecerli timestamp uretilemez
  if (!yedekVarMi()) return;

  File f = LittleFS.open(YEDEK_DOSYA, FILE_READ);
  if (!f) return;

  String satirlar[YEDEK_TUR_LIMIT];
  int adet = 0;
  String kalan = "";       // bu turda islenmeyecek satirlar

  while (f.available()) {
    String satir = f.readStringUntil('\n');
    satir.trim();
    if (satir.length() == 0) continue;
    if (adet < YEDEK_TUR_LIMIT) satirlar[adet++] = satir;
    else                        kalan += satir + "\n";
  }
  f.close();

  Serial.print("Yedek gonderiliyor: ");
  Serial.print(adet);
  Serial.println(" kayit");

  String basarisiz = "";
  bool durduruldu = false;   // ilk hatadan sonra kalanlari bosuna deneme

  for (int i = 0; i < adet; i++) {
    if (durduruldu) {
      basarisiz += satirlar[i] + "\n";
      continue;
    }

    int n1 = satirlar[i].indexOf(';');
    int n2 = satirlar[i].indexOf(';', n1 + 1);
    if (n1 < 0 || n2 < 0) continue;   // bozuk satir, at

    String uid = satirlar[i].substring(0, n1);
    long   gram = satirlar[i].substring(n1 + 1, n2).toInt();
    time_t an   = (time_t)satirlar[i].substring(n2 + 1).toInt();

    bool yeni;
    int  sira;
    if (!firestoreyeGonder(uid, gram, isoZaman(an), yeni, sira)) {
      basarisiz += satirlar[i] + "\n";
      durduruldu = true;
    }
  }

  String yeniIcerik = basarisiz + kalan;
  if (yeniIcerik.length() == 0) {
    LittleFS.remove(YEDEK_DOSYA);
    Serial.println("Yedek kuyrugu bosaldi.");
  } else {
    File y = LittleFS.open(YEDEK_DOSYA, FILE_WRITE);   // FILE_WRITE dosyayi sifirlar
    if (y) {
      y.print(yeniIcerik);
      y.close();
    }
  }
}

// ============================================================
// TARE
// ============================================================

void tareYap(const char* sebep) {
  Serial.print("TARE (");
  Serial.print(sebep);
  Serial.println(") - platform bos olmali");

  oledMesaj("TARE", "Platformu bosalt", "Bekleyin...");
  delay(2000);
  olcek.tare(TARE_ORNEK);

  // Elle TARE, oto-sifirlamanin biriktirdigi kaymayi da temizler:
  // kutuphanenin offset'i yeniden olculdugu icin eski duzeltme gecersiz.
  sifirDuzeltme = 0.0;
  anlikAgirlik = 0.0;
  otoSifirReferans = 0.0;
  otoSifirBaslangic = millis();

  Serial.println("Tare: TAMAM (0.0 g)");

  oledOlcumZamani = 0;
  oledBekleme();
}

// HIGH->LOW kenari: basili tutmak tekrar tetiklemesin
void butonKontrol() {
  bool seviye = digitalRead(TARE_BUTON);
  if (butonOncekiSeviye == HIGH && seviye == LOW) {
    delay(30);                                      // titresim bastirma
    if (digitalRead(TARE_BUTON) == LOW) tareYap("buton");
  }
  butonOncekiSeviye = seviye;
}

// ============================================================
// KURULUM
// ============================================================

void setup() {
  Serial.begin(115200);
  delay(2000);            // USB seri portun acilmasi icin pay
  Serial.println();
  Serial.println("=== FILAMENT TARTISI (ESP32 DevKit) ===");
  // Bir onceki resetin sebebi. Cihaz surekli yeniden basliyorsa bu satir
  // sebebini soyler - ozellikle BROWNOUT (besleme cokmesi) durumunda.
  acilisSebebi = esp_reset_reason();
  Serial.print("Acilis sebebi: ");
  switch (acilisSebebi) {
    case ESP_RST_POWERON:  Serial.println("guc verildi");                    break;
    case ESP_RST_SW:       Serial.println("yazilim reset");                  break;
    case ESP_RST_PANIC:    Serial.println("PANIC / exception (core dump)");  break;
    case ESP_RST_INT_WDT:  Serial.println("interrupt watchdog");             break;
    case ESP_RST_TASK_WDT: Serial.println("task watchdog");                  break;
    case ESP_RST_WDT:      Serial.println("diger watchdog");                 break;
    case ESP_RST_BROWNOUT: Serial.println("BROWNOUT - besleme cokuyor!");    break;
    case ESP_RST_EXT:      Serial.println("harici reset (EN pini)");         break;
    default:               Serial.println((int)acilisSebebi);                break;
  }
  if (acilisSebebi == ESP_RST_BROWNOUT) {
    Serial.println("  -> 3.3V rayina tampon kondansator ve daha guclu besleme gerekiyor.");
    Serial.println("     Bkz. CLAUDE.md > Guc ve brownout.");
  }
  Serial.print("Bos heap: ");
  Serial.println(ESP.getFreeHeap());
  Serial.flush();

  adim("1/9 buton pini");
  pinMode(TARE_BUTON, INPUT_PULLUP);

  // Ortak SPI hatti - TEK SEFER cagriliyor. RC522 ve OLED bunu paylasiyor.
  adim("2/9 SPI.begin");
  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI, RC522_SS);

  // OLED heap'te olusturuluyor. Basarisiz olursa cihaz durmaz, oled*
  // fonksiyonlari sessizce atlanir; tarti / seri monitor / Firestore etkilenmez.
  adim("3/9 OLED");
  oledBaslat();
  oledKurulum("3/9 OLED tamam");

  // Onceki acilis brownout/cokme ise kullanici ekranda okuyabilsin.
  // Seri monitore bakilamayan durumda tek uyari bu.
  if (acilisSebebiSorunlu()) delay(3000);

  adim("4/9 LittleFS (bekle)");
  if (LittleFS.begin(true)) {          // true: ilk acilista bicimlendir
    Serial.println("LittleFS: TAMAM");
  } else {
    Serial.println("LittleFS: HATA (yerel yedek devre disi)");
  }

  adim("5/9 HX711");

  // DIKKAT: olcek.begin() KENDISI kilitlenebilir. Kutuphanenin begin()'i
  // set_gain() -> read() -> wait_ready() zincirini calistiriyor ve
  // wait_ready() timeout'suz bir "while (!is_ready()) delay()" dongusu.
  // HX711 cevap vermiyorsa cihaz orada sonsuza kadar donar; begin()'den
  // SONRAYA konan hicbir koruma calismaz.
  //
  // Bu yuzden hazir olma kontrolu once PIN SEVIYESINDE, kendi timeout'umuzla
  // yapiliyor. HX711 donusum bitince DOUT'u LOW'a cekiyor; LOW gormeden
  // kutuphaneye kontrol devredilmiyor.
  pinMode(HX711_SCK, OUTPUT);
  pinMode(HX711_DT,  INPUT_PULLUP);

  // SCK'yi acikca LOW'a cek: 60 us'den uzun HIGH kalirsa HX711 power-down'a
  // gecer ve DOUT'u hic indirmez. Onceki sketch pini HIGH birakmis olabilir.
  digitalWrite(HX711_SCK, LOW);
  delay(10);

  unsigned long t0 = millis();
  while (digitalRead(HX711_DT) == HIGH) {
    delay(10);                         // bekleme dongusu watchdog'u ac birakmasin
    if (millis() - t0 > HX711_TIMEOUT_MS) {
      hataDur("HX711 yok", "DT=16 SCK=17 5V?",
              "Cevap vermiyor. DT=GPIO16, SCK=GPIO17 ve 5V beslemeyi kontrol et.");
    }
  }

  // DOUT LOW: cip hazir, artik begin() guvenle cagrilabilir
  olcek.begin(HX711_DT, HX711_SCK);
  olcek.set_scale(KALIBRASYON);
  Serial.println("HX711: TAMAM");

  adim("6/9 RC522");
  rfid.PCD_Init();
  delay(50);
  byte surum = rfid.PCD_ReadRegister(MFRC522::VersionReg);
  if (surum == 0x00 || surum == 0xFF) {
    hataDur("RC522 yok", "SS=5 RST=27 3.3V?",
            "SPI pinlerini (SCK=18 MISO=19 MOSI=23 SS=5 RST=27) ve VCC=3.3V kontrol et.");
  }
  Serial.print("RC522: TAMAM (VersionReg 0x");
  Serial.print(surum, HEX);
  Serial.println(")");

  adim("7/9 WiFi");
  oledMesaj("FILAMENT TARTISI", "WiFi baglaniyor...", "");
  Serial.print("WiFi baglaniyor");
  wifiBaglan(true);

  adim("8/9 Kalibrasyon");
  oledMesaj("FILAMENT TARTISI", "Kalibrasyon...", "");
  kalibrasyonOku();

  adim("9/9 Tare + yedek");
  tareYap("acilis");
  yedegiGonder();
  oledBekleme();

  Serial.println("--- Hazir. Makarayi koy, etiketi okuyucuya yaklastir. ---");
  Serial.flush();
}

// ============================================================
// ANA DONGU
// ============================================================

void loop() {
  butonKontrol();
  wifiKontrol();

  // Olcum / hata ekraninin 3 sn'lik suresi doldu mu?
  // delay() yerine zaman damgasi: bu sirada etiketin cekilmesi de fark edilebilsin.
  if (oledOlcumZamani != 0 && millis() - oledOlcumZamani > OLCUM_EKRAN_MS) {
    oledOlcumZamani = 0;
    oledBekleme();
  }

  // Onceki etiket hala okuyucudaysa yeni olcum yapma
  if (etiketBekleniyor) {
    if (etiketCekildiMi()) {
      etiketBekleniyor = false;
      Serial.println("(etiket cekildi, hazir)");
      yedegiGonder();          // bos zamanda kuyrugu bosalt
    }
    delay(DONGU_BEKLEME_MS);
    return;
  }

  // Bekleme ekranindayken agirligi canli tazele.
  // digitalRead ile HX711'in hazir oldugu ONCE dogrulaniyor: get_units()
  // iceride timeout'suz wait_ready() cagiriyor, cip cevap vermezse cihaz
  // ana dongude kilitlenirdi. DOUT LOW degilse bu tur atlanir.
  if (oledOlcumZamani == 0 && millis() - sonAgirlikOkuma > AGIRLIK_TAZELEME_MS) {
    if (digitalRead(HX711_DT) == LOW) {
      sonAgirlikOkuma = millis();
      anlikAgirlik = agirlikOku(1);
      otoSifirlamaTakibi();      // bosken kendini sifirlasin
      oledBekleme();
    }
  }

  // Etiket bekle
  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) {
    delay(DONGU_BEKLEME_MS);
    return;
  }

  // UID al, karti uyut (olcum sirasinda tekrar okunmasin)
  String uid = uidMetni();
  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();

  etiketBekleniyor = true;
  kartYokSayaci = 0;

  // Agirlik kararli olana kadar bekle
  float gram = 0.0;
  bool kararli = kararliAgirlikOlc(gram);

  Serial.print("UID: ");
  Serial.print(uid);
  Serial.print("  |  ");
  Serial.print(gram, 1);
  Serial.print(" g");
  if (!kararli) Serial.print("  [KARARSIZ - 5 sn zaman asimi]");
  Serial.println();

  // NEGATIF OLCUM KORUMASI - buluta da yedege de yazilmaz
  if (gram < NEGATIF_ESIK) {
    Serial.println("Negatif olcum: yazilmadi. TARE gerekiyor.");
    oledNegatifHata();
    oledOlcumZamani = millis();
    return;
  }

  long yuvarlanmisGram = lround(gram < 0 ? 0 : gram);   // -5..0 arasi gurultu 0 sayilir
  time_t an = zamanHazirMi() ? time(nullptr) : 0;

  // Makara bilgisi (malzeme/renk/dara) - OLED icin, ek istek degil
  String malzeme = "", renk = "";
  float dara = 0;
  int dokumanDurumu = makaraOku(uid, malzeme, renk, dara);

  bool   yeniMakara = false;
  int    yeniSiraNo = 0;
  String durumMetni = "Firestore: OK";

  if (dokumanDurumu < 0) {
    // Offline veya istek basarisiz -> yerel yedek
    yedegeYaz(uid, yuvarlanmisGram, an);
    durumMetni = "Yerel yedek";

  } else if (dokumanDurumu == 1) {
    if (tartimYaz(uid, yuvarlanmisGram, isoZaman(an))) {
      durumMetni = "Firestore: OK";
    } else {
      yedegeYaz(uid, yuvarlanmisGram, an);
      durumMetni = "Yerel yedek";
    }

  } else {
    // Ogretme modu - siraNo alinamazsa dokuman acilmaz, olcum yedege gider
    int sira = sonrakiSiraNo();
    if (sira > 0 && makaraOlustur(uid, yuvarlanmisGram, isoZaman(an), sira)) {
      yeniMakara = true;
      yeniSiraNo = sira;
    } else {
      yedegeYaz(uid, yuvarlanmisGram, an);
      durumMetni = "Yerel yedek";
    }
  }

  if (yeniMakara) {
    Serial.print("Yeni makara acildi, siraNo=");
    Serial.println(yeniSiraNo);
    oledYeniMakara(uid, yeniSiraNo, (float)yuvarlanmisGram);
  } else {
    // Bilgi okunamadiysa dara 0 kabul edilir, ekranda brut gram gorunur
    float net   = (float)yuvarlanmisGram - dara;
    float metre = kalanMetreHesapla(malzeme, net);
    oledOlcum(uid, (float)yuvarlanmisGram, metre, malzeme, renk, durumMetni);
  }

  oledOlcumZamani = millis();
}
