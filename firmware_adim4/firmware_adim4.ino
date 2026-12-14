/*
  Filament Tartisi - Adim 4
  HX711 (tarti) + RC522 (RFID) birlesik firmware. WiFi / Firestore YOK.

  Akis:
    1. Acilista HX711 ve RC522 varlik kontrolu, ardindan tare
    2. Surekli RFID etiketi bekle
    3. Etiket okununca UID al
    4. Agirlik kararli olana kadar bekle (art arda 3 okuma 2 g icindeyse kararli, max 5 sn)
    5. Seri monitore tek satir: UID + gram
    6. Ayni etiket art arda okunmaz; etiket cekilene kadar yeni olcum yapilmaz

  Kart: Deneyap Kart 1A v2 (pin numarasi degil, kart etiketi kullaniliyor: D8, D9, ...)
*/

#include "HX711.h"
#include <SPI.h>
#include <MFRC522.h>

// ---------- Pinler (bkz. CLAUDE.md pin haritasi) ----------
const int HX711_DT  = D8;
const int HX711_SCK = D9;

#define RC522_SS    D4
#define RC522_RST   D1
#define SPI_SCK     D12
#define SPI_MOSI    D13
#define SPI_MISO    D14

// ---------- Ayarlar ----------
const float KALIBRASYON        = 384.94;  // CLAUDE.md kalibrasyon katsayisi
const byte  TARE_ORNEK         = 20;      // acilis tare ortalama ornek sayisi
const byte  OLCUM_ORNEK        = 3;       // her okumada HX711 ortalama ornek sayisi
const float KARARLILIK_ESIGI   = 2.0;     // art arda 3 okumanin max-min farki (gram)
const unsigned long OLCUM_TIMEOUT_MS = 5000;  // kararlilik icin max bekleme
const unsigned long HX711_TIMEOUT_MS = 2000;  // acilista HX711 cevap bekleme
const unsigned long DONGU_BEKLEME_MS = 100;   // ana dongu nabiz araligi
const byte  CEKILME_ONAY_SAYISI = 5;      // bu kadar ardisik "kart yok" -> etiket cekildi

HX711 olcek;
MFRC522 rfid(RC522_SS, RC522_RST);

bool etiketBekleniyor = false;  // true: onceki etiketin cekilmesi bekleniyor
byte kartYokSayaci = 0;

// ---------- Yardimci fonksiyonlar ----------

// Kurtarilamaz donanim hatasi: mesaji tekrarlayarak dur.
void hataDur(const char* mesaj) {
  while (true) {
    Serial.print("HATA: ");
    Serial.println(mesaj);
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
// WUPA (PICC_WakeupA) halt durumundaki karti da uyandirdigi icin
// varlik kontrolu bununla yapiliyor; kart hemen tekrar uyutuluyor.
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
    float okuma = olcek.get_units(OLCUM_ORNEK);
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
      float enKucuk = pencere[0];
      float enBuyuk = pencere[0];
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

// ---------- Kurulum ----------

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("=== FILAMENT TARTISI - ADIM 4 ===");

  // 1a. HX711 varlik kontrolu
  olcek.begin(HX711_DT, HX711_SCK);
  unsigned long t0 = millis();
  while (!olcek.is_ready()) {
    if (millis() - t0 > HX711_TIMEOUT_MS) {
      hataDur("HX711 cevap vermiyor. DT=D8, SCK=D9 ve besleme baglantisini kontrol et.");
    }
  }
  olcek.set_scale(KALIBRASYON);
  Serial.println("HX711: TAMAM");

  // 1b. RC522 varlik kontrolu
  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI, RC522_SS);
  rfid.PCD_Init();
  delay(50);
  byte surum = rfid.PCD_ReadRegister(MFRC522::VersionReg);
  if (surum == 0x00 || surum == 0xFF) {
    hataDur("RC522 cevap vermiyor. SPI pinlerini ve VCC=3.3V oldugunu kontrol et.");
  }
  Serial.print("RC522: TAMAM (VersionReg 0x");
  Serial.print(surum, HEX);
  Serial.println(")");

  // 1c. Tare - platform bos olmali
  Serial.println("Platformu bosalt, dokunma... (3 sn)");
  delay(3000);
  olcek.tare(TARE_ORNEK);
  Serial.println("Tare: TAMAM (0.0 g)");

  Serial.println("--- Hazir. Makarayi koy, etiketi okuyucuya yaklastir. ---");
}

// ---------- Ana dongu ----------

void loop() {
  // 6. Onceki etiket hala okuyucudaysa yeni olcum yapma
  if (etiketBekleniyor) {
    if (etiketCekildiMi()) {
      etiketBekleniyor = false;
      Serial.println("(etiket cekildi, hazir)");
    }
    delay(DONGU_BEKLEME_MS);
    return;
  }

  // 2. Etiket bekle
  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) {
    delay(DONGU_BEKLEME_MS);
    return;
  }

  // 3. UID al, karti uyut (olcum sirasinda tekrar okunmasin)
  String uid = uidMetni();
  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();

  // 4. Agirlik kararli olana kadar bekle
  float gram = 0.0;
  bool kararli = kararliAgirlikOlc(gram);

  // 5. Tek satir cikti
  Serial.print("UID: ");
  Serial.print(uid);
  Serial.print("  |  ");
  Serial.print(gram, 1);
  Serial.print(" g");
  if (!kararli) Serial.print("  [KARARSIZ - 5 sn zaman asimi]");
  Serial.println();

  etiketBekleniyor = true;
  kartYokSayaci = 0;
}
