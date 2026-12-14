#include "HX711.h"
#include <SPI.h>
#include <MFRC522.h>

const int DT_PIN  = D8;
const int SCK_PIN = D9;
const float KALIBRASYON = 384.94;
HX711 olcek;

#define SS_PIN    D4
#define RST_PIN   D1
#define SPI_SCK   D12
#define SPI_MOSI  D13
#define SPI_MISO  D14
MFRC522 rfid(SS_PIN, RST_PIN);

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("=== DONANIM TESTI ===");

  olcek.begin(DT_PIN, SCK_PIN);
  delay(500);
  olcek.set_scale(KALIBRASYON);
  Serial.println("Bosalt, dokunma...");
  delay(4000);
  olcek.tare(20);
  Serial.println("HX711: TAMAM");

  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI, SS_PIN);
  rfid.PCD_Init();
  delay(500);
  byte v = rfid.PCD_ReadRegister(MFRC522::VersionReg);
  if (v == 0x00 || v == 0xFF) {
    Serial.println("RC522: HATA");
  } else {
    Serial.println("RC522: TAMAM");
  }

  Serial.println("--- Hazir. Siseyi koy, etiketi yaklaistir. ---");
}

void loop() {
  float agirlik = olcek.get_units(5);
  Serial.print("Agirlik: ");
  Serial.print(agirlik, 1);
  Serial.print(" g");

  if (rfid.PICC_IsNewCardPresent() && rfid.PICC_ReadCardSerial()) {
    Serial.print("  |  UID: ");
    for (byte i = 0; i < rfid.uid.size; i++) {
      if (rfid.uid.uidByte[i] < 0x10) Serial.print("0");
      Serial.print(rfid.uid.uidByte[i], HEX);
    }
    rfid.PICC_HaltA();
    rfid.PCD_StopCrypto1();
  }

  Serial.println();
  delay(1000);
}