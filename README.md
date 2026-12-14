# Filament Tartısı – RFID Filament Scale Station

An ESP32-based filament spool scale for a makerspace with several 3D printers. Each spool carries an RFID tag; when a spool is placed on the scale, the station reads the tag, weighs the spool and writes the remaining filament amount to Cloud Firestore. A single-file web panel shows every spool in the workshop in real time.

Built and used at TÜBİTAK Milli Teknoloji Atölyesi (Van, Türkiye) to keep track of filament stock across the workshop's printers.

*Türkçe açıklama aşağıdadır.*

## Features

- **RFID + weight in one step:** place a tagged spool on the scale, the UID is read and a stable weight is taken (3 consecutive readings within 2 g).
- **Teach mode:** an unknown tag automatically creates a new spool record; material, colour, brand and tare weight are filled in later from the web panel.
- **Offline queue:** if Wi-Fi or Firestore is unreachable, measurements are stored in LittleFS and uploaded once the connection returns.
- **Wi-Fi reconnect** and brownout-aware startup (reduced TX power, reset-reason reporting, step-by-step boot log for crash diagnosis).
- **Remote calibration:** the calibration factor is stored in Firestore and read at boot, so it can be changed from the panel without re-flashing.
- **Auto-zero tracking** for slow drift of the load cell.
- **Web panel** (`panel.html`): live spool list, remaining filament estimate per material density, edit / delete, calibration setting. Works as a plain static page.
- **Firestore security rules** that restrict *what* each client may write (field-level checks), since the project currently has no authentication.

## Hardware

| Part | Notes |
|---|---|
| ESP32 DevKit (ESP32-WROOM) | Arduino board: "ESP32 Dev Module" |
| Load cell + HX711 | DT = GPIO16, SCK = GPIO17 |
| RC522 RFID reader | Hardware SPI (VSPI): SCK 18, MISO 19, MOSI 23, SS 5, RST 27 |
| SSD1306 128x64 SPI OLED (7-pin) | Shares the SPI bus: CS 15, DC 26, RST 25 |
| Tare button | GPIO4, INPUT_PULLUP |
| 13.56 MHz RFID tags | One per spool |

**Power:** the ESP32 can brown out when Wi-Fi starts. Use a solid 5 V supply (phone charger or bench supply on VIN) rather than a laptop USB port, and add a capacitor on the 3V3 rail.

## Repository layout

| Path | Contents |
|---|---|
| `firmware/firmware.ino` | Main firmware: HX711 + RC522 + OLED + Wi-Fi + Firestore + offline queue |
| `panel.html` | Web panel (Firebase JS SDK, single file) |
| `firestore.rules` | Firestore security rules |
| `donanim_testi/` | Hardware test sketch (checks each module separately) |
| `firmware_adim4/` | Intermediate step: HX711 + RFID only, no network (useful for bring-up) |

## Setup

1. **Firebase:** create a Firebase project, enable Cloud Firestore and deploy `firestore.rules`.
2. **Firmware:** install the libraries *HX711 (bogde)*, *MFRC522*, *Adafruit GFX Library* and *Adafruit SSD1306*. In `firmware/firmware.ino`, fill in `WIFI_SSID`, `WIFI_SIFRE`, `FIREBASE_PROJE` and `FIREBASE_API_KEY`, then flash with board "ESP32 Dev Module".
3. **Panel:** in `panel.html`, replace the placeholder values in `firebaseConfig` with your project's web config and open the file or host it as a static page.
4. **Calibration:** weigh a few known reference weights and set the calibration factor from the panel.

> **Security note:** there is no authentication yet. The Firestore rules limit which fields can be written, which protects against mistakes but not against someone who has your API key. Adding Firebase Auth is on the roadmap.

## Roadmap

- 3D-printed enclosure and final calibration in the enclosure
- Firebase Authentication for the panel and the device

## Acknowledgements

The idea and the mechanical reference (CAD files) come from [TheoCominotto/Filament-Scale-Database](https://github.com/TheoCominotto/Filament-Scale-Database). The firmware, web panel and Firestore integration in this repository were written from scratch.

## License

MIT – see [LICENSE](LICENSE).

---

## Türkçe

**Filament Tartısı**, atölyedeki 3D yazıcıların filament makaralarını takip etmek için yapılmış ESP32 tabanlı bir tartı istasyonudur. Her makarada bir RFID etiketi bulunur. Makara tartıya konduğunda istasyon etiketi okur, makarayı tartar ve kalan filament miktarını Cloud Firestore'a yazar. Web paneli atölyedeki bütün makaraları anlık olarak gösterir.

Öne çıkan özellikler: öğretme modu (yeni etiket otomatik kayıt açar), Wi-Fi yokken LittleFS'e çevrimdışı kayıt, panelden kalibrasyon, otomatik sıfırlama ve alan bazında denetim yapan Firestore güvenlik kuralları.

Kurulum için yukarıdaki *Setup* bölümüne bakın. Firmware'deki Wi-Fi ve Firebase bilgileri ile paneldeki `firebaseConfig` değerleri yer tutucu olarak bırakılmıştır, bunları kendi bilgilerinizle doldurun.

Geliştiren: Eren Yağan – TÜBİTAK Milli Teknoloji Atölyesi, Van
