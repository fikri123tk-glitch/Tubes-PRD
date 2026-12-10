#include <Arduino.h>
#include <DHT.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <MFRC522.h>
#include <ESP32Servo.h>
#include "esp_system.h"

#define PAKAI_RFID  1
#define PAKAI_SERVO 1

// ---------- pin ----------
#define TFT_CS  5
#define TFT_DC  16
#define TFT_RST 17
#define SDA_PIN 21
#define SCL_PIN 22
#define MPU_ADDR 0x68
#define DHT_PIN 14
#define Gas_PIN 34

#define SPI_SCK  18
#define SPI_MISO 19
#define SPI_MOSI 23

#define BUZZER_PIN 12
#define BEEP_MS       150   // getaran: putus-putus sedang
#define BEEP_CEPAT_MS 70    // gas bahaya: putus-putus cepat
#define BEEP_ALERT_MS 300   // alert rumah: putus-putus lambat

#define RFID_SS   4
#define RFID_RST  27
#define SERVO_PIN 13

#define BTN1 32
#define BTN2 33
#define BTN3 26

// ---------- pengaturan ----------
#define SERVO_TUTUP     0
#define SERVO_BUKA      90
#define GERBANG_BUKA_MS 3000

// layar landscape
#define LEBAR_LAYAR  160
#define TINGGI_LAYAR 128
#define Y_GARIS_ATAS  34    // garis pemisah di bawah judul
#define Y_GARIS_BAWAH 104   // garis pemisah di atas area gerbang dan gas

// ambang simpangan dari kondisi diam (g)
#define TH_RINGAN 0.10
#define TH_SEDANG 0.15
#define TH_KUAT   0.20

#define JENDELA_MS     100   // puncak guncangan dihitung tiap 100 ms
#define HIT_MASUK      3     // 3 jendela beruntun (0,3 detik) baru dianggap gempa
#define TENANG_KELUAR  20    // 20 jendela tenang (2 detik) baru status gempa padam

#define GAS_PANAS_MS   20000
#define GAS_AMBANG     3000  // nilai ADC (0-4095) di atas ini dianggap bahaya, setel sesuai sensormu
#define GAS_TAHAN_MS   10000

Adafruit_ST7735 tft(TFT_CS, TFT_DC, TFT_RST);
MFRC522 rfid(RFID_SS, RFID_RST);
Servo servoGerbang;
DHT dht(DHT_PIN, DHT22);

enum Status { S_AMAN, S_GETAR, S_SEDANG, S_KUAT, S_ALERT };
int tampilan = -1;
uint16_t bgSekarang = ST77XX_BLACK;
float dasar = 1.0;   // besar tarikan saat diam, diukur waktu kalibrasi

// data terbaru dari MPU, diisi oleh bacaG()
float ax = 0, ay = 0, az = 0;      // percepatan per sumbu (g)
float gx = 0, gy = 0, gz = 0;      // kecepatan sudut per sumbu (derajat per detik)
float suhuC = 0;                   // suhu chip MPU (bukan suhu ruangan)
float gTotal = 0;                  // besar total percepatan (g)

uint32_t tUI = 0;

float suhuRuang = NAN;
float kelembapan = NAN;
int gas = 0;
bool gasBahaya = false;
uint32_t gasBahayaSampai = 0;

// alert rumah: true selama belum dimatikan dengan menekan button yang sama lagi
bool alertRumah[3] = {false, false, false};

const byte KARTU_OK[][4] = {
  {0x23, 0xE0, 0x51, 0x07},
  {0xFA, 0xFA, 0x91, 0xD5},
  {0x4A, 0xF4, 0x90, 0xD5}
};
const int JML_KARTU = sizeof(KARTU_OK) / sizeof(KARTU_OK[0]);

bool gerbangBuka = false;
bool modeGempa = false;
uint32_t gerbangTutupAt = 0;
uint32_t tolakSampai = 0;
int gateTampil = -1;

bool mute = false;
uint32_t simSampai = 0;          // simulasi gempa aktif sampai waktu ini

// ---------- diagnosa reset ----------

const char *alasanReset() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "power on normal";
    case ESP_RST_SW:        return "restart software";
    case ESP_RST_PANIC:     return "CRASH (panic)";
    case ESP_RST_INT_WDT:   return "watchdog interrupt";
    case ESP_RST_TASK_WDT:  return "watchdog task";
    case ESP_RST_WDT:       return "watchdog lain";
    case ESP_RST_BROWNOUT:  return "BROWNOUT (daya drop)";
    case ESP_RST_DEEPSLEEP: return "bangun deep sleep";
    default:                return "tidak diketahui";
  }
}

// ---------- I2C ----------

void tulis(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

uint8_t baca1(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1) != 1) return 0xFF;
  return Wire.read();
}

// baca 14 byte sekaligus: accel XYZ, suhu, gyro XYZ. Total percepatan keluar lewat parameter g.
bool bacaG(float &g) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return false;
  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();

  ax = (int16_t)((b[0] << 8) | b[1]) / 8192.0;     // range +-4 g
  ay = (int16_t)((b[2] << 8) | b[3]) / 8192.0;
  az = (int16_t)((b[4] << 8) | b[5]) / 8192.0;
  suhuC = (int16_t)((b[6] << 8) | b[7]) / 333.87 + 21.0;
  gx = (int16_t)((b[8] << 8) | b[9]) / 131.0;      // range +-250 dps
  gy = (int16_t)((b[10] << 8) | b[11]) / 131.0;
  gz = (int16_t)((b[12] << 8) | b[13]) / 131.0;

  g = sqrt(ax * ax + ay * ay + az * az);
  gTotal = g;
  return true;
}

// ---------- DHT22 dan sensor gas ----------

void bacaLingkungan() {
  static uint32_t tDHT = 0, tGas = 0;

  if (millis() - tDHT >= 2000) {          // DHT22 minimal 2 detik antar bacaan
    tDHT = millis();
    float h = dht.readHumidity();
    float t = dht.readTemperature();
    if (!isnan(h) && !isnan(t)) {
      kelembapan = h;
      suhuRuang = t;
    }
  }

  if (millis() - tGas >= 250) {
    tGas = millis();
    gas = analogRead(Gas_PIN);
    if (millis() > GAS_PANAS_MS && gas > GAS_AMBANG) {
      if (!gasBahaya) Serial.printf("GAS BAHAYA (ADC %d)\n", gas);
      gasBahaya = true;
      gasBahayaSampai = millis() + GAS_TAHAN_MS;
    } else if (gasBahaya && (int32_t)(millis() - gasBahayaSampai) >= 0) {
      gasBahaya = false;
      Serial.println("Gas kembali aman");
    }
  }
}

// ---------- alert rumah ----------

bool adaAlert() {
  return alertRumah[0] || alertRumah[1] || alertRumah[2];
}

// tekan sekali = alert rumah itu aktif, tekan lagi = alert rumah itu mati
void ubahAlert(int rumah) {
  bool &a = alertRumah[rumah - 1];
  a = !a;
  Serial.printf("Rumah %d: %s\n", rumah, a ? "ALERT AKTIF" : "ALERT DIMATIKAN");
  tampilan = -1;   // paksa layar digambar ulang supaya daftar rumah ikut berubah
}

// ---------- tampilan (landscape 160 x 128) ----------

// cetak teks rata tengah secara horizontal
void tengah(const char *t, int y, int size) {
  tft.setTextSize(size);
  int w = strlen(t) * 6 * size;
  tft.setCursor((LEBAR_LAYAR - w) / 2, y);
  tft.print(t);
}

void gambar(int s) {
  if (s == tampilan) return;
  tampilan = s;
  gateTampil = -1;   // paksa gambar ulang info gerbang
  tUI = 0;           // paksa gambar ulang angka sensor
  const char *nama[] = {"AMAN", "GETARAN RINGAN", "GEMPA SEDANG", "GEMPA KUAT", "ALERT RUMAH"};
  Serial.printf("Status: %s\n", nama[s]);

  tft.setTextWrap(false);
  if (s == S_AMAN) {
    bgSekarang = ST77XX_BLACK;
    tft.fillScreen(bgSekarang);
    tft.setTextColor(ST77XX_GREEN, bgSekarang);
    tengah("AMAN", 2, 2);
    tengah("Tidak ada getaran", 22, 1);
  } else if (s == S_GETAR) {
    bgSekarang = ST77XX_BLACK;
    tft.fillScreen(bgSekarang);
    tft.setTextColor(ST77XX_YELLOW, bgSekarang);
    tengah("GETARAN", 2, 2);
    tengah("Ringan, belum gempa", 22, 1);
  } else if (s == S_ALERT) {
    bgSekarang = ST77XX_RED;
    tft.fillScreen(bgSekarang);
    tft.setTextColor(ST77XX_WHITE, bgSekarang);
    tengah("ALERT", 0, 2);
    char buf[24] = "RUMAH";
    for (int i = 0; i < 3; i++) {
      if (alertRumah[i]) {
        char d[4];
        snprintf(d, sizeof(d), " %d", i + 1);
        strcat(buf, d);
      }
    }
    tengah(buf, 17, 2);
  } else {
    bgSekarang = ST77XX_RED;
    tft.fillScreen(bgSekarang);
    tft.setTextColor(ST77XX_WHITE, bgSekarang);
    tengah("GEMPA", 2, 2);
    tengah(s == S_SEDANG ? "Level SEDANG" : "Level KUAT", 22, 1);
  }

  tft.drawFastHLine(0, Y_GARIS_ATAS, LEBAR_LAYAR, ST77XX_WHITE);
  tft.drawFastHLine(0, Y_GARIS_BAWAH, LEBAR_LAYAR, ST77XX_WHITE);
  // area bawah (gerbang dan gas) selalu hitam supaya teks gas merah tetap terbaca
  tft.fillRect(0, Y_GARIS_BAWAH + 1, LEBAR_LAYAR, TINGGI_LAYAR - Y_GARIS_BAWAH - 1, ST77XX_BLACK);
}

// kolom kiri: accel dan ringkasan MPU, kolom kanan: gyro dan DHT22, bawah: gas
void updateUI(float simp) {
  char buf[32];
  const int KIRI = 2, KANAN = 84;
  tft.setTextSize(1);

  // judul kolom
  tft.setTextColor(ST77XX_YELLOW, bgSekarang);
  tft.setCursor(KIRI, 37);   tft.print("ACCEL(g)");
  tft.setCursor(KANAN, 37);  tft.print("GYRO(dps)");

  tft.setTextColor(ST77XX_WHITE, bgSekarang);
  snprintf(buf, sizeof(buf), "X:%+.3f", ax);   tft.setCursor(KIRI, 46);   tft.print(buf);
  snprintf(buf, sizeof(buf), "Y:%+.3f", ay);   tft.setCursor(KIRI, 55);   tft.print(buf);
  snprintf(buf, sizeof(buf), "Z:%+.3f", az);   tft.setCursor(KIRI, 64);   tft.print(buf);
  snprintf(buf, sizeof(buf), "X:%+6.1f", gx);  tft.setCursor(KANAN, 46);  tft.print(buf);
  snprintf(buf, sizeof(buf), "Y:%+6.1f", gy);  tft.setCursor(KANAN, 55);  tft.print(buf);
  snprintf(buf, sizeof(buf), "Z:%+6.1f", gz);  tft.setCursor(KANAN, 64);  tft.print(buf);

  // ringkasan MPU di kiri
  snprintf(buf, sizeof(buf), "Tot  %.3f g", gTotal);  tft.setCursor(KIRI, 75);  tft.print(buf);
  snprintf(buf, sizeof(buf), "Simp %.3f g", simp);    tft.setCursor(KIRI, 84);  tft.print(buf);
  snprintf(buf, sizeof(buf), "MPU %5.1f C", suhuC);   tft.setCursor(KIRI, 93);  tft.print(buf);

  // DHT22 di kanan
  tft.setTextColor(ST77XX_YELLOW, bgSekarang);
  tft.setCursor(KANAN, 75);  tft.print("DHT22");
  tft.setTextColor(ST77XX_WHITE, bgSekarang);
  if (isnan(suhuRuang)) {
    snprintf(buf, sizeof(buf), "T: belum    ");
    tft.setCursor(KANAN, 84);  tft.print(buf);
    snprintf(buf, sizeof(buf), "H: belum    ");
    tft.setCursor(KANAN, 93);  tft.print(buf);
  } else {
    snprintf(buf, sizeof(buf), "T:%.1f C   ", suhuRuang);
    tft.setCursor(KANAN, 84);  tft.print(buf);
    snprintf(buf, sizeof(buf), "H:%.0f %%   ", kelembapan);
    tft.setCursor(KANAN, 93);  tft.print(buf);
  }

  // gas, di area hitam paling bawah
  if (gasBahaya) {
    tft.setTextColor(ST77XX_RED, ST77XX_BLACK);
    snprintf(buf, sizeof(buf), "GAS BAHAYA! %4d   ", gas);
  } else if (millis() < GAS_PANAS_MS) {
    tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
    snprintf(buf, sizeof(buf), "Gas: pemanasan...  ");
  } else {
    tft.setTextColor(ST77XX_GREEN, ST77XX_BLACK);
    snprintf(buf, sizeof(buf), "Gas: %4d aman     ", gas);
  }
  tft.setCursor(4, 118);  tft.print(buf);
}

void gambarGerbang(int st) {
  if (st == gateTampil) return;
  gateTampil = st;
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(4, 108);
  if (st == 1)      tft.print("Gerbang: BUKA    ");
  else if (st == 2) tft.print("Kartu ditolak   ");
  else              tft.print("Gerbang: TUTUP  ");
}

// ---------- buzzer ----------

// 0 mati, 1 putus-putus sedang (getaran), 2 bunyi terus (gempa),
// 3 putus-putus cepat (gas), 4 putus-putus lambat (alert rumah)
int modeBuzzer = 0;

void updateBuzzer() {
  if (mute || modeBuzzer == 0) {
    digitalWrite(BUZZER_PIN, LOW);
  } else if (modeBuzzer == 2) {
    digitalWrite(BUZZER_PIN, HIGH);
  } else {
    uint32_t periode = BEEP_MS;
    if (modeBuzzer == 3) periode = BEEP_CEPAT_MS;
    else if (modeBuzzer == 4) periode = BEEP_ALERT_MS;
    digitalWrite(BUZZER_PIN, ((millis() / periode) % 2) ? LOW : HIGH);
  }
}

// ---------- RFID dan gerbang ----------

void bukaGerbang() {
#if PAKAI_SERVO
  servoGerbang.write(SERVO_BUKA);
#endif
  gerbangBuka = true;
  Serial.println("Gerbang: BUKA");
}

void tutupGerbang() {
#if PAKAI_SERVO
  servoGerbang.write(SERVO_TUTUP);
#endif
  gerbangBuka = false;
  Serial.println("Gerbang: TUTUP");
}

#if PAKAI_RFID
bool kartuValid() {
  if (rfid.uid.size != 4) return false;
  for (int k = 0; k < JML_KARTU; k++) {
    bool cocok = true;
    for (int i = 0; i < 4; i++) {
      if (rfid.uid.uidByte[i] != KARTU_OK[k][i]) { cocok = false; break; }
    }
    if (cocok) return true;
  }
  return false;
}

void cekKartu() {
  static uint32_t tBaca = 0;
  if (millis() - tBaca < 150) return;   // cukup 6-7 kali per detik
  tBaca = millis();

  if (!rfid.PICC_IsNewCardPresent()) return;
  if (!rfid.PICC_ReadCardSerial()) return;

  Serial.print("UID:");
  for (byte i = 0; i < rfid.uid.size; i++) Serial.printf(" %02X", rfid.uid.uidByte[i]);
  Serial.println();

  if (kartuValid()) {
    if (!gerbangBuka) bukaGerbang();
    gerbangTutupAt = millis() + GERBANG_BUKA_MS;
  } else {
    tolakSampai = millis() + 1500;
    Serial.println("Kartu tidak dikenal");
  }

  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
}
#endif

void updateGerbang() {
  // saat gempa, gerbang dipaksa buka buat evakuasi (hapus blok ini kalau tidak mau)
  if (modeGempa) {
    if (!gerbangBuka) bukaGerbang();
    gerbangTutupAt = millis() + GERBANG_BUKA_MS;
  }

  if (gerbangBuka && (int32_t)(millis() - gerbangTutupAt) >= 0) tutupGerbang();

  if (millis() < tolakSampai) gambarGerbang(2);
  else                        gambarGerbang(gerbangBuka ? 1 : 0);
}

// ---------- tombol rumah ----------

bool tekan(int pin, int idx) {
  static bool lama[3] = {HIGH, HIGH, HIGH};
  static uint32_t t[3] = {0, 0, 0};
  bool now = digitalRead(pin);
  if (now != lama[idx] && millis() - t[idx] > 50) {
    t[idx] = millis();
    lama[idx] = now;
    return now == LOW;   // true cuma saat baru ditekan
  }
  return false;
}

void cekButton() {
  if (tekan(BTN1, 0)) ubahAlert(1);
  if (tekan(BTN2, 1)) ubahAlert(2);
  if (tekan(BTN3, 2)) ubahAlert(3);
}

// ---------- setup dan loop ----------

void setup() {
  Serial.begin(115200);
  dht.begin();
  delay(300);
  Serial.println();
  Serial.println("=== BOOT ===");
  Serial.printf("Alasan reset: %s\n", alasanReset());

  // kunci dua chip SPI dulu supaya tidak saling nyaut
  pinMode(TFT_CS, OUTPUT);   digitalWrite(TFT_CS, HIGH);
  pinMode(RFID_SS, OUTPUT);  digitalWrite(RFID_SS, HIGH);
  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(Gas_PIN, INPUT);
  pinMode(BTN1, INPUT_PULLUP);
  pinMode(BTN2, INPUT_PULLUP);
  pinMode(BTN3, INPUT_PULLUP);

  tft.initR(INITR_BLACKTAB);   // kalau warna aneh, coba INITR_GREENTAB
  tft.setRotation(1);          // landscape 160x128, kalau terbalik (atas jadi bawah) ganti jadi 3
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setCursor(4, 4);
  tft.print("Reset:");
  tft.setCursor(4, 16);
  tft.print(alasanReset());
  Serial.println("TFT siap");

#if PAKAI_RFID
  rfid.PCD_Init();
  byte v = rfid.PCD_ReadRegister(MFRC522::VersionReg);
  Serial.printf("RC522 versi: 0x%02X (normal 0x91 atau 0x92)\n", v);
  tft.setCursor(4, 32);
  tft.printf("RC522: 0x%02X", v);
#else
  Serial.println("RFID dimatikan lewat PAKAI_RFID");
#endif

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  tulis(0x6B, 0x00);   // bangunin sensor
  delay(100);

  uint8_t who = baca1(0x75);
  Serial.printf("MPU WHO_AM_I: 0x%02X\n", who);
  tft.setCursor(4, 48);
  tft.printf("MPU: 0x%02X", who);
  if (who == 0x00 || who == 0xFF) {
    tft.setTextColor(ST77XX_RED, ST77XX_BLACK);
    tft.setCursor(4, 64);
    tft.print("MPU tidak terdeteksi");
    while (true) delay(1000);
  }
  delay(2000);   // waktu buat baca info boot di layar
  tft.fillScreen(ST77XX_BLACK);

  tulis(0x1C, 0x08);   // accel +-4 g, cukup buat guncangan keras
  tulis(0x1B, 0x00);   // gyro +-250 derajat per detik
  tulis(0x1A, 0x03);   // filter bawaan chip
  tulis(0x1D, 0x03);

  // kalibrasi 2 detik, sensor harus diam
  tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setCursor(29, 50);  tft.print("Kalibrasi 2 detik");
  tft.setCursor(29, 66);  tft.print("Jangan digerakkan");
  float total = 0;
  int n = 0;
  for (int i = 0; i < 200; i++) {
    float g;
    if (bacaG(g)) { total += g; n++; }
    delay(10);
  }
  if (n > 0) dasar = total / n;
  Serial.printf("Dasar: %.3f g\n", dasar);

  digitalWrite(BUZZER_PIN, HIGH);   // bip sekali tanda siap sekaligus tes buzzer
  delay(150);
  digitalWrite(BUZZER_PIN, LOW);

#if PAKAI_SERVO
  // servo dinyalakan paling akhir supaya lonjakan arusnya tidak ganggu boot
  ESP32PWM::allocateTimer(0);
  servoGerbang.setPeriodHertz(50);
  servoGerbang.attach(SERVO_PIN, 500, 2400);
  servoGerbang.write(SERVO_TUTUP);
  Serial.println("Servo siap");
#else
  Serial.println("Servo dimatikan lewat PAKAI_SERVO");
#endif
  Serial.println("=== SIAP ===");
}

void loop() {
  static uint32_t tJendela = millis();
  static float puncak = 0, terakhir = 0;
  static int hit = 0, tenang = 0, levelMax = 0;
  static bool gempa = false;
  static uint32_t getarSampai = 0;                // getaran ringan dianggap berlangsung sampai waktu ini
  static float gMin = 9, gMax = 0, gJumlah = 0;   // statistik per jendela buat mendeteksi diam
  static int gN = 0, diam = 0;

  // status gabungan dihitung tiap putaran, jadi buzzer tetap benar walau MPU sempat gagal baca
  bool sim = millis() < simSampai;
  bool getar = millis() < getarSampai;
  bool alert = adaAlert();
  modeGempa = gempa || sim;
  // prioritas: gempa (terus) > gas bahaya (cepat) > alert rumah (lambat) > getaran (sedang) > mati
  modeBuzzer = modeGempa ? 2 : (gasBahaya ? 3 : (alert ? 4 : (getar ? 1 : 0)));

  updateBuzzer();
  bacaLingkungan();
#if PAKAI_RFID
  cekKartu();
#endif
  updateGerbang();
  cekButton();

  float g;
  if (!bacaG(g)) { delay(50); return; }

  float simpang = fabs(g - dasar);
  if (simpang > puncak) puncak = simpang;
  if (g < gMin) gMin = g;
  if (g > gMax) gMax = g;
  gJumlah += g;
  gN++;

  if (millis() - tJendela >= JENDELA_MS) {
    tJendela = millis();
    int lv = puncak >= TH_KUAT ? 3 : puncak >= TH_SEDANG ? 2 : puncak >= TH_RINGAN ? 1 : 0;
    terakhir = puncak;
    puncak = 0;
    if (lv >= 1) getarSampai = millis() + 1000;   // tahan 1 detik biar buzzer dan layar nggak kedip-kedip

    // sensor benar-benar diam (jitter kecil) selama 0,5 detik: patokan digeser ke posisi sekarang
    if (gN > 0) {
      float rata = gJumlah / gN;
      diam = ((gMax - gMin) < 0.03) ? diam + 1 : 0;
      if (diam >= 5) dasar += 0.3 * (rata - dasar);
    }
    gMin = 9; gMax = 0; gJumlah = 0; gN = 0;

    if (!gempa) {
      hit = (lv >= 2) ? hit + 1 : 0;
      if (hit >= HIT_MASUK) {
        gempa = true;
        tenang = 0;
        levelMax = lv;
      }
    } else {
      if (lv > levelMax) levelMax = lv;
      tenang = (lv < 2) ? tenang + 1 : 0;
      if (tenang >= TENANG_KELUAR) {
        gempa = false;
        hit = 0;
        levelMax = 0;
      }
    }

    sim = millis() < simSampai;
    getar = millis() < getarSampai;
    alert = adaAlert();
    bool gempaAktif = gempa || sim;
    modeGempa = gempaAktif;

    if (gempaAktif) gambar((sim || levelMax >= 3) ? S_KUAT : S_SEDANG);
    else if (alert) gambar(S_ALERT);
    else            gambar(getar ? S_GETAR : S_AMAN);
  }

  if (millis() - tUI > 200 && tampilan >= 0) {
    tUI = millis();
    updateUI(terakhir);
  }

  delay(5);
}