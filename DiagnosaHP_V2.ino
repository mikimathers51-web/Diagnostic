/*
  Diagnosa HP Universal V2.1 - ESP32-S3 BLE UART Monitor + Smart Power
  Library: NimBLE-Arduino 2.x
  Board: ESP32-S3 Dev Module (or matching board definition)
  Optional: INA219 atau INA226 (I2C) untuk arus/tegangan + MOSFET load switch

  V2.1 vs V2:
  - Smart Power mode: baca arus/tegangan (INA219/INA226), ON/OFF supply via MOSFET
  - Limit arus software + auto cut-off overcurrent
  - Status JSON: i_mA, vbat_mV, pwr, limit_mA, oc, pwr_ok
  - Perintah baru: PWR=ON|OFF, LIMIT=<mA>, PWR?
  - Ring buffer 64KB (ESP32-S3), dropped counter, uptime_ms, lastLine

  SAFETY:
  - RX_ONLY UART. Phone UART TX -> ESP32 RX + common GND.
  - Jangan sambungkan ESP32 TX ke HP.
  - Verifikasi tegangan test point. ESP32 GPIO TIDAK 5V tolerant.
  - Supply HP HARUS dari PSU lab, BUKAN dari USB ESP32.
  - INA219/INA226 high-side + shunt sesuai range (default 0.1 ohm, 3.2A). Pilih via POWER_SENSOR.
  - Kalibrasi shunt sebelum dipakai di board real.
*/

#include <Arduino.h>
#include <Wire.h>
#include <NimBLEDevice.h>

// ===================== PIN & FITUR =====================
#define DEVICE_NAME       "DiagnosaHP-S3"
#define UART_RX_PIN       18       // UBAH sesuai pinout board
#define UART_PORT         1
#define DEFAULT_BAUD      115200
#define LOG_RING_SIZE     65536    // 64KB — turunkan ke 16384 jika SRAM ketat
#define NOTIFY_CHUNK      160
#define CMD_QUEUE_SIZE    4
#define LINE_MAX          320

// Smart Power (set 0 untuk matikan total fitur power)
#define ENABLE_SMART_POWER  1
#define I2C_SDA_PIN         8      // UBAH sesuai board
#define I2C_SCL_PIN         9
#define PWR_MOSFET_PIN      7      // GPIO ke gate driver / logic-level MOSFET
#define PWR_ACTIVE_HIGH     1      // 1 = HIGH = supply ON
#define DEFAULT_LIMIT_MA    1500   // soft limit default
#define PWR_SAMPLE_MS       5      // cek arus cepat
#define PWR_OC_DELAY_MS     50     // toleransi lonjakan di atas limit
#define PWR_HARD_MA         3100   // di atas ini (dekat batas sensor) putus cepat
#define PWR_HARD_DELAY_MS   10
#define PWR_MAX_ON_MS       (10UL * 60UL * 1000UL)  // mati otomatis 10 menit
#define PWR_MAX_READ_FAIL   10     // sensor gagal berturut-turut -> OFF

// Pilih sensor: 219 atau 226
#define POWER_SENSOR_INA219  1
#define POWER_SENSOR_INA226  2
#define POWER_SENSOR         POWER_SENSOR_INA219   // <-- ganti ke POWER_SENSOR_INA226 jika perlu

#define INA_I2C_ADDR        0x40   // default banyak modul; cek A0/A1

// Shunt (ohm) & arus max yang diharapkan — sesuaikan modul
// INA219 modul umum 0.1 ohm; INA226 sering 0.1 ohm juga
#define INA_SHUNT_OHMS      0.1f
#define INA_MAX_EXPECTED_A  3.2f

static const char* SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
static const char* RX_UUID      = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";
static const char* TX_UUID      = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";
static const char* STATUS_UUID  = "6E400004-B5A3-F393-E0A9-E50E24DCCA9E";
static const char* DATA_UUID    = "6E400005-B5A3-F393-E0A9-E50E24DCCA9E";
NimBLECharacteristic* dataCharacteristic = nullptr;

HardwareSerial PhoneUART(UART_PORT);
NimBLECharacteristic* txCharacteristic = nullptr;
NimBLECharacteristic* statusCharacteristic = nullptr;

static char logRing[LOG_RING_SIZE];
static size_t ringWrite = 0;
static size_t ringUsed = 0;
static uint32_t droppedBytes = 0;

static uint32_t currentBaud = DEFAULT_BAUD;
static uint64_t totalBytes = 0;
static uint8_t  bootStage = 0;
static uint8_t  chipset = 0;   // 0=? 1=MTK 2=QC 3=Samsung 4=Unisoc
static uint32_t lastStatusUpdate = 0;
static uint32_t sessionStartMs = 0;
static bool     bleReady = false;

static uint16_t errStorage = 0;
static uint16_t errRam     = 0;
static uint16_t errPmic    = 0;
static uint16_t errAuth    = 0;
static uint16_t errKernel  = 0;
static uint16_t errMisc    = 0;
static uint16_t errTotal   = 0;

static char lastErrorHint[48] = "-";
static char lastLineBuf[96] = "-";
static String lineWindow;

static char cmdQueue[CMD_QUEUE_SIZE][48];
static volatile uint8_t cmdHead = 0;
static volatile uint8_t cmdTail = 0;

#if ENABLE_SMART_POWER
static bool  pwrEnabled = false;
static bool  pwrSensorOk = false;
static bool  pwrOvercurrent = false;
static int32_t pwrLimitMa = DEFAULT_LIMIT_MA;
static float pwrCurrentMa = 0;
static float pwrBusMv = 0;
static uint32_t lastPwrSample = 0;
static float inaCurrentLsb = 0; // mA per bit
#endif

// ---------- ring / helpers ----------
void appendRing(const uint8_t* data, size_t len) {
  for (size_t i = 0; i < len; ++i) {
    if (ringUsed >= LOG_RING_SIZE) {
      // full: drop oldest by advancing conceptually via overwrite + count drop
      droppedBytes++;
    }
    logRing[ringWrite] = (char)data[i];
    ringWrite = (ringWrite + 1) % LOG_RING_SIZE;
    if (ringUsed < LOG_RING_SIZE) ringUsed++;
  }
}

bool enqueueCmd(const char* s) {
  uint8_t next = (cmdHead + 1) % CMD_QUEUE_SIZE;
  if (next == cmdTail) return false;
  strncpy(cmdQueue[cmdHead], s, sizeof(cmdQueue[0]) - 1);
  cmdQueue[cmdHead][sizeof(cmdQueue[0]) - 1] = 0;
  cmdHead = next;
  return true;
}

bool dequeueCmd(char* out, size_t outLen) {
  if (cmdTail == cmdHead) return false;
  strncpy(out, cmdQueue[cmdTail], outLen - 1);
  out[outLen - 1] = 0;
  cmdTail = (cmdTail + 1) % CMD_QUEUE_SIZE;
  return true;
}

String lowerCopy(const String& in) {
  String s = in;
  s.toLowerCase();
  return s;
}

bool hasWord(const String& s, const char* w) {
  return s.indexOf(w) >= 0;
}

void setLastLine(const String& line) {
  size_t n = line.length();
  if (n >= sizeof(lastLineBuf)) n = sizeof(lastLineBuf) - 1;
  memcpy(lastLineBuf, line.c_str(), n);
  lastLineBuf[n] = 0;
  // strip non-printable for JSON safety
  for (size_t i = 0; i < n; ++i) {
    char c = lastLineBuf[i];
    if (c < 32 || c > 126) lastLineBuf[i] = ' ';
  }
}

void detectChipset(const String& s) {
  if (chipset) return;
  if (hasWord(s, "mtk") || hasWord(s, "mediatek") || hasWord(s, "preloader") ||
      hasWord(s, "brom") || hasWord(s, "da_preloader")) {
    chipset = 1;
    return;
  }
  if (hasWord(s, "qualcomm") || hasWord(s, "qcom") || hasWord(s, "xbl") ||
      hasWord(s, "sahara") || hasWord(s, "abl")) {
    chipset = 2;
    return;
  }
  if (hasWord(s, "exynos") || hasWord(s, "sboot") ||
      (hasWord(s, "samsung") && hasWord(s, "boot"))) {
    chipset = 3;
    return;
  }
  if (hasWord(s, "unisoc") || hasWord(s, "spreadtrum") || hasWord(s, "ums")) {
    chipset = 4;
  }
}

void classifyError(const String& s) {
  const char* generic[] = {
    "error", "failed", "fail", "panic", "fatal", "timeout", "not found", NULL
  };
  bool hit = false;
  if (hasWord(s, "emmc") || hasWord(s, "ufs") || hasWord(s, "nand") ||
      hasWord(s, "mmc") || hasWord(s, "partition") || hasWord(s, "rpmb") ||
      hasWord(s, "storage")) {
    errStorage++; hit = true; strncpy(lastErrorHint, "storage", sizeof(lastErrorHint) - 1);
  }
  if (hasWord(s, "dram") || hasWord(s, "ddr") || hasWord(s, "ram init") ||
      hasWord(s, "oom") || (hasWord(s, "ram") && hasWord(s, "fail"))) {
    errRam++; hit = true; strncpy(lastErrorHint, "ram", sizeof(lastErrorHint) - 1);
  }
  if (hasWord(s, "pmic") || hasWord(s, "voltage") || hasWord(s, "brownout") ||
      hasWord(s, "charger") || hasWord(s, "thermal") || hasWord(s, "power")) {
    errPmic++; hit = true; strncpy(lastErrorHint, "pmic", sizeof(lastErrorHint) - 1);
  }
  if (hasWord(s, "auth") || hasWord(s, "secure") || hasWord(s, "fuse") ||
      hasWord(s, "avb") || hasWord(s, "signature") || hasWord(s, "tee") ||
      hasWord(s, "dm-verity")) {
    errAuth++; hit = true; strncpy(lastErrorHint, "auth", sizeof(lastErrorHint) - 1);
  }
  if (hasWord(s, "panic") || hasWord(s, "oops") || hasWord(s, "watchdog") ||
      hasWord(s, "soft lockup") || hasWord(s, "kernel")) {
    errKernel++; hit = true; strncpy(lastErrorHint, "kernel", sizeof(lastErrorHint) - 1);
  }
  if (!hit) {
    for (int i = 0; generic[i]; ++i) {
      if (hasWord(s, generic[i])) {
        errMisc++;
        strncpy(lastErrorHint, "misc", sizeof(lastErrorHint) - 1);
        hit = true;
        break;
      }
    }
  }
  if (hit) errTotal++;
}

void updateBootStage(const String& s) {
  uint8_t st = 0;
  if (hasWord(s, "preloader") || hasWord(s, "brom") || hasWord(s, "pbl") ||
      hasWord(s, "xbl") || hasWord(s, "sbl1") || hasWord(s, "sboot")) st = 1;
  if (hasWord(s, "dram") || hasWord(s, "ddr") || hasWord(s, "ram init") ||
      hasWord(s, "memory")) st = 2;
  if (hasWord(s, "emmc") || hasWord(s, "ufs") || hasWord(s, "mmc") ||
      hasWord(s, "storage")) st = 3;
  if (hasWord(s, "lk ") || hasWord(s, "little kernel") || hasWord(s, "abl") ||
      hasWord(s, "android bootloader")) st = 4;
  if (hasWord(s, "linux version") || hasWord(s, "booting linux") ||
      hasWord(s, "kernel")) st = 5;
  if (hasWord(s, "zygote") || hasWord(s, "init: ") ||
      hasWord(s, "boot completed") || hasWord(s, "sys.boot_completed")) st = 6;
  if (st > bootStage) bootStage = st;
}

void analyzeBytes(const uint8_t* data, size_t len) {
  for (size_t i = 0; i < len; ++i) {
    char c = (char)data[i];
    if (c == '\r') continue;
    if (c == '\n') {
      if (lineWindow.length() > 0) {
        setLastLine(lineWindow);
        String s = lowerCopy(lineWindow);
        detectChipset(s);
        updateBootStage(s);
        classifyError(s);
      }
      lineWindow = "";
    } else if ((int)lineWindow.length() < LINE_MAX) {
      lineWindow += c;
    }
  }
}

const char* chipsetName() {
  switch (chipset) {
    case 1: return "MTK";
    case 2: return "QC";
    case 3: return "Samsung";
    case 4: return "Unisoc";
    default: return "?";
  }
}

String jsonEscape(const char* s) {
  String o;
  for (; *s; ++s) {
    if (*s == '"' || *s == '\\') { o += '\\'; o += *s; }
    else if ((uint8_t)*s < 32) o += ' ';
    else o += *s;
  }
  return o;
}

// ===================== INA219 / INA226 (minimal, no external lib) =====================
#if ENABLE_SMART_POWER

static const char* powerSensorName() {
#if POWER_SENSOR == POWER_SENSOR_INA226
  return "INA226";
#else
  return "INA219";
#endif
}

static bool inaWrite16(uint8_t reg, uint16_t val) {
  Wire.beginTransmission(INA_I2C_ADDR);
  Wire.write(reg);
  Wire.write((val >> 8) & 0xFF);
  Wire.write(val & 0xFF);
  return Wire.endTransmission() == 0;
}

static bool inaRead16(uint8_t reg, uint16_t* out) {
  Wire.beginTransmission(INA_I2C_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((int)INA_I2C_ADDR, 2) != 2) return false;
  uint16_t v = Wire.read();
  v = (v << 8) | Wire.read();
  *out = v;
  return true;
}

#if POWER_SENSOR == POWER_SENSOR_INA226
// ----- INA226 -----
// Reg: 0x00 config, 0x01 shunt, 0x02 bus, 0x03 power, 0x04 current, 0x05 cal
bool inaSensorBegin() {
  // Reset
  if (!inaWrite16(0x00, 0x8000)) return false;
  delay(2);

  // current_lsb (A) ≈ max_expected / 32768
  float currentLsbA = INA_MAX_EXPECTED_A / 32768.0f;
  inaCurrentLsb = currentLsbA * 1000.0f; // mA/bit for read path

  // CAL = 0.00512 / (current_lsb_A * Rshunt)
  float calF = 0.00512f / (currentLsbA * INA_SHUNT_OHMS);
  if (calF < 1.0f) calF = 1.0f;
  if (calF > 65535.0f) calF = 65535.0f;
  uint16_t cal = (uint16_t)calF;
  if (!inaWrite16(0x05, cal)) return false;

  // Config continuous shunt+bus, averages, conversion times ~1ms
  // AVG=16 (bits 9-11 = 010), VBUSCT=1.1ms, VSHCT=1.1ms, mode=111
  // 0x4127 is a common continuous setting; use 0x4527-ish — simple continuous:
  // B15..0: RST=0, AVG=001 (4), VBUSCT=100 (1.1ms), VSHCT=100, MODE=111
  uint16_t cfg = 0x0000;
  cfg |= (1 << 9);          // AVG bit minimal
  cfg |= (4 << 6);          // VBUSCT
  cfg |= (4 << 3);          // VSHCT
  cfg |= 0x7;               // continuous shunt & bus
  if (!inaWrite16(0x00, cfg)) return false;
  return true;
}

bool inaSensorRead(float* ma, float* busMv) {
  uint16_t rawBus = 0, rawCurrent = 0;
  if (!inaRead16(0x02, &rawBus)) return false;     // bus
  if (!inaRead16(0x04, &rawCurrent)) return false; // current

  // Bus voltage LSB = 1.25 mV; value is bits as-is (no shift like 219)
  *busMv = (float)rawBus * 1.25f;

  int16_t sc = (int16_t)rawCurrent;
  *ma = (float)sc * inaCurrentLsb;
  return true;
}

#else
// ----- INA219 (default) -----
bool inaSensorBegin() {
  if (!inaWrite16(0x00, 0x8000)) return false; // reset
  delay(2);

  inaCurrentLsb = (INA_MAX_EXPECTED_A * 1000.0f) / 32768.0f; // mA/bit
  float currentLsbA = inaCurrentLsb / 1000.0f;
  uint16_t cal = (uint16_t)(0.04096f / (currentLsbA * INA_SHUNT_OHMS));
  if (cal == 0) cal = 1;
  if (!inaWrite16(0x05, cal)) return false;

  // Continuous shunt+bus, 12-bit
  if (!inaWrite16(0x00, 0x399F)) return false;
  return true;
}

bool inaSensorRead(float* ma, float* busMv) {
  uint16_t rawBus = 0, rawCurrent = 0;
  if (!inaRead16(0x02, &rawBus)) return false;
  if (!inaRead16(0x04, &rawCurrent)) return false;

  // Bus: bits 15..3, LSB 4 mV
  *busMv = (float)((rawBus >> 3) * 4);

  int16_t sc = (int16_t)rawCurrent;
  *ma = (float)sc * inaCurrentLsb;
  return true;
}
#endif // POWER_SENSOR

static uint32_t pwrOnSince = 0;
static uint32_t pwrOverSince = 0;   // 0 = arus di bawah limit
static uint32_t pwrHardSince = 0;
static uint8_t  pwrReadFail = 0;

void pwrApplyMosfet(bool on) {
  bool level = PWR_ACTIVE_HIGH ? on : !on;
  digitalWrite(PWR_MOSFET_PIN, level ? HIGH : LOW);
  pwrEnabled = on;
  if (on) pwrOnSince = millis();
  pwrOverSince = 0;
  pwrHardSince = 0;
  pwrReadFail = 0;
  if (!on) pwrOvercurrent = false;
}

void smartPowerSetup() {
  pinMode(PWR_MOSFET_PIN, OUTPUT);
  pwrApplyMosfet(false);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000);
  delay(20);
  pwrSensorOk = inaSensorBegin();
  Serial.printf("SmartPower: MOSFET GPIO %d | %s %s @0x%02X (shunt %.3f ohm)\n",
                PWR_MOSFET_PIN,
                powerSensorName(),
                pwrSensorOk ? "OK" : "NOT FOUND",
                INA_I2C_ADDR,
                INA_SHUNT_OHMS);
}

// 50 sampel/detik, dikirim per 10 sampel (20 byte, uint16 mA)
static uint16_t pwrBatch[10];
static uint8_t  pwrBatchN = 0;
static uint32_t pwrLastRecord = 0;

static void pwrFlush() {
  if (pwrBatchN && dataCharacteristic) {
    dataCharacteristic->setValue((uint8_t*)pwrBatch, pwrBatchN * 2);
    dataCharacteristic->notify();
  }
  pwrBatchN = 0;
}

void smartPowerSample() {
  if (!pwrSensorOk) {
    pwrCurrentMa = 0;
    pwrBusMv = 0;
    return;
  }
  float ma = 0, mv = 0;
  if (!inaSensorRead(&ma, &mv)) {
    if (pwrEnabled && ++pwrReadFail >= PWR_MAX_READ_FAIL) {
      pwrApplyMosfet(false);
      pwrSensorOk = false; // perlu restart ESP32 setelah sensor diperiksa
      Serial.println("[ESP32] Sensor gagal dibaca — PWR OFF");
    }
    return; // keep last values on glitch
  }
  pwrReadFail = 0;
  pwrCurrentMa = fabsf(ma);
  pwrBusMv = mv;

  if (!pwrEnabled) return;
  uint32_t now = millis() | 1; // tidak pernah 0

  if (millis() - pwrLastRecord >= 20) {
    pwrLastRecord = millis();
    pwrBatch[pwrBatchN++] = (uint16_t)pwrCurrentMa;
    if (pwrBatchN >= 10) pwrFlush();
  }

  if (pwrLimitMa > 0 && pwrCurrentMa > (float)pwrLimitMa) {
    if (!pwrOverSince) pwrOverSince = now;
  } else {
    pwrOverSince = 0;
  }
  if (pwrCurrentMa >= PWR_HARD_MA) {
    if (!pwrHardSince) pwrHardSince = now;
  } else {
    pwrHardSince = 0;
  }

  if ((pwrOverSince && now - pwrOverSince >= PWR_OC_DELAY_MS) ||
      (pwrHardSince && now - pwrHardSince >= PWR_HARD_DELAY_MS)) {
    pwrApplyMosfet(false);
    pwrOvercurrent = true;
    pwrFlush(); // kirim lonjakan terakhir
    Serial.printf("[ESP32] OVERCURRENT %.0f mA > limit %d — PWR OFF\n",
                  pwrCurrentMa, (int)pwrLimitMa);
  }
}

void sendStringNotification(const String& s);

// Matikan output jika BLE putus atau terlalu lama menyala
void smartPowerGuard() {
  if (!pwrEnabled) return;
  if (NimBLEDevice::getServer()->getConnectedCount() == 0) {
    pwrApplyMosfet(false);
    Serial.println("[ESP32] BLE putus — PWR OFF");
  } else if (millis() - pwrOnSince >= PWR_MAX_ON_MS) {
    pwrApplyMosfet(false);
    sendStringNotification("\r\n[ESP32] Batas waktu 10 menit — PWR OFF\r\n");
  }
}
#endif // ENABLE_SMART_POWER

// ---------- BLE notify / status ----------
void sendTextNotification(const uint8_t* data, size_t len) {
  if (!txCharacteristic || !bleReady || NimBLEDevice::getServer()->getConnectedCount() == 0) return;

  size_t mtu = NimBLEDevice::getServer()->getPeerInfo(0).getMTU();
  size_t maxLen = min((size_t)NOTIFY_CHUNK, mtu > 23 ? mtu - 3 : (size_t)20);

  size_t offset = 0;
  while (offset < len) {
    size_t n = min(maxLen, len - offset);
    txCharacteristic->setValue(data + offset, n);
    for (int t = 0; t < 20 && !txCharacteristic->notify(); ++t) delay(5);
    offset += n;
    delay(maxLen >= 100 ? 1 : 2);
  }
}

void sendStringNotification(const String& s) {
  sendTextNotification((const uint8_t*)s.c_str(), s.length());
}

String makeStatusJson() {
  String j = "{";
  j += "\"baud\":" + String(currentBaud) + ",";
  j += "\"total\":" + String((unsigned long long)totalBytes) + ",";
  j += "\"dropped\":" + String(droppedBytes) + ",";
  j += "\"uptime_ms\":" + String(millis() - sessionStartMs) + ",";
  j += "\"tahap\":" + String(bootStage) + ",";
  j += "\"chip\":\"" + String(chipsetName()) + "\",";
  j += "\"err\":{";
  j += "\"all\":" + String(errTotal) + ",";
  j += "\"sto\":" + String(errStorage) + ",";
  j += "\"ram\":" + String(errRam) + ",";
  j += "\"pmic\":" + String(errPmic) + ",";
  j += "\"auth\":" + String(errAuth) + ",";
  j += "\"ker\":" + String(errKernel) + ",";
  j += "\"misc\":" + String(errMisc);
  j += "},";
  j += "\"last\":\"" + jsonEscape(lastErrorHint) + "\",";
  j += "\"lastLine\":\"" + jsonEscape(lastLineBuf) + "\",";
  j += "\"uart\":\"rx-only\"";
#if ENABLE_SMART_POWER
  j += ",\"pwr\":\"" + String(pwrEnabled ? "on" : "off") + "\"";
  j += ",\"pwr_ok\":" + String(pwrSensorOk ? "true" : "false");
  j += ",\"sensor\":\"" + String(powerSensorName()) + "\"";
  j += ",\"i_mA\":" + String(pwrCurrentMa, 1);
  j += ",\"vbat_mV\":" + String(pwrBusMv, 0);
  j += ",\"limit_mA\":" + String((int)pwrLimitMa);
  j += ",\"oc\":" + String(pwrOvercurrent ? "true" : "false");
#endif
  j += "}";
  return j;
}

void updateStatus() {
  if (!statusCharacteristic) return;
  statusCharacteristic->setValue(makeStatusJson().c_str());
}

void clearLog() {
  ringWrite = 0;
  ringUsed = 0;
  totalBytes = 0;
  droppedBytes = 0;
  bootStage = 0;
  chipset = 0;
  errStorage = errRam = errPmic = errAuth = errKernel = errMisc = errTotal = 0;
  strncpy(lastErrorHint, "-", sizeof(lastErrorHint) - 1);
  strncpy(lastLineBuf, "-", sizeof(lastLineBuf) - 1);
  lineWindow = "";
  sessionStartMs = millis();
}

void setBaud(uint32_t baud) {
  if (baud != 115200 && baud != 921600 && baud != 3000000) return;
  currentBaud = baud;
  PhoneUART.end();
  delay(20);
  PhoneUART.begin(currentBaud, SERIAL_8N1, UART_RX_PIN, -1);
  sendStringNotification("\r\n[ESP32] UART baud -> " + String(currentBaud) + "\r\n");
}

void runCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd == "PING") {
    sendStringNotification("\r\n[ESP32] PONG\r\n");
  } else if (cmd.startsWith("BAUD=")) {
    setBaud(cmd.substring(5).toInt());
  } else if (cmd == "CLEAR") {
    clearLog();
    sendStringNotification("\r\n[ESP32] LOG CLEARED\r\n");
  } else if (cmd == "REPORT") {
    sendStringNotification("\r\n[ESP32] === REPORT ===\r\n");
    sendStringNotification(makeStatusJson() + "\r\n");
    size_t start = (ringWrite + LOG_RING_SIZE - ringUsed) % LOG_RING_SIZE;
    size_t remaining = ringUsed;
    while (remaining > 0) {
      size_t n = min(remaining, (size_t)NOTIFY_CHUNK);
      uint8_t temp[NOTIFY_CHUNK];
      for (size_t i = 0; i < n; ++i) temp[i] = (uint8_t)logRing[(start + i) % LOG_RING_SIZE];
      sendTextNotification(temp, n);
      start = (start + n) % LOG_RING_SIZE;
      remaining -= n;
    }
    sendStringNotification("\r\n[ESP32] === END REPORT ===\r\n");
  } else if (cmd == "STATUS") {
    sendStringNotification("\r\n[ESP32] " + makeStatusJson() + "\r\n");
#if ENABLE_SMART_POWER
  } else if (cmd == "PWR=ON" || cmd == "PWR ON") {
    if (!pwrSensorOk) {
      // tanpa sensor tidak ada pengaman: tolak
      sendStringNotification("\r\n[ESP32] PWR ditolak: sensor tidak terdeteksi\r\n");
    } else {
      pwrOvercurrent = false;
      pwrApplyMosfet(true);
      sendStringNotification("\r\n[ESP32] PWR ON (limit " + String((int)pwrLimitMa) + " mA)\r\n");
    }
  } else if (cmd == "PWR=OFF" || cmd == "PWR OFF") {
    pwrApplyMosfet(false);
    sendStringNotification("\r\n[ESP32] PWR OFF\r\n");
  } else if (cmd.startsWith("LIMIT=")) {
    int v = cmd.substring(6).toInt();
    if (v < 50) v = 50;
    if (v > 10000) v = 10000;
    pwrLimitMa = v;
    sendStringNotification("\r\n[ESP32] LIMIT=" + String((int)pwrLimitMa) + " mA\r\n");
  } else if (cmd == "PWR?" || cmd == "PWR") {
    String s = "\r\n[ESP32] pwr=";
    s += pwrEnabled ? "on" : "off";
    s += " i_mA=";
    s += String(pwrCurrentMa, 1);
    s += " vbat_mV=";
    s += String(pwrBusMv, 0);
    s += " limit=";
    s += String((int)pwrLimitMa);
    s += " oc=";
    s += pwrOvercurrent ? "1" : "0";
    s += " sensor=";
    s += powerSensorName();
    s += pwrSensorOk ? ":ok" : ":missing";
    s += "\r\n";
    sendStringNotification(s);
#endif
  } else {
    sendStringNotification("\r\n[ESP32] CMD? PING BAUD= CLEAR REPORT STATUS"
#if ENABLE_SMART_POWER
      " PWR=ON PWR=OFF LIMIT= PWR?"
#endif
      "\r\n");
  }
}

class CommandCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* characteristic, NimBLEConnInfo& connInfo) override {
    std::string raw = characteristic->getValue();
    if (raw.size() > 0) enqueueCmd(raw.c_str());
  }
};

void setupBle() {
  NimBLEDevice::init(DEVICE_NAME);
  NimBLEDevice::setMTU(247);

  NimBLEServer* server = NimBLEDevice::createServer();
  server->advertiseOnDisconnect(true);
  NimBLEService* service = server->createService(SERVICE_UUID);

  txCharacteristic = service->createCharacteristic(TX_UUID, NIMBLE_PROPERTY::NOTIFY);

  NimBLECharacteristic* rxCharacteristic = service->createCharacteristic(
    RX_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  rxCharacteristic->setCallbacks(new CommandCallbacks());

  dataCharacteristic = service->createCharacteristic(DATA_UUID, NIMBLE_PROPERTY::NOTIFY);
  statusCharacteristic = service->createCharacteristic(STATUS_UUID, NIMBLE_PROPERTY::READ);
  statusCharacteristic->setValue(makeStatusJson().c_str());

  service->start();

  NimBLEAdvertising* advertising = NimBLEDevice::getAdvertising();
  advertising->addServiceUUID(SERVICE_UUID);
  advertising->enableScanResponse(true);
  advertising->setName(DEVICE_NAME);
  advertising->start();

  bleReady = true;
}

void setup() {
  Serial.begin(115200);
  delay(200);
  sessionStartMs = millis();

#if ENABLE_SMART_POWER
  smartPowerSetup();
#endif

  PhoneUART.setRxBufferSize(32768);
  PhoneUART.begin(DEFAULT_BAUD, SERIAL_8N1, UART_RX_PIN, -1);
  setupBle();

  Serial.println();
  Serial.println("Diagnosa HP V2.1 ready (UART + Smart Power INA219/226)");
  Serial.printf("BLE: %s | UART RX GPIO: %d (RX-only)\n", DEVICE_NAME, UART_RX_PIN);
  Serial.println("CMD: PING BAUD= CLEAR REPORT STATUS PWR=ON PWR=OFF LIMIT= PWR?");
}

void loop() {
  static uint8_t buffer[NOTIFY_CHUNK];
  static char cmdBuf[48];

  while (dequeueCmd(cmdBuf, sizeof(cmdBuf))) {
    runCommand(String(cmdBuf));
  }

  if (PhoneUART.available() > 0) {
    size_t n = 0;
    while (PhoneUART.available() && n < sizeof(buffer)) {
      int v = PhoneUART.read();
      if (v >= 0) buffer[n++] = (uint8_t)v;
    }
    if (n > 0) {
      totalBytes += n;
      appendRing(buffer, n);
      analyzeBytes(buffer, n);
      sendTextNotification(buffer, n);
    }
  }

#if ENABLE_SMART_POWER
  if (millis() - lastPwrSample >= PWR_SAMPLE_MS) {
    bool prevOc = pwrOvercurrent;
    smartPowerSample();
    if (pwrOvercurrent && !prevOc) {
      sendStringNotification(
        "\r\n[ESP32] OVERCURRENT " + String(pwrCurrentMa, 0) +
        " mA > " + String((int)pwrLimitMa) + " — PWR OFF\r\n");
    }
    lastPwrSample = millis();
  }
  smartPowerGuard();
#endif

  if (millis() - lastStatusUpdate >= 200) {
    updateStatus();
    lastStatusUpdate = millis();
  }

  delay(1);
}
