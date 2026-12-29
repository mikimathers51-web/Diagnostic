/*
  Diagnosa HP Universal V2 - ESP32-S3 BLE UART Monitor (Optimized)
  Library: NimBLE-Arduino 2.x
  Board: ESP32-S3 Dev Module (or matching board definition)

  V2 vs V1:
  - Klasifikasi error: storage / RAM / PMIC / auth / kernel / misc
  - Deteksi chipset heuristik: MTK / Qualcomm / Samsung / Unisoc
  - Last-error hint
  - Ring buffer 16KB, UART RX buffer 32KB
  - Command queue (bukan single pending)
  - Status JSON lebih kaya
  - MTU lebih besar + notify delay dinamis
  - Prompt AI di web UI menyertakan ringkasan klasifikasi

  SAFETY:
  - RX_ONLY. Phone UART TX -> ESP32 RX + common GND.
  - Jangan sambungkan ESP32 TX ke HP.
  - Verifikasi tegangan test point. ESP32 GPIO TIDAK 5V tolerant.
*/

#include <Arduino.h>
#include <NimBLEDevice.h>

#define DEVICE_NAME       "DiagnosaHP-S3"
#define UART_RX_PIN       18       // UBAH sesuai pinout board ESP32-S3 Anda
#define UART_PORT         1
#define DEFAULT_BAUD      115200
#define LOG_RING_SIZE     16384
#define NOTIFY_CHUNK      160
#define CMD_QUEUE_SIZE    4
#define LINE_MAX          320

static const char* SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
static const char* RX_UUID      = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";
static const char* TX_UUID      = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";
static const char* STATUS_UUID  = "6E400004-B5A3-F393-E0A9-E50E24DCCA9E";

HardwareSerial PhoneUART(UART_PORT);
NimBLECharacteristic* txCharacteristic = nullptr;
NimBLECharacteristic* statusCharacteristic = nullptr;

static char logRing[LOG_RING_SIZE];
static size_t ringWrite = 0;
static size_t ringUsed = 0;

static uint32_t currentBaud = DEFAULT_BAUD;
static uint64_t totalBytes = 0;
static uint8_t  bootStage = 0;
static uint8_t  chipset = 0;   // 0=? 1=MTK 2=QC 3=Samsung 4=Unisoc
static uint32_t lastStatusUpdate = 0;
static bool     bleReady = false;

static uint16_t errStorage = 0;
static uint16_t errRam     = 0;
static uint16_t errPmic    = 0;
static uint16_t errAuth    = 0;
static uint16_t errKernel  = 0;
static uint16_t errMisc    = 0;
static uint16_t errTotal   = 0;

static char lastErrorHint[48] = "-";
static String lineWindow;

static char cmdQueue[CMD_QUEUE_SIZE][40];
static volatile uint8_t cmdHead = 0;
static volatile uint8_t cmdTail = 0;

// ---------- helpers ----------
void appendRing(const uint8_t* data, size_t len) {
  for (size_t i = 0; i < len; ++i) {
    logRing[ringWrite] = (char)data[i];
    ringWrite = (ringWrite + 1) % LOG_RING_SIZE;
    if (ringUsed < LOG_RING_SIZE) ringUsed++;
  }
}

String lowerCopy(String s) {
  s.toLowerCase();
  return s;
}

bool hasWord(const String& s, const char* w) {
  int n = strlen(w);
  for (int i = s.indexOf(w); i >= 0; i = s.indexOf(w, i + 1)) {
    bool left  = (i == 0) || !isalnum((unsigned char)s[i - 1]);
    bool right = (i + n >= (int)s.length()) || !isalnum((unsigned char)s[i + n]);
    if (left && right) return true;
  }
  return false;
}

bool containsAny(const String& s, const char* const* words, size_t n) {
  for (size_t i = 0; i < n; ++i) {
    if (s.indexOf(words[i]) >= 0) return true;
  }
  return false;
}

void setLastError(const char* hint) {
  strlcpy(lastErrorHint, hint, sizeof(lastErrorHint));
}

void detectChipset(const String& s) {
  if (chipset) return;
  // MTK: marker kuat
  if (s.indexOf("mediatek") >= 0 || s.indexOf("mtk") >= 0 ||
      s.indexOf("mt67") >= 0 || s.indexOf("mt68") >= 0 ||
      (hasWord(s, "brom") && s.indexOf("preloader") >= 0)) {
    chipset = 1;
    return;
  }
  // Qualcomm
  if (s.indexOf("qualcomm") >= 0 || s.indexOf("qcom") >= 0 ||
      hasWord(s, "xbl") || s.indexOf("sdm") >= 0 ||
      s.indexOf("sm8") >= 0 || s.indexOf("sm7") >= 0) {
    chipset = 2;
    return;
  }
  // Samsung
  if (s.indexOf("exynos") >= 0 || s.indexOf("sboot") >= 0 ||
      (s.indexOf("samsung") >= 0 && s.indexOf("boot") >= 0)) {
    chipset = 3;
    return;
  }
  // Unisoc
  if (s.indexOf("unisoc") >= 0 || s.indexOf("spreadtrum") >= 0 ||
      s.indexOf("sprd") >= 0 || s.indexOf("ums9") >= 0) {
    chipset = 4;
  }
}

void classifyError(const String& s) {
  static const char* ERR_MARKERS[] = {
    "error", "failed", "fail", "panic", "fatal", "timeout",
    "oops", "assert", "exception", "fault", "corrupt",
    "not found", "unable", "denied", "crc", "ecc"
  };
  if (!containsAny(s, ERR_MARKERS, sizeof(ERR_MARKERS) / sizeof(ERR_MARKERS[0]))) return;

  errTotal++;

  static const char* STO[] = {
    "emmc", "ufs", "nand", "mmc", "storage", "partition", "fdisk",
    "blk0", "rpmb", "userdata", "super"
  };
  if (containsAny(s, STO, sizeof(STO) / sizeof(STO[0]))) {
    errStorage++; setLastError("storage"); return;
  }

  static const char* RAMW[] = {
    "dram", "lpddr", "ram init", "sdram", "memory", "oom", "out of memory"
  };
  if (containsAny(s, RAMW, sizeof(RAMW) / sizeof(RAMW[0])) || hasWord(s, "ddr")) {
    errRam++; setLastError("ram"); return;
  }

  static const char* PMICW[] = {
    "pmic", "vbat", "voltage", "power", "charger", "battery", "uvlo",
    "overcurrent", "thermal", "regulator"
  };
  if (containsAny(s, PMICW, sizeof(PMICW) / sizeof(PMICW[0]))) {
    errPmic++; setLastError("pmic"); return;
  }

  static const char* AUTHW[] = {
    "auth", "secure", "fuse", "efuse", "trustzone", "avb", "verified",
    "signature", "keymaster", "tee"
  };
  if (containsAny(s, AUTHW, sizeof(AUTHW) / sizeof(AUTHW[0]))) {
    errAuth++; setLastError("auth"); return;
  }

  static const char* KERW[] = {
    "panic", "oops", "kernel", "watchdog", "soft lockup", "bug:"
  };
  if (containsAny(s, KERW, sizeof(KERW) / sizeof(KERW[0]))) {
    errKernel++; setLastError("kernel"); return;
  }

  errMisc++;
  setLastError("misc");
}

void updateBootStage(const String& s) {
  uint8_t st = 0;
  if (s.indexOf("preloader") >= 0 || hasWord(s, "brom") || hasWord(s, "pbl") ||
      hasWord(s, "xbl") || hasWord(s, "sbl1") || s.indexOf("sboot") >= 0) st = 1;
  if (hasWord(s, "dram") || hasWord(s, "ddr") || s.indexOf("ram init") >= 0 ||
      s.indexOf("dram init") >= 0) st = 2;
  if (s.indexOf("emmc") >= 0 || hasWord(s, "ufs") || s.indexOf("mmc init") >= 0) st = 3;
  if (hasWord(s, "lk") || hasWord(s, "abl") || s.indexOf("little kernel") >= 0 ||
      s.indexOf("android bootloader") >= 0) st = 4;
  if (s.indexOf("linux version") >= 0 || s.indexOf("booting linux") >= 0 ||
      s.indexOf("starting kernel") >= 0 || s.indexOf("kernel cmdline") >= 0) st = 5;
  if (s.indexOf("init:") >= 0 || hasWord(s, "zygote") || hasWord(s, "servicemanager") ||
      s.indexOf("boot completed") >= 0 || s.indexOf("sys.boot_completed") >= 0) st = 6;
  if (st > bootStage) bootStage = st;
}

void analyzeBytes(const uint8_t* data, size_t len) {
  for (size_t i = 0; i < len; ++i) {
    char c = (char)data[i];
    if (c == '\r') continue;
    if (c == '\n') {
      if (lineWindow.length() > 0) {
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

String makeStatusJson() {
  String j = "{";
  j += "\"baud\":" + String(currentBaud) + ",";
  j += "\"total\":" + String((unsigned long long)totalBytes) + ",";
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
  j += "\"last\":\"" + String(lastErrorHint) + "\",";
  j += "\"uart\":\"rx-only\"";
  j += "}";
  return j;
}

void updateStatus() {
  if (!statusCharacteristic) return;
  statusCharacteristic->setValue(makeStatusJson().c_str());
}

void sendTextNotification(const uint8_t* data, size_t len) {
  if (!txCharacteristic || !bleReady || NimBLEDevice::getServer()->getConnectedCount() == 0) return;

  size_t mtu = NimBLEDevice::getServer()->getPeerInfo(0).getMTU();
  size_t maxLen = min((size_t)NOTIFY_CHUNK, mtu > 23 ? mtu - 3 : (size_t)20);

  size_t offset = 0;
  while (offset < len) {
    size_t n = min(maxLen, len - offset);
    txCharacteristic->setValue(data + offset, n);
    // coba lagi jika antrean BLE penuh, agar data tidak hilang
    for (int t = 0; t < 20 && !txCharacteristic->notify(); ++t) delay(5);
    offset += n;
    delay(maxLen >= 100 ? 1 : 2);
  }
}

void sendStringNotification(const String& s) {
  sendTextNotification((const uint8_t*)s.c_str(), s.length());
}

void clearLog() {
  ringWrite = 0;
  ringUsed = 0;
  totalBytes = 0;
  bootStage = 0;
  chipset = 0;
  errStorage = errRam = errPmic = errAuth = errKernel = errMisc = errTotal = 0;
  setLastError("-");
  lineWindow = "";
}

void setBaud(uint32_t baud) {
  if (baud != 115200 && baud != 921600 && baud != 3000000) return;
  currentBaud = baud;
  PhoneUART.end();
  delay(30);
  PhoneUART.setRxBufferSize(32768);
  PhoneUART.begin(currentBaud, SERIAL_8N1, UART_RX_PIN, -1);
  sendStringNotification("\r\n[ESP32] UART baud -> " + String(currentBaud) + "\r\n");
}

void enqueueCmd(const char* raw) {
  uint8_t next = (cmdTail + 1) % CMD_QUEUE_SIZE;
  if (next == cmdHead) return;
  strlcpy(cmdQueue[cmdTail], raw, sizeof(cmdQueue[0]));
  cmdTail = next;
}

bool dequeueCmd(char* out, size_t outLen) {
  if (cmdHead == cmdTail) return false;
  strlcpy(out, cmdQueue[cmdHead], outLen);
  cmdHead = (cmdHead + 1) % CMD_QUEUE_SIZE;
  return true;
}

void runCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.startsWith("BAUD=")) {
    setBaud((uint32_t)cmd.substring(5).toInt());
  } else if (cmd == "CLEAR") {
    clearLog();
    sendStringNotification("\r\n[ESP32] Log & counters cleared\r\n");
  } else if (cmd == "PING") {
    sendStringNotification("\r\n[ESP32] PONG\r\n");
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
  PhoneUART.setRxBufferSize(32768);
  PhoneUART.begin(DEFAULT_BAUD, SERIAL_8N1, UART_RX_PIN, -1);
  setupBle();

  Serial.println();
  Serial.println("Diagnosa HP V2 ready (optimized)");
  Serial.printf("BLE: %s | UART RX GPIO: %d (RX-only)\n", DEVICE_NAME, UART_RX_PIN);
}

void loop() {
  static uint8_t buffer[NOTIFY_CHUNK];
  static char cmdBuf[40];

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

  if (millis() - lastStatusUpdate >= 800) {
    updateStatus();
    lastStatusUpdate = millis();
  }

  delay(1);
}
