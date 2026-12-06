// Barracuda interim sender box
// Board: ESP32-WROOM-32 DevKit ("ESP32 Dev Module" in the Arduino IDE), ESP32 Arduino core 3.x.
//
// Reads the fuel, oil pressure and coolant temperature senders, talks to the Bluetooth LE OBD reader
// (Vgate iCar Pro BLE and similar ELM327 readers) itself, and sends both to every connected screen
// over Bluetooth LE. All sender maths (pull-up value, ohms, calibration) is done on the screens, so
// nothing here needs changing when a sender or a resistor changes.
//
// Why the box talks to the OBD reader (Ron, 2026-12-06): a BLE OBD reader takes one connection
// only, so whichever screen grabbed it first (the tablet) locked the other one (the Z Fold) out.
// Now the box holds the reader and serves the readings to the tablet and the phone at the same time.
//
// Each sender input (see the wiring sheet):
//
//   ESP32 3V3 ──[ pull-up: four 1k in parallel = 250 ohm ]──┬── sender wire ── sender ── engine/body ground
//                                                           │
//                                                           └──[ 10k ]── GPIO pin (ADC)
//
// The 10k only protects the pin: if the sender wire ever touches 12 V, it limits the current
// into the pin to under 1 mA. It carries no current in normal use, so it does not change the reading.
//
// Pins (all on ADC1, which works while Bluetooth is on):
//   fuel    GPIO34
//   oil     GPIO35
//   coolant GPIO32
//
// Bluetooth: advertises as "Barracuda Senders" and keeps advertising after a screen connects, so
// two screens (tablet + phone) can be connected at once. One service, 6b1a0001-...:
//
//   6b1a0002 (read + notify) every 200 ms, 20 bytes, little-endian:
//     [0-1] packet counter  [2-3] fuel mV  [4-5] oil mV  [6-7] coolant mV
//       (firmware 1.x sent only these 8 bytes; the mV values are the voltage at the sender wire)
//     [8]  OBD state: 0 off (a screen talks to the reader itself), 1 looking for the reader,
//          2 connecting to the reader, 3 reader linked, ECU not answering (key off?), 4 ECU answering,
//          5 reader let go after 5 min with no ECU (so it can sleep) until a screen wakes it
//     [9]  info counter: goes up by one each time the 6b1a0005 text changes (read it again then)
//     [10-11] RPM x4 (as the ECU sends it)  [12] coolant, ECU byte (deg C + 40)  [13] speed km/h
//     [14-15] battery volts x100 (the reader's ATRV)
//     [16] RPM age  [17] coolant age  [18] speed age  [19] volts age: tenths of a second since that
//          reading came in, 254 = 25 s or more, 255 = none yet
//   6b1a0003 (write + notify) wireless update, see below
//   6b1a0004 (read) firmware version text
//   6b1a0005 (read) OBD details as JSON text, for example
//     {"st":4,"msg":"","rd":"IOS-Vlink","ra":"aa:bb:cc:dd:ee:ff","pr":"SAE J1850 VPW","elm":"ELM327 v2.2",
//      "codes":["P0420"],"ca":12,"seen":[["IOS-Vlink","aa:bb:cc:dd:ee:ff",-61,1]],"scr":2}
//     rd/ra = the reader in use (or remembered), pr = OBD protocol, codes = stored trouble codes,
//     ca = seconds since the codes were read (-1 never), seen = what the last search found
//     [name, address, signal, 1 if it looks like an OBD reader], scr = screens connected
//   6b1a0006 (write) commands from a screen, text:
//     "w"       wake: key on / car moving / a screen opened, get the reader back if it was let go
//     "c"       read the trouble codes now
//     "s"       forget the remembered reader and search again
//     "r" + address, e.g. "raa:bb:cc:dd:ee:ff"   use that reader (from the "seen" list)
//     "o0" / "o1"  OBD off (a screen talks to the reader itself) / on (the box talks to it). Kept
//                  through restarts.
//
// OBD reader rules (same as the phone page had them, Ron 2026-12-05/06):
//   - The box looks for a BLE reader that advertises FFF0/FFE0/18F0/vLinker serial services or is
//     named like one (OBD, Vgate, Vlink, iCar, ELM, vLinker), connects, remembers it, and from then on
//     goes straight to that one.
//   - RPM gets 3 of every 4 requests; coolant, speed and battery volts take turns with the rest;
//     stored trouble codes every 60 s. Car is SAE J1850 VPW (slow bus), so each answer takes ~0.1 s.
//   - After 5 minutes with no answer from the ECU (key off) the box lets go of the reader so it can
//     sleep. ATRV doesn't count (the reader answers that by itself). A screen connecting, or a
//     screen's "w" (key on, car moving), picks it up again. A restart of the box (key on, if the box
//     is on switched power) does too.
//
// Wireless updates (over Bluetooth, from the screen's Setup, "Update sender box"):
//   characteristic 6b1a0003 (write + notify), first byte is the command:
//     0x01 + uint32 size   start an update of that many bytes   -> notify 01 00 (ok) or 01 ee (error)
//     0x02 + data          the next piece of the .bin file (written with response, in order)
//     0x03                 finish: check the image and restart  -> notify 03 00, restarts 1 s later
//     0x04                 cancel
// The first upload has to be over USB. After that, in the Arduino IDE use Sketch > Export Compiled
// Binary and send the "barracuda_senders.ino.bin" file (not the bootloader or merged one) from the page.
// Partition scheme must have two app slots: Tools > Partition Scheme > "Minimal SPIFFS (1.9MB APP with OTA)".
// A bad image is refused (the chip checks it before switching), and the old firmware keeps running.

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEClient.h>
#include <BLEScan.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Preferences.h>
#include <Update.h>
#include <vector>
#include <algorithm>

#define SVC_UUID  "6b1a0001-9d4e-4c2b-9a1f-3e2b1d0ca7e5"
#define DATA_UUID "6b1a0002-9d4e-4c2b-9a1f-3e2b1d0ca7e5"
#define OTA_UUID  "6b1a0003-9d4e-4c2b-9a1f-3e2b1d0ca7e5"
#define VER_UUID  "6b1a0004-9d4e-4c2b-9a1f-3e2b1d0ca7e5"
#define INFO_UUID "6b1a0005-9d4e-4c2b-9a1f-3e2b1d0ca7e5"
#define CMD_UUID  "6b1a0006-9d4e-4c2b-9a1f-3e2b1d0ca7e5"
#define FW_VERSION "2.0"

static const int PIN_FUEL = 34;
static const int PIN_OIL = 35;
static const int PIN_COOL = 32;
static const int PIN_LED = 2;       // blue LED on most WROOM DevKits: on while a screen is connected

// The ESP32's Bluetooth takes 3 links at most: the OBD reader plus two screens.
static const int MAX_SCREENS = 2;

static BLEServer *server = nullptr;
static BLECharacteristic *dataChr = nullptr;
static BLECharacteristic *otaChr = nullptr;
static BLECharacteristic *infoChr = nullptr;
static Preferences prefs;

// A spinlock for the small fixed-size things the OBD task shares with the Bluetooth callbacks (no
// memory is allocated while it is held), and a mutex for the OBD details text.
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t infoMx;
#define INFO_LOCK() xSemaphoreTake(infoMx, portMAX_DELAY)
#define INFO_UNLOCK() xSemaphoreGive(infoMx)
#define LOCK() portENTER_CRITICAL(&mux)
#define UNLOCK() portEXIT_CRITICAL(&mux)

// ---- screens ----
static uint16_t screens[4];                  // connection ids of connected screens
static int nScreens = 0;
static uint8_t readerBda[6];                 // the reader's address while the box links to it
static volatile bool readerBdaSet = false;
static volatile int screenCount = 0;

// ---- wireless update state ----
static volatile bool otaBusy = false;      // an update is coming in: pause the readings
static volatile uint32_t otaSize = 0, otaGot = 0;
static volatile uint32_t otaRestartAt = 0; // millis() to restart at after a good update, 0 = none
static volatile int otaConn = -1;          // the screen sending the update

// ---- OBD state, shared with the main loop and the Bluetooth callbacks ----
enum { ST_OFF = 0, ST_SEARCH = 1, ST_CONNECT = 2, ST_NOECU = 3, ST_LIVE = 4, ST_PARKED = 5 };
static volatile uint8_t obdState = ST_SEARCH;
static volatile uint8_t infoSeq = 0;
static volatile uint16_t obdRpmRaw = 0, obdVolts100 = 0;
static volatile uint8_t obdCoolRaw = 0, obdKmh = 0;
static volatile uint32_t obdRpmAt = 0, obdCoolAt = 0, obdKmhAt = 0, obdVoltsAt = 0;   // 0 = none
static volatile bool wakeReq = false, codesReq = false, searchReq = false;
static volatile bool obdEnabled = true;
static char pickReq[18] = "";               // "r<address>" from a screen, waiting for the OBD task

// text for the 6b1a0005 JSON (changed only under INFO_LOCK, then infoSeq++)
static String infoMsg, infoProto, infoElm, infoReaderName, infoReaderAddr;
static std::vector<String> infoCodes;
static uint32_t codesAt = 0;
struct Seen { String name, addr; int rssi; bool obd; };
static std::vector<Seen> seenList;

static void bumpInfo() { infoSeq = infoSeq + 1; }

static void setState(uint8_t st, const char *msg) {
  INFO_LOCK();
  bool changed = obdState != st || infoMsg != msg;
  obdState = st;
  if (changed) { infoMsg = msg; bumpInfo(); }
  INFO_UNLOCK();
  if (changed) Serial.printf("OBD: state %u %s\n", st, msg);
}
static void setInfo(String &field, const String &v) {
  INFO_LOCK();
  if (field != v) { field = v; bumpInfo(); }
  INFO_UNLOCK();
}

static String jsonEsc(const String &s) {
  String o;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((uint8_t)c < 0x20) o += ' ';
    else o += c;
  }
  return o;
}

static String buildInfo() {
  INFO_LOCK();
  String j = "{\"st\":" + String(obdState) + ",\"msg\":\"" + jsonEsc(infoMsg) + "\",\"rd\":\"" + jsonEsc(infoReaderName) +
             "\",\"ra\":\"" + jsonEsc(infoReaderAddr) + "\",\"pr\":\"" + jsonEsc(infoProto) + "\",\"elm\":\"" + jsonEsc(infoElm) + "\",\"codes\":[";
  for (size_t i = 0; i < infoCodes.size(); i++) j += (i ? ",\"" : "\"") + infoCodes[i] + "\"";
  j += "],\"ca\":" + String(codesAt ? (long)((millis() - codesAt) / 1000) : -1L) + ",\"seen\":[";
  for (size_t i = 0; i < seenList.size(); i++) {
    const Seen &s = seenList[i];
    j += (i ? "," : "") + String("[\"") + jsonEsc(s.name) + "\",\"" + s.addr + "\"," + String(s.rssi) + "," + (s.obd ? "1" : "0") + "]";
  }
  j += "],\"scr\":" + String(screenCount) + ",\"on\":" + (obdEnabled ? "1" : "0") + "}";
  INFO_UNLOCK();
  return j;
}

// ============================================================================================
// Wireless update
// ============================================================================================
static void otaReply(uint8_t cmd, uint8_t status) {
  uint8_t r[2] = {cmd, status};
  otaChr->setValue(r, 2);
  otaChr->notify();
}

static void otaCancel() {
  if (otaBusy) Update.abort();
  otaBusy = false; otaSize = otaGot = 0; otaConn = -1;
}

class OtaCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c, esp_ble_gatts_cb_param_t *param) override {
    String v = c->getValue();
    const uint8_t *d = (const uint8_t *)v.c_str();
    size_t n = v.length();
    if (n < 1) return;
    switch (d[0]) {
      case 0x01: {                                    // start
        otaCancel();
        if (n < 5) { otaReply(0x01, 0xee); return; }
        uint32_t size = d[1] | (d[2] << 8) | (d[3] << 16) | ((uint32_t)d[4] << 24);
        if (size == 0 || !Update.begin(size, U_FLASH)) {
          Serial.printf("OTA: can't start (%u bytes): %s\n", size, Update.errorString());
          otaReply(0x01, 0xee); return;
        }
        otaBusy = true; otaSize = size; otaGot = 0; otaConn = param->write.conn_id;
        Serial.printf("OTA: receiving %u bytes\n", size);
        otaReply(0x01, 0x00);
        break;
      }
      case 0x02: {                                    // data
        if (!otaBusy || n < 2) return;
        size_t len = n - 1;
        if (Update.write((uint8_t *)d + 1, len) != len) {
          Serial.printf("OTA: write failed: %s\n", Update.errorString());
          otaCancel(); otaReply(0x02, 0xee); return;
        }
        otaGot += len;
        break;
      }
      case 0x03: {                                    // finish
        if (!otaBusy) { otaReply(0x03, 0xee); return; }
        bool ok = otaGot == otaSize && Update.end(false);
        Serial.printf("OTA: %s (%u of %u bytes) %s\n", ok ? "done, restarting" : "FAILED", otaGot, otaSize, ok ? "" : Update.errorString());
        if (!ok) { otaCancel(); otaReply(0x03, 0xee); return; }
        otaBusy = false;
        otaReply(0x03, 0x00);
        otaRestartAt = millis() + 1000;
        break;
      }
      case 0x04: otaCancel(); otaReply(0x04, 0x00); break;   // cancel
    }
  }
};

// ============================================================================================
// Screens: connect, commands, OBD details
// ============================================================================================
static bool isReader(const uint8_t *bda) { return readerBdaSet && memcmp(bda, readerBda, 6) == 0; }

// Fast (20-40 ms) while no screen is linked, so the tablet wakes and links quickly at key on; slow
// (0.5-1 s) once one is, which is plenty for the second screen and keeps the tablet's background
// key-on watch from hearing it many times a second.
// Only the main loop touches advertising; the Bluetooth callbacks just ask (advReq).
static uint16_t advMin = 0;
static volatile bool advReq = false;
static void advertiseIfRoom() {
  if (screenCount >= MAX_SCREENS) return;
  BLEAdvertising *a = BLEDevice::getAdvertising();
  uint16_t lo = screenCount ? 0x320 : 0x20, hi = screenCount ? 0x640 : 0x40;   // units of 0.625 ms
  if (lo != advMin) { advMin = lo; a->stop(); a->setMinInterval(lo); a->setMaxInterval(hi); }
  a->start();
}

class ServerCb : public BLEServerCallbacks {
  void onConnect(BLEServer *s, esp_ble_gatts_cb_param_t *param) override {
    // The ESP32 also reports its own link to the OBD reader here: that one isn't a screen.
    if (!isReader(param->connect.remote_bda)) {
      LOCK();
      if (nScreens < 4) screens[nScreens++] = param->connect.conn_id;
      screenCount = nScreens;
      UNLOCK();
      wakeReq = true;                  // a screen opened: get the reader back if it was let go
      Serial.printf("Screen connected (%d)\n", screenCount);
    }
    advReq = true;                     // stay findable for the second screen (the main loop restarts it)
  }
  void onDisconnect(BLEServer *s, esp_ble_gatts_cb_param_t *param) override {
    uint16_t id = param->disconnect.conn_id;
    bool was = false;
    LOCK();
    for (int i = 0; i < nScreens; i++) if (screens[i] == id) { screens[i] = screens[--nScreens]; was = true; break; }
    screenCount = nScreens;
    UNLOCK();
    if (was) {
      Serial.printf("Screen left (%d)\n", screenCount);
      if (otaConn == (int)id) otaCancel();   // a half-sent update is thrown away; the old firmware keeps running
    }
    advReq = true;
  }
};

class InfoCb : public BLECharacteristicCallbacks {
  void onRead(BLECharacteristic *c) override { c->setValue(buildInfo()); }
};

class CmdCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    String v = c->getValue();
    if (!v.length()) return;
    char k = v[0];
    if (k == 'w') wakeReq = true;
    else if (k == 'c') codesReq = true;
    else if (k == 's') searchReq = true;
    else if (k == 'r' && v.length() >= 18) { LOCK(); strncpy(pickReq, v.c_str() + 1, 17); pickReq[17] = 0; UNLOCK(); }
    else if (k == 'o' && v.length() >= 2) {
      bool on = v[1] == '1';
      if (on != obdEnabled) { obdEnabled = on; prefs.putBool("obd", on); if (on) wakeReq = true; }
    }
  }
};

// ============================================================================================
// OBD reader (BLE central) and ELM327 talk
// ============================================================================================
static BLEClient *client = nullptr;
static BLERemoteCharacteristic *rdTx = nullptr;
static volatile bool readerLinked = false;
static char rxBuf[2048];              // text from the reader, guarded by LOCK
static volatile int rxLen = 0;
static bool rxDrain = false;          // the next '>' ends a late answer to a timed-out command

static const char *OBD_SVCS[] = {"0000fff0-0000-1000-8000-00805f9b34fb", "0000ffe0-0000-1000-8000-00805f9b34fb",
                                 "000018f0-0000-1000-8000-00805f9b34fb", "e7810a71-73ae-499d-8c15-faa9aef0c3f2"};

class ClientCb : public BLEClientCallbacks {
  void onConnect(BLEClient *c) override {}
  void onDisconnect(BLEClient *c) override { readerLinked = false; }
};

static void onReaderText(BLERemoteCharacteristic *, uint8_t *data, size_t len, bool) {
  LOCK();
  if (rxLen + (int)len > (int)sizeof(rxBuf)) rxLen = 0;      // nonsense pile-up: start over
  if (len <= sizeof(rxBuf)) { memcpy(rxBuf + rxLen, data, len); rxLen += len; }
  UNLOCK();
}

static bool looksLikeObd(const String &nameIn) {
  String n = nameIn; n.toLowerCase();
  const char *keys[] = {"obd", "vgate", "vlink", "v-link", "icar", "elm", "vlinker", "ios-"};
  for (const char *k : keys) if (n.indexOf(k) >= 0) return true;
  return false;
}

// Search for readers for a few seconds. Fills seenList. Returns the index of the best OBD-looking
// reader, or the remembered one if it was seen; -1 if none.
static BLEAddress foundAddr((uint8_t *)"\0\0\0\0\0\0");
static esp_ble_addr_type_t foundType = BLE_ADDR_TYPE_PUBLIC;
static String foundName;
static bool scanFor(const String &want) {
  BLEScan *sc = BLEDevice::getScan();
  sc->setActiveScan(true);
  sc->setInterval(100);
  sc->setWindow(90);
  BLEScanResults *res = sc->start(5, false);
  std::vector<Seen> list;
  int best = -1, bestRssi = -999;
  bool got = false;
  int n = res ? res->getCount() : 0;
  for (int i = 0; i < n; i++) {
    BLEAdvertisedDevice d = res->getDevice(i);
    String name = d.haveName() ? d.getName() : String("");
    String addr = d.getAddress().toString();
    bool obd = looksLikeObd(name);
    for (const char *u : OBD_SVCS) if (d.haveServiceUUID() && d.isAdvertisingService(BLEUUID(u))) obd = true;
    if (name == "Barracuda Senders") continue;
    if (!obd && !name.length()) continue;
    list.push_back({name.length() ? name : addr, addr, d.getRSSI(), obd});
    if (want.length() ? addr.equalsIgnoreCase(want) : (obd && d.getRSSI() > bestRssi)) {
      if (!want.length()) bestRssi = d.getRSSI();
      best = i; got = true;
      foundAddr = d.getAddress(); foundType = d.getAddressType(); foundName = name.length() ? name : addr;
      if (want.length()) break;
    }
  }
  sc->clearResults();
  // OBD-looking first, then strongest; keep it short
  std::sort(list.begin(), list.end(), [](const Seen &a, const Seen &b) { return a.obd != b.obd ? a.obd : a.rssi > b.rssi; });
  if (list.size() > 6) list.resize(6);
  INFO_LOCK(); seenList = list; bumpInfo(); INFO_UNLOCK();
  (void)best;
  return got;
}

static void readerClose() {
  rdTx = nullptr;
  if (client && client->isConnected()) client->disconnect();
  readerLinked = false;
  for (int i = 0; i < 20 && client && client->isConnected(); i++) delay(50);
  readerBdaSet = false;
}

static bool readerOpen(BLEAddress addr, esp_ble_addr_type_t type, const String &name) {
  if (!client) { client = BLEDevice::createClient(); client->setClientCallbacks(new ClientCb()); }
  memcpy(readerBda, *addr.getNative(), 6); readerBdaSet = true;
  setState(ST_CONNECT, ("Connecting to " + name).c_str());
  if (!client->connect(addr, type, 10000)) { readerClose(); return false; }
  readerLinked = true;
  client->getServices();               // look them up fresh: the library keeps the last device's list otherwise
  BLERemoteCharacteristic *rx = nullptr, *tx = nullptr;
  for (const char *u : OBD_SVCS) {
    BLERemoteService *s = client->getService(BLEUUID(u));
    if (!s) continue;
    auto *chs = s->getCharacteristics();
    if (!chs) continue;
    rx = tx = nullptr;
    for (auto &p : *chs) {
      BLERemoteCharacteristic *c = p.second;
      if (!rx && (c->canNotify() || c->canIndicate())) rx = c;
      if (!tx && (c->canWrite() || c->canWriteNoResponse())) tx = c;
    }
    if (rx && tx) break;
  }
  if (!rx || !tx) { Serial.println("OBD: no serial service on that device"); readerClose(); return false; }
  LOCK(); rxLen = 0; UNLOCK();
  rx->registerForNotify(onReaderText, rx->canNotify());
  rdTx = tx;
  return true;
}

static bool readerWrite(const String &s) {
  if (!rdTx || !readerLinked) return false;
  bool noRsp = rdTx->canWriteNoResponse();
  for (size_t i = 0; i < s.length(); i += 20) {
    String part = s.substring(i, i + 20);
    rdTx->writeValue((uint8_t *)part.c_str(), part.length(), !noRsp);
  }
  return true;
}

// Takes the text up to the first '>' out of the buffer. False if no '>' yet.
static bool takePrompt(char *out, int max) {
  bool got = false;
  LOCK();
  for (int i = 0; i < rxLen; i++) if (rxBuf[i] == '>') {
    int n = i < max - 1 ? i : max - 1;
    if (out) { memcpy(out, rxBuf, n); out[n] = 0; }
    memmove(rxBuf, rxBuf + i + 1, rxLen - i - 1); rxLen -= i + 1;
    got = true; break;
  }
  UNLOCK();
  return got;
}

// Send one command, wait for the ELM's '>' prompt. Returns false on timeout (the late answer is
// thrown away when it arrives, so it can't be mistaken for the next command's answer).
static bool elm(const char *cmd, uint32_t ms, String &out) {
  out = "";
  if (!readerLinked) return false;
  // wait a little for a late '>' still owed by a timed-out command
  for (int k = 0; rxDrain && k < 20; k++) { if (takePrompt(nullptr, 0)) rxDrain = false; else delay(50); }
  rxDrain = false;
  LOCK(); rxLen = 0; UNLOCK();
  if (!readerWrite(String(cmd) + "\r")) return false;
  static char ans[1024];
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (!readerLinked) return false;
    if (takePrompt(ans, sizeof ans)) { out = ans; out.trim(); return true; }
    delay(5);
  }
  rxDrain = true;
  return false;
}

static int hexVal(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1; }

// "41 0C 1A F8" -> bytes after "410C". Returns the count, 0 if not found.
static int pidData(const String &resp, uint8_t pid, uint8_t *out, int max) {
  char want[5]; snprintf(want, sizeof want, "41%02X", pid);
  int start = 0;
  while (start < (int)resp.length()) {
    int end = resp.indexOf('\r', start); if (end < 0) end = resp.indexOf('\n', start); if (end < 0) end = resp.length();
    String h;
    for (int i = start; i < end; i++) { char c = toupper(resp[i]); if (hexVal(c) >= 0) h += c; }
    int at = h.indexOf(want);
    if (at >= 0) {
      int n = 0;
      for (int k = at + 4; k + 2 <= (int)h.length() && n < max; k += 2) out[n++] = hexVal(h[k]) * 16 + hexVal(h[k + 1]);
      return n;
    }
    start = end + 1;
  }
  return 0;
}

static String dtcText(uint8_t b1, uint8_t b2) {
  char s[6]; snprintf(s, sizeof s, "%c%u%X%02X", "PCBU"[b1 >> 6], (b1 >> 4) & 3, b1 & 15, b2);
  return String(s);
}

// Mode 03 answer -> codes. Handles CAN (count byte, "0:" "1:" lines) and older buses like J1850
// (up to 3 codes per "43" line).
static void parseDtc(const String &resp, std::vector<String> &codes) {
  codes.clear();
  String up = resp; up.toUpperCase();
  if (up.indexOf("NO DATA") >= 0 || up.indexOf("NODATA") >= 0) return;
  std::vector<String> lines, msgs;
  int start = 0;
  while (start <= (int)up.length()) {
    int end = start; while (end < (int)up.length() && up[end] != '\r' && up[end] != '\n') end++;
    String l; for (int i = start; i < end; i++) if (up[i] != ' ') l += up[i];
    if (l.length() && l.indexOf("SEARCHING") < 0 && l != "OK") lines.push_back(l);
    start = end + 1;
  }
  bool can = false;
  for (auto &l : lines) if (l.length() > 2 && hexVal(l[0]) >= 0 && l[1] == ':') can = true;
  if (can) { String m; for (auto &l : lines) if (l.length() > 2 && l[1] == ':') m += l.substring(2); msgs.push_back(m); }
  else for (auto &l : lines) if (l.startsWith("43")) msgs.push_back(l);
  for (auto m : msgs) {
    int at = m.indexOf("43"); if (at < 0) continue; m = m.substring(at + 2);
    std::vector<uint8_t> b;
    for (int k = 0; k + 2 <= (int)m.length(); k += 2) { int hi = hexVal(m[k]), lo = hexVal(m[k + 1]); if (hi < 0 || lo < 0) break; b.push_back(hi * 16 + lo); }
    size_t from = 0, to = b.size();
    if (b.size() % 2 == 1) { from = 1; to = std::min(b.size(), (size_t)(1 + 2 * b[0])); }   // CAN: count byte first
    for (size_t k = from; k + 1 < to; k += 2) {
      if (!b[k] && !b[k + 1]) continue;
      String c = dtcText(b[k], b[k + 1]);
      bool dup = false; for (auto &x : codes) if (x == c) dup = true;
      if (!dup && codes.size() < 16) codes.push_back(c);
    }
  }
}

static uint8_t supported[4];
static bool haveSupported = false, fastReply = true;

static bool has(uint8_t pid) {
  if (!haveSupported) return true;
  uint8_t i = pid - 1;
  return supported[i >> 3] & (0x80 >> (i & 7));
}

// one PID with the fast-reply option (a trailing "1": answer as soon as one ECU replies, a big help
// on slow J1850), dropped if the reader ignores it
static int q(uint8_t pid, uint8_t *d, int n) {
  char base[5]; snprintf(base, sizeof base, "01%02X", pid);
  String r;
  int got = 0;
  if (elm(fastReply ? (String(base) + "1").c_str() : base, 1500, r)) got = pidData(r, pid, d, 8);
  if (fastReply && got < n) {
    if (elm(base, 1500, r)) got = pidData(r, pid, d, 8);
    if (got >= n) { fastReply = false; Serial.println("OBD: reader ignores the fast reply option"); }
  }
  return got >= n ? got : 0;
}

static bool resetElm() {
  String r;
  if (!elm("ATZ", 3000, r)) { delay(500); if (!elm("ATZ", 3000, r)) return false; }
  r.replace("\r", " "); r.replace("\n", " "); r.trim();
  setInfo(infoElm, r);
  Serial.printf("OBD: reader says %s\n", r.c_str());
  const char *init[] = {"ATE0", "ATL0", "ATS0", "ATH0", "ATAT2", "ATSP0"};
  for (const char *c : init) elm(c, 1500, r);
  return true;
}

static bool findEcu() {
  String r;
  bool ok = elm("0100", 12000, r);
  uint8_t d[8];
  if (!ok || pidData(r, 0x00, d, 8) < 4) return false;
  memcpy(supported, d, 4); haveSupported = true;
  if (elm("ATDP", 1500, r)) {
    r.replace("AUTO, ", ""); r.replace("AUTO,", "");
    setInfo(infoProto, r);
  }
  Serial.printf("OBD: ECU found, %s\n", infoProto.c_str());
  return true;
}

static void readCodes() {
  String r;
  if (!elm("03", 4000, r)) return;
  std::vector<String> c;
  parseDtc(r, c);
  INFO_LOCK(); infoCodes = c; codesAt = millis(); bumpInfo(); INFO_UNLOCK();
  Serial.printf("OBD: %u trouble codes\n", (unsigned)c.size());
}

static bool interrupted() { return !obdEnabled || searchReq || pickReq[0]; }

// Poll until the ECU stops answering (20 misses in a row), the link drops, or a screen changes the setup.
static void poll() {
  uint32_t slot = 0, misses = 0, lastCodes = millis() - 40000;
  while (readerLinked && !interrupted()) {
    if (otaBusy) { delay(100); continue; }
    bool ok = false, volts = false;
    uint8_t d[8];
    if (slot++ % 4 != 3 && has(0x0C)) {
      if (q(0x0C, d, 2)) { obdRpmRaw = (d[0] << 8) | d[1]; obdRpmAt = millis(); ok = true; }
    } else {
      int k = (slot >> 2) % 3;
      if (k == 0 && has(0x05)) { if (q(0x05, d, 1)) { obdCoolRaw = d[0]; obdCoolAt = millis(); ok = true; } }
      else if (k == 1 && has(0x0D)) { if (q(0x0D, d, 1)) { obdKmh = d[0]; obdKmhAt = millis(); ok = true; } }
      else {
        String r;
        volts = true;
        if (elm("ATRV", 1500, r)) {
          float v = r.toFloat();
          if (v > 3 && v < 20) { obdVolts100 = (uint16_t)(v * 100 + 0.5f); obdVoltsAt = millis(); }
        }
      }
    }
    // ATRV is the reader measuring the battery itself, so it answers with the key off too: only
    // answers from the ECU count as "the car is on"
    if (!volts) misses = ok ? 0 : misses + 1;
    if (misses > 20) return;
    if (codesReq || millis() - lastCodes > 60000) { codesReq = false; lastCodes = millis(); readCodes(); }
  }
}

static void loadReader(String &addr, uint8_t &type, String &name) {
  addr = prefs.getString("ra", ""); type = prefs.getUChar("rt", 0); name = prefs.getString("rn", "");
}

static void obdTask(void *) {
  const uint32_t QUIET = 5UL * 60000;      // no ECU this long: let the reader sleep
  uint32_t fails = 0;
  bool parked = false;
  for (;;) {
    if (!obdEnabled) {
      if (client && client->isConnected()) readerClose();
      setState(ST_OFF, "OBD is set to a screen's own link");
      parked = false;
      delay(500);
      continue;
    }
    if (wakeReq) { wakeReq = false; if (parked) Serial.println("OBD: woken"); parked = false; }
    if (parked) { setState(ST_PARKED, "No ECU for 5 min (key off?), reader let go so it can sleep"); delay(200); continue; }
    if (otaBusy) { delay(200); continue; }

    String addr, name; uint8_t type;
    loadReader(addr, type, name);
    if (searchReq) {
      searchReq = false;
      prefs.remove("ra"); prefs.remove("rn"); addr = ""; name = "";
      setInfo(infoReaderName, ""); setInfo(infoReaderAddr, "");
    }
    String pick;
    LOCK(); if (pickReq[0]) { pick = pickReq; pickReq[0] = 0; } UNLOCK();
    if (pick.length()) { addr = pick; name = pick; type = 0; prefs.putString("ra", addr); prefs.putString("rn", ""); }
    setInfo(infoReaderAddr, addr); if (name.length()) setInfo(infoReaderName, name);

    // find it: a search shows what's around (and the right address type); the remembered reader is
    // also tried directly, since some readers advertise rarely
    bool ok = false;
    setState(ST_SEARCH, addr.length() ? "Looking for the reader (key on?)" : "Looking for a BLE OBD reader");
    if (scanFor(addr)) {
      if (!interrupted()) ok = readerOpen(foundAddr, foundType, foundName);
      if (ok) { addr = foundAddr.toString(); name = foundName; type = foundType; }
    } else if (addr.length() && fails % 2 == 1 && !interrupted()) {
      ok = readerOpen(BLEAddress(addr), (esp_ble_addr_type_t)type, name.length() ? name : addr);
    }
    if (!ok) {
      fails++;
      setState(ST_SEARCH, addr.length() ? "Reader not found (key on? plugged in?)" : "No BLE OBD reader found yet");
      for (int i = 0; i < 40 && !wakeReq && !interrupted(); i++) delay(50);
      continue;
    }

    // linked: check it is an ELM327, then keep it
    uint32_t ecuAt = millis();
    if (!resetElm()) { Serial.println("OBD: reader did not answer ATZ"); readerClose(); fails++; delay(2000); continue; }
    fails = 0;
    if (prefs.getString("ra", "") != addr || prefs.getString("rn", "") != name) {
      prefs.putString("ra", addr); prefs.putUChar("rt", type); prefs.putString("rn", name);
    }
    setInfo(infoReaderAddr, addr); setInfo(infoReaderName, name);
    haveSupported = false; fastReply = true;
    while (readerLinked && !interrupted()) {
      if (otaBusy) { delay(200); continue; }
      if (!findEcu()) {
        if (millis() - ecuAt > QUIET) break;
        setState(ST_NOECU, "Reader connected. ECU not answering (key on?)");
        for (int i = 0; i < 60 && readerLinked && !interrupted(); i++) delay(50);
        continue;
      }
      ecuAt = millis();
      setState(ST_LIVE, "");
      poll();
      ecuAt = millis();
      if (readerLinked) Serial.println("OBD: ECU went quiet");
    }
    bool quiet = readerLinked && millis() - ecuAt > QUIET;
    readerClose();
    if (quiet) { parked = true; Serial.println("OBD: no ECU for 5 min, letting the reader sleep"); }
    else if (!interrupted()) { setState(ST_SEARCH, "Reader link dropped"); delay(2000); }
  }
}

// ============================================================================================
// Senders
// ============================================================================================
// Average of n readings at one attenuation, in mV (uses the chip's factory ADC calibration).
static uint32_t readAvg(int pin, adc_attenuation_t att, int n) {
  analogSetPinAttenuation(pin, att);
  analogReadMilliVolts(pin);           // throw one away after switching range
  uint32_t sum = 0;
  for (int i = 0; i < n; i++) sum += analogReadMilliVolts(pin);
  return sum / n;
}

// Read in the full range (11 dB, 0 to about 3.1 V) only. v1.0/1.1 re-read low voltages in the 0 dB
// range, but the core's millivolt calibration stays set up for 11 dB, so those readings came out
// about 2.7 times too high (Ron's car, 2026-11-29: 0.84 V on the temp wire read as 2.22 V).
// 64 samples averaged give about 1 mV steps, plenty for the senders.
static uint16_t readSender(int pin) {
  uint32_t mv = readAvg(pin, ADC_11db, 64);
  return (uint16_t)(mv > 65535 ? 65535 : mv);
}

static uint8_t age(uint32_t at) {
  if (!at) return 255;
  uint32_t t = (millis() - at) / 100;
  return t > 254 ? 254 : t;
}

void setup() {
  Serial.begin(115200);
  analogSetAttenuation(ADC_11db);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  analogReadResolution(12);
  infoMx = xSemaphoreCreateMutex();
  prefs.begin("bx", false);
  obdEnabled = prefs.getBool("obd", true);

  BLEDevice::init("Barracuda Senders");
  BLEDevice::setMTU(517);              // bigger pieces make wireless updates faster
  server = BLEDevice::createServer();
  server->setCallbacks(new ServerCb());
  BLEService *svc = server->createService(BLEUUID(SVC_UUID), 20);
  dataChr = svc->createCharacteristic(DATA_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  dataChr->addDescriptor(new BLE2902());
  otaChr = svc->createCharacteristic(OTA_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY);
  otaChr->addDescriptor(new BLE2902());
  otaChr->setCallbacks(new OtaCb());
  BLECharacteristic *verChr = svc->createCharacteristic(VER_UUID, BLECharacteristic::PROPERTY_READ);
  verChr->setValue(FW_VERSION);
  infoChr = svc->createCharacteristic(INFO_UUID, BLECharacteristic::PROPERTY_READ);
  infoChr->setCallbacks(new InfoCb());
  BLECharacteristic *cmdChr = svc->createCharacteristic(CMD_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  cmdChr->setCallbacks(new CmdCb());
  svc->start();

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SVC_UUID);
  adv->setScanResponse(true);
  advertiseIfRoom();
  Serial.println("Barracuda Senders " FW_VERSION ": advertising");

  xTaskCreatePinnedToCore(obdTask, "obd", 8192, nullptr, 1, nullptr, 1);
}

void loop() {
  static uint16_t seq = 0;
  static uint32_t last = 0;
  static uint32_t lastPrint = 0;
  static uint32_t lastAdv = 0;
  if (otaRestartAt && (int32_t)(millis() - otaRestartAt) >= 0) ESP.restart();
  if (otaBusy) { digitalWrite(PIN_LED, (millis() / 100) & 1); delay(20); return; }   // fast blink while updating
  if (millis() - last < 200) { delay(5); return; }
  last = millis();

  uint8_t pkt[20];
  uint16_t v[4] = {seq++, readSender(PIN_FUEL), readSender(PIN_OIL), readSender(PIN_COOL)};
  memcpy(pkt, v, 8);                   // ESP32 is little-endian
  pkt[8] = obdState;
  pkt[9] = infoSeq;
  uint16_t rpm = obdRpmRaw, volts = obdVolts100;
  memcpy(pkt + 10, &rpm, 2);
  pkt[12] = obdCoolRaw;
  pkt[13] = obdKmh;
  memcpy(pkt + 14, &volts, 2);
  pkt[16] = age(obdRpmAt); pkt[17] = age(obdCoolAt); pkt[18] = age(obdKmhAt); pkt[19] = age(obdVoltsAt);

  dataChr->setValue(pkt, sizeof(pkt));
  if (screenCount > 0) dataChr->notify();
  digitalWrite(PIN_LED, screenCount > 0 ? HIGH : LOW);

  // keep advertising while there's room for another screen (a failed connect can leave it off)
  if (advReq || millis() - lastAdv > 5000) { advReq = false; lastAdv = millis(); advertiseIfRoom(); }

  // once a second on the USB serial monitor (115200), handy for checking the wiring on the bench
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Serial.printf("fuel %u mV   oil %u mV   coolant %u mV   screens %d   OBD %u rpm %u\n", v[1], v[2], v[3], screenCount, obdState, obdRpmRaw / 4);
  }
}
