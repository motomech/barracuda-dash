// Barracuda interim sender box
// Board: ESP32-WROOM-32 DevKit ("ESP32 Dev Module" in the Arduino IDE), ESP32 Arduino core 3.x.
//
// Reads the fuel, oil pressure and coolant temperature senders and sends the voltages to the
// phone page over Bluetooth LE. All sender maths (pull-up value, ohms, calibration) is done on
// the phone, so nothing here needs changing when a sender or a resistor changes.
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
// Bluetooth: advertises as "Barracuda Senders". One service, one notify characteristic.
// Every 200 ms it sends 8 bytes, little-endian uint16:
//   [0] packet counter  [1] fuel mV  [2] oil mV  [3] coolant mV
// The mV values are the voltage at the sender wire (the 10k drops nothing at ADC input current).
//
// Wireless updates (over Bluetooth, from the phone page's Setup, "Update sender box"):
//   characteristic 6b1a0003 (write + notify), first byte is the command:
//     0x01 + uint32 size   start an update of that many bytes   -> notify 01 00 (ok) or 01 ee (error)
//     0x02 + data          the next piece of the .bin file (written with response, in order)
//     0x03                 finish: check the image and restart  -> notify 03 00, restarts 1 s later
//     0x04                 cancel
//   characteristic 6b1a0004 (read): firmware version text.
// The first upload has to be over USB. After that, in the Arduino IDE use Sketch > Export Compiled
// Binary and send the "barracuda_senders.ino.bin" file (not the bootloader or merged one) from the page.
// Partition scheme must have two app slots: Tools > Partition Scheme > "Minimal SPIFFS (1.9MB APP with OTA)".
// A bad image is refused (the chip checks it before switching), and the old firmware keeps running.

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Update.h>

#define SVC_UUID  "6b1a0001-9d4e-4c2b-9a1f-3e2b1d0ca7e5"
#define DATA_UUID "6b1a0002-9d4e-4c2b-9a1f-3e2b1d0ca7e5"
#define OTA_UUID  "6b1a0003-9d4e-4c2b-9a1f-3e2b1d0ca7e5"
#define VER_UUID  "6b1a0004-9d4e-4c2b-9a1f-3e2b1d0ca7e5"
#define FW_VERSION "1.2"

static const int PIN_FUEL = 34;
static const int PIN_OIL = 35;
static const int PIN_COOL = 32;
static const int PIN_LED = 2;       // blue LED on most WROOM DevKits: on while the phone is connected

static BLECharacteristic *dataChr = nullptr;
static BLECharacteristic *otaChr = nullptr;
static volatile bool connected = false;

// ---- wireless update state ----
static volatile bool otaBusy = false;      // an update is coming in: pause the readings
static volatile uint32_t otaSize = 0, otaGot = 0;
static volatile uint32_t otaRestartAt = 0; // millis() to restart at after a good update, 0 = none

static void otaReply(uint8_t cmd, uint8_t status) {
  uint8_t r[2] = {cmd, status};
  otaChr->setValue(r, 2);
  otaChr->notify();
}

static void otaCancel() {
  if (otaBusy) Update.abort();
  otaBusy = false; otaSize = otaGot = 0;
}

class OtaCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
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
        otaBusy = true; otaSize = size; otaGot = 0;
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

class ServerCb : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override { connected = true; }
  void onDisconnect(BLEServer *s) override {
    connected = false;
    otaCancel();                       // a half-sent update is thrown away; the old firmware keeps running
    delay(100);
    BLEDevice::startAdvertising();   // let the phone reconnect
  }
};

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

void setup() {
  Serial.begin(115200);
  analogSetAttenuation(ADC_11db);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  analogReadResolution(12);

  BLEDevice::init("Barracuda Senders");
  BLEDevice::setMTU(517);              // bigger pieces make wireless updates faster
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCb());
  BLEService *svc = server->createService(SVC_UUID);
  dataChr = svc->createCharacteristic(DATA_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  dataChr->addDescriptor(new BLE2902());
  otaChr = svc->createCharacteristic(OTA_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY);
  otaChr->addDescriptor(new BLE2902());
  otaChr->setCallbacks(new OtaCb());
  BLECharacteristic *verChr = svc->createCharacteristic(VER_UUID, BLECharacteristic::PROPERTY_READ);
  verChr->setValue(FW_VERSION);
  svc->start();

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SVC_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("Barracuda Senders " FW_VERSION ": advertising");
}

void loop() {
  static uint16_t seq = 0;
  static uint32_t last = 0;
  static uint32_t lastPrint = 0;
  if (otaRestartAt && (int32_t)(millis() - otaRestartAt) >= 0) ESP.restart();
  if (otaBusy) { digitalWrite(PIN_LED, (millis() / 100) & 1); delay(20); return; }   // fast blink while updating
  if (millis() - last < 200) { delay(5); return; }
  last = millis();

  uint16_t pkt[4];
  pkt[0] = seq++;
  pkt[1] = readSender(PIN_FUEL);
  pkt[2] = readSender(PIN_OIL);
  pkt[3] = readSender(PIN_COOL);

  dataChr->setValue((uint8_t *)pkt, sizeof(pkt));   // ESP32 is little-endian
  if (connected) dataChr->notify();
  digitalWrite(PIN_LED, connected ? HIGH : LOW);

  // once a second on the USB serial monitor (115200), handy for checking the wiring on the bench
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Serial.printf("fuel %u mV   oil %u mV   coolant %u mV   %s\n", pkt[1], pkt[2], pkt[3], connected ? "phone connected" : "waiting for phone");
  }
}
