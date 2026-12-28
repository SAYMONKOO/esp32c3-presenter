/*
 * ESP32-C3 SuperMini - Okamzity jednotlacitkovy Bluetooth (BLE) ovladac prezentaci
 * Nevyzaduje zadne externi knihovny (pouziva vestaveny BLE stack z balicku esp32 by Espressif).
 *
 * Funkce:
 *   - OKAMZITE odeslani Sipky doprava hned pri stisknuti (neblokujici, bez Serial/CDC zaseku)
 *   - Deep sleep po 3 minutach neaktivity (probuzeni stiskem tlacitka)
 *   - Pri kazdem probuzeni/zapnuti vygeneruje novou BLE MAC adresu a smaze stare vazby,
 *     takze se nikdy automaticky nepripoji k drivejsimu PC a je vzdy "fresh" pro nove parovani
 *
 * Zapojeni:
 *   Tlacitko:  GPIO 5  <--->  GND  (volitelne externi 10k pull-up mezi GPIO 5 a 3V3)
 */

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLEHIDDevice.h>
#include <BLESecurity.h>
#include <HIDTypes.h>
#include <esp_mac.h>
#include <esp_sleep.h>
#include <bootloader_random.h>
#if defined(CONFIG_NIMBLE_ENABLED)
#include <host/ble_store.h>
#endif

// --- Nastaveni pinu (pro deep sleep wakeup pouzivej jen GPIO 0..5!) ---
const uint8_t PIN_BTN = 5;   // Tlacitko -> GND
const uint8_t PIN_LED = 8;   // Vestavena modra LED na ESP32-C3 SuperMini (aktivni v LOW)

// --- Casovani (ms) ---
const unsigned long KEY_HOLD_MS           = 35;                   // Doba podrzeni klavesy pred UP
const unsigned long PRESS_DEBOUNCE_MS     = 25;                   // Tlacitko musi byt souvisle stisknute 25 ms (filtruje ruseni)
const unsigned long RELEASE_DEBOUNCE_MS   = 40;                   // Tlacitko musi byt souvisle pustene 40 ms
const unsigned long MIN_CLICK_INTERVAL_MS = 200;                  // Max 5 kliku/s, chrani proti spamu a zakmitum
const unsigned long UNPAIRED_SLEEP_MS     = 30UL * 1000UL;        // 30 s bez pripojeni -> deep sleep
const unsigned long CONNECTED_SLEEP_MS    = 5UL * 60UL * 1000UL;  // 5 minut bez kliku pri pripojeni -> deep sleep

// --- USB HID kod klavesy (Usage Page 0x07) ---
const uint8_t KEY_RIGHT_ARROW = 0x4F;

// Standardni HID Report Map pro klavesnici (Report ID 1)
static const uint8_t HID_REPORT_MAP[] = {
  0x05, 0x01,       // Usage Page (Generic Desktop)
  0x09, 0x06,       // Usage (Keyboard)
  0xA1, 0x01,       // Collection (Application)
  0x85, 0x01,       //   Report ID (1)
  0x05, 0x07,       //   Usage Page (Key Codes)
  0x19, 0xE0,       //   Usage Minimum (224 - Left Ctrl)
  0x29, 0xE7,       //   Usage Maximum (231 - Right GUI)
  0x15, 0x00,       //   Logical Minimum (0)
  0x25, 0x01,       //   Logical Maximum (1)
  0x75, 0x01,       //   Report Size (1)
  0x95, 0x08,       //   Report Count (8)
  0x81, 0x02,       //   Input (Data, Variable, Absolute) - Modifier byte
  0x95, 0x01,       //   Report Count (1)
  0x75, 0x08,       //   Report Size (8)
  0x81, 0x01,       //   Input (Constant) - Reserved byte
  0x95, 0x05,       //   Report Count (5)
  0x75, 0x01,       //   Report Size (1)
  0x05, 0x08,       //   Usage Page (LEDs)
  0x19, 0x01,       //   Usage Minimum (1 - Num Lock)
  0x29, 0x05,       //   Usage Maximum (5 - Kana)
  0x91, 0x02,       //   Output (Data, Variable, Absolute) - LED report
  0x95, 0x01,       //   Report Count (1)
  0x75, 0x03,       //   Report Size (3)
  0x91, 0x01,       //   Output (Constant) - LED padding
  0x95, 0x06,       //   Report Count (6)
  0x75, 0x08,       //   Report Size (8)
  0x15, 0x00,       //   Logical Minimum (0)
  0x25, 0x65,       //   Logical Maximum (101)
  0x05, 0x07,       //   Usage Page (Key Codes)
  0x19, 0x00,       //   Usage Minimum (0)
  0x29, 0x65,       //   Usage Maximum (101)
  0x81, 0x00,       //   Input (Data, Array) - 6 soucasnych klaves
  0xC0              // End Collection
};

BLEHIDDevice*          hid            = nullptr;
BLECharacteristic*     inputReport    = nullptr;
volatile bool          isConnected    = false;
volatile unsigned long lastActivityMs = 0;

// Stav tlacitka a neblokujicich casovacu
bool          waitingRelease     = false;
unsigned long lowSinceMs         = 0;
unsigned long highSinceMs        = 0;
unsigned long nextAllowedClickMs = 0;
unsigned long keyUpAtMs          = 0;
unsigned long ledOffAtMs         = 0;

void ledSet(bool on) {
  digitalWrite(PIN_LED, on ? LOW : HIGH);  // LED na SuperMini je aktivni v LOW
}

void flashLed(unsigned long ms = 35) {
  ledSet(true);
  ledOffAtMs = millis() + ms;
}

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) override {
    isConnected = true;
    lastActivityMs = millis();
    ledOffAtMs = 0;
    ledSet(false);
  }

  void onDisconnect(BLEServer* pServer) override {
    isConnected = false;
    keyUpAtMs = 0;
    BLEDevice::startAdvertising();
  }
};

// Nastavi nahodnou BLE MAC adresu pred startem BLE (kazdy start = cerstve zarizeni)
void setFreshRandomMac() {
  uint8_t mac[6];
  bootloader_random_enable();
  esp_fill_random(mac, sizeof(mac));
  bootloader_random_disable();

  mac[0] = (mac[0] & 0xFC) | 0x02;
  if (mac[5] > 0xFC) mac[5] -= 4;

  esp_base_mac_addr_set(mac);
}

// Smaze vsechny ulozene Bluetooth vazby v NVS
void clearAllBleBonds() {
#if defined(CONFIG_NIMBLE_ENABLED)
  ble_store_clear();
#elif defined(CONFIG_BLUEDROID_ENABLED)
  int devNum = esp_ble_get_bond_device_num();
  if (devNum <= 0) return;

  esp_ble_bond_dev_t* devList = (esp_ble_bond_dev_t*)malloc(sizeof(esp_ble_bond_dev_t) * devNum);
  if (!devList) return;

  if (esp_ble_get_bond_device_list(&devNum, devList) == ESP_OK) {
    for (int i = 0; i < devNum; i++) {
      esp_ble_remove_bond_device(devList[i].bd_addr);
    }
  }
  free(devList);
#endif
}

void goToDeepSleep() {
  for (int i = 0; i < 2; i++) {
    ledSet(true);  delay(80);
    ledSet(false); delay(80);
  }

  while (digitalRead(PIN_BTN) == LOW) {
    delay(20);
  }

  // Zastav BLE vysilani bez rizikoveho deinit() (ktery u NimBLE muze zpusobit restart)
  BLEDevice::stopAdvertising();
  delay(50);

  // Zrus pripadne jine zdroje probuzeni a povol jen GPIO 5 (LOW)
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  esp_deep_sleep_enable_gpio_wakeup(1ULL << PIN_BTN, ESP_GPIO_WAKEUP_GPIO_LOW);
  esp_deep_sleep_start();
}

void sendKeyDown() {
  if (!isConnected) return;
  uint8_t report[8] = { 0x00, 0x00, KEY_RIGHT_ARROW, 0, 0, 0, 0, 0 };
  inputReport->setValue(report, sizeof(report));
  inputReport->notify();
  keyUpAtMs = millis() + KEY_HOLD_MS;
  flashLed(35);
}

void sendKeyUp() {
  if (!isConnected) return;
  uint8_t release[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
  inputReport->setValue(release, sizeof(release));
  inputReport->notify();
}

void handleButton(unsigned long now) {
  bool isLow = (digitalRead(PIN_BTN) == LOW);

  if (!waitingRelease) {
    if (isLow) {
      if (lowSinceMs == 0) {
        lowSinceMs = now;
      } else if ((now - lowSinceMs) >= PRESS_DEBOUNCE_MS &&
                 keyUpAtMs == 0 &&
                 (long)(now - nextAllowedClickMs) >= 0) {
        waitingRelease = true;
        lowSinceMs = 0;
        highSinceMs = 0;
        lastActivityMs = now;
        nextAllowedClickMs = now + MIN_CLICK_INTERVAL_MS;
        sendKeyDown();
      }
    } else {
      lowSinceMs = 0;
    }
  } else {
    if (isLow) {
      highSinceMs = 0;
    } else {
      if (highSinceMs == 0) {
        highSinceMs = now;
      } else if ((now - highSinceMs) >= RELEASE_DEBOUNCE_MS) {
        waitingRelease = false;
        highSinceMs = 0;
        lastActivityMs = now;
      }
    }
  }
}

void setup() {
  pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  ledSet(false);

  while (digitalRead(PIN_BTN) == LOW) {
    delay(10);
  }

  setFreshRandomMac();

  BLEDevice::init("ovladac");
  clearAllBleBonds();

  BLEServer* pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  hid = new BLEHIDDevice(pServer);
  inputReport = hid->inputReport(1);

  hid->manufacturer()->setValue("DIY");
  hid->pnp(0x02, 0xe502, 0xa111, 0x0210);
  hid->hidInfo(0x00, 0x01);
  hid->reportMap((uint8_t*)HID_REPORT_MAP, sizeof(HID_REPORT_MAP));
  hid->setBatteryLevel(100);
  hid->startServices();

  BLESecurity* pSecurity = new BLESecurity();
  pSecurity->setAuthenticationMode(ESP_LE_AUTH_BOND);

  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->setAppearance(HID_KEYBOARD);
  pAdvertising->addServiceUUID(hid->hidService()->getUUID());
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->setMaxPreferred(0x0C);
  pAdvertising->start();

  lastActivityMs = millis();
}

void loop() {
  unsigned long now = millis();

  unsigned long sleepTimeout = isConnected ? CONNECTED_SLEEP_MS : UNPAIRED_SLEEP_MS;
  if ((now - lastActivityMs) >= sleepTimeout) {
    goToDeepSleep();
  }

  // Neblokujici odeslani UP (pusteni klavesy) po 35 ms
  if (keyUpAtMs != 0 && (long)(now - keyUpAtMs) >= 0) {
    keyUpAtMs = 0;
    sendKeyUp();
  }

  if (ledOffAtMs != 0 && (long)(now - ledOffAtMs) >= 0) {
    ledOffAtMs = 0;
    ledSet(false);
  }

  handleButton(now);

  if (!isConnected) {
    static unsigned long lastBlink = 0;
    static bool ledState = false;
    if (now - lastBlink >= 600) {
      lastBlink = now;
      ledState = !ledState;
      ledSet(ledState);
    }
    delay(5);
    return;
  }

  delay(1);
}
