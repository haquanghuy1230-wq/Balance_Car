// BLE -> UART bridge for the balance car.
// Phone writes "V<speed> T<turn>\n" (each -100..100) to the Nordic UART RX characteristic
// about every 100 ms. Each valid command is re-formatted (clamped) and sent to the STM32 on
// UART0 (TX0/GPIO1 -> STM32 PB7, RX0/GPIO3 <- STM32 PB6, 115200), the same UART as USB.
// Print nothing else on Serial: every byte reaches the STM32 (it rejects the ROM boot log).
// Flashing over USB: unplug VIN first, and the PB6 wire if the upload fails.
// No command for CMD_TIMEOUT_MS or a disconnect -> "V0 T0" once, so the car stops.
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>

#define SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"  // Nordic UART service
#define RX_UUID      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  // phone -> ESP32 (write)
#define LED_PIN 2
#define CMD_TIMEOUT_MS 500

static volatile bool connected = false;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static char pending[32];               // last command from BLE, handed to loop()
static volatile bool have_pending = false;

// "V<int> T<int>" -> clamped values; false if the text is not a command.
static bool parse_cmd(const char *s, int *v, int *t)
{
  if (sscanf(s, "V%d T%d", v, t) != 2) return false;
  *v = constrain(*v, -100, 100);
  *t = constrain(*t, -100, 100);
  return true;
}

static void send_cmd(int v, int t)
{
  char line[24];
  snprintf(line, sizeof line, "V%d T%d\n", v, t);
  Serial.print(line);
}

class ServerCb : public BLEServerCallbacks {
  void onConnect(BLEServer *) override { connected = true; }
  void onDisconnect(BLEServer *s) override {
    connected = false;
    s->getAdvertising()->start();      // let the phone reconnect
  }
};

class RxCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    std::string v = c->getValue();     // runs in the BLE task: copy only, loop() does the UART
    portENTER_CRITICAL(&mux);
    strlcpy(pending, v.c_str(), sizeof pending);
    have_pending = true;
    portEXIT_CRITICAL(&mux);
  }
};

void setup()
{
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);

  int v, t;  // self-check of the parser
  assert(parse_cmd("V50 T-20\n", &v, &t) && v == 50 && t == -20);
  assert(parse_cmd("V999 T-999", &v, &t) && v == 100 && t == -100);
  assert(!parse_cmd("hello", &v, &t));

  BLEDevice::init("BalanceCar");
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCb());
  BLEService *svc = server->createService(SERVICE_UUID);
  BLECharacteristic *rx = svc->createCharacteristic(
      RX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCb());
  svc->start();
  server->getAdvertising()->addServiceUUID(SERVICE_UUID);
  server->getAdvertising()->start();
}

void loop()
{
  static uint32_t last_cmd = 0;
  static bool stopped = true;

  char cmd[32] = "";
  portENTER_CRITICAL(&mux);
  if (have_pending) { strlcpy(cmd, pending, sizeof cmd); have_pending = false; }
  portEXIT_CRITICAL(&mux);

  int v, t;
  if (cmd[0] && connected && parse_cmd(cmd, &v, &t)) {
    send_cmd(v, t);
    last_cmd = millis();
    stopped = (v == 0 && t == 0);
  }
  if (!stopped && (!connected || millis() - last_cmd > CMD_TIMEOUT_MS)) {
    send_cmd(0, 0);                    // link lost: stop once
    stopped = true;
  }
  digitalWrite(LED_PIN, connected);
  delay(5);
}
