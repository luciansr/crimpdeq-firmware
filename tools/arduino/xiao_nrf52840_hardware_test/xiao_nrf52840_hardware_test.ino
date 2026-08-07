#include <Adafruit_NeoPixel.h>
#include <bluefruit.h>

namespace {

constexpr uint8_t kExternalRgbPin = D6;
constexpr uint8_t kExternalRgbCount = 1;
constexpr char kBleName[] = "Crimpdeq_ARD_TEST";
constexpr uint32_t kStepDurationMs = 3000;

Adafruit_NeoPixel external_rgb(
    kExternalRgbCount,
    kExternalRgbPin,
    NEO_GRB + NEO_KHZ800);

struct TestStep {
  const char* code;
  uint8_t red;
  uint8_t green;
  uint8_t blue;
};

constexpr TestStep kSteps[] = {
    {"0 OFF", 0, 0, 0},
    {"1 RED", 32, 0, 0},
    {"2 GREEN", 0, 32, 0},
    {"3 BLUE", 0, 0, 32},
    {"4 ALL/WHITE", 24, 24, 24},
};

void set_onboard_rgb(uint8_t red, uint8_t green, uint8_t blue) {
  // The XIAO's three onboard LED dies are active-low.
  digitalWrite(LED_RED, red == 0 ? HIGH : LOW);
  digitalWrite(LED_GREEN, green == 0 ? HIGH : LOW);
  digitalWrite(LED_BLUE, blue == 0 ? HIGH : LOW);
}

void set_both_rgb(const TestStep& step) {
  set_onboard_rgb(step.red, step.green, step.blue);
  external_rgb.setPixelColor(
      0,
      external_rgb.Color(step.red, step.green, step.blue));
  external_rgb.show();
}

void start_ble_advertising() {
  Bluefruit.begin();
  Bluefruit.setTxPower(4);
  Bluefruit.setName(kBleName);

  Bluefruit.Advertising.clearData();
  Bluefruit.ScanResponse.clearData();
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}

}  // namespace

void setup() {
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  set_onboard_rgb(0, 0, 0);

  external_rgb.begin();
  external_rgb.setBrightness(32);
  external_rgb.clear();
  external_rgb.show();

  Serial.begin(115200);
  const uint32_t serial_wait_started = millis();
  while (!Serial && millis() - serial_wait_started < 5000) {
    delay(10);
  }

  Serial.println();
  Serial.println("CRIMPDEQ XIAO NRF52840 HARDWARE TEST v1");
  Serial.println("CHECKPOINT A: USB SERIAL OK");

  start_ble_advertising();
  Serial.print("CHECKPOINT B: BLE ADVERTISING AS ");
  Serial.println(kBleName);
  Serial.println("LED codes: 0=OFF 1=RED 2=GREEN 3=BLUE 4=ALL/WHITE");
}

void loop() {
  static size_t step_index = 0;
  static uint32_t cycle = 0;

  const TestStep& step = kSteps[step_index];
  set_both_rgb(step);

  Serial.print("CHECKPOINT C: cycle=");
  Serial.print(cycle);
  Serial.print(" code=");
  Serial.print(step.code);
  Serial.print(" ble=");
  Serial.println(Bluefruit.Advertising.isRunning() ? "RUNNING" : "STOPPED");

  delay(kStepDurationMs);

  step_index++;
  if (step_index == sizeof(kSteps) / sizeof(kSteps[0])) {
    step_index = 0;
    cycle++;
  }
}
