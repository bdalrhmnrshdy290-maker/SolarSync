/************************************************************
  SMART SOLAR LI-ION BATTERY COMPENSATION SYSTEM
  ESP32 DevKit V1 + Blynk

  B1 = Storage battery (solar-charged)
  B2 = Main/load battery

  Functions:
  - Read B1/B2 voltage using dividers on GPIO35/GPIO34
  - Automatic compensation with hysteresis
  - Manual START/STOP in Blynk, with safety interlocks
  - Voltage-based estimated battery percentages
  - GREEN LED = compensation active
  - RED LED = fault/inhibit
  - Active buzzer = intermittent alarm during a fault
  - Local AUTO control when Wi-Fi/Blynk is unavailable

  IMPORTANT:
  This firmware is a control prototype, NOT a battery protection system.
  Verify the schematic, module pinouts, MOSFET driver polarity, cell ratings,
  charger/load power-path behavior, fuse ratings, and ADC calibration before
  connecting real Li-ion cells. TP4056 modules do not provide proper
  load-sharing/power-path management by themselves.
************************************************************/

#define BLYNK_TEMPLATE_ID   "TMPL2S28YKxAE"
#define BLYNK_TEMPLATE_NAME "Smart Battery System"
#define BLYNK_AUTH_TOKEN    "YOUR_NEW_BLYNK_AUTH_TOKEN"

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>

// ---------- Wi-Fi ----------
char ssid[] = "YOUR_WIFI_NAME";
char pass[] = "YOUR_WIFI_PASSWORD";

// ---------- ESP32 pins (match the proposed schematic) ----------
constexpr uint8_t B1_VOLTAGE_PIN = 35;
constexpr uint8_t B2_VOLTAGE_PIN = 34;
constexpr uint8_t MOSFET_PIN     = 18;

constexpr uint8_t GREEN_LED_PIN  = 26;
constexpr uint8_t RED_LED_PIN    = 25;
constexpr uint8_t BUZZER_PIN     = 27;  // Active HIGH active buzzer

// ---------- Voltage divider: 100k from battery+ to ADC, 33k ADC to GND ----------
constexpr float DIVIDER_R_TOP    = 100000.0f;
constexpr float DIVIDER_R_BOTTOM = 33000.0f;
constexpr float DIVIDER_RATIO =
    (DIVIDER_R_TOP + DIVIDER_R_BOTTOM) / DIVIDER_R_BOTTOM;

// Calibrate these by comparing ESP32 readings against a multimeter.
float B1_CALIBRATION = 1.000f;
float B2_CALIBRATION = 1.000f;

// ---------- Control thresholds (firmware setpoints, NOT cell protection) ----------
constexpr float B2_START_VOLTAGE = 3.20f;  // Start compensation at/below this
constexpr float B2_STOP_VOLTAGE  = 3.90f;  // Stop compensation at/above this
constexpr float B1_INHIBIT_VOLTAGE = 3.30f; // Inhibit if B1 falls to/below this
constexpr float B1_REENABLE_VOLTAGE = 3.50f; // Clear inhibit only at/above this

// Plausibility checks. Hardware protection is still required.
constexpr float MIN_VALID_BATTERY_VOLTAGE = 2.00f;
constexpr float MAX_VALID_BATTERY_VOLTAGE = 4.25f;

// ---------- Blynk datastreams: MUST match the Blynk template ----------
/*
  V0 = B1 Voltage          | Double  | Gauge: 0 to 5 V
  V1 = B2 Voltage          | Double  | Gauge: 0 to 5 V
  V2 = Compensation Status | Integer | LED/Indicator: 0=OFF, 1=ON
  V3 = System Fault        | Integer | LED/Indicator: 0=NORMAL, 1=FAULT
  V4 = B1 Percentage       | Integer | Gauge: 0 to 100 %
  V5 = B2 Percentage       | Integer | Gauge: 0 to 100 %
  V6 = Operation Mode      | Integer | Switch: 0=AUTO, 1=MANUAL
  V7 = Manual Control      | Integer | Switch: 0=STOP, 1=START

  Dashboard widget mapping:
  B1 Voltage          -> V0
  B2 Voltage          -> V1
  B1 Percentage      -> V4
  B2 Percentage      -> V5
  Operation Mode     -> V6
  Manual Control     -> V7
  Compensation Status-> V2
  System Fault       -> V3
*/

// ---------- State ----------
BlynkTimer timer;

float B1_voltage = 0.0f;
float B2_voltage = 0.0f;
int B1_percentage = 0;
int B2_percentage = 0;

bool manualMode = false;          // Always boot into AUTO
bool manualRequest = false;
bool sensorFault = true;          // Remain safe until first valid readings
bool b1InhibitLatched = true;     // Startup-safe until B1 >= re-enable level
bool compensationOutput = false;  // Commanded GPIO state, not physical feedback

unsigned long lastWiFiAttempt = 0;
unsigned long lastBlynkAttempt = 0;
unsigned long lastBuzzerToggle = 0;
bool buzzerState = false;
constexpr unsigned long WIFI_RETRY_INTERVAL_MS  = 10000UL;
constexpr unsigned long BLYNK_RETRY_INTERVAL_MS = 5000UL;

// ---------- Helpers ----------
int estimateBatteryPercentage(float voltage) {
  // Rough Li-ion voltage estimate only; not an accurate state-of-charge gauge.
  if (voltage <= 3.00f) return 0;
  if (voltage >= 4.20f) return 100;

  if (voltage < 3.30f)
    return constrain((int)((voltage - 3.00f) * (10.0f / 0.30f)), 0, 10);

  if (voltage < 3.50f)
    return constrain((int)(10.0f + (voltage - 3.30f) * (20.0f / 0.20f)), 10, 30);

  if (voltage < 3.70f)
    return constrain((int)(30.0f + (voltage - 3.50f) * (30.0f / 0.20f)), 30, 60);

  if (voltage < 3.90f)
    return constrain((int)(60.0f + (voltage - 3.70f) * (25.0f / 0.20f)), 60, 85);

  return constrain((int)(85.0f + (voltage - 3.90f) * (15.0f / 0.30f)), 85, 100);
}

float readBatteryVoltage(uint8_t pin, float calibration) {
  constexpr int SAMPLES = 20;
  uint32_t totalMilliVolts = 0;

  for (int i = 0; i < SAMPLES; ++i) {
    totalMilliVolts += analogReadMilliVolts(pin);
    delay(2);
  }

  const float adcVoltage = (totalMilliVolts / (float)SAMPLES) / 1000.0f;
  return adcVoltage * DIVIDER_RATIO * calibration;
}

bool voltageIsPlausible(float voltage) {
  return isfinite(voltage) &&
         voltage >= MIN_VALID_BATTERY_VOLTAGE &&
         voltage <= MAX_VALID_BATTERY_VOLTAGE;
}

void setCompensation(bool enabled) {
  // Assumes the proposed driver is ACTIVE-HIGH:
  // GPIO18 HIGH -> Q2 ON -> P-MOSFET Q1 ON.
  // Verify this polarity and the physical MOSFET wiring before use.
  compensationOutput = enabled;
  digitalWrite(MOSFET_PIN, enabled ? HIGH : LOW);
}

void readAndValidateBatteries() {
  B1_voltage = readBatteryVoltage(B1_VOLTAGE_PIN, B1_CALIBRATION);
  B2_voltage = readBatteryVoltage(B2_VOLTAGE_PIN, B2_CALIBRATION);

  sensorFault = !(voltageIsPlausible(B1_voltage) &&
                  voltageIsPlausible(B2_voltage));

  if (!sensorFault) {
    // B1 inhibit has hysteresis to avoid rapid switching when its voltage sags.
    if (B1_voltage <= B1_INHIBIT_VOLTAGE) {
      b1InhibitLatched = true;
    } else if (B1_voltage >= B1_REENABLE_VOLTAGE) {
      b1InhibitLatched = false;
    }

    B1_percentage = estimateBatteryPercentage(B1_voltage);
    B2_percentage = estimateBatteryPercentage(B2_voltage);
  } else {
    // Fail-safe: never request compensation with invalid readings.
    b1InhibitLatched = true;
    B1_percentage = 0;
    B2_percentage = 0;
  }

  Serial.printf(
    "B1: %.3f V (%d%%) | B2: %.3f V (%d%%) | sensorFault=%d | B1 inhibit=%d\n",
    B1_voltage, B1_percentage, B2_voltage, B2_percentage,
    sensorFault, b1InhibitLatched
  );
}

void updateControl() {
  readAndValidateBatteries();

  // Highest-priority interlocks.
  if (sensorFault || b1InhibitLatched) {
    setCompensation(false);
    updateLEDs();
    return;
  }

  // Stop condition applies in both AUTO and MANUAL.
  if (B2_voltage >= B2_STOP_VOLTAGE) {
    setCompensation(false);
    updateLEDs();
    return;
  }

  if (manualMode) {
    // Manual START is allowed only while all interlocks pass and B2 is below stop.
    setCompensation(manualRequest);
  } else {
    // AUTO mode with hysteresis:
    // start at <=3.20 V, stop at >=3.90 V, keep previous state in between.
    if (B2_voltage <= B2_START_VOLTAGE) {
      setCompensation(true);
    } else if (B2_voltage >= B2_STOP_VOLTAGE) {
      setCompensation(false);
    }
    // Between thresholds, deliberately preserve previous output state.
  }

  updateLEDs();
}

void updateLEDs() {
  // GREEN = compensation is commanded ON.
  // RED = sensor fault or B1 low-voltage inhibit.
  const bool faultPresent = sensorFault || b1InhibitLatched;

  digitalWrite(RED_LED_PIN, faultPresent ? HIGH : LOW);
  digitalWrite(GREEN_LED_PIN,
               (!faultPresent && compensationOutput) ? HIGH : LOW);

  // Non-blocking intermittent alarm while a fault/inhibit is present.
  // This assumes an ACTIVE buzzer (HIGH = sound).
  const unsigned long now = millis();

  if (!faultPresent) {
    buzzerState = false;
    digitalWrite(BUZZER_PIN, LOW);
    lastBuzzerToggle = now;
    return;
  }

  const unsigned long interval = buzzerState ? 200UL : 800UL;
  if (now - lastBuzzerToggle >= interval) {
    lastBuzzerToggle = now;
    buzzerState = !buzzerState;
    digitalWrite(BUZZER_PIN, buzzerState ? HIGH : LOW);
  }
}

void sendDataToBlynk() {
  if (!Blynk.connected()) return;

  // Send every value to the exact virtual pin used by the mobile dashboard.
  Blynk.virtualWrite(V0, B1_voltage);  // B1 Voltage (V)
  Blynk.virtualWrite(V1, B2_voltage);  // B2 Voltage (V)
  Blynk.virtualWrite(V2, compensationOutput ? 1 : 0); // Compensation Status
  Blynk.virtualWrite(V3, (sensorFault || b1InhibitLatched) ? 1 : 0); // System Fault
  Blynk.virtualWrite(V4, B1_percentage); // B1 Percentage
  Blynk.virtualWrite(V5, B2_percentage); // B2 Percentage
  Blynk.virtualWrite(V6, manualMode ? 1 : 0); // Operation Mode
  Blynk.virtualWrite(V7, manualRequest ? 1 : 0); // Manual Control
}

// ---------- Blynk controls ----------
BLYNK_WRITE(V6) {
  manualMode = (param.asInt() == 1);
  // Do not unexpectedly resume an old START request when changing modes.
  manualRequest = false;
  setCompensation(false);
  updateControl();
  sendDataToBlynk();
}

BLYNK_WRITE(V7) {
  // The manual button is ignored in AUTO mode.
  if (!manualMode) {
    manualRequest = false;
  } else {
    manualRequest = (param.asInt() == 1);
  }

  updateControl();
  sendDataToBlynk();
}

BLYNK_CONNECTED() {
  Serial.println("Blynk connected; entering safe AUTO mode.");

  // Start in AUTO after every reconnection; never restore an old START command.
  manualMode = false;
  manualRequest = false;
  setCompensation(false);

  // Immediately synchronize the two control widgets on the phone.
  Blynk.virtualWrite(V6, 0); // Operation Mode = AUTO
  Blynk.virtualWrite(V7, 0); // Manual Control = STOP

  // Publish current sensor/status values immediately (not only after timer tick).
  sendDataToBlynk();
}

// ---------- Connectivity ----------
void maintainConnections() {
  const unsigned long now = millis();

  if (WiFi.status() != WL_CONNECTED) {
    // If remote control is lost, fail back to local AUTO control.
    if (manualMode) {
      manualMode = false;
      manualRequest = false;
      setCompensation(false);
    }

    if (now - lastWiFiAttempt >= WIFI_RETRY_INTERVAL_MS) {
      lastWiFiAttempt = now;
      WiFi.disconnect();
      WiFi.begin(ssid, pass);
    }
    return;
  }

  if (!Blynk.connected() && now - lastBlynkAttempt >= BLYNK_RETRY_INTERVAL_MS) {
    lastBlynkAttempt = now;

    // Fail safe: no stale manual request while cloud is unavailable.
    if (manualMode) {
      manualMode = false;
      manualRequest = false;
      setCompensation(false);
    }
    Blynk.connect(1000);
  }
}

void setup() {
  Serial.begin(115200);

  // Establish the OFF state as early as possible.
  pinMode(MOSFET_PIN, OUTPUT);
  digitalWrite(MOSFET_PIN, LOW);
  compensationOutput = false;

  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(GREEN_LED_PIN, LOW);
  digitalWrite(RED_LED_PIN, HIGH); // Safe/unknown until first valid reading.
  digitalWrite(BUZZER_PIN, LOW);

  analogReadResolution(12);
  analogSetPinAttenuation(B1_VOLTAGE_PIN, ADC_11db);
  analogSetPinAttenuation(B2_VOLTAGE_PIN, ADC_11db);

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, pass);
  lastWiFiAttempt = millis();
  lastBlynkAttempt = millis();

  // Read/control every second; publish dashboard values every 2 seconds.
  timer.setInterval(1000L, updateControl);
  timer.setInterval(2000L, sendDataToBlynk);

  Serial.println("Smart Solar Battery Compensation System started.");
  Serial.println("Default mode: AUTO; compensation output starts OFF.");
}

void loop() {
  maintainConnections();

  if (WiFi.status() == WL_CONNECTED && Blynk.connected()) {
    Blynk.run();
  }

  timer.run();
}
