#include <DHT.h>


constexpr uint8_t MQ2_PIN = A0;
constexpr uint8_t MQ135_PIN = A1;
constexpr uint8_t BATTERY_PIN = A3;

// The 0-25 V module is a 5:1 resistor divider (30 kOhm / 7.5 kOhm).
// Measure the Mega 5 V rail and compare the module input with a multimeter.
// Adjust these constants only after checking the actual hardware.
constexpr float ADC_REFERENCE_V = 5.0f;
constexpr float VOLTAGE_DIVIDER_RATIO = 5.0f;
constexpr float BATTERY_CALIBRATION_FACTOR = 1.0f;
constexpr uint8_t BATTERY_SAMPLE_COUNT = 20;

constexpr uint8_t DHT_PIN = 28;
constexpr uint8_t DHT_TYPE = DHT22;

constexpr unsigned long SERIAL_BAUD = 115200;

constexpr unsigned long TELEMETRY_INTERVAL_MS = 500;
constexpr unsigned long DHT_INTERVAL_MS = 2000;


DHT dht(DHT_PIN, DHT_TYPE);

unsigned long lastTelemetryMs = 0;
unsigned long lastDhtMs = 0;

float temperatureC = NAN;
float humidityPct = NAN;


void updateDht(unsigned long now)
{
  if (
    lastDhtMs != 0
    && now - lastDhtMs < DHT_INTERVAL_MS
  ) {
    return;
  }

  lastDhtMs = now;

  float newTemperature = dht.readTemperature();
  float newHumidity = dht.readHumidity();

  // Publish the result of this DHT transaction, including failure. Keeping a previous
  // good value here would incorrectly make a failed read look fresh downstream.
  temperatureC = newTemperature;
  humidityPct = newHumidity;
}


void printNullableFloat(float value, uint8_t digits)
{
  if (isnan(value)) {
    Serial.print("null");
    return;
  }

  Serial.print(value, digits);
}


float readBatteryAdc()
{
  // The previous analog channel is A1. Discard one read after switching to A3.
  analogRead(BATTERY_PIN);
  unsigned long sum = 0;
  for (uint8_t i = 0; i < BATTERY_SAMPLE_COUNT; ++i) {
    sum += analogRead(BATTERY_PIN);
  }
  return static_cast<float>(sum) / BATTERY_SAMPLE_COUNT;
}


void publishTelemetry(unsigned long now)
{
  int mq2Raw = analogRead(MQ2_PIN);
  int mq135Raw = analogRead(MQ135_PIN);
  float batteryAdc = readBatteryAdc();
  float batteryVoltage = batteryAdc * ADC_REFERENCE_V * VOLTAGE_DIVIDER_RATIO
                         * BATTERY_CALIBRATION_FACTOR / 1023.0f;

  Serial.print("{\"mq2_raw\":");
  Serial.print(mq2Raw);

  Serial.print(",\"mq135_raw\":");
  Serial.print(mq135Raw);

  Serial.print(",\"temperature_c\":");
  printNullableFloat(
    temperatureC,
    1
  );

  Serial.print(",\"humidity_pct\":");
  printNullableFloat(
    humidityPct,
    1
  );

  Serial.print(",\"battery_voltage_v\":");
  Serial.print(batteryVoltage, 2);

  Serial.print(",\"battery_adc_raw\":");
  Serial.print(batteryAdc, 1);

  Serial.print(",\"battery_millivolts\":");
  if (batteryVoltage < 1.0f) {
    Serial.print("null");
  } else {
    Serial.print(static_cast<unsigned int>(batteryVoltage * 1000.0f + 0.5f));
  }

  Serial.print(",\"uptime_ms\":");
  Serial.print(now);

  Serial.println("}");
}


void setup()
{
  Serial.begin(SERIAL_BAUD);

  pinMode(MQ2_PIN, INPUT);
  pinMode(MQ135_PIN, INPUT);
  pinMode(BATTERY_PIN, INPUT);

  dht.begin();

  delay(1500);
}


void loop()
{
  unsigned long now = millis();

  updateDht(now);

  if (
    now - lastTelemetryMs
    >= TELEMETRY_INTERVAL_MS
  ) {
    lastTelemetryMs = now;
    publishTelemetry(now);
  }
}
