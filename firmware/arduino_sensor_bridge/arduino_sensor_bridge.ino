#include <DHT.h>


constexpr uint8_t MQ2_PIN = A0;
constexpr uint8_t MQ135_PIN = A1;
constexpr uint8_t BATTERY_PIN = A3;

// The 0-25 V module is a 5:1 resistor divider (30 kOhm / 7.5 kOhm).
// Calibrate ADC_REFERENCE_V against the Mega 5 V rail if needed.
constexpr float ADC_REFERENCE_V = 5.0f;
constexpr float VOLTAGE_DIVIDER_RATIO = 5.0f;
// Starting points for a 4S Li-ion pack. Set these to the actual pack's
// empty-under-load and full voltages before using the percentage.
constexpr float BATTERY_EMPTY_V = 12.8f;
constexpr float BATTERY_FULL_V = 16.8f;
constexpr uint8_t BATTERY_SAMPLE_COUNT = 8;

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


float readBatteryVoltage()
{
  // Average several ADC readings to reduce motor and supply noise.
  unsigned long sum = 0;
  for (uint8_t i = 0; i < BATTERY_SAMPLE_COUNT; ++i) {
    sum += analogRead(BATTERY_PIN);
  }
  float adc = static_cast<float>(sum) / BATTERY_SAMPLE_COUNT;
  return adc * ADC_REFERENCE_V * VOLTAGE_DIVIDER_RATIO / 1023.0f;
}


uint8_t batteryPercent(float voltage)
{
  float percent = (voltage - BATTERY_EMPTY_V) * 100.0f
                  / (BATTERY_FULL_V - BATTERY_EMPTY_V);
  if (percent <= 0.0f) return 0;
  if (percent >= 100.0f) return 100;
  return static_cast<uint8_t>(percent + 0.5f);
}


void publishTelemetry(unsigned long now)
{
  int mq2Raw = analogRead(MQ2_PIN);
  int mq135Raw = analogRead(MQ135_PIN);
  float batteryVoltage = readBatteryVoltage();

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

  Serial.print(",\"battery_millivolts\":");
  if (batteryVoltage < 1.0f) {
    Serial.print("null");
  } else {
    Serial.print(static_cast<unsigned int>(batteryVoltage * 1000.0f + 0.5f));
  }

  Serial.print(",\"battery_percent\":");
  if (batteryVoltage < 1.0f) {
    Serial.print("null");
  } else {
    Serial.print(batteryPercent(batteryVoltage));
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
