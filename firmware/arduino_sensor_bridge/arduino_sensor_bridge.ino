#include <DHT.h>


constexpr uint8_t MQ2_PIN = A0;
constexpr uint8_t MQ135_PIN = A1;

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


void publishTelemetry(unsigned long now)
{
  int mq2Raw = analogRead(MQ2_PIN);
  int mq135Raw = analogRead(MQ135_PIN);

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

  Serial.print(",\"uptime_ms\":");
  Serial.print(now);

  Serial.println("}");
}


void setup()
{
  Serial.begin(SERIAL_BAUD);

  pinMode(MQ2_PIN, INPUT);
  pinMode(MQ135_PIN, INPUT);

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
