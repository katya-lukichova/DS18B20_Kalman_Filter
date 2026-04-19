#include <OneWire.h>             // Library for 1-Wire protocol
#include <DallasTemperature.h>   // Library for DS18B20
#include <math.h>

#define ONE_WIRE_BUS 15          // DS18B20 data pin
#define NUM_SAMPLES 100          // Number of samples
#define DELAY_MS 2000            // Delay between readings

float Q = 0.022f;                // Process noise
float R = 0.617f;                // Measurement noise

OneWire oneWire(ONE_WIRE_BUS);   // 1-Wire bus object
DallasTemperature sensors(&oneWire);

float rawData[NUM_SAMPLES];      // Raw temperature data
float kalmanData[NUM_SAMPLES];   // Filtered temperature data

void applyKalman(float input[], float output[], int size) {
  // Initialize filter state
  float xLast = input[0];
  float pLast = 1.0f;

  for (int i = 0; i < size; i++) {
    float z = input[i];

    // Prediction step
    float xTemp = xLast;
    float pTemp = pLast + Q;

    // Kalman gain
    float k = pTemp / (pTemp + R);

    // Correction step
    float x = xTemp + k * (z - xTemp);
    float p = (1.0f - k) * pTemp;

    output[i] = x;

    xLast = x;
    pLast = p;
  }
}

void printResults() {
  // Print raw and filtered data
  for (int i = 0; i < NUM_SAMPLES; i++) {
    Serial.print(i + 1);
    Serial.print(" | Raw: ");
    Serial.print(rawData[i], 2);
    Serial.print(" C | Kalman: ");
    Serial.print(kalmanData[i], 2);
    Serial.println(" C");
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  // Initialize sensor
  sensors.begin();
}

void loop() {
  // Read temperature samples
  for (int i = 0; i < NUM_SAMPLES; i++) {
    sensors.requestTemperatures();
    rawData[i] = sensors.getTempCByIndex(0);

    Serial.print("T");
    Serial.print(i + 1);
    Serial.print(": ");
    Serial.print(rawData[i], 2);
    Serial.println(" C");

    delay(DELAY_MS);
  }

  // Apply Kalman filter
  applyKalman(rawData, kalmanData, NUM_SAMPLES);

  // Print comparison
  printResults();

  while (1) {
    delay(1000);
  }
}
