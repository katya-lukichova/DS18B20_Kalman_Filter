#include <OneWire.h>             // Library for 1-Wire protocol
#include <DallasTemperature.h>   // Library for DS18B20
#include <math.h>

#define ONE_WIRE_BUS 15          // DS18B20 data pin
#define NUM_SAMPLES 100          // Number of samples
#define DELAY_MS 2000            // Delay between readings

float Q = 0.022f;                // Process noise (model uncertainty)
float R = 0.617f;                // Measurement noise (sensor noise)

OneWire oneWire(ONE_WIRE_BUS);   // 1-Wire bus object
DallasTemperature sensors(&oneWire);

float rawData[NUM_SAMPLES];      // Array for raw temperature values
float kalmanData[NUM_SAMPLES];   // Array for filtered values

// Apply Kalman filter to input data
void applyKalman(float input[], float output[], int size) {
  float xLast = input[0];        // Initial estimated value
  float pLast = 1.0f;            // Initial estimation error

  for (int i = 0; i < size; i++) {
    float z = input[i];          // Current measurement

    // Prediction step (model assumes constant value)
    float xTemp = xLast;
    float pTemp = pLast + Q;

    // Compute Kalman gain (balance between trust in model vs measurement)
    float k = pTemp / (pTemp + R);

    // Correction step (update estimate using measurement)
    float x = xTemp + k * (z - xTemp);

    // Update estimation error
    float p = (1.0f - k) * pTemp;

    output[i] = x;               // Save filtered value

    xLast = x;                   // Update state for next iteration
    pLast = p;
  }
}

// Print comparison of raw and filtered data
void printResults() {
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

  // Initialize DS18B20 sensor
  sensors.begin();
}

void loop() {
  // Collect temperature samples
  for (int i = 0; i < NUM_SAMPLES; i++) {
    sensors.requestTemperatures();           // Start measurement
    rawData[i] = sensors.getTempCByIndex(0); // Read temperature

    Serial.print("T");
    Serial.print(i + 1);
    Serial.print(": ");
    Serial.print(rawData[i], 2);
    Serial.println(" C");

    delay(DELAY_MS); // Wait between measurements
  }

  // Apply Kalman filter to collected data
  applyKalman(rawData, kalmanData, NUM_SAMPLES);

  // Print results
  printResults();

  // Stop program after one full cycle
  while (1) {
    delay(1000);
  }
}
