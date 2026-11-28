#include <Arduino.h>
#include <OneWire.h>
#include <DallasTemperature.h>

#define ONE_WIRE_BUS 2
#define FAN_PIN 3
#define BATT_TURN_ON 4
#define BAT_PIN A3

#define R1 300000.0
#define R2 12000.0

#define VREF 1.105021443
#define COUNT_OF_CYCLES 16
#define CELL_COUNT 6
#define MIN_CELL_VOLTAGE 2.8

#define DIVIDER ((R1 + R2) / R2) 


OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
int numberOfDevices; // Number of temperature devices found
bool turnedOffBattery = false;

#define temp_turn_on 65.0
#define temp_turn_off 50.0

float readBatteryVoltage() {
  long sum = 0;
  analogRead(BAT_PIN);  
  for (int i = 0; i < COUNT_OF_CYCLES; i++) {
    if (i >= 2) {
      sum += analogRead(BAT_PIN);
    }
    delay(2);
  }
  float vout = (sum / ((float)(COUNT_OF_CYCLES - 2)) / 1023.0) * VREF;
  return vout * DIVIDER;
}

void setup() {
  pinMode(BATT_TURN_ON, OUTPUT); // Sets pin 4 as output
  digitalWrite(BATT_TURN_ON, HIGH); // Turns the battery on
  pinMode(FAN_PIN, OUTPUT); // Sets pin 3 as output
  digitalWrite(FAN_PIN, LOW); // Ensure the fan is off at startup

  Serial.begin(9600);
  Serial.println("Dallas Temperature IC Control Library Simple Demo");
  sensors.begin(); // Start up the library
    // Grab a count of devices on the wire
  numberOfDevices = sensors.getDeviceCount();
  Serial.print("Locating devices... Found ");
  Serial.print(numberOfDevices, DEC);
  Serial.println(" devices.");
  analogReference(INTERNAL);   
  turnedOffBattery = false;

}

void loop() {
  // Call sensors.requestTemperatures() to issue a global temperature
  // request to all devices on the bus
  Serial.print("Requesting temperatures...");
  sensors.requestTemperatures(); // Send the command to get temperatures
  Serial.println("DONE");

  // Loop through each device and print temperature
  auto maxTemp = -1.0; // Initialize maxTemp to a very low value

  for(int i=0; i<numberOfDevices; i++) {
    auto tempC = sensors.getTempCByIndex(i);
    if(tempC != DEVICE_DISCONNECTED_C) 
    {
      Serial.print("Sensor ");
      Serial.print(i);
      Serial.print(": ");
      Serial.print(tempC);
      Serial.print("°C | ");
      Serial.println(""); // New line 
      if (tempC > maxTemp) 
        maxTemp = tempC;
    } 
    else
    {
      Serial.print("Sensor ");
      Serial.print(i);
      Serial.println(": Error: Could not read temperature data");
    }
  }
  if (maxTemp != -1.0) { 
    Serial.print("Max Temperature: ");
    Serial.print(maxTemp);
    Serial.println("°C");
    if (maxTemp >= temp_turn_on) {
      digitalWrite(FAN_PIN, HIGH); // Turns the fan on
      Serial.println("Fan turned ON");
    } else if (maxTemp <= temp_turn_off) {
      digitalWrite(FAN_PIN, LOW); // Turns the fan off
      Serial.println("Fan turned OFF");
    }
  } else {
    Serial.println("No valid temperature readings found.");
  }

  float batteryVoltage = readBatteryVoltage();
  Serial.print("Battery Voltage: ");
  Serial.print(batteryVoltage);
  Serial.println("V");
  if (batteryVoltage < MIN_CELL_VOLTAGE * CELL_COUNT && !turnedOffBattery) {
    Serial.println("Battery voltage is low!");
    digitalWrite(BATT_TURN_ON, LOW); // Turns the battery off
    turnedOffBattery = true;
  } 
  delay(1000);

}


