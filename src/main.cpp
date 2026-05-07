#include <Arduino.h>
#include <OneWire.h>
#include <DallasTemperature.h>

#define ONE_WIRE_BUS 2
#define FAN_PIN 3


OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
int numberOfDevices; // Number of temperature devices found

#define temp_turn_on 65.0
#define temp_turn_off 55.0



void setup() {
  Serial.begin(9600);
  Serial.println("Dallas Temperature IC Control Library Simple Demo");
  sensors.begin(); // Start up the library
    // Grab a count of devices on the wire
  numberOfDevices = sensors.getDeviceCount();
  Serial.print("Locating devices... Found ");
  Serial.print(numberOfDevices, DEC);
  Serial.println(" devices.");
  pinMode(FAN_PIN, OUTPUT); // Sets pin 3 as output
  digitalWrite(FAN_PIN, LOW); // Turns the fan off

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
  delay(1000);
}


