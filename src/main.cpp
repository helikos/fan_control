#include <Arduino.h>
#include <OneWire.h>
#include <DallasTemperature.h>

#define ONE_WIRE_BUS 2
#define FAN_PIN 11
#define BATT_TURN_ON 10
#define BAT_PIN A3
#define LED_PIN 13          // onboard LED heartbeat

#define MAX_SENSORS 8

#define COUNT_OF_CYCLES 16
#define CELL_COUNT 6
#define MIN_CELL_VOLTAGE 2.8
#define LOW_VOLTAGE_READINGS_REQUIRED 10

#define temp_turn_on 65.0
#define temp_turn_off 50.0

// =====================================================================
//  BUILD MODE
//    1 - calibration: raw ADC is printed, the average over CAL_AVG_CYCLES
//        cycles is computed and printed, the low-voltage battery cutoff
//        is DISABLED (so a point near 16.8 V can be taken).
//    0 - production: calibration output and averaging are compiled out,
//        battery protection is active.
//  Can also be set from platformio.ini: build_flags = -D CALIBRATION_MODE=0
// =====================================================================
#ifndef CALIBRATION_MODE
#define CALIBRATION_MODE 0
#endif

// Number of loop() cycles (~2 s each) averaged for one calibration point.
#define CAL_AVG_CYCLES 20

// =====================================================================
//  BATTERY VOLTAGE MEASUREMENT CALIBRATION
// =====================================================================
//
//  Divider: R1 = 300 kOhm (to battery), R2 = 12 kOhm (to GND), internal
//  1.1 V reference. Nominally 1 ADC step ~ 28 mV of battery, max ~ 28.6 V.
//
//  Voltage is computed from the line  V = gain * ADC + offset,
//  whose coefficients are fitted at startup from the CAL_POINTS table
//  by least squares.
//    - 1 point   -> scale only (offset = 0)
//    - 2+ points -> scale and offset
//
//  The table stores the RAW ADC value ("ADC=" in the serial monitor),
//  not a computed voltage. So the points do not depend on the current
//  calibration: old points stay valid, new ones are simply added.
//
//  Calibration is done in two stages:
//    Stage 1 - the CAL_POINTS table, using a lab power supply (several points).
//    Stage 2 - the battery correction factor (one point).
//  Stage 2 can be repeated any number of times without touching the table.
//  If the table is re-taken (stage 1), stage 2 must be repeated.
//
//  Always connect the multimeter AT THE SAME POINT on the board: plus to
//  the top end of R1, minus to Arduino GND (bottom of R2).
//
//  STAGE 1. TABLE (lab power supply)
//  1. Set CALIBRATION_MODE 1.
//     Set BATT_REAL_V and BATT_ARDUINO_V equal (e.g. 25.0 and 25.0)
//     -> factor 1.
//     Upload the firmware, open the serial monitor (9600).
//  2. Connect the lab power supply instead of the battery (Arduino is
//     powered by a separate DC-DC, so this is safe). Set the voltage.
//  3. Every CAL_AVG_CYCLES cycles the firmware prints a block framed with
//     asterisks: average ADC, spread and a ready-made table line. Skip the
//     first block after changing the voltage, use the next one. Note the
//     multimeter reading while the block is being collected.
//     If spread is above ~3, the voltage is unstable - wait.
//  4. Copy the "{ V_METER, ... }" line from the block into CAL_POINTS and
//     replace V_METER with the multimeter reading.
//  5. Repeat at other voltages: 3-5 points across the whole working
//     range, MANDATORY one near the cutoff threshold
//     (CELL_COUNT * MIN_CELL_VOLTAGE = 16.8 V) and one near full charge
//     (~25 V). Points closer than 0.5 V to each other add almost nothing.
//  6. Re-upload (calibration mode). At startup the coefficients and the
//     deviation of each point from the line ("err") are printed. If some
//     point deviates noticeably more than the others - re-take it.
//
//  STAGE 2. BATTERY CORRECTION
//  7. Firmware is still in calibration mode (CALIBRATION_MODE 1).
//     Connect the battery and wait until the voltage settles (after
//     charging or removing a load the battery drifts for a few minutes).
//  8. Wait for an asterisk block (skip the first one) and write down:
//       BATT_REAL_V    = multimeter reading while the block was collected;
//       BATT_ARDUINO_V = "V (table only)" value from the block.
//     IMPORTANT: use "table only" (without correction), not
//     "with correction". Then old values are simply replaced by new
//     ones, with no recalculation.
//  9. Re-upload and check: "V (with correction)" in the next block must
//     match the multimeter.
//
//  FINISH
//  10. Set CALIBRATION_MODE 0 and upload the production build.
//      WARNING: in calibration mode the low-voltage battery cutoff does
//      NOT work - never leave it in service.
//
//  Tips:
//   - The multimeter must be more accurate than the accuracy you need
//     (its error goes entirely into the calibration).
//   - Take measurements in working conditions (enclosure assembled, fan
//     in the state it is usually in).
// =====================================================================

struct CalPoint {
  float volts;  // multimeter reading, V
  float adc;    // average "ADC=" value from the serial monitor
};

const CalPoint CAL_POINTS[] = {
  // { volts, adc }   measured with the lab power supply
  { 25.00, 878.94 },
  { 22.00, 772.05 },
  { 20.00, 702.10 },
  { 18.00, 631.22 },
  { 16.80, 589.47 },
};

// =====================================================================
//  BATTERY CORRECTION
// =====================================================================
//  Final voltage = (table voltage) * BATT_REAL_V / BATT_ARDUINO_V
//
//  How to measure - see "STAGE 2" in the instructions above. In short:
//  - while the table is being taken (stage 1): both values equal -> factor 1;
//  - on the battery: BATT_REAL_V = multimeter,
//                    BATT_ARDUINO_V = "V (table only)" from the asterisk block;
//  - if CAL_POINTS changed, take the correction again.
// =====================================================================
#define BATT_REAL_V    25.0
#define BATT_ARDUINO_V 25.0

constexpr float BATT_CORRECTION = BATT_REAL_V / BATT_ARDUINO_V;
static_assert(BATT_CORRECTION > 0.95 && BATT_CORRECTION < 1.05,
              "BATT_REAL_V / BATT_ARDUINO_V differ by more than 5% - typo?");

const uint8_t CAL_COUNT = sizeof(CAL_POINTS) / sizeof(CAL_POINTS[0]);
static_assert(sizeof(CAL_POINTS) / sizeof(CAL_POINTS[0]) >= 1,
              "CAL_POINTS must contain at least one point");

float calGain = 0.0;    // V per ADC unit
float calOffset = 0.0;  // V

OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
DeviceAddress sensorAddr[MAX_SENSORS];
int numberOfDevices = 0;
bool turnedOffBattery = false;
unsigned int lowVoltageReadings = 0;

#if CALIBRATION_MODE
float calAdcSum = 0.0;
float calAdcMin = 0.0;
float calAdcMax = 0.0;
unsigned int calAdcCount = 0;
#endif

void computeCalibration() {
  if (CAL_COUNT == 1) {
    calGain = CAL_POINTS[0].volts / CAL_POINTS[0].adc;
    calOffset = 0.0;
    return;
  }

  // Least squares on centered values to keep float precision on AVR.
  float meanAdc = 0.0, meanV = 0.0;
  for (uint8_t i = 0; i < CAL_COUNT; i++) {
    meanAdc += CAL_POINTS[i].adc;
    meanV += CAL_POINTS[i].volts;
  }
  meanAdc /= CAL_COUNT;
  meanV /= CAL_COUNT;

  float sxx = 0.0, sxy = 0.0;
  for (uint8_t i = 0; i < CAL_COUNT; i++) {
    float dx = CAL_POINTS[i].adc - meanAdc;
    float dy = CAL_POINTS[i].volts - meanV;
    sxx += dx * dx;
    sxy += dx * dy;
  }

  if (sxx < 1.0) {
    // Points are (almost) at the same voltage: slope is unreliable,
    // fall back to scale-only through the mean point.
    calGain = meanV / meanAdc;
    calOffset = 0.0;
  } else {
    calGain = sxy / sxx;
    calOffset = meanV - calGain * meanAdc;
  }
}

#if CALIBRATION_MODE
void printCalibration() {
  Serial.print("Calibration points: ");
  Serial.println(CAL_COUNT);
  Serial.print("  V = ");
  Serial.print(calGain, 6);
  Serial.print(" * ADC + ");
  Serial.println(calOffset, 4);
  for (uint8_t i = 0; i < CAL_COUNT; i++) {
    float fitted = calGain * CAL_POINTS[i].adc + calOffset;
    Serial.print("  ");
    Serial.print(CAL_POINTS[i].volts, 3);
    Serial.print(" V @ ADC ");
    Serial.print(CAL_POINTS[i].adc, 2);
    Serial.print(" -> ");
    Serial.print(fitted, 3);
    Serial.print(" V, err ");
    Serial.print((fitted - CAL_POINTS[i].volts) * 1000.0, 1);
    Serial.println(" mV");
  }
}
#endif

float readBatteryAdc() {
  long sum = 0;

  // Perform and discard two actual conversions before averaging.
  for (int i = 0; i < 2; i++) {
    analogRead(BAT_PIN);
    delay(2);
  }

  for (int i = 0; i < COUNT_OF_CYCLES; i++) {
    sum += analogRead(BAT_PIN);
    delay(2);
  }

  return sum / (float)COUNT_OF_CYCLES;
}

// Voltage from the calibration table only (no battery correction).
float adcToTableVoltage(float adc) {
  return calGain * adc + calOffset;
}

// Final voltage: table voltage with the battery correction applied.
float adcToVoltage(float adc) {
  return adcToTableVoltage(adc) * BATT_CORRECTION;
}

void printBatteryVoltage(float adc) {
  Serial.print("Battery Voltage: ");
  Serial.print(adcToVoltage(adc), 2);
  Serial.print("V (table ");
  Serial.print(adcToTableVoltage(adc), 2);
  Serial.println("V)");
}

#if CALIBRATION_MODE
void calibrationAccumulate(float adc) {
  if (calAdcCount == 0) {
    calAdcSum = 0.0;
    calAdcMin = adc;
    calAdcMax = adc;
  }
  calAdcSum += adc;
  if (adc < calAdcMin) calAdcMin = adc;
  if (adc > calAdcMax) calAdcMax = adc;
  calAdcCount++;

  Serial.print("Battery: ADC=");
  Serial.print(adc, 2);
  Serial.print("  V=");
  Serial.print(adcToVoltage(adc), 3);
  Serial.print("V  table=");
  Serial.print(adcToTableVoltage(adc), 3);
  Serial.print("V  [");
  Serial.print(calAdcCount);
  Serial.print("/");
  Serial.print(CAL_AVG_CYCLES);
  Serial.println("]");

  if (calAdcCount < CAL_AVG_CYCLES) {
    return;
  }

  float avg = calAdcSum / calAdcCount;
  Serial.println();
  Serial.println("****************************************");
  Serial.print("* CALIBRATION: average of ");
  Serial.print(calAdcCount);
  Serial.println(" cycles");
  Serial.print("*   ADC avg = ");
  Serial.println(avg, 2);
  Serial.print("*   ADC min = ");
  Serial.print(calAdcMin, 2);
  Serial.print("  max = ");
  Serial.print(calAdcMax, 2);
  Serial.print("  spread = ");
  Serial.println(calAdcMax - calAdcMin, 2);
  Serial.print("*   V (table only)      = ");
  Serial.print(adcToTableVoltage(avg), 3);
  Serial.println(" V");
  Serial.print("*   V (with correction) = ");
  Serial.print(adcToVoltage(avg), 3);
  Serial.println(" V");
  Serial.println("*   Line for CAL_POINTS:");
  Serial.print("*     { V_METER, ");
  Serial.print(avg, 2);
  Serial.println(" },");
  Serial.println("****************************************");
  Serial.println();

  calAdcCount = 0;
}
#endif

void setup() {
  pinMode(BATT_TURN_ON, OUTPUT);
  digitalWrite(BATT_TURN_ON, HIGH);
  pinMode(FAN_PIN, OUTPUT);
  digitalWrite(FAN_PIN, LOW);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial.begin(9600);
  Serial.println("Dallas Temperature IC Control Library Simple Demo");
  sensors.begin();

  // Store sensor addresses once: reading by address is faster than by
  // index and keeps sensor numbering stable.
  int found = sensors.getDeviceCount();
  numberOfDevices = 0;
  for (int i = 0; i < found && numberOfDevices < MAX_SENSORS; i++) {
    if (sensors.getAddress(sensorAddr[numberOfDevices], i)) {
      numberOfDevices++;
    }
  }
  Serial.print("Locating devices... Found ");
  Serial.print(numberOfDevices, DEC);
  Serial.println(" devices.");

  // The reference actually switches on the first analogRead(); give the
  // AREF capacitor time to discharge from 5 V to 1.1 V.
  analogReference(INTERNAL);
  analogRead(BAT_PIN);
  delay(20);

  computeCalibration();
#if CALIBRATION_MODE
  Serial.println("*** CALIBRATION BUILD: low-voltage cutoff is DISABLED ***");
  printCalibration();
#endif
  Serial.print("Battery correction: ");
  Serial.print(BATT_REAL_V, 3);
  Serial.print(" / ");
  Serial.print(BATT_ARDUINO_V, 3);
  Serial.print(" = ");
  Serial.println(BATT_CORRECTION, 5);

  turnedOffBattery = false;
  lowVoltageReadings = 0;
  // quick boot blink — proves setup started
  for (int i = 0; i < 6; i++) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(100);
  }
  digitalWrite(FAN_PIN, HIGH);
  delay(2000);
  digitalWrite(FAN_PIN, LOW);
}

void loop() {
  if (!turnedOffBattery) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));   // heartbeat
  }
  Serial.print("Requesting temperatures...");
  sensors.requestTemperatures();
  Serial.println("DONE");

  bool haveTemp = false;
  float maxTemp = 0.0;

  for (int i = 0; i < numberOfDevices; i++) {
    float tempC = sensors.getTempC(sensorAddr[i]);
    if (tempC != DEVICE_DISCONNECTED_C) {
      Serial.print("Sensor ");
      Serial.print(i);
      Serial.print(": ");
      Serial.print(tempC);
      Serial.println("°C");
      if (!haveTemp || tempC > maxTemp) {
        maxTemp = tempC;
        haveTemp = true;
      }
    } else {
      Serial.print("Sensor ");
      Serial.print(i);
      Serial.println(": Error: Could not read temperature data");
    }
  }

  if (haveTemp) {
    Serial.print("Max Temperature: ");
    Serial.print(maxTemp);
    Serial.println("°C");
    if (maxTemp >= temp_turn_on) {
      digitalWrite(FAN_PIN, HIGH);
      Serial.println("Fan turned ON");
    } else if (maxTemp <= temp_turn_off) {
      digitalWrite(FAN_PIN, LOW);
      Serial.println("Fan turned OFF");
    }
  } else {
    Serial.println("No valid temperature readings found.");
  }

  float batteryAdc = readBatteryAdc();

#if CALIBRATION_MODE
  calibrationAccumulate(batteryAdc);
#else
  float batteryVoltage = adcToVoltage(batteryAdc);
  printBatteryVoltage(batteryAdc);

  if (!turnedOffBattery) {
    if (batteryVoltage < MIN_CELL_VOLTAGE * CELL_COUNT) {
      lowVoltageReadings++;
      if (lowVoltageReadings >= LOW_VOLTAGE_READINGS_REQUIRED) {
        Serial.println("Battery voltage is low!");
        digitalWrite(BATT_TURN_ON, LOW);
        turnedOffBattery = true;
      }
    } else {
      // All required low-voltage readings must be consecutive.
      lowVoltageReadings = 0;
    }
  } else {
    Serial.println("Battery turned OFF due to low voltage");
    for (int i = 0; i < 6; i++) {
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      delay(100);
    }
  }
#endif
  delay(1000);
}
