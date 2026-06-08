#include <AccelStepper.h>
#include <LiquidCrystal.h>

// Tempatature sensor pin 
#define TEMP_PIN  A7
// Hotend pins
#define HOT_END   53

// NTC settings
const float FIXED_RESISTOR = 100000.0;
const float NOMINAL_RESISTANCE = 100000.0;
const float NOMINAL_TEMPERATURE = 25.0;
const float BETA_COEFFICIENT = 3950.0;

// Stepper pins
#define STEP_PIN_X 2
#define DIR_PIN_X  5
#define EN_PIN_X   8

// Rotary encoder for stepper RPM
#define ENC_CLK    22
#define ENC_DT     23
#define ENC_SW     24

// Rotary encoder for temperature setting
#define ENC_CLK_1  40
#define ENC_DT_1   41
#define ENC_SW_1   42

// Stepper LCD pins
#define RS1   28
#define EN1   29
#define DB4_1 30
#define DB5_1 31
#define DB6_1 32
#define DB7_1 33

// Temperature LCD pins
#define RS2   34
#define EN2   35
#define DB4_2 36
#define DB5_2 37
#define DB6_2 38
#define DB7_2 39

#define FULL_STEPS_PER_REV 200
#define MICROSTEP_DIVISOR  1
#define STEPS_PER_REV      (FULL_STEPS_PER_REV * MICROSTEP_DIVISOR)

// Stepper variables
float RPM = 1.0;   // preview RPM
float rpm = 1.0;   // applied RPM

// Temperature variables
int tempSetting = 30;   // preview temperature
int setTemp = 30;       // confirmed set temperature
float currentTemp = 0.0;

// Hotend control
bool hotendState = false;
const float TEMP_HYSTERESIS = 2.0; 
// Example: setTemp = 100
// ON below 98
// OFF at 100 or above

// Encoder states
int lastStepperCLK;
int lastTempCLK;

bool lastStepperButton = HIGH;
bool lastTempButton = HIGH;

unsigned long lastStepperButtonTime = 0;
unsigned long lastTempButtonTime = 0;

// Timers
unsigned long lastTempReadTime = 0;
unsigned long lastLcdUpdateTime = 0;
unsigned long lastSerialPrintTime = 0;

const unsigned long TEMP_READ_INTERVAL = 300;
const unsigned long LCD_UPDATE_INTERVAL = 300;
const unsigned long SERIAL_PRINT_INTERVAL = 1000;

AccelStepper stepperX(AccelStepper::DRIVER, STEP_PIN_X, DIR_PIN_X);

LiquidCrystal stepperLcd(RS1, EN1, DB4_1, DB5_1, DB6_1, DB7_1);
LiquidCrystal tempLcd(RS2, EN2, DB4_2, DB5_2, DB6_2, DB7_2);

float getTemperatureC(float resistance) {
  float steinhart;

  steinhart = resistance / NOMINAL_RESISTANCE;
  steinhart = log(steinhart);
  steinhart /= BETA_COEFFICIENT;
  steinhart += 1.0 / (NOMINAL_TEMPERATURE + 273.15);
  steinhart = 1.0 / steinhart;

  return steinhart - 273.15;
}

float readTemperature() {
  long total = 0;

  for (int i = 0; i < 10; i++) {
    total += analogRead(TEMP_PIN);
  }

  float adcValue = total / 10.0;

  if (adcValue <= 0 || adcValue >= 1023) {
    return -999;
  }

  // Wiring:
  // 5V -> 100k resistor -> A7 -> NTC -> GND
  float resistance = FIXED_RESISTOR * (adcValue / (1023.0 - adcValue));

  float temperatureC = getTemperatureC(resistance);

  return temperatureC;
}

void applyStepperRPM(float speedRPM) {
  float stepsPerSec = (speedRPM * STEPS_PER_REV) / 60.0;

  stepperX.setMaxSpeed(stepsPerSec);
  stepperX.setSpeed(stepsPerSec);
}

void readStepperEncoder() {
  int currentCLK = digitalRead(ENC_CLK);

  if (lastStepperCLK == HIGH && currentCLK == LOW) {
    if (digitalRead(ENC_DT) == LOW) {
      RPM += 1.0;
    } else {
      RPM -= 1.0;
    }

    RPM = constrain(RPM, 1.0, 350.0);

    Serial.print("Preview RPM: ");
    Serial.println(RPM);
  }

  lastStepperCLK = currentCLK;
}

void readStepperButton() {
  bool buttonState = digitalRead(ENC_SW);

  if (lastStepperButton == HIGH && buttonState == LOW) {
    if (millis() - lastStepperButtonTime > 250) {
      rpm = RPM;
      applyStepperRPM(rpm);

      Serial.print("Stepper RPM SET to: ");
      Serial.println(rpm);

      lastStepperButtonTime = millis();
    }
  }

  lastStepperButton = buttonState;
}

void readTempEncoder() {
  int currentCLK = digitalRead(ENC_CLK_1);

  if (lastTempCLK == HIGH && currentCLK == LOW) {
    if (digitalRead(ENC_DT_1) == LOW) {
      tempSetting++;
    } else {
      tempSetting--;
    }

    tempSetting = constrain(tempSetting, 0, 300);

    Serial.print("Preview Temperature: ");
    Serial.print(tempSetting);
    Serial.println(" C");
  }

  lastTempCLK = currentCLK;
}

void readTempButton() {
  bool buttonState = digitalRead(ENC_SW_1);

  if (lastTempButton == HIGH && buttonState == LOW) {
    if (millis() - lastTempButtonTime > 250) {
      setTemp = tempSetting;

      Serial.print("Temperature SET to: ");
      Serial.print(setTemp);
      Serial.println(" C");

      lastTempButtonTime = millis();
    }
  }

  lastTempButton = buttonState;
}

void controlHotend() {
  if (currentTemp == -999) {
    digitalWrite(HOT_END, LOW);
    hotendState = false;
    return;
  }

  if (currentTemp < setTemp - TEMP_HYSTERESIS) {
    hotendState = true;
  }

  if (currentTemp >= setTemp) {
    hotendState = false;
  }

  digitalWrite(HOT_END, hotendState ? HIGH : LOW);
}

void updateStepperLCD() {
  stepperLcd.setCursor(0, 0);
  stepperLcd.print("SET RPM:        ");
  stepperLcd.setCursor(9, 0);
  stepperLcd.print(rpm, 0);

  stepperLcd.setCursor(0, 1);
  stepperLcd.print("ADJ RPM:        ");
  stepperLcd.setCursor(9, 1);
  stepperLcd.print(RPM, 0);
}

void updateTempLCD() {
  tempLcd.setCursor(0, 0);
  tempLcd.print("CUR:");
  if (currentTemp == -999) {
    tempLcd.print("ERR ");
  } else {
    tempLcd.print(currentTemp, 1);
    tempLcd.print((char)223);
    tempLcd.print("C ");
  }

  tempLcd.setCursor(0, 1);
  tempLcd.print("SET:");
  tempLcd.print(setTemp);
  tempLcd.print((char)223);
  tempLcd.print(" ADJ:");
  tempLcd.print(tempSetting);
  tempLcd.print("   ");
}

void setup() {
  Serial.begin(115200);

  pinMode(EN_PIN_X, OUTPUT);
  digitalWrite(EN_PIN_X, LOW);

  pinMode(TEMP_PIN, INPUT);
  pinMode(HOT_END, OUTPUT);
  digitalWrite(HOT_END, LOW);

  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);

  pinMode(ENC_CLK_1, INPUT_PULLUP);
  pinMode(ENC_DT_1, INPUT_PULLUP);
  pinMode(ENC_SW_1, INPUT_PULLUP);

  lastStepperCLK = digitalRead(ENC_CLK);
  lastTempCLK = digitalRead(ENC_CLK_1);

  stepperLcd.begin(16, 2);
  tempLcd.begin(16, 2);

  stepperLcd.clear();
  tempLcd.clear();

  applyStepperRPM(rpm);

  Serial.println("System Started");
  Serial.println("Encoder 1: Stepper RPM control");
  Serial.println("Encoder 2: Temperature setting control");
}

void loop() {
  // These must run fast
  readStepperEncoder();
  readStepperButton();

  readTempEncoder();
  readTempButton();

  stepperX.runSpeed();

  // Read temperature without blocking the motor
  if (millis() - lastTempReadTime >= TEMP_READ_INTERVAL) {
    currentTemp = readTemperature();
    controlHotend();
    lastTempReadTime = millis();
  }

  // Update LCDs
  if (millis() - lastLcdUpdateTime >= LCD_UPDATE_INTERVAL) {
    updateStepperLCD();
    updateTempLCD();
    lastLcdUpdateTime = millis();
  }

  // Serial monitor debug
  if (millis() - lastSerialPrintTime >= SERIAL_PRINT_INTERVAL) {
    Serial.print("Current Temp: ");
    Serial.print(currentTemp);
    Serial.print(" C | Set Temp: ");
    Serial.print(setTemp);
    Serial.print(" C | Hotend: ");
    Serial.print(hotendState ? "ON" : "OFF");
    Serial.print(" | RPM: ");
    Serial.println(rpm);

    lastSerialPrintTime = millis();
  }
}
