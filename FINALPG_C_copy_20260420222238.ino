#include <Arduino.h>
#include <math.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <SPI.h>
#include <LoRa.h>
#include <DHT.h>

// -------- LCD --------
LiquidCrystal_I2C lcd(0x27, 20, 4);

// -------- PINS --------
#define GAS_SENSOR_PIN 34
#define TEMP_SENSOR_PIN 25
#define DHTTYPE DHT11
DHT dht(TEMP_SENSOR_PIN, DHTTYPE);

#define BUZZER_PIN 12
#define FAN_PIN 27
#define LED_SAFE 33
#define LED_DANGER 32

#define LORA_NSS 5
#define LORA_RST 14
#define LORA_DIO0 26

// -------- CONSTANTS --------
float R0 = 5.0;
float RL = 10.0;
float CLEAN_AIR_FACTOR = 4.4;

// -------- KALMAN FILTER --------
float x = 1.0;
float P = 0.1;
float Q = 0.0005;
float R = 0.05;

// -------- FUNCTIONS --------

// Average ADC
int readAverage(int pin) 
{
  long sum = 0;
  for (int i = 0; i < 10; i++) 
  {
    sum += analogRead(pin);
    delay(2);
  }
  return sum / 10;
}

// Temperature compensation
float temp_compensation(float temp_C) 
{
  return 1.0 + 0.004 * (temp_C - 25.0);
}

// Kalman filter
void kalman_update(float z) 
{
  float x_pred = x;
  float P_pred = P + Q;
  float K = P_pred / (P_pred + R);
  x = x_pred + K * (z - x_pred);
  P = (1 - K) * P_pred;
}

// MQ4 PPM formula (CH4)
float ratio_to_ppm(float ratio) 
{
  if (ratio < 0.1) ratio = 0.1;
  if (ratio > 10.0) ratio = 10.0;
  return 1200.0 * pow(ratio, -2.786);
}
// Calibration
void calibrate_R0() 
{
  float calcR0 = 0;

  for (int i = 0; i < 10; i++) 
  {
    int gasADC = readAverage(GAS_SENSOR_PIN);
    float voltageGas = gasADC * (3.3 / 4095.0);
    float Rs = RL * (3.3 - voltageGas) / voltageGas;
    calcR0 += Rs;
  }
  R0 = (calcR0 / 10) / CLEAN_AIR_FACTOR;

  if (R0 <= 0.1) R0 = 0.1;

  Serial.print("Calibrated R0: ");
  Serial.println(R0);
}

// -------- SETUP --------
void setup() 
{

  Serial.begin(115200);

  // LCD INIT FIRST
  Wire.begin(21, 22);
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("Warming up...");
  dht.begin();
  delay(20000);  // MQ warmup

  // OUTPUT PINS
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(FAN_PIN, OUTPUT);
  pinMode(LED_SAFE, OUTPUT);
  pinMode(LED_DANGER, OUTPUT);

  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(FAN_PIN, HIGH);
  digitalWrite(LED_SAFE, LOW);
  digitalWrite(LED_DANGER, LOW);

  // ADC
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  // CALIBRATION
  lcd.clear();
  lcd.print("Calibrating...");
  calibrate_R0();
  delay(2000);
  lcd.clear();
  lcd.print("System Ready");
  delay(1000);
  lcd.clear();

  // LORA INIT
  SPI.begin(18, 19, 23, 5);
  LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(433E6)) 
  {
    Serial.println("LoRa failed!");
    lcd.setCursor(0, 1);
    lcd.print("LoRa Fail!");
    delay(2000);   //
  }

  Serial.println("LoRa Ready");
}

// -------- LOOP --------
void loop()
 {

  int gasADC = readAverage(GAS_SENSOR_PIN);

  float temperature = dht.readTemperature();
  if (isnan(temperature)) 
  {
    temperature = 25;
  }
  float voltageGas = (float)gasADC / 4095.0 * 3.3;
  if (voltageGas < 0.05) voltageGas = 0.05;
  float Rs = RL * (3.3 - voltageGas) / voltageGas;
  float ratio = Rs / R0;

  float ratio_corrected = ratio * temp_compensation(temperature);

  kalman_update(ratio_corrected);

  float filtered_ratio = x;

  float ppm = ratio_to_ppm(filtered_ratio);

  // SERIAL
  Serial.print("Temp: ");
  Serial.print(temperature);
  Serial.print(" | PPM: ");
  Serial.println(ppm);
  Serial.print(" | Ratio: ");
  Serial.println(filtered_ratio);
  // LCD
  lcd.setCursor(0, 0);
  lcd.print("Temp: ");
  lcd.print(temperature);
  lcd.print("C   ");

  lcd.setCursor(0, 1);
  lcd.print("PPM: ");
  lcd.print((int)ppm);
  lcd.print("   ");

  lcd.setCursor(0, 2);

  // ALERT SYSTEM (FIXED LOGIC)
  if (ppm > 1000) 
  {
    digitalWrite(BUZZER_PIN, HIGH);
    digitalWrite(FAN_PIN, LOW);
    digitalWrite(LED_SAFE, LOW);
    digitalWrite(LED_DANGER, HIGH);
    lcd.print("DANGER GAS      ");
  }
  else if (ppm > 500) 
  {
    digitalWrite(BUZZER_PIN, LOW);
    digitalWrite(FAN_PIN, LOW);
    digitalWrite(LED_SAFE, LOW);
    digitalWrite(LED_DANGER, HIGH);
    lcd.print("WARNING         ");
  }
  else 
  {
    digitalWrite(BUZZER_PIN, LOW);
    digitalWrite(FAN_PIN, HIGH);
    digitalWrite(LED_SAFE, HIGH);
    digitalWrite(LED_DANGER, LOW);
    lcd.print("SAFE            ");
  }

  lcd.setCursor(0, 3);
  lcd.print("Ratio:");
  lcd.print(filtered_ratio, 2);
  lcd.print("   ");

  // LORA TX
 LoRa.beginPacket();
 static int id=0;
 LoRa.print("ID:");
 LoRa.print(id++);
 LoRa.print(",");

 LoRa.print("T:");
 LoRa.print(temperature, 1);

 LoRa.print(",PPM:");
 LoRa.print((int)ppm);
 LoRa.print("SAFE:");
 if (ppm > 1000) LoRa.print("DANGER");
 else if (ppm > 500) LoRa.print("WARNING");
 else LoRa.print("SAFE");
 LoRa.println();   // important → packet end marker
 LoRa.endPacket(true);   // non-blocking TX
 delay(1000);
}
