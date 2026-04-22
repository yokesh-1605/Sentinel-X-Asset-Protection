#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Adafruit_ADXL345_U.h>
#include <Adafruit_SSD1306.h>

// ---------- OLED ----------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ---------- PINS ----------
#define TEMP_PIN 4
#define CURRENT_PIN 34
#define BUZZER 25

#define LED_R 27
#define LED_G 12
#define LED_B 13

#define LORA_SS 5
#define LORA_RST 14
#define LORA_DIO0 26

// ---------- OBJECTS ----------
OneWire oneWire(TEMP_PIN);
DallasTemperature tempSensor(&oneWire);
Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified(123);

// ---------- THRESHOLDS ----------
float I_HIGH = 2.5;
float T_HIGH = 50;
float T_RATE_HIGH = 1.5;
float V_SPIKE = 1.5;
float V_CONT = 0.8;
int RSSI_LOW = -100;
float LOSS_HIGH = 30;

// ---------- COMM STATS ----------
int sentPackets = 0;
int ackPackets = 0;
int lastRSSI = 0;
float packetLoss = 0;

float ax_base = 0;
float ay_base = 0;
float az_base = 0;
// ---------- STATE ----------
float I_prev = 0, T_prev = 0;
unsigned long lastTime;
String FAULT = "SYSTEM HEALTHY";
String detailedFault = "NONE";

float sx = 0, sy = 0, sz = 0;

void setRGB(bool r, bool g, bool b) {
  digitalWrite(LED_R, r ? HIGH : LOW);
  digitalWrite(LED_G, g ? HIGH : LOW);
  digitalWrite(LED_B, b ? HIGH : LOW);
}

void setup() {
  Serial.begin(9600);

  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  pinMode(BUZZER, OUTPUT);

  // 1. I2C FIRST — before any I2C device
  Wire.begin(21, 22);

  //  2. OLED init
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED failed");
    while (1);
  }
  display.clearDisplay();
  display.display();

  //  3. Accelerometer init
  if (!accel.begin()) {
    Serial.println("ADXL345 not found!");
    while (1);
  }
  // After accel.begin() in setup():

  for (int i = 0; i < 50; i++) {
    sensors_event_t e;
    accel.getEvent(&e);
    sx += e.acceleration.x;
    sy += e.acceleration.y;
    sz += e.acceleration.z;
    delay(10);
  }
  ax_base = sx / 50.0;
  ay_base = sy / 50.0;
  az_base = sz / 50.0;

  //  4. Temperature sensor
  tempSensor.begin();

  //  5. SPI FIRST — before LoRa
  SPI.begin(18, 19, 23, 5);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(433E6)) {
    Serial.println("LoRa failed");
    while (1);
  }

  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();
  LoRa.setSyncWord(0x12);

  lastTime = millis();
}

void loop() {

  // ---------- TIME ----------
  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  if (dt < 0.001) dt = 0.001;
  lastTime = now;

  // ---------- READ SENSORS ----------
  tempSensor.requestTemperatures();
  float T = tempSensor.getTempCByIndex(0);

  int raw = analogRead(CURRENT_PIN);
  float voltage = raw * (3.3 / 4095.0);
  float I = (voltage - 1.65) / 0.185;
  if (abs(I) < 0.2) I = 0.0;

  sensors_event_t event;
  accel.getEvent(&event);
  float dx = event.acceleration.x - ax_base;  
  float dy = event.acceleration.y - ay_base;
  float dz = event.acceleration.z - az_base;
  float V = sqrt(dx*dx + dy*dy + dz*dz); 

  float T_rate = (T - T_prev) / dt;
  float I_rate = (I - I_prev) / dt;
  

  // ---------- SEND PACKET ----------
  sentPackets++;
  LoRa.beginPacket();
  LoRa.print("DATA");
  LoRa.endPacket();

  // ---------- WAIT FOR ACK ----------
  unsigned long start = millis();
  while (millis() - start < 1000) {
    int size = LoRa.parsePacket();
    if (size) {
      String msg = "";
      while (LoRa.available()) msg += (char)LoRa.read();
      if (msg == "ACK") {
        ackPackets++;
        lastRSSI = LoRa.packetRssi();
        break;
      }
    }
  }

  if (sentPackets > 0)
    packetLoss = ((float)(sentPackets - ackPackets) / sentPackets) * 100.0;

  // ================== RESET FLAGS ==================
  bool electricalFault = false;
  bool thermalFault = false;
  bool mechanicalFault = false;
  bool physicalAttack = false;
  bool jammingAttack = false;
  bool interferenceAttack = false;
  bool commDisturbance = false;

  detailedFault = "NONE";

  // ================== ELECTRICAL / THERMAL (DETAILED) ==================

  // Overload / Winding Stress
  if (I > I_HIGH && V < V_CONT && T_rate < T_RATE_HIGH) {
    electricalFault = true;
    detailedFault = "OVERLOAD / WINDING STRESS";
  }

  // Insulation Degradation
  if (I > I_HIGH && T_rate > T_RATE_HIGH) {
    electricalFault = true;
    thermalFault = true;
    detailedFault = "INSULATION DEGRADATION";
  }

  // Cooling Failure
  if (I <= I_HIGH && T > T_HIGH) {
    thermalFault = true;
    detailedFault = "COOLING FAILURE";
  }

  // Thermal Path Failure
  if (T_rate > T_RATE_HIGH && I_rate < 0.5) {
    thermalFault = true;
    detailedFault = "THERMAL PATH FAILURE";
  }

  // Insulation Aging
  if (I < I_prev && T > T_HIGH) {
    electricalFault = true;
    detailedFault = "INSULATION AGING";
  }

  // ================== MECHANICAL / PHYSICAL ==================
  if (V > V_SPIKE && abs(I - I_prev) < 0.2)
    physicalAttack = true;

  if (V > V_CONT && I > I_HIGH)
    mechanicalFault = true;

  // ================== COMMUNICATION ==================
  if (lastRSSI < RSSI_LOW && packetLoss > LOSS_HIGH)
    jammingAttack = true;

  if (lastRSSI >= RSSI_LOW && packetLoss > LOSS_HIGH)
    interferenceAttack = true;

  if (lastRSSI < RSSI_LOW && packetLoss < 10 &&
      !physicalAttack && !electricalFault && !thermalFault)
    commDisturbance = true;

  // ================== COORDINATED PATTERNS ==================
  bool pattern1 = physicalAttack && jammingAttack;
  bool pattern2 = physicalAttack && electricalFault;
  bool pattern3 = jammingAttack && thermalFault;
  bool pattern4 = interferenceAttack && mechanicalFault;
  bool pattern5 = commDisturbance;

  // ================== FINAL DECISION ==================
  if (pattern1)
    FAULT = "CRITICAL: SABOTAGE + JAMMING";

  else if (pattern2)
    FAULT = "COORDINATED: SABOTAGE + ELECTRICAL";

  else if (pattern3)
    FAULT = "CRITICAL: THERMAL + COMM LOSS";

  else if (pattern4)
    FAULT = "MULTI-DOMAIN: MECH + CYBER";

  else if (pattern5)
    FAULT = "COMMUNICATION DISTURBANCE";

  else if (physicalAttack)
    FAULT = "PHYSICAL SABOTAGE";

  else if (jammingAttack)
    FAULT = "COMMUNICATION JAMMING";

  else if (interferenceAttack)
    FAULT = "CYBER INTERFERENCE";

  else if (electricalFault || thermalFault)
    FAULT = detailedFault;

  else if (mechanicalFault)
    FAULT = "MECHANICAL FAULT";

  else
    FAULT = "SYSTEM HEALTHY";

  // ================== OUTPUT ==================
  digitalWrite(LED_G, FAULT == "SYSTEM HEALTHY");
  digitalWrite(LED_B, electricalFault || thermalFault || mechanicalFault);
  digitalWrite(LED_R, physicalAttack || jammingAttack || interferenceAttack);
  digitalWrite(BUZZER, physicalAttack || pattern1);
  T_prev = T;
  I_prev = I;

  // ================== OLED ==================
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);
  display.setCursor(0, 0);
  display.println("Sentinel-X");
  display.println("----------------");
  display.println(FAULT);
  display.print("I: "); display.print(I); display.println(" A");
  display.print("T: "); display.print(T); display.println(" C");
  display.print("Loss: "); display.print(packetLoss); display.println(" %");
  display.display();

  Serial.println(FAULT);
  delay(2000);
}