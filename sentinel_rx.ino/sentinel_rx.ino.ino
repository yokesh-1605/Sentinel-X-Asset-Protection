#include <SPI.h>
#include <LoRa.h>

// -------- LORA PINS (ARDUINO UNO) --------
#define LORA_SS 10
#define LORA_RST 9
#define LORA_DIO0 2

void setup() {
  Serial.begin(9600);

  Serial.println("Control Room Ready");

  // Initialize SPI
  SPI.begin();

  // Set LoRa pins
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  // Start LoRa
  if (!LoRa.begin(433E6)) {
    Serial.println("LoRa init failed!");
    while (1);
  }

  // ---- MUST MATCH TRANSMITTER ----
  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();
  LoRa.setSyncWord(0x12);

  Serial.println("LoRa Receiver Started");
}

void loop() {

  int packetSize = LoRa.parsePacket();

  if (packetSize) {

    String message = "";

    while (LoRa.available()) {
      message += (char)LoRa.read();
    }

    int rssi = LoRa.packetRssi();

    Serial.print("Received: ");
    Serial.print(message);
    Serial.print(" | RSSI: ");
    Serial.println(rssi);

    // -------- SEND ACK BACK --------
    LoRa.beginPacket();
    LoRa.print("ACK");
    LoRa.endPacket();
  }
}