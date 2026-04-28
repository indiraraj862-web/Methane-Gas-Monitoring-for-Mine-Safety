#include <SPI.h>
#include <LoRa.h>
// -------- LoRa Pins --------
#define LORA_NSS 5
#define LORA_RST 14
#define LORA_DIO0 26

void setup() 
{
  Serial.begin(115200);
  delay(1000);
  SPI.begin(18, 19, 23, 5); // SCK, MISO, MOSI, SS
  LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(433E6)) 
  {
    Serial.println("LoRa RX init failed!");
    while (1);
  }
  Serial.println("LoRa Receiver Ready ");
}
String lastData ="";
void loop() 
{
  int packetSize = LoRa.parsePacket();
  if (packetSize) 
  {
    Serial.print("Received: ");
    while (LoRa.available()) 
    {
      char c=(char)LoRa.read();
      Serial.print(c);
    }
    Serial.print(" | RSSI: ");
    Serial.println(LoRa.packetRssi());
    
  }
}
