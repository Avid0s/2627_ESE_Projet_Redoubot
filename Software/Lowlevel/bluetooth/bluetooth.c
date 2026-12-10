#include <SoftwareSerial.h>
#define RX 56
#define TX 57
SoftwareSerial HM10(RX,TX);

int bt_setup() {
    HM10.begin(115200);
    //Serial.begin(115200);


    //attente de connection bluetooth
    while (!HM10) {
        Serial.print("Attente de connexion Bluetooth...");
        delay(500);
    }

    Serial.println("Connection Bluetooth établie (serial_message)");
    HM10.println("Connection Bluetooth établie (bt_message)");

    return 0;
}

void bt_loop() {
  if (HM10.available()) {
     delay(100);
    Serial.write(HM10.read());
  }
  while (Serial.available()) {
    HM10.write(Serial.read());
  }
}