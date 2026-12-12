/*
  ============================================================
   RASPBERRY PI SIMULATOR (Proteus only)
   Course : COM0454 Embedded Systems
   Board  : Arduino Uno (second Arduino in the simulation)
  ============================================================
   Proteus has no Raspberry Pi or camera model, so this second
   Arduino sends the same serial messages as the real Pi:
     "A,<x>"  flame seen at horizontal position x (-1 .. +1)
     "Y"      no flame
   at 9600 baud, one line every 100 ms.

   Three switches choose where the "flame" is:
     SW1 on A1 -> flame on the LEFT   (A,-0.60)
     SW2 on A2 -> flame in the CENTRE (A,0.00)
     SW3 on A3 -> flame on the RIGHT  (A,0.60)
     no switch  -> no flame           (Y)
   Each switch: one end to the Arduino pin, other end to GND.

   Wiring: this Arduino's TX (D1) -> robot Arduino's RX (D0).
  ============================================================
*/

const int SW_LEFT   = A1;
const int SW_CENTER = A2;
const int SW_RIGHT  = A3;

const unsigned long SEND_INTERVAL = 100;  // ms between messages
unsigned long lastSend = 0;

// A closed switch pulls the pin to GND (internal pull-up is used)
bool isOn(int pin) {
  return digitalRead(pin) == LOW;
}

void setup() {
  pinMode(SW_LEFT,   INPUT_PULLUP);
  pinMode(SW_CENTER, INPUT_PULLUP);
  pinMode(SW_RIGHT,  INPUT_PULLUP);
  Serial.begin(9600);             // same speed as the robot sketch
}

void loop() {
  if (millis() - lastSend < SEND_INTERVAL) return;
  lastSend = millis();

  if (isOn(SW_CENTER)) {
    Serial.println("A,0.00");     // flame straight ahead
  } else if (isOn(SW_LEFT)) {
    Serial.println("A,-0.60");    // flame on the left
  } else if (isOn(SW_RIGHT)) {
    Serial.println("A,0.60");     // flame on the right
  } else {
    Serial.println("Y");          // no flame
  }
}
