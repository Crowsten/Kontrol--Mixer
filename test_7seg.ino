#define PIN_ENA 25
#define PIN_IN1 26
#define PIN_IN2 27

void setup() {
  Serial.begin(115200);
  pinMode(12, OUTPUT); pinMode(26, OUTPUT); pinMode(27, OUTPUT);
  digitalWrite(25, HIGH);
  digitalWrite(26, HIGH);
  digitalWrite(27, HIGH);
  Serial.println("GPIO25, 26, 27 = HIGH terus");
}
void loop() {}