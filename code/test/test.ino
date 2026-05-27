#define BUZZER_PIN 2
#define LED_PIN 8   // ESP32-C3 onboard blue LEDz

bool buzzerOn = false;

void setup() {
  Serial.begin(115200);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH); // HIGH - OFF

  // Setup LEDC for buzzer - ESP32 3.x API
  ledcAttach(BUZZER_PIN, 1000, 8);  // 2kHz tone, 8-bit resolution

  Serial.println("Setup!");
}

void loop() {

  if (buzzerOn)
  {
    Serial.println("Off!");
    digitalWrite(LED_PIN, HIGH);
    digitalWrite(BUZZER_PIN, HIGH); // HIGH - OFF
    ledcWrite(BUZZER_PIN, 0);  // Buzzer off
  }
  else
  {
    Serial.println("On!");
    digitalWrite(LED_PIN, LOW);
    ledcWrite(BUZZER_PIN, 128);  // Buzzer on (50% duty cycle)
  }
  buzzerOn = !buzzerOn;
  delay(1000);
}