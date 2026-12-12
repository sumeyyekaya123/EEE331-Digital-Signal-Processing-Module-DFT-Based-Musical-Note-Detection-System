void setup() {
  // Configure the built-in LED as an output.
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop() {
  // Turn the LED on.
  digitalWrite(LED_BUILTIN, HIGH);
  delay(2000);

  // Turn the LED off.
  digitalWrite(LED_BUILTIN, LOW);
  delay(2000);
}