void setup() {
  // Initialize serial communication.
  Serial.begin(9600);
}

void loop() {
  // Send a test message to the computer.
  Serial.println("Arduino UNO R4 Minima is working.");

  // Wait for one second.
  delay(1000);
}