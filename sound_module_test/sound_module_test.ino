const int microphonePin = A0;

void setup() {
  // Initialize serial communication.
  Serial.begin(115200);

  // Configure the ADC resolution.
  analogReadResolution(12);

  // Configure the microphone input.
  pinMode(microphonePin, INPUT);
}

void loop() {
  // Read the analog microphone signal.
  int microphoneValue = analogRead(microphonePin);

  // Send the ADC value to the computer.
  Serial.println(microphoneValue);

  delay(1);
}