
// EEE331 Digital Signal Processing
// ADC Sampling Timing Test

const int MICROPHONE_PIN = A0;

const unsigned long SAMPLING_FREQUENCY = 8000;
const unsigned long SAMPLING_PERIOD = 125;
const int SAMPLE_COUNT = 1024;

int samples[SAMPLE_COUNT];

void setup() {
  Serial.begin(115200);

  analogReadResolution(12);
  pinMode(MICROPHONE_PIN, INPUT);
}

void loop() {
  unsigned long firstTime = 0;
  unsigned long previousTime = 0;
  unsigned long currentTime = 0;

  unsigned long minimumInterval = 0xFFFFFFFFUL;
  unsigned long maximumInterval = 0;

  unsigned long nextSampleTime = micros();
  int missedDeadlines = 0;

  // Collect samples at regular time intervals.
  for (int i = 0; i < SAMPLE_COUNT; i++) {

    while ((long)(micros() - nextSampleTime) < 0) {
      // Wait for the next sampling instant.
    }

    currentTime = micros();

    if (i == 0) {
      firstTime = currentTime;
    } else {
      unsigned long interval = currentTime - previousTime;

      if (interval < minimumInterval) {
        minimumInterval = interval;
      }

      if (interval > maximumInterval) {
        maximumInterval = interval;
      }
    }

    samples[i] = analogRead(MICROPHONE_PIN);

    previousTime = currentTime;
    nextSampleTime += SAMPLING_PERIOD;

    if ((long)(micros() - nextSampleTime) > 0) {
      missedDeadlines++;
    }
  }

  // Calculate the measured sampling frequency.
  unsigned long duration = previousTime - firstTime;

  float averageInterval =
      (float)duration / (SAMPLE_COUNT - 1);

  float measuredFrequency =
      1000000.0 / averageInterval;

  // Print the timing results after sampling.
  Serial.println("------------------------------");
  Serial.println("ADC Sampling Timing Test");

  Serial.print("Target Frequency: ");
  Serial.print(SAMPLING_FREQUENCY);
  Serial.println(" Hz");

  Serial.print("Measured Frequency: ");
  Serial.print(measuredFrequency, 2);
  Serial.println(" Hz");

  Serial.print("Average Interval: ");
  Serial.print(averageInterval, 2);
  Serial.println(" us");

  Serial.print("Minimum Interval: ");
  Serial.print(minimumInterval);
  Serial.println(" us");

  Serial.print("Maximum Interval: ");
  Serial.print(maximumInterval);
  Serial.println(" us");

  Serial.print("Missed Deadlines: ");
  Serial.println(missedDeadlines);

  delay(2000);
}
