
// EEE331 Digital Signal Processing
// Full Hardware Validation Test

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>

// Pin configuration
const int TFT_CS = 8;
const int TFT_RST = 9;
const int TFT_DC = 10;
const int BUTTON_PIN = 7;
const int MICROPHONE_PIN = A0;

// Display object
Adafruit_ILI9341 tft(TFT_CS, TFT_DC, TFT_RST);

// Test variables
const int SAMPLE_COUNT = 128;
int samples[SAMPLE_COUNT];

int currentMode = 0;
int buttonCount = 0;

int minimumValue;
int maximumValue;
int peakToPeak;

bool lastButtonState = HIGH;
bool stableButtonState = HIGH;

unsigned long lastDebounceTime = 0;
unsigned long lastUpdateTime = 0;

// Collect microphone samples
void readMicrophone() {
  minimumValue = 4095;
  maximumValue = 0;

  for (int i = 0; i < SAMPLE_COUNT; i++) {
    samples[i] = analogRead(MICROPHONE_PIN);

    if (samples[i] < minimumValue) {
      minimumValue = samples[i];
    }

    if (samples[i] > maximumValue) {
      maximumValue = samples[i];
    }

    delayMicroseconds(250);
  }

  peakToPeak = maximumValue - minimumValue;
}

// Draw the screen header
void drawHeader(const char* title) {
  tft.fillScreen(ILI9341_BLACK);
  tft.fillRect(0, 0, 320, 35, ILI9341_BLUE);

  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);
  tft.setCursor(10, 10);
  tft.print(title);

  tft.setTextSize(1);
  tft.setCursor(10, 225);
  tft.print("Press button to change screen");
}

// Mode 1: Display test
void displayTest() {
  drawHeader("1. Display Test");

  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);
  tft.setCursor(15, 50);
  tft.println("EEE331 DSP PROJECT");

  tft.fillRect(15, 85, 90, 70, ILI9341_RED);
  tft.fillRect(115, 85, 90, 70, ILI9341_GREEN);
  tft.fillRect(215, 85, 90, 70, ILI9341_BLUE);

  tft.setCursor(15, 175);
  tft.print("Button count: ");
  tft.print(buttonCount);
}

// Mode 2: Microphone values
void microphoneTest() {
  readMicrophone();

  tft.fillRect(10, 45, 300, 170, ILI9341_BLACK);
  tft.setTextSize(2);

  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(15, 55);
  tft.print("ADC: ");
  tft.println(samples[SAMPLE_COUNT - 1]);

  tft.setCursor(15, 90);
  tft.print("Min: ");
  tft.println(minimumValue);

  tft.setCursor(15, 125);
  tft.print("Max: ");
  tft.println(maximumValue);

  tft.setTextColor(ILI9341_GREEN);
  tft.setCursor(15, 160);
  tft.print("Peak-to-Peak: ");
  tft.println(peakToPeak);

  Serial.print("Peak-to-Peak: ");
  Serial.println(peakToPeak);
}

// Mode 3: Raw signal waveform
void rawSignalTest() {
  readMicrophone();

  tft.fillRect(10, 45, 300, 170, ILI9341_BLACK);

  // Draw the graph axes
  tft.drawFastVLine(20, 50, 140, ILI9341_WHITE);
  tft.drawFastHLine(20, 190, 285, ILI9341_WHITE);

  // Automatic vertical scaling
  int lowerLimit = minimumValue - 10;
  int upperLimit = maximumValue + 10;

  for (int i = 1; i < SAMPLE_COUNT; i++) {
    int x1 = map(i - 1, 0, SAMPLE_COUNT - 1, 21, 304);
    int x2 = map(i, 0, SAMPLE_COUNT - 1, 21, 304);

    int y1 = map(samples[i - 1],
                 lowerLimit, upperLimit, 189, 51);

    int y2 = map(samples[i],
                 lowerLimit, upperLimit, 189, 51);

    tft.drawLine(x1, y1, x2, y2, ILI9341_GREEN);
  }

  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(1);
  tft.setCursor(130, 200);
  tft.print("Sample Index");
}

// Change the active screen
void changeMode() {
  currentMode = (currentMode + 1) % 3;
  buttonCount++;

  Serial.print("Button count: ");
  Serial.println(buttonCount);

  Serial.print("Active mode: ");
  Serial.println(currentMode + 1);

  switch (currentMode) {
    case 0:
      displayTest();
      break;

    case 1:
      drawHeader("2. Microphone Test");
      microphoneTest();
      break;

    case 2:
      drawHeader("3. Raw Signal");
      rawSignalTest();
      break;
  }
}

// Read the push button with debounce
void checkButton() {
  bool reading = digitalRead(BUTTON_PIN);

  if (reading != lastButtonState) {
    lastDebounceTime = millis();
  }

  if (millis() - lastDebounceTime > 40) {
    if (reading != stableButtonState) {
      stableButtonState = reading;

      if (stableButtonState == LOW) {
        changeMode();
      }
    }
  }

  lastButtonState = reading;
}

void setup() {
  Serial.begin(115200);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(MICROPHONE_PIN, INPUT);

  analogReadResolution(12);

  // Initialize the TFT at a conservative SPI speed
  tft.begin(2000000);
  tft.setRotation(1);

  Serial.println("Full Hardware Test Started");

  displayTest();
}

void loop() {
  checkButton();

  if (millis() - lastUpdateTime >= 500) {
    lastUpdateTime = millis();

    if (currentMode == 1) {
      microphoneTest();
    }

    if (currentMode == 2) {
      rawSignalTest();
    }
  }
}
