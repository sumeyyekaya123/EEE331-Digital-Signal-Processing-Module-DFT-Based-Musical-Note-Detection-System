
// EEE331 Digital Signal Processing
// Full Hardware Validation Test V2

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>

// Pin configuration
const int TFT_CS = 8;
const int TFT_RST = 9;
const int TFT_DC = 10;
const int BUTTON_PIN = 7;
const int MICROPHONE_PIN = A0;

Adafruit_ILI9341 tft(TFT_CS, TFT_DC, TFT_RST);

// Sampling variables
const int SAMPLE_COUNT = 128;
int samples[SAMPLE_COUNT];
int previousY[SAMPLE_COUNT];

int minimumValue;
int maximumValue;
int peakToPeak;

// Screen and button variables
int currentMode = 0;
int buttonCount = 0;

bool lastButtonState = HIGH;
bool stableButtonState = HIGH;
bool graphDrawn = false;

unsigned long lastDebounceTime = 0;
unsigned long lastUpdateTime = 0;

// Read microphone samples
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

// Update a numerical value without clearing the screen
void printValue(int x, int y, int value) {
  char buffer[8];

  snprintf(buffer, sizeof(buffer), "%4d", value);

  tft.setTextSize(2);
  tft.setTextColor(ILI9341_GREEN, ILI9341_BLACK);
  tft.setCursor(x, y);
  tft.print(buffer);
}

// Draw the screen layout
void drawScreen() {
  tft.fillScreen(ILI9341_BLACK);
  tft.fillRect(0, 0, 320, 35, ILI9341_BLUE);

  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);
  tft.setCursor(10, 10);

  graphDrawn = false;

  if (currentMode == 0) {
    tft.print("1. Display Test");

    tft.setCursor(15, 50);
    tft.print("EEE331 DSP PROJECT");

    tft.fillRect(15, 85, 90, 70, ILI9341_RED);
    tft.fillRect(115, 85, 90, 70, ILI9341_GREEN);
    tft.fillRect(215, 85, 90, 70, ILI9341_BLUE);

    tft.setCursor(15, 175);
    tft.print("Button count: ");
    tft.print(buttonCount);
  }

  else if (currentMode == 1) {
    tft.print("2. Microphone Test");

    tft.setCursor(15, 55);
    tft.print("ADC:");

    tft.setCursor(15, 90);
    tft.print("Min:");

    tft.setCursor(15, 125);
    tft.print("Max:");

    tft.setCursor(15, 160);
    tft.print("Peak-to-Peak:");
  }

  else if (currentMode == 2) {
    tft.print("3. Raw Signal");

    tft.drawFastVLine(20, 50, 140, ILI9341_WHITE);
    tft.drawFastHLine(20, 190, 285, ILI9341_WHITE);

    tft.setTextSize(1);
    tft.setCursor(130, 200);
    tft.print("Sample Index");
  }

  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(1);
  tft.setCursor(10, 225);
  tft.print("Press button to change screen");
}

// Update microphone values
void updateMicrophone() {
  readMicrophone();

  printValue(200, 55, samples[SAMPLE_COUNT - 1]);
  printValue(200, 90, minimumValue);
  printValue(200, 125, maximumValue);
  printValue(200, 160, peakToPeak);

  Serial.print("Peak-to-Peak: ");
  Serial.println(peakToPeak);
}

// Update the waveform
void updateGraph() {
  readMicrophone();

  int lowerLimit = minimumValue - 50;
  int upperLimit = maximumValue + 50;

  // Erase only the previous waveform
  if (graphDrawn) {
    for (int i = 1; i < SAMPLE_COUNT; i++) {
      int x1 = map(i - 1, 0, SAMPLE_COUNT - 1, 22, 304);
      int x2 = map(i, 0, SAMPLE_COUNT - 1, 22, 304);

      tft.drawLine(x1, previousY[i - 1],
                   x2, previousY[i], ILI9341_BLACK);
    }
  }

  // Calculate new graph coordinates
  for (int i = 0; i < SAMPLE_COUNT; i++) {
    previousY[i] = map(samples[i],
                       lowerLimit, upperLimit, 185, 55);
  }

  // Draw the new waveform
  for (int i = 1; i < SAMPLE_COUNT; i++) {
    int x1 = map(i - 1, 0, SAMPLE_COUNT - 1, 22, 304);
    int x2 = map(i, 0, SAMPLE_COUNT - 1, 22, 304);

    tft.drawLine(x1, previousY[i - 1],
                 x2, previousY[i], ILI9341_GREEN);
  }

  graphDrawn = true;
}

// Check the push button
void checkButton() {
  bool reading = digitalRead(BUTTON_PIN);

  if (reading != lastButtonState) {
    lastDebounceTime = millis();
  }

  lastButtonState = reading;

  if (millis() - lastDebounceTime >= 30) {
    if (reading != stableButtonState) {
      stableButtonState = reading;

      if (stableButtonState == LOW) {
        currentMode = (currentMode + 1) % 3;
        buttonCount++;

        Serial.print("Button count: ");
        Serial.println(buttonCount);

        Serial.print("Active mode: ");
        Serial.println(currentMode + 1);

        drawScreen();
        lastUpdateTime = millis();
      }
    }
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(MICROPHONE_PIN, INPUT);

  analogReadResolution(12);

  tft.begin(2000000);
  tft.setRotation(1);

  Serial.println("Full Hardware Test V2 Started");

  drawScreen();
}

void loop() {
  checkButton();

  if (millis() - lastUpdateTime >= 1000) {

    if (currentMode == 1) {
      updateMicrophone();
    }

    else if (currentMode == 2) {
      updateGraph();
    }

    lastUpdateTime = millis();
  }
}
