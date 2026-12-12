
// EEE331 Digital Signal Processing
// DFT-Based Musical Note Detection System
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

Adafruit_ILI9341 tft(TFT_CS, TFT_DC, TFT_RST);

// Sampling configuration
const int SAMPLE_COUNT = 128;
int samples[SAMPLE_COUNT];
int previousY[SAMPLE_COUNT];

int minimumValue = 0;
int maximumValue = 0;
int peakToPeak = 0;

// Screen configuration
int currentMode = 0;
bool graphDrawn = false;

unsigned long lastUpdateTime = 0;
const unsigned long UPDATE_INTERVAL = 500;

// Button configuration
bool lastRawState;
bool stableButtonState;

unsigned long lastDebounceTime = 0;
const unsigned long DEBOUNCE_TIME = 30;

unsigned long buttonCount = 0;
unsigned long handledPresses = 0;

// Check the push button
void checkButton() {
  bool reading = digitalRead(BUTTON_PIN);

  if (reading != lastRawState) {
    lastDebounceTime = millis();
    lastRawState = reading;
  }

  if (millis() - lastDebounceTime >= DEBOUNCE_TIME) {
    if (reading != stableButtonState) {
      stableButtonState = reading;

      if (stableButtonState == LOW) {
        buttonCount++;
      }
    }
  }
}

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

    checkButton();
    delayMicroseconds(250);
  }

  peakToPeak = maximumValue - minimumValue;
}

// Clear the screen in small sections
void clearScreen() {
  for (int y = 0; y < 240; y += 8) {
    tft.fillRect(0, y, 320, 8, ILI9341_BLACK);
    checkButton();
  }
}

// Draw a common screen header
void drawHeader(const char* title) {
  for (int y = 0; y < 32; y += 8) {
    tft.fillRect(0, y, 320, 8, ILI9341_BLUE);
    checkButton();
  }

  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE, ILI9341_BLUE);
  tft.setCursor(10, 8);
  tft.print(title);
}

// Draw the screen footer
void drawFooter() {
  tft.setTextSize(1);
  tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);

  tft.setCursor(10, 215);
  tft.print("Press button to change mode");

  tft.setCursor(10, 228);
  tft.print("Button count: ");
  tft.print(handledPresses);
}

// Print a numerical value
void printValue(int x, int y, int value) {
  char buffer[12];

  snprintf(buffer, sizeof(buffer), "%5d", value);

  tft.setTextSize(2);
  tft.setTextColor(ILI9341_GREEN, ILI9341_BLACK);
  tft.setCursor(x, y);
  tft.print(buffer);
}

// Draw the active screen
void drawScreen() {
  clearScreen();
  graphDrawn = false;

  // Mode 1: Display validation
  if (currentMode == 0) {
    drawHeader("1. Display Test");

    tft.setTextColor(ILI9341_WHITE);
    tft.setTextSize(2);
    tft.setCursor(45, 48);
    tft.print("EEE331 DSP PROJECT");

    tft.fillRect(15, 85, 90, 65, ILI9341_RED);
    checkButton();

    tft.fillRect(115, 85, 90, 65, ILI9341_GREEN);
    checkButton();

    tft.fillRect(215, 85, 90, 65, ILI9341_BLUE);
    checkButton();

    tft.setCursor(55, 175);
    tft.setTextColor(ILI9341_GREEN);
    tft.print("Display Test");
  }

  // Mode 2: Microphone validation
  else if (currentMode == 1) {
    drawHeader("2. Microphone Test");

    tft.setTextSize(2);
    tft.setTextColor(ILI9341_WHITE);

    tft.setCursor(15, 55);
    tft.print("ADC:");

    tft.setCursor(15, 90);
    tft.print("Minimum:");

    tft.setCursor(15, 125);
    tft.print("Maximum:");

    tft.setCursor(15, 160);
    tft.print("Peak-to-Peak:");
  }

  // Mode 3: Raw signal visualization
  else if (currentMode == 2) {
    drawHeader("3. Raw Signal");

    tft.drawFastVLine(20, 45, 140, ILI9341_WHITE);
    tft.drawFastHLine(20, 185, 285, ILI9341_WHITE);

    tft.setTextSize(1);
    tft.setTextColor(ILI9341_WHITE);

    tft.setCursor(125, 190);
    tft.print("Sample Index");

    tft.setCursor(15, 202);
    tft.print("P-P:");
  }

  drawFooter();
}

// Update microphone measurements
void updateMicrophone() {
  readMicrophone();

  printValue(205, 55, samples[SAMPLE_COUNT - 1]);
  checkButton();

  printValue(205, 90, minimumValue);
  checkButton();

  printValue(205, 125, maximumValue);
  checkButton();

  printValue(205, 160, peakToPeak);
  checkButton();

  Serial.print("Minimum: ");
  Serial.print(minimumValue);

  Serial.print(" | Maximum: ");
  Serial.print(maximumValue);

  Serial.print(" | Peak-to-Peak: ");
  Serial.println(peakToPeak);
}

// Update the raw signal graph
void updateGraph() {
  readMicrophone();

  // Set the vertical scale
  int lowerLimit = minimumValue - 50;
  int upperLimit = maximumValue + 50;

  // Erase only the previous waveform
  if (graphDrawn) {
    for (int i = 1; i < SAMPLE_COUNT; i++) {
      int x1 = map(i - 1, 0, SAMPLE_COUNT - 1, 22, 304);
      int x2 = map(i, 0, SAMPLE_COUNT - 1, 22, 304);

      tft.drawLine(x1, previousY[i - 1],
                   x2, previousY[i], ILI9341_BLACK);

      checkButton();
    }
  }

  // Calculate the new waveform coordinates
  for (int i = 0; i < SAMPLE_COUNT; i++) {
    previousY[i] = map(samples[i],
                       lowerLimit,
                       upperLimit,
                       180,
                       48);
  }

  // Draw the new waveform
  for (int i = 1; i < SAMPLE_COUNT; i++) {
    int x1 = map(i - 1, 0, SAMPLE_COUNT - 1, 22, 304);
    int x2 = map(i, 0, SAMPLE_COUNT - 1, 22, 304);

    tft.drawLine(x1, previousY[i - 1],
                 x2, previousY[i], ILI9341_GREEN);

    checkButton();
  }

  graphDrawn = true;

  char buffer[12];
  snprintf(buffer, sizeof(buffer), "%5d", peakToPeak);

  tft.setTextSize(1);
  tft.setTextColor(ILI9341_GREEN, ILI9341_BLACK);
  tft.setCursor(45, 202);
  tft.print(buffer);
}

void setup() {
  Serial.begin(115200);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(MICROPHONE_PIN, INPUT);

  analogReadResolution(12);

  // Initialize the actual button state
  lastRawState = digitalRead(BUTTON_PIN);
  stableButtonState = lastRawState;
  lastDebounceTime = millis();

  // Initialize the TFT display
  tft.begin(2000000);
  tft.setRotation(1);
  tft.setTextWrap(false);

  Serial.println("Full Hardware Validation Test");
  Serial.println("System initialized");

  drawScreen();
}

void loop() {
  checkButton();

  // Process one detected button press
  if (handledPresses != buttonCount) {
    handledPresses++;

    currentMode = (currentMode + 1) % 3;

    Serial.print("Button count: ");
    Serial.println(handledPresses);

    Serial.print("Active mode: ");
    Serial.println(currentMode + 1);

    drawScreen();
    lastUpdateTime = millis();
  }

  // Update the active measurement screen
  if (millis() - lastUpdateTime >= UPDATE_INTERVAL) {
    if (currentMode == 1) {
      updateMicrophone();
    }

    else if (currentMode == 2) {
      updateGraph();
    }

    lastUpdateTime = millis();
  }
}
