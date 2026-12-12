
// EEE331 Digital Signal Processing
// Push Button and TFT Display Test

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>

const int TFT_CS = 8;
const int TFT_RST = 9;
const int TFT_DC = 10;
const int BUTTON_PIN = 7;

Adafruit_ILI9341 tft(TFT_CS, TFT_DC, TFT_RST);

int previousState = -1;

void setup() {
  Serial.begin(115200);

  pinMode(BUTTON_PIN, INPUT_PULLUP);

  tft.begin(2000000);
  tft.setRotation(1);
  tft.fillScreen(ILI9341_BLACK);

  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);
  tft.setCursor(35, 25);
  tft.print("PUSH BUTTON TEST");
}

void loop() {
  int buttonState = digitalRead(BUTTON_PIN);

  // Update the display only when the button state changes.
  if (buttonState != previousState) {

    tft.fillRect(20, 80, 280, 100, ILI9341_BLACK);
    tft.setTextSize(3);
    tft.setCursor(80, 115);

    if (buttonState == LOW) {
      tft.setTextColor(ILI9341_GREEN);
      tft.print("PRESSED");
      Serial.println("PRESSED");
    } else {
      tft.setTextColor(ILI9341_RED);
      tft.print("RELEASED");
      Serial.println("RELEASED");
    }

    previousState = buttonState;
  }

  delay(30);
}
