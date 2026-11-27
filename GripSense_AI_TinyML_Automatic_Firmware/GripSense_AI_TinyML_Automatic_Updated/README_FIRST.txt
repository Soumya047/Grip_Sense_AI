GRIP SENSE AI - TINYML AUTOMATIC FIRMWARE

Files:
- GripSense_AI_TinyML_Automatic_Updated.ino
- gripsense_model_int8_model.h

Before compiling:
1. Open the .ino in Arduino IDE.
2. In the Wi-Fi section, enter your hotspot SSID and NEW password. The previously shared password is intentionally not included.
3. Ensure TFLiteMicro_ArduinoESP32S3, Adafruit GFX, Adafruit SSD1306 and FastLED are installed.
4. Select the correct ESP32-S3 board and enable PSRAM.
5. Compile first, then upload.

The firmware runs inference periodically (about every 2.5 seconds) on the camera frame. The model only has BAD and GOOD classes, so it cannot reliably identify an empty/no-tyre scene. This is an experimental visual classifier, not a tread-depth gauge or tyre-safety certification.
