# Grip Sense AI
### AI-Based Automatic Tyre Inspection System

## 1. Project Overview
Grip Sense AI is a camera-based tyre inspection system that uses an ESP32-S3 microcontroller and TinyML to classify tyre images into two categories: GOOD and BAD.

The system captures tyre images, processes them using a trained machine learning model, and displays the classification result and confidence on the OLED display and web dashboard.

## 2. Key Features
- Camera-based tyre image capture.
- TinyML-based GOOD/BAD classification.
- ESP32-S3 embedded processing.
- Automatic periodic image classification.
- OLED display for inspection results.
- Web dashboard for monitoring results.
- LED ring illumination with automatic and manual control.

## 3. Hardware Components
- ESP32-S3 N16R8 development board
- OV3660 camera module
- 0.96-inch SSD1306 OLED display
- WS2812B LED ring
- BH1750 ambient light sensor
- LM2596 buck converter
- Two 18650 Li-ion batteries

## 4. Software and Technologies
- Arduino IDE
- Embedded C/C++
- TensorFlow and Keras
- TensorFlow Lite for Microcontrollers
- Google Colab
- HTML, CSS and JavaScript

## 5. AI Model
The TinyML model is trained using tyre images belonging to two classes:

- GOOD: Images representing good-condition tyres.
- BAD: Images representing defective tyres.

The trained model is converted into an INT8 TensorFlow Lite model for deployment on the ESP32-S3.

**Note:** BAD represents the dataset's defective class and does not independently establish actual tread depth or roadworthiness.

## 6. Working Principle
1. Power is supplied to the ESP32-S3 system.
2. The camera initializes and the system connects to Wi-Fi.
3. A tyre is positioned in front of the camera.
4. The camera captures images for AI classification.
5. The TinyML model predicts GOOD or BAD.
6. The result and confidence are displayed on the OLED and web dashboard.

## 7. Repository Structure
- Firmware: ESP32-S3 firmware and model header.
- AI Training: Google Colab training notebook.
- README: Project overview and setup instructions.

## 8. Project Objective
To develop a compact, low-cost embedded AI system for camera-based tyre-condition classification using TinyML.

## 9. Future Scope
- Improve model accuracy and dataset quality.
- Develop a dedicated mobile application.
- Improve automatic tyre detection and image capture.
- Expand testing under different lighting and tyre conditions.

---
**Project: Grip Sense AI**  
**Platform: ESP32-S3 + TinyML**
