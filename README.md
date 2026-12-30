# Obstacle Detection System

Smart FOV V8.1 is an Arduino Uno robot car that uses an HC-SR04 ultrasonic sensor mounted on a servo to compare distances and steer around obstacles.

## Project files

- [Arduino sketch](final/final.ino)
- [Project demonstration](demo.mp4)

## How it works

The car checks the front, right and left at startup. While moving, it measures the distance ahead. At 25 cm or less, it stops and checks for a route around the obstacle. If the primary scan finds no opening, the servo scans wider. Corner recovery allows up to three timed reverse attempts.

## Hardware and connections

| Component | Connection |
| --- | --- |
| Ultrasonic sensor | TRIG to A0, ECHO to A1, VCC to 5V, GND to GND |
| Servo | Signal to D10 |
| L293D V1 motor shield | M1 and M2 on the left, M3 and M4 on the right |

## Run the sketch

1. Install the AFMotor-compatible V1 motor shield library and Servo in Arduino IDE.
2. Open `final/final.ino`, select Arduino Uno and the connected port, then upload.
3. Start with the wheels raised. Open Serial Monitor at 9600 baud to inspect the distance readings.

The car starts automatically. Test under supervision with space behind it. Reverse is timed and there is no rear sensor. With OPEN_SPACE_MODE enabled, two missed readings are treated as 400 cm of clear space. Check the sensor before driving.

## Team

| Name | Roll Number |
| --- | --- |
| Zohaib Abbas | 2024-CS-050 |
| Zain Tariq | 2024-CS-036 |
| Huma Sarfraz | 2024-CS-080 |

**Supervisor** Rana Marwat
