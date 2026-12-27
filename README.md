<div align="center">

# IoT Based Multi-Functional Robot Car

An ESP32 robot car that you can drive from any web browser, or let drive itself.

<img src="Hardware_Images/Front_View.jpg" width="420" alt="Front view of the robot car">

[Overview](#system-overview) · [Features](#features) · [Block Diagram](#block-diagram) · [Hardware](#hardware) · [Working](#working-principle) · [Videos](#project-videos) · [Setup](#getting-started)

</div>

---

## System Overview

This project is a four-wheel robot car controlled by an **ESP32**. The ESP32 creates its own Wi-Fi network and hosts a web dashboard, so a phone or computer can control the car without any app. An ultrasonic sensor on a servo lets the car detect obstacles, avoid them and follow objects.

## Features

<table width="100%">
<tr><th width="28%" align="center">Feature</th><th width="72%" align="center">Description</th></tr>
<tr><td><b>Manual Mode</b></td><td>Drive forward, backward, left and right from on-screen buttons or the keyboard. A slider sets the speed.</td></tr>
<tr><td><b>Obstacle Avoiding Mode</b></td><td>The sensor sweeps left and right while moving. If the path is blocked, the car backs up and turns to the more open side.</td></tr>
<tr><td><b>Object Follower Mode</b></td><td>The car moves forward or backward to keep a set distance from an object in front of it.</td></tr>
<tr><td><b>Return to Start</b></td><td>Records the manual drive and replays it backward. It is approximate because the wheels have no encoders.</td></tr>
<tr><td><b>Safety Stop</b></td><td>In manual mode, the car stops for a close front obstacle or a lost connection.</td></tr>
<tr><td><b>Live Dashboard</b></td><td>Shows distance, mode, speed, a 2D path map and a 3D view in real time.</td></tr>
<tr><td><b>Lighting System</b></td><td>Headlight, pass flash, turn indicators and hazard lights.</td></tr>
<tr><td><b>Wireless Update</b></td><td>New code can be uploaded over Wi-Fi (OTA) without a USB cable.</td></tr>
</table>

## Block Diagram

<div align="center">
<img src="Circuit_Diagram/Block_Diagram.png" width="100%" alt="Block diagram">
</div>

**Blue arrows** show signals and **orange arrows** show power. A double arrow means data moves both ways.

## Hardware

<table width="100%">
<tr><th width="30%" align="center">Component</th><th width="70%" align="center">Purpose</th></tr>
<tr><td><b>ESP32 DevKit V1</b></td><td>Main controller and web server</td></tr>
<tr><td><b>L298N</b></td><td>Drives the motors</td></tr>
<tr><td><b>4 DC gear motors</b></td><td>Move the car</td></tr>
<tr><td><b>4WD chassis and wheels</b></td><td>Body of the car</td></tr>
<tr><td><b>HC-SR04</b></td><td>Measures distance</td></tr>
<tr><td><b>SG90 servo</b></td><td>Rotates the distance sensor</td></tr>
<tr><td><b>3 x BC547 transistor</b></td><td>Switch the LEDs using the small ESP32 signal</td></tr>
<tr><td><b>3 x 1k resistor</b></td><td>Limit the transistor base current</td></tr>
<tr><td><b>2 x white LED</b></td><td>Headlight</td></tr>
<tr><td><b>4 x orange LED</b></td><td>Left and right indicators</td></tr>
<tr><td><b>6 x 220 ohm resistor</b></td><td>Limit the LED current</td></tr>
<tr><td><b>Mode button</b></td><td>Changes the driving mode</td></tr>
<tr><td><b>Power switch</b></td><td>Turns the car on or off</td></tr>
<tr><td><b>2 x 18650 cells</b></td><td>Power supply</td></tr>
<tr><td><b>LM2596</b></td><td>Steps voltage down to 5V</td></tr>
</table>

### Pin Connections

<table width="100%">
<tr><th width="50%" align="center">Part</th><th width="50%" align="center">GPIO</th></tr>
<tr><td><b>Motor IN1, IN2, IN3, IN4</b></td><td>25, 26, 27, 14</td></tr>
<tr><td><b>Motor ENA, ENB</b></td><td>16, 17</td></tr>
<tr><td><b>Sensor Trig, Echo</b></td><td>18, 19</td></tr>
<tr><td><b>Servo</b></td><td>13</td></tr>
<tr><td><b>Headlight</b></td><td>32</td></tr>
<tr><td><b>Left, Right indicator</b></td><td>21, 23</td></tr>
<tr><td><b>Mode button</b></td><td>33</td></tr>
</table>

### Circuit Diagram

<div align="center">
<img src="Circuit_Diagram/Proteus_Circuit.png" width="100%" alt="Circuit diagram">
</div>

## Working Principle

- **Connection:** The browser connects to the ESP32 over Wi-Fi. Commands and live data travel through a WebSocket.
- **Motor control:** The ESP32 sends direction and speed (PWM) signals to the L298N, which drives the wheels.
- **LED driving:** A GPIO signal turns on a BC547 through a 1k base resistor. The transistor then switches the LEDs, each protected by a 220 ohm resistor.
- **Headlight:** Turned on or off from the dashboard. The flash button blinks it three times.
- **Indicators:** The left or right pair blinks while turning. Both blink for a front obstacle and stay on while STOP is held.
- **Manual mode:** The car moves while a button is held and stops when it is released.
- **Obstacle avoiding:** The servo turns the sensor to scan ahead. On finding an obstacle, the car stops, reverses, compares both sides and turns. If both are blocked, it makes a U-turn.
- **Object following:** It reverses at 10 cm or less, waits from 11 to 40 cm, and follows from 41 to 60 cm.

## Hardware Gallery

<table width="100%">
<tr><th width="50%">Left Side View</th><th width="50%">Right Side View</th></tr>
<tr><td><img src="Hardware_Images/Left_Side_View.jpg" width="100%" alt="Left side"></td><td><img src="Hardware_Images/Right_Side_View.jpg" width="100%" alt="Right side"></td></tr>
</table>

## Dashboard

<div align="center">
<img src="Dashboard/Web_Dashboard.png" width="320" alt="Web dashboard">
</div>

## Project Videos

<table width="100%">
<tr><th width="50%" align="center">Obstacle Avoiding</th><th width="50%" align="center">Manual Control</th></tr>
<tr><td align="center"><a href="PASTE_OBSTACLE_VIDEO_LINK">▶ Watch Video</a></td><td align="center"><a href="PASTE_MANUAL_VIDEO_LINK">▶ Watch Video</a></td></tr>
</table>

## Getting Started

1. Install the ESP32 board package in Arduino IDE.
2. Install the libraries `ESP32Servo`, `NewPing` and `WebSockets`.
3. In `Arduino_Code/Robot_Car/`, copy `secrets.example.h` to `secrets.h` and fill in your details.
4. Upload `Robot_Car.ino`.
5. Join the `Multi_Functional_Robot_Car` Wi-Fi and open `http://192.168.4.1`.

## Project Documentation

📄 [**Project Description (PDF)**](Documentation/Project_Description.pdf): introduction, objectives, working principle, limitations and conclusion.

## Author

<div align="center">

### Md. Jewel Rana
Department of Electrical and Electronic Engineering<br>
Daffodil International University, Bangladesh

[GitHub](https://github.com/YOUR_USERNAME) · [LinkedIn](PASTE_LINKEDIN_LINK)

⭐ If you find this project useful, consider giving it a star.

</div>
