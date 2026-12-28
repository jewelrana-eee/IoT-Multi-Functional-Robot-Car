<div align="center">

# IoT Based Multi-Functional Robot Car

An ESP32 robot car that you can drive from any web browser, or let drive itself.

<img src="Hardware_Images/Front_View.jpg" width="420" alt="Front view of the robot car">

[Overview](#system-overview) · [Features](#features) · [Block Diagram](#block-diagram) · [Hardware](#hardware) · [Working](#working-principle) · [Gallery](#hardware-gallery) · [Videos](#project-videos) · [Setup](#getting-started) · [Author](#author)

</div>

---

## System Overview

This project is a four-wheel robot car controlled by an **ESP32**. The ESP32 creates its own Wi-Fi network and hosts a web dashboard, so a phone or computer can control the car without any app. An ultrasonic sensor on a servo lets the car detect obstacles, avoid them and follow objects.

## Features

<table align="center">
<tr><th align="center">Feature</th><th align="center">Description</th></tr>
<tr><td align="left"><b>Manual Mode</b></td><td align="left">Drive forward, backward, left and right from on-screen buttons or the keyboard. A slider sets the speed.</td></tr>
<tr><td align="left"><b>Obstacle Avoiding Mode</b></td><td align="left">The sensor sweeps left and right while moving. If the path is blocked, the car backs up and turns to the more open side.</td></tr>
<tr><td align="left"><b>Object Follower Mode</b></td><td align="left">The car moves forward or backward to keep a set distance from an object in front of it.</td></tr>
<tr><td align="left"><b>Return to Start</b></td><td align="left">Records the manual drive and replays it backward. It is approximate because the wheels have no encoders.</td></tr>
<tr><td align="left"><b>Safety Stop</b></td><td align="left">In manual mode, the car stops for a close front obstacle or a lost connection.</td></tr>
<tr><td align="left"><b>Live Dashboard</b></td><td align="left">Shows distance, mode, speed, a 2D path map and a 3D view in real time.</td></tr>
<tr><td align="left"><b>Lighting System</b></td><td align="left">Headlight, pass flash, turn indicators and hazard lights.</td></tr>
<tr><td align="left"><b>Wireless Update</b></td><td align="left">New code can be uploaded over Wi-Fi (OTA) without a USB cable.</td></tr>
</table>

## Block Diagram

<div align="center">
<img src="Circuit_Diagram/Block_Diagram.png" width="100%" alt="Block diagram">
</div>

**Blue arrows** show signals and **orange arrows** show power. A double arrow means data moves both ways.

## Hardware

### Required Components

<table align="center">
<tr><th width="300" align="center">Component</th><th width="80" align="center">Qty</th><th width="520" align="center">Purpose</th></tr>
<tr><td align="left">ESP32 DevKit V1</td><td align="center">1</td><td align="left">Controls the whole car and hosts the web dashboard</td></tr>
<tr><td align="left">L298N motor driver</td><td align="center">1</td><td align="left">Sets motor direction and speed from ESP32 signals</td></tr>
<tr><td align="left">DC gear motor</td><td align="center">4</td><td align="left">Turns each wheel to move and steer the car</td></tr>
<tr><td align="left">4WD chassis with wheels</td><td align="center">1</td><td align="left">Holds the motors, battery and electronic parts</td></tr>
<tr><td align="left">HC-SR04 ultrasonic sensor</td><td align="center">1</td><td align="left">Detects obstacles by measuring distance with sound</td></tr>
<tr><td align="left">SG90 servo</td><td align="center">1</td><td align="left">Turns the sensor to scan left, center and right</td></tr>
<tr><td align="left">BC547 transistor</td><td align="center">3</td><td align="left">Switches the LEDs on and off using ESP32 signals</td></tr>
<tr><td align="left">1k ohm resistor</td><td align="center">3</td><td align="left">Protects the ESP32 pin and transistor base</td></tr>
<tr><td align="left">White LED</td><td align="center">2</td><td align="left">Lights up the path as the headlight</td></tr>
<tr><td align="left">Orange LED</td><td align="center">4</td><td align="left">Shows left turn, right turn and hazard signals</td></tr>
<tr><td align="left">220 ohm resistor</td><td align="center">6</td><td align="left">Prevents the LEDs from drawing too much current</td></tr>
<tr><td align="left">Mode button</td><td align="center">1</td><td align="left">Switches between Manual, Avoid and Follow modes</td></tr>
<tr><td align="left">Power switch</td><td align="center">1</td><td align="left">Connects or disconnects the battery power</td></tr>
<tr><td align="left">18650 Li-ion cell</td><td align="center">2</td><td align="left">Rechargeable power source for the whole car</td></tr>
<tr><td align="left">LM2596 buck converter</td><td align="center">1</td><td align="left">Steps battery voltage down to a stable 5V</td></tr>
</table>

### Pin Mapping

<table align="center">
<tr><th width="380" align="center">Part</th><th width="220" align="center">GPIO</th><th width="300" align="center">Direction</th></tr>
<tr><td align="left">Motor IN1, IN2, IN3, IN4</td><td align="center">25, 26, 27, 14</td><td align="left">Output</td></tr>
<tr><td align="left">Motor ENA, ENB</td><td align="center">16, 17</td><td align="left">Output (PWM)</td></tr>
<tr><td align="left">Sensor Trig</td><td align="center">18</td><td align="left">Output</td></tr>
<tr><td align="left">Sensor Echo</td><td align="center">19</td><td align="left">Input</td></tr>
<tr><td align="left">Servo</td><td align="center">13</td><td align="left">Output (PWM)</td></tr>
<tr><td align="left">Headlight</td><td align="center">32</td><td align="left">Output</td></tr>
<tr><td align="left">Left, Right indicator</td><td align="center">21, 23</td><td align="left">Output</td></tr>
<tr><td align="left">Mode button</td><td align="center">33</td><td align="left">Input</td></tr>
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

<table align="center">
<tr><th align="center">Left Side View</th><th align="center">Right Side View</th></tr>
<tr><td align="center"><img src="Hardware_Images/Left_Side_View.jpg" width="100%" alt="Left side"></td><td align="center"><img src="Hardware_Images/Right_Side_View.jpg" width="100%" alt="Right side"></td></tr>
</table>

## Dashboard

<div align="center">
<img src="Dashboard/Web_Dashboard.png" width="320" alt="Web dashboard">
</div>

## Project Videos

<table align="center">
<tr><th align="center">Obstacle Avoiding</th><th align="center">Manual Control</th></tr>
<tr><td align="center"><a href="https://drive.google.com/file/d/1z_2uEqtTeb4HtGuVmCHgyxCo6ZdaR9in/view?usp=sharing">▶ Watch Video</a></td><td align="center"><a href="https://drive.google.com/file/d/1OkUt4_0AT5IVTeqj9aW9ojmqVF3FMt_x/view?usp=sharing">▶ Watch Video</a></td></tr>
</table>

## Getting Started

1. Install the ESP32 board package in Arduino IDE.
2. Install the libraries `ESP32Servo`, `NewPing` and `WebSockets`.
3. In `Robot_Car.ino`, enter your Wi-Fi details and set your own passwords.
4. Upload `Robot_Car.ino`.
5. Join the `Multi_Functional_Robot_Car` Wi-Fi and open `http://192.168.4.1`.

## Project Documentation

📄 [**Project Description (PDF)**](Documentation/Project_Description.pdf)

## Author

<div align="center">

### Md. Jewel Rana
Electrical and Electronic Engineering<br>
Daffodil International University

[GitHub](https://github.com/jewelrana-eee) · [LinkedIn](https://www.linkedin.com/in/md-jewel-rana1/)

</div>
