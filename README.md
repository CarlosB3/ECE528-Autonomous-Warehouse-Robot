
# Autonomous Warehouse Delivery Robot

**Carlos Bautista**  
ECE 528/L - Robotics and Embedded Systems  
California State University, Northridge  
Fall 2026

## 1. Project Overview

The objective of this project was to develop a miniature automated guided vehicle (AGV) capable of transporting a small payload to one of three delivery stations using the TI-RSLK MAX and MSP432P401R microcontroller.

The robot follows a predefined black tape path, navigates to a destination selected through Bluetooth, and autonomously returns to HOME after completing a delivery.

![Autonomous Warehouse Delivery Robot](images/robot.jpg)

### Project Features

- Autonomous line following and junction detection.
- Bluetooth destination selection (A, B, or C).
- PWM motor speed and direction control.
- Delivery detection and three-second pause.
- Autonomous turnaround and return HOME.
- Bumper collision detection and emergency stop.

## 2. System Architecture

The MSP432P401R processes reflectance sensor readings, Bluetooth commands, and bumper interrupts to control the movement of the robot. Finite state machines (FSMs) manage navigation, delivery, and return operations.

![System Architecture](images/system_architecture.png)

### Hardware Components

| Component | Function |
| --- | --- |
| MSP432P401R LaunchPad | Main controller |
| TI-RSLK MAX | Robotic chassis |
| QTRX Reflectance Sensor | Line and marker detection |
| DC Motors and DRV8838 Drivers | Motor control |
| Adafruit Bluefruit LE UART Friend | Wireless communication |
| Bumper Switches | Collision detection |
| Battery Pack | Power supply |

### Warehouse Layout

The warehouse course consists of a main corridor, three delivery stations, and a double-bar HOME marker.

![Warehouse Course](images/warehouse_track.jpg)

![Warehouse Navigation Diagram](images/warehouse_track_diagram.png)

### Navigation Sequence

```mermaid
flowchart TD
    A[Select Destination and START] --> B[Follow Line and Count Junctions]
    B --> C[Enter Selected Station]
    C --> D[Detect Marker and Pause 3 Seconds]
    D --> E[180-Degree Turnaround]
    E --> F[Return to Main Corridor]
    F --> G[Turn Right Toward HOME]
    G --> H[Detect HOME Double-Bar Marker]
    H --> I[Stop Motors]
```

### Design Decisions

- Proportional line following adjusts motor PWM based on reflectance sensor feedback.
- Stations A and B use calibrated 1200 ms left turns followed by 200 ms of forward movement.
- Station C uses sensor-based turning.
- Delivery markers require three consecutive `0xFF` readings.
- HOME is identified using two black bars separated by normal line readings.
- Bluetooth STOP and bumper collisions latch motor shutdown until MCU reset.

## 3. Interfaces and Peripherals Used

| Peripheral | Application |
| --- | --- |
| GPIO | Sensors, LEDs, and motor direction |
| Timer_A0 | PWM motor control |
| Timer_A1 | Periodic sensor sampling and navigation timing |
| eUSCI_A3 UART | Bluetooth communication |
| eUSCI_A0 UART | Serial debugging |
| Port 4 Interrupts | Bumper collision detection |

### MSP432 Pinout

![MSP432 Pinout](images/pinout_table.png)

![Pin-Level Interface Diagram](images/pinout_diagram.png)

| Component | MSP432 Pins |
| --- | --- |
| Reflectance Sensor Outputs | P7.0-P7.7 |
| Reflectance CTRL EVEN | P5.3 |
| Reflectance CTRL ODD | P9.2 |
| Right Motor PWM | P2.6 |
| Left Motor PWM | P2.7 |
| Right Motor Direction | P5.5 |
| Left Motor Direction | P5.4 |
| Right Motor nSLEEP | P3.6 |
| Left Motor nSLEEP | P3.7 |
| Bumper Switches | P4.0, P4.2, P4.3, P4.5, P4.6, P4.7 |
| BLE TXO | P9.6 |
| BLE RXI | P9.7 |
| BLE MOD | P1.6 |
| BLE VIN | 3.3V |
| BLE CTS and GND | GND |
| Red LED | P1.0 |
| RGB LED | P2.0-P2.2 |

### Bluetooth Commands

| Command | Function |
| --- | --- |
| A | Select Station A |
| B | Select Station B |
| C | Select Station C |
| START | Begin delivery |
| STOP | Emergency motor shutdown |

## 4. Verification and Testing

The project was developed incrementally. Each subsystem was tested individually before integrating the complete autonomous navigation sequence.

### Testing Results

| Test | Result |
| --- | --- |
| PWM Motor Control | Pass |
| Reflectance Sensor Line Following | Pass |
| Junction Detection and Counting | Pass |
| Station A Delivery and Return | Pass |
| Station B Delivery and Return | Pass |
| Station C Delivery and Return | Pass |
| Bluetooth Communication | Pass |
| Bumper Collision Detection | Pass |
| Delivery Marker Detection | Pass |
| Three-Second Delivery Pause | Pass |
| 180-Degree Turnaround | Pass |
| HOME Double-Bar Detection | Pass |

### Implementation Challenges

The primary challenges were aligning the robot with Stations A and B, calibrating turning durations, and distinguishing the HOME marker from other intersections.

These challenges were addressed through timed turning maneuvers, consecutive sensor sample confirmation, finite state machines, and incremental hardware testing.

## 5. Project Demonstration

### Operating Instructions

1. Position the robot at HOME facing the delivery stations.
2. Connect to the robot using the Bluefruit Connect application.
3. Select Station A, B, or C through UART.
4. Send `START`.
5. Observe the delivery, turnaround, and autonomous return HOME.

The `STOP` command can be used to halt the robot. Reset the MSP432 and reposition the robot before starting another delivery.

### Demonstration Video

[Autonomous Warehouse Delivery Robot Demonstration](https://youtu.be/s4-7kuBCpqs)

The video demonstrates Bluetooth destination selection, autonomous navigation, delivery, and return HOME.

## 6. Conclusion

The project successfully demonstrated autonomous warehouse navigation using the MSP432P401R and TI-RSLK MAX. GPIO, PWM, hardware timers, UART communication, interrupts, and finite state machines were integrated into a functioning robotic system.

Incremental testing and calibration were essential to achieving reliable navigation on the predefined course.

Potential future improvements include multiple deliveries without resetting the MSP432 and encoder-based turning for improved precision.

### References

- ECE 528/L Lab 1 - Motor Control.
- ECE 528/L Lab 2 - Reflectance Sensor.
- ECE 528/L Lab 3 - Line Follower.
- ECE 528/L Lab 4 - Wireless Control.
- ECE 528/L Unit 5a - eUSCI UART.
- ECE 528/L Unit 5b - Adafruit BLE UART.
