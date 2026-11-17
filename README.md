# Smart Elevator System

An embedded systems project that simulates an intelligent five-floor elevator using the **PIC16F877A microcontroller**.

The system is designed to improve traditional elevator operation through intelligent request scheduling, load estimation, and safety management. Instead of processing requests using a simple FIFO approach, it uses the **SCAN (Elevator) Scheduling Algorithm** to organize requests based on the elevator's current floor and direction of movement.

The elevator handles both external floor requests and internal destination selections while continuously monitoring cabin load and emergency conditions.

## Features

- **Intelligent Scheduling:** Implements the SCAN algorithm to prioritize requests along the current direction of movement and reduce unnecessary elevator trips.
- **Request Management:** Handles external UP/DOWN requests separately from internal destination requests, with support for multiple pending requests.
- **Load Estimation:** Uses the PIC's ADC to estimate the approximate cabin weight.
- **Overload Prevention:** Prevents elevator movement when the estimated load exceeds the maximum capacity and activates visual and audio warnings.
- **Emergency Mode:** Overrides normal scheduling and directs the elevator to Floor 1, while maintaining overload protection.
- **LCD Monitoring:** Uses a 20x4 LCD to display the current floor, movement direction, cabin load, pending requests, and system warnings.
- **Destination Indicators:** Uses LEDs inside the cabin to indicate selected floors and turns them OFF when the corresponding requests are served.

## System Specifications

| Specification | Value |
|---|---|
| Microcontroller | PIC16F877A |
| Number of Elevators | 1 |
| Number of Floors | 5 |
| Scheduling Algorithm | SCAN |
| Programming Language | Embedded C |
| Compiler | MPLAB XC8 |
| Simulation Software | Proteus 8 |
| Display | 20x4 LCD |

