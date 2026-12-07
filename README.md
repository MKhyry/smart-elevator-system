# Smart Elevator System

A working five-floor elevator model controlled by a **PIC16F877A microcontroller**.

The elevator uses real floor switches to know where the cabin is, serves requests with the **SCAN (elevator) scheduling algorithm**, moves at an adjustable slow speed using PWM, and stops safely on overload, emergency, or sensor faults.

## Features

- **Floor switches:** One switch per floor tells the controller the exact cabin position. The motor stops when the requested floor's switch is detected, not after a fixed time.
- **Simple requests:** One keypad key per floor (1–5). The floor's LED stays on until the cabin arrives. No duplicate requests, and new requests are accepted while moving.
- **SCAN scheduling:** The elevator keeps its direction, stops at requested floors on the way, then reverses to serve the rest. When idle it goes to the nearest request first.
- **Smooth motor control:** PWM speed control with a soft start. Direction changes only after the motor has stopped.
- **Emergency mode (key A):** Cancels all requests, returns to Floor 1, sounds the buzzer, and stays disabled until reset.
- **Overload protection:** A potentiometer simulates the cabin load. Above the limit the motor stops, the buzzer sounds, and the LCD shows a warning. Movement resumes when the load is reduced.
- **Fault detection:** Stops and shows the reason for multiple active switches, lost switch, wrong floor sequence, end-of-travel, and travel timeout. Faults stay until reset.
- **20x4 LCD:** Shows the floor, direction, pending requests, load, and status or warnings.

## Controls

| Key | Action |
|---|---|
| 1 – 5 | Request that floor |
| A | Emergency |
| Other keys | Unused |

Reset button: clears emergency and fault states.

## Hardware

| Part | Used |
|---|---|
| Microcontroller | PIC16F877A, 8 MHz crystal |
| Display | 20x4 LCD (4-bit mode) |
| Input | 4x4 keypad, 5 floor switches, potentiometer (simulated load) |
| Motor | 9 V DC motor with L293D driver |
| Indicators | 5 floor LEDs, buzzer |
| Supply | 5 V regulated for logic, 9 V for the motor, common ground |

Full wiring is in [`Smart_Elevator_Connection_Guide.md`](hardware/Smart_Elevator_Connection_Guide.md).

## Software

| Item | Value |
|---|---|
| Language | Embedded C |
| Compiler | MPLAB XC8 |
| Scheduling | SCAN |
| Program structure | One non-blocking loop with a 1 ms timer tick |

Main firmware: [`firmware/xc8/Smart_Elevator_XC8.c`](firmware/xc8/Smart_Elevator_XC8.c)

## Getting Started

1. Wire the circuit following the connection guide.
2. Open the firmware in MPLAB X (PIC16F877A, XC8) and build it.
3. Program the PIC.
4. Calibrate on your own model:
   - Set the motor speed with `PWM_UP_PERMILLE` and `PWM_DOWN_PERMILLE`.
   - Place each floor switch so it stays pressed while the cabin brakes.
   - Adjust the safety timeout `TRAVEL_TIMEOUT_MS` to about twice the slowest floor-to-floor time.

