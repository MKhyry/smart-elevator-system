# Smart Elevator – Connection Guide

PIC16F877A · 8 MHz crystal · 20×4 LCD · 4×4 keypad · 5 floor switches · L293D motor driver

> Not verified on real hardware by the author of this guide. Check every connection with a multimeter before powering the motor.

## 1. Power

| Rail | Source | Feeds |
|---|---|---|
| **+5 V** (regulated) | Buck converter or 5 V adapter | PIC, LCD, keypad pull-ups, switch pull-ups, LEDs, buzzer, potentiometer, L293D pin 16 |
| **9 V** (motor) | Battery pack or 9 V adapter | L293D pin 8 and the motor only |
| **GND** | One common ground | Everything (motor supply, 5 V supply, PIC, driver) |

Rules:
- Never connect 9 V to the PIC or LCD.
- Set the 5 V supply to 5.00 V with a multimeter before connecting the PIC.
- A rectangular 9 V (PP3) battery cannot run a motor. Use a 9 V adapter or an AA battery pack.
- Join all grounds at one point near the supply.
- 100 nF capacitor across every PIC supply pair (pins 11–12 and 32–31), 10 µF on the 5 V rail near the PIC.

## 2. PIC16F877A pins

| Pin | Name | Connected to |
|---|---|---|
| 1 | MCLR | 10 kΩ to +5 V, reset button to GND, programmer pin 1 |
| 2 | RA0 | Potentiometer wiper |
| 3 | RA1 | Floor 1 switch |
| 4 | RA2 | Floor 2 switch |
| 5 | RA3 | Floor 3 switch |
| 6 | RA4 | Floor 4 switch (4.7 kΩ pull-up is mandatory) |
| 7 | RA5 | Floor 5 switch |
| 8 | RE0 | Buzzer transistor base (via 1 kΩ) |
| 9 | RE1 | Not connected (driver standby, unused with L293D) |
| 10 | RE2 | Not connected |
| 11, 32 | VDD | +5 V |
| 12, 31 | VSS | GND |
| 13 | OSC1 | Crystal + 22 pF to GND |
| 14 | OSC2 | Crystal + 22 pF to GND |
| 15 | RC0 | L293D pin 2 |
| 16 | RC1 | L293D pin 7 |
| 17 | RC2 | L293D pin 1 (PWM) |
| 18 | RC3 | LED Floor 5 |
| 19 | RD0 | LCD RS |
| 20 | RD1 | LCD E |
| 21, 22 | RD2, RD3 | Not connected |
| 23 | RC4 | LED Floor 4 |
| 24 | RC5 | LED Floor 3 |
| 25 | RC6 | LED Floor 2 |
| 26 | RC7 | LED Floor 1 |
| 27–30 | RD4–RD7 | LCD D4–D7 |
| 33–36 | RB0–RB3 | Keypad rows 1–4 |
| 37–40 | RB4–RB7 | Keypad columns 1–4 |

## 3. Clock and reset

- Crystal **8 MHz** between pins 13 and 14, with 22 pF from each pin to GND.
- MCLR (pin 1): 10 kΩ to +5 V. Never connect MCLR directly to +5 V.
- Reset button: pin 1 to GND. It is also the reset for emergency and fault states.

## 4. LCD (20×4, 4-bit)

| LCD pin | Connect to |
|---|---|
| 1 VSS | GND |
| 2 VDD | +5 V |
| 3 V0 | Contrast trimmer 10 kΩ wiper (other ends to +5 V and GND) |
| 4 RS | RD0 (pin 19) |
| 5 RW | **GND** |
| 6 E | RD1 (pin 20) |
| 7–10 D0–D3 | Not connected |
| 11–14 D4–D7 | RD4–RD7 (pins 27–30) |
| 15 A | +5 V (series resistor if the module has none) |
| 16 K | GND |

If the screen is blank or shows only blocks, adjust the contrast trimmer first.

## 5. Keypad (4×4)

Rows → RB0–RB3 (pins 33–36). Columns → RB4–RB7 (pins 37–40).

Layout used by the firmware (`KEYPAD_LAYOUT 1`):

| | C1 | C2 | C3 | C4 |
|---|---|---|---|---|
| **R1** | **1** | **2** | **3** | **A** |
| **R2** | **4** | **5** | 6 | B |
| **R3** | 7 | 8 | 9 | C |
| **R4** | * | 0 | # | D |

- **Keys 1–5** = floor requests.
- **Key A** = emergency.
- All other keys are unused.

## 6. Floor switches

One micro-switch per floor, wired the same way:

| Switch terminal | Connect to |
|---|---|
| COM | GND |
| NO | PIC pin (RA1–RA5) |
| NC | Not connected |

For each PIC input add a **4.7 kΩ pull-up to +5 V** and a 100 nF capacitor to GND.

- Not pressed = HIGH (5 V). Pressed = LOW (0 V).
- Floor 1 → RA1 (pin 3), Floor 2 → RA2 (pin 4), Floor 3 → RA3 (pin 5), Floor 4 → RA4 (pin 6), Floor 5 → RA5 (pin 7).
- Place each switch so it stays pressed while the cabin brakes.

## 7. Motor driver L293D

| L293D pin | Name | Connect to |
|---|---|---|
| 1 | 1,2 EN | **RC2 (pin 17)** and 10 kΩ to GND |
| 2 | 1A | **RC0 (pin 15)** |
| 3 | 1Y | Motor terminal 1 |
| 4, 5 | GND | GND |
| 6 | 2Y | Motor terminal 2 |
| 7 | 2A | **RC1 (pin 16)** |
| 8 | VCC2 | **9 V** motor supply (470 µF + 100 nF to GND) |
| 9 | 3,4 EN | GND |
| 10 | 3A | GND |
| 11 | 3Y | Not connected |
| 12, 13 | GND | GND |
| 14 | 4Y | Not connected |
| 15 | 4A | GND |
| 16 | VCC1 | **+5 V** (100 nF to GND) |

- Put 100 nF across the motor terminals, soldered at the motor.
- If UP moves the cabin down, swap the two motor wires (or set `MOTOR_REVERSE_POLARITY` to 1 in the code).
- L293D limits: 600 mA continuous, 1.2 A peak (100 µs). It loses about 2.6 V, so the motor gets less than 9 V.
- Stops are a coast with this driver.

## 8. LEDs

Each LED: PIC pin → 330 Ω → LED anode (long leg); LED cathode (short leg) → GND.

| Floor | Pin | Port |
|---|---|---|
| 1 | 26 | RC7 |
| 2 | 25 | RC6 |
| 3 | 24 | RC5 |
| 4 | 23 | RC4 |
| 5 | 18 | RC3 |

## 9. Buzzer (active 5 V buzzer)

| Part | Connection |
|---|---|
| RE0 (pin 8) | 1 kΩ → transistor base |
| Base to GND | 10 kΩ |
| Transistor (NPN 2N2222A or BC547) | Emitter → GND, collector → buzzer **−** |
| Buzzer **+** | +5 V |
| Diode 1N4148 | Across the buzzer, cathode to +5 V, anode to collector |

## 10. Load potentiometer

10 kΩ linear potentiometer:

| Terminal | Connect to |
|---|---|
| One outer | +5 V |
| Other outer | GND |
| Wiper | RA0 (pin 2) and 100 nF to GND |

Above the middle position = overload (about 500 on the 0–1000 scale).

## 11. Programming (ICSP)

| Header pin | Signal | PIC pin |
|---|---|---|
| 1 | MCLR | 1 |
| 2 | +5 V | +5 V |
| 3 | GND | GND |
| 4 | PGD | 40 (RB7) |
| 5 | PGC | 39 (RB6) |

- RB6 and RB7 are also keypad columns 3 and 4. Unplug the keypad (or use jumpers on those two lines) while programming.
- Do not add capacitors or small resistors on RB6/RB7 or MCLR.

## 12. Components list

| Qty | Part |
|---|---|
| 1 | PIC16F877A + 40-pin socket |
| 1 | 8 MHz crystal, 2× 22 pF |
| 1 | 20×4 LCD, 10 kΩ contrast trimmer |
| 1 | 4×4 keypad |
| 5 | Micro-switches |
| 5 | 4.7 kΩ resistors, 5× 100 nF (switch inputs) |
| 5 | LEDs, 5× 330 Ω |
| 1 | Active buzzer, NPN transistor, 1 kΩ, 10 kΩ, 1N4148 |
| 1 | 10 kΩ potentiometer, 100 nF |
| 1 | L293D |
| 1 | 9 V DC motor |
| 1 | 10 kΩ (MCLR), reset button |
| 1 | 5 V buck converter (≥ 1 A) or 5 V adapter |
| 1 | 9 V motor supply (adapter or AA pack) |
| – | 100 nF ×4, 10 µF, 470 µF, 10 kΩ (L293D enable pull-down), fuse, power switch |

## 13. Test steps

1. **Supplies:** 5 V rail reads 5.00 V; 9 V supply reads about 9 V. Disconnect the motor.
2. **PIC:** pins 11/32 read 5 V; pin 1 reads about 5 V.
3. **LED blink:** run a small test program to confirm the clock.
4. **LCD:** show text; adjust contrast.
5. **Keypad:** press 1–5 and A.
6. **Switches:** close each one and check the matching LCD floor.
7. **LEDs:** all five light at start-up.
8. **Buzzer and load:** turn the potentiometer past the middle → buzzer and overload message.
9. **Motor free (no cabin):** press a floor key; check direction; stop it if the current exceeds 0.5 A.
10. **Speed:** adjust the PWM duty values in the code until the cabin moves slowly and steadily.
11. **Stops:** check every floor stops at its switch.
12. **Queue:** press several floors, including while moving.
13. **Emergency (A):** cabin returns to Floor 1, buzzer on, disabled until reset.
14. **Overload:** movement stops and resumes when the load is reduced.

## 14. Safety

- Add a fuse in the motor supply and a master power switch.
- Fit mechanical end stops at the top and bottom.
- This is a model; it must not carry people.
