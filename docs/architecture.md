# Architecture, pin map, and build notes

Prepared from the offsets and register macros in `src/final_project.c` and
`src/milestone4_obstacle_avoidance.c` — nothing here is measured on
hardware; it documents what the code assumes.

## Final project: XY navigation state machine

```mermaid
stateDiagram-v2
    [*] --> MOVE_Y
    MOVE_Y --> TURN: Y encoder target reached
    TURN --> MOVE_X: 90° turn complete
    MOVE_X --> END: X encoder target reached
    END --> MOVE_Y: reset for next run
```

- Target X/Y are entered with the pushbuttons and clamped to ±30.
- Distance targets convert to quadrature-encoder counts
  (calibrated 700 counts/rotation; wheel circumference 7.42,
  `GoodRotation = 7.42 / 360`).
- While driving, software PWM (normal duty 80/100) is corrected
  proportionally from the left/right encoder-count difference,
  `(left - right) / 2`, clamped 0–100, to hold a straight heading.
- Turn distance uses the 7-unit wheel base: `TURN_DISTANCE = π·7/4`
  (quarter-turn arc), with a `TURN_OFFSET` of 10 counts.

## Milestone 4: reactive obstacle avoidance

Separate firmware (`src/milestone4_obstacle_avoidance.c`): drive forward,
poll the HC-SR04, stop and turn when an object is within 5 inches, and
finish after 3 objects. The final project's `main()` runs XY navigation;
the reactive routine is included in the final file but not called from
final main.

## Pin map (as coded)

| Signal | Port | Notes |
| --- | --- | --- |
| Left motor PWM | JC[0] | software PWM |
| Left motor direction | JC[1], JC[2] | H-bridge inputs |
| Right motor PWM | JC[3] | software PWM |
| Right motor direction | JC[4], JC[5] | H-bridge inputs |
| Left quadrature encoder | JA[0] | input |
| Right quadrature encoder | JA[1] | input |
| HC-SR04 trigger | JB[7] | output, 10 µs pulse |
| HC-SR04 echo | JB[6] | input, via logic level converter |
| Buttons | btnU/btnL/btnR/btnD/btnC | coordinate entry |
| Seven-segment | an[3:0], seg[6:0] + dp | coordinate display, dash for negative |
| LEDs | led[15:0] | status |

Memory map assumed by the code (course MicroBlaze design):
buttons `0x40000000`, JA `0x40001000`, JB `0x40002000`, JC `0x40003000`,
JXADC `0x40004000`, LEDs `0x40005000`, anodes/seven-seg `0x40006000`,
switches `0x40007000`, UART `0x40008000`, AXI timers from `0x40009000`.

## Build notes

This is application firmware, not a standalone project: it builds against
the EECE 287 course MicroBlaze platform (Basys3, Artix-7) whose GPIO and
timer address map is listed above. To run it:

1. Open the course hardware platform (`.xsa`) in Vitis and create an
   application project targeting the MicroBlaze processor.
2. Add either `src/final_project.c` (XY navigation) or
   `src/milestone4_obstacle_avoidance.c` (obstacle avoidance) as the
   application source — one at a time, they each define `main()`.
3. Build, program the Basys3 with the platform bitstream, and run the
   application on the MicroBlaze.
4. Wire motors to JC, encoders to JA, and the HC-SR04 (through the logic
   level converter) to JB per the pin map before powering the motors.

No Vivado/Vitis version is recorded from the lab build, so none is
claimed here.
