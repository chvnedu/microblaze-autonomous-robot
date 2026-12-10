# MicroBlaze Autonomous Robot

Embedded C firmware for a Basys3 (Artix-7) MicroBlaze robot, built for
Binghamton EECE 287 Sophomore Design Lab, April–May 2026.

## What it does

- Navigates to user-entered XY coordinates (clamped to ±30) through a
  MOVE_Y → TURN → MOVE_X → END state machine, converting target distance
  to quadrature-encoder count targets (calibrated 700 counts/rotation).
- Software PWM motor drive with proportional correction from the
  left/right encoder-count difference, `(left - right) / 2`, clamped
  0–100, to hold a straight heading.
- HC-SR04 ultrasonic sensing (10 µs trigger, echo-time conversion) with
  reactive obstacle avoidance: stop and turn within 5 inches, ending
  after 3 objects (Milestone 4 behavior; final-project main runs XY
  navigation).

## Files

- `src/final_project.c` — final XY-coordinate navigation firmware
- `src/milestone4_obstacle_avoidance.c` — Milestone 4 reactive
  obstacle-avoidance firmware

## Hardware

- Digilent Basys3, Artix-7 FPGA, MicroBlaze soft processor
- DC motors via PMOD, quadrature wheel encoders
- HC-SR04 ultrasonic sensor with logic level converter
- Memory-mapped GPIO and AXI hardware timers

## Attribution

Course-provided: register/timer macros and the three timer-control
functions (`configure_timers`, `reset_timer`, `get_timer_value`), plus
starter skeletons for motor/PWM/button/ultrasonic primitives.
Student-written: XY navigation and coordinate clamp, encoder-count
distance targets, proportional heading correction, obstacle-avoidance
logic, and the filled-in primitive implementations.

## Limitations

- No photos or video retained from the lab build; a recorded run will
  be added after finals.
- No measured position accuracy or speed results were recorded, so
  none are claimed here.
- Final-project `main()` runs XY navigation; the reactive-navigation
  routine is included but not called from final main.
