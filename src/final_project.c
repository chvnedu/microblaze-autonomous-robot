/*
 * EECE 287 final project - XY-coordinate navigation (Apr-May 2026)
 * Basys3 Artix-7, MicroBlaze, Embedded C.
 *
 * Attribution: register/timer macros and the three timer-control
 * functions (configure_timers, reset_timer, get_timer_value_us) are
 * course-provided; motor/PWM/button/ultrasonic primitives began as
 * course starter skeletons (ENTER CODE HERE) filled in by the student.
 * Student-written: XY navigation and +-30 coordinate clamp,
 * encoder-count distance targets, proportional heading correction,
 * and reactive obstacle-avoidance logic.
 * Extracted verbatim from the EECE 287 Labs document; doc-export
 * artifacts only removed. No results are claimed in this file.
 */

#include <stdbool.h>
#include <stdint.h>
#include <xil_printf.h>
#include <xil_types.h>


// Macros for MicroBlaze hardware registers
#define BUTTONS                                                                \
  (*(unsigned volatile *)0x40000000) // 4 pin in        btnU, btnL, btnR, btnD
#define JA (*(unsigned volatile *)0x40001000) // 8 pin in/out    JA[7:0]
#define JA_DDR                                                                 \
  (*(unsigned volatile *)0x40001004) // 8 pin DDR       1 for in, 0 for out
#define JB (*(unsigned volatile *)0x40002000) // 8 pin in/out    JB[7:0]
#define JB_DDR                                                                 \
  (*(unsigned volatile *)0x40002004) // 8 pin DDR       1 for in, 0 for out
#define JC (*(unsigned volatile *)0x40003000) // 8 pin in/out    JC[7:0]
#define JC_DDR                                                                 \
  (*(unsigned volatile *)0x40003004) // 8 pin DDR       1 for in, 0 for out
#define JXADC (*(unsigned volatile *)0x40004000) // 8 pin in/out    JXADC[7:0]
#define JXADC_DDR                                                              \
  (*(unsigned volatile *)0x40004004) // 8 pin DDR       1 for in, 0 for out
#define LEDS (*(unsigned volatile *)0x40005000)   // 16 pin out      led[15:0]
#define ANODES (*(unsigned volatile *)0x40006000) // 4 pin out       an[3:0]
#define SEVEN_SEG                                                              \
  (*(unsigned volatile *)0x40006008) // 8 pin out       dp, seg[6:0] (GFEDCBA)
#define SWITCHES (*(unsigned volatile *)0x40007000) // 16 pin in       sw[15:0]
#define UART (*(unsigned volatile *)0x40008000)     // out of scope


// Addresses for all the hardware timer registers
#define ITP                                                                    \
  (uint32_t *) // converts an integer to a pointer so we can access the register
const uint32_t *TIMERS[] = {ITP 0x40009000, ITP 0x40009010, ITP 0x4000A000,
                            ITP 0x4000A010, ITP 0x4000B000, ITP 0x4000B010,
                            ITP 0x4000C000, ITP 0x4000C010};
const volatile uint32_t TCSR_OFFSET = 0; // control and status register
const volatile uint32_t TLR_OFFSET = 1;  // load register
const volatile uint32_t TCR_OFFSET = 2;  // counter register


// Change these to your trig and echo pins if necessary
#define TRIG_OFFSET 7
#define ECHO_OFFSET 6


//—---------------FROM LAB 6—----------------


// Macros for button offsets
#define BTNU_OFFSET 3
#define BTNL_OFFSET 2
#define BTNR_OFFSET 1
#define BTND_OFFSET 0
#define BTNC_OFFSET 4


// Macros for motor driver offsets
#define L_PWM_OFFSET 0       // JC[0]
#define LEFT1_OFFSET 1       // JC[1]
#define LEFT2_OFFSET 2       // JC[2]
#define R_PWM_OFFSET 3       // JC[3]
#define RIGHT2_OFFSET 4      // JC[4]
#define RIGHT1_OFFSET 5      // JC[5]
#define L1_QUAD_ENC_OFFSET 0 // JA[0]
#define R1_QUAD_ENC_OFFSET 1 // JA[1]


#define DUTY_CYCLE_MAX 100
#define NORMAL_DUTY_CYCLE 80


// Wheel Diameter - 2.36, Circumference = 7.42, Encoder Value = 360 deg,
// Circumfere
#define GoodRotation (7.42 / 360)


#define DASH 0b10111111
#define A 0b10001000
#define B 0b10000000
#define C 0b11000110
#define D 0b11000000
#define E 0b10000110


// Wheel Base - 7, Pi = 3.14159265, 90 deg = pi/4, 180 deg = pi/2
#define DRIVE_DISTANCE 30
#define TURN_DISTANCE (3.14159265 * 7 / 4)
#define SPIN_DISTANCE (3.14159265 * 7 / 2)
#define TURN_OFFSET 10


// Function declarations (see implementations below)
void configure_motors();
void configure_left();
void configure_right();
void turn_on_left_motor();
void turn_on_right_motor();
void turn_off_left_motor();
void turn_off_right_motor();
void move_motors_with_pwm(uint8_t duty_cycle);
void move_right_motor(uint8_t duty_cycle);
void move_left_motor(uint8_t duty_cycle);
void move_both_motors(uint8_t duty_cycle, uint32_t left_quad_enc_value,
                      uint32_t right_quad_enc_value);


void drive_straight(uint16_t distance, _Bool *isMoving);
void drive_reversed(uint16_t distance, _Bool *isMoving);
void turn_left(uint16_t distance, _Bool *isMoving);
void turn_right(uint16_t distance, _Bool *isMoving);
void spin_around(uint16_t distance, _Bool *isMoving);
void reverse_motors();


void input_directions(uint16_t distance, _Bool *isMoving, _Bool *started,
                      uint16_t actions[]);
void directions(uint16_t distance, _Bool *isMoving, _Bool *started,
                uint8_t switches_value);


void reactive(uint16_t distance, _Bool *isMoving, _Bool *started);


void update_coordinates(int8_t *x_final_coordinate, int8_t *y_final_coordinate,
                        _Bool *ready);
void update_sseg_coords(int8_t x_coordinate, int8_t y_coordinate);
void xy_instructions(int8_t *x_final_coordinate, int8_t *y_final_coordinate,
                     _Bool *isMoving, _Bool *started);


uint32_t read_L1_quad_enc(_Bool reset);
uint32_t read_R1_quad_enc(_Bool reset);


_Bool btnU_is_pressed();
_Bool btnD_is_pressed();
_Bool btnL_is_pressed();
_Bool btnR_is_pressed();
_Bool btnC_is_pressed();


void delay_ms(uint32_t ms);
void delay_us(uint32_t us);
//—--------------- - - - - -—----------------
//—---------------ENTER CODE HERE—----------------
// ultrasonic sensor stuff from lab6 part 2
//—-----------------------------------------------
void configure_timers();
void reset_timer(uint8_t timer_number);
uint32_t get_timer_value_us(uint8_t timer_number);


void configure_ultrasonic_sensor();
void set_trig_pin();
void clear_trig_pin();
_Bool read_echo_pin();
uint16_t read_ultrasonic_sensor();


void update_sseg(uint8_t segment_data[4]);


void configure_timers();
void reset_timer(uint8_t timer_number);
uint32_t get_timer_value_us(uint8_t timer_number);


// How long to wait (us) before assuming the signal was lost
#define TIMEOUT 100000


static const uint8_t sseg_lut[16] = {
    0b11000000, 0b11111001, 0b10100100, 0b10110000, // 0123
    0b10011001, 0b10010010, 0b10000010, 0b11111000, // should be 4567
    0b10000000, 0b10011000, 0b10001000, 0b10000000, // should be 89AB
    0b11000110, 0b11000000, 0b10000110, 0b10001110, // should be CDEF
};
uint16_t objectCount = 0;


int main() {
  configure_timers();
  configure_motors();
  LEDS = 0x00;
  ANODES = 0x0;


  uint8_t digits[4];
  uint8_t segment_data[4];


  uint32_t left_quad_enc_value, right_quad_enc_value;
  _Bool isMoving = false;
  _Bool started = false;


  uint16_t sensorDistance = 0;
  int8_t x_final_coordinate = 0;
  int8_t y_final_coordinate = 0;


  while (1) {
    delay_us(100);
    update_coordinates(&x_final_coordinate, &y_final_coordinate, &started);
    if (started == true) {
      xy_instructions(&x_final_coordinate, &y_final_coordinate, &isMoving,
                      &started);
    }
  }
  return 0;
}


//—---------------ENTER CODE HERE—----------------
// Copy over your ultrasonic sensor control functions
// from Part 2:
// configure_ultrasonic_sensor, set_trig_pin,
// clear_trig_pin, and read_echo_pin.
//—-----------------------------------------------
void xy_instructions(int8_t *x_final_coordinate, int8_t *y_final_coordinate,
                     _Bool *isMoving, _Bool *started) {
  static enum { MOVE_Y, TURN, MOVE_X, END } state = MOVE_Y;


  switch (state) {
  case MOVE_Y:
    *isMoving = true;
    if (*y_final_coordinate == 0) {
      *isMoving = false;
    }
    if (*y_final_coordinate < 0) {
      drive_reversed(abs(*y_final_coordinate), isMoving);
    } else {
      drive_straight(abs(*y_final_coordinate), isMoving);
    }
    if (*isMoving == false) {
      state = TURN;
    }
    break;


  case TURN:
    // facing +Y: right → +X, left → -X
    // if Y was negative, we drove backward so orientation unchanged
    *isMoving = true;
    if (*x_final_coordinate == 0) {
      *isMoving = false;
    }
    if (*x_final_coordinate >= 0) {
      turn_right(TURN_DISTANCE, isMoving);
    } else {
      turn_left(TURN_DISTANCE, isMoving);
    }
    if (*isMoving == false) {
      state = MOVE_X;
    }
    break;


  case MOVE_X:
    *isMoving = true;
    drive_straight(abs(*x_final_coordinate), isMoving);
    if (*isMoving == false) {
      state = END;
    }
    break;


  case END:
    turn_off_left_motor();
    turn_off_right_motor();
    *started = false;
    state = MOVE_Y; // reset for next run
    break;
  }
}


void update_coordinates(int8_t *x_final_coordinate, int8_t *y_final_coordinate,
                        _Bool *started) {


  static int8_t x_coordinate = 0, y_coordinate = 0;
  static enum { Input_x, Input_y, Wait_for_start } state = Input_x;
  if (btnC_is_pressed()) {
    x_coordinate = 0;
    y_coordinate = 0;
    *x_final_coordinate = 0;
    *y_final_coordinate = 0;
    *started = false;
    state = Input_x;
    xil_printf("Reset");
  }


  switch (state) {
  case Input_x:
    if (btnU_is_pressed() && x_coordinate < 30) {
      x_coordinate++;
    }
    if (btnD_is_pressed() && x_coordinate > -30) {
      x_coordinate--;
    }
    if (btnL_is_pressed()) {
      state = Input_y;
    }
    break;


  case Input_y:
    if (btnU_is_pressed() && y_coordinate < 30) {
      y_coordinate++;
    }
    if (btnD_is_pressed() && y_coordinate > -30) {
      y_coordinate--;
    }
    if (btnL_is_pressed()) {
      state = Wait_for_start;


      *x_final_coordinate = x_coordinate;
      *y_final_coordinate = y_coordinate;
      state = Wait_for_start;
    }
    break;


  case Wait_for_start:
    if (btnR_is_pressed()) {
      xil_printf("right button is presed. begin movement");
      *started = true;
    }
    break;
  }
  if (get_timer_value_us(6) >= 1000) {
    reset_timer(6);
    update_sseg_coords(x_coordinate, y_coordinate);
  }
}


// negative values inficated by decimal check for negative value in movement
// logic to determine if we are going fowards/reverse
void update_sseg_coords(int8_t x_coordinate, int8_t y_coordinate) {
  uint8_t digits[4];
  uint8_t segment_data[4];
  uint8_t absolute_x, absolute_y;
  if (x_coordinate < 0) {
    absolute_x = -x_coordinate;
  } else {
    absolute_x = x_coordinate;
  }


  if (y_coordinate < 0) {
    absolute_y = -y_coordinate;
  } else {
    absolute_y = y_coordinate;
  }
  digits[0] = absolute_y % 10;
  digits[1] = absolute_y / 10;
  digits[2] = absolute_x % 10;
  digits[3] = absolute_x / 10;


  for (uint8_t i = 0; i < 4; i++) {
    segment_data[i] = sseg_lut[digits[i]];
  }
  if (x_coordinate < 0) {
    segment_data[3] &= ~(1 << 7);
  }
  if (y_coordinate < 0) {
    segment_data[1] &= ~(1 << 7);
  }
  update_sseg(segment_data);
}


void reactive(uint16_t sensorDistance, _Bool *isMoving, _Bool *started) {
  static uint16_t objectDetected = 0;
  static enum {
    GO_FORWARD,
    OBJECT_DETECTED,
    WAIT_TIMER,
    DONE
  } state = GO_FORWARD;


  uint32_t left = read_L1_quad_enc(false);
  uint32_t right = read_R1_quad_enc(false);


  switch (state) {
  case GO_FORWARD:
    if (objectDetected >= 3) {
      if (get_timer_value_us(4) <= 3000000) {
        if (get_timer_value_us(3) >= 1000000) {
          reset_timer(3);
          LEDS = !LEDS;
        }
      }
      state = DONE;
      break;
    }
    move_both_motors(NORMAL_DUTY_CYCLE, left, right);
    if (sensorDistance < 5) {
      xil_printf("Object %d detected\n\n", objectDetected);
      state = OBJECT_DETECTED;
      *isMoving = true;
      turn_off_left_motor();
      turn_off_right_motor();
    }
    break;


  case OBJECT_DETECTED:
    turn_left(TURN_DISTANCE, isMoving);
    if (*isMoving == false) {
      state = WAIT_TIMER;
      objectDetected++;
      objectCount++;
      xil_printf("object detected, moving to next\n\n");
    }
    reset_timer(4);
    reset_timer(3);
    break;


  case WAIT_TIMER:
    if (get_timer_value_us(3) >= 1000000) {
      read_L1_quad_enc(true);
      read_R1_quad_enc(true);
      state = GO_FORWARD;
      xil_printf("timer done, moving to next\n\n");
    }
    break;


  case DONE:
    *isMoving = false;
    *started = false;
    objectDetected = 0;
    state = GO_FORWARD;
    turn_off_left_motor();
    turn_off_right_motor();
    xil_printf("All Done\n");
    break;
  }
}


void directions(uint16_t distance, _Bool *isMoving, _Bool *started,
                uint8_t switches_value) {
  static uint16_t currentAction = 0;
  static enum { RUN_ACTION, WAIT_TIMER, DONE } state = RUN_ACTION;


  switch (state) {
  case RUN_ACTION:
    if (currentAction >= 3) {
      state = DONE;
      break;
    }
    if (currentAction == 0) {
      drive_straight(DRIVE_DISTANCE, isMoving);
    } else if (currentAction == 1) {
      if (switches_value == 1) {
        turn_left(TURN_DISTANCE, isMoving);
      } else if (switches_value == 2) {
        turn_right(TURN_DISTANCE, isMoving);
      }
    } else if (currentAction == 2) {
      drive_straight(DRIVE_DISTANCE, isMoving);
    }


    if (*isMoving == false) {
      xil_printf("action %d done, moving to next\n\n", currentAction);
      reset_timer(3);
      state = WAIT_TIMER;
    }
    break;


  case WAIT_TIMER:
    if (get_timer_value_us(3) >= 3000000) {
      currentAction++;
      *isMoving = true;
      state = RUN_ACTION;
      xil_printf("timer done, moving to next\n\n");
    }
    break;


  case DONE:
    *isMoving = false;
    *started = false;
    currentAction = 0;
    state = RUN_ACTION;
    turn_off_left_motor();
    turn_off_right_motor();
    xil_printf("All Done\n");
    break;
  }
}


void input_directions(uint16_t distance, _Bool *isMoving, _Bool *started,
                      uint16_t actions[]) {
  static uint16_t currentAction = 0;
  static enum { RUN_ACTION, WAIT_TIMER, DONE } state = RUN_ACTION;


  switch (state) {
  case RUN_ACTION:
    if (currentAction >= 3) {
      state = DONE;
      break;
    }
    if (actions[currentAction] == A) {
      drive_straight(DRIVE_DISTANCE, isMoving);
    } else if (actions[currentAction] == B) {
      turn_left(TURN_DISTANCE, isMoving);
    } else if (actions[currentAction] == C) {
      turn_right(TURN_DISTANCE, isMoving);
    } else if (actions[currentAction] == D) {
      drive_reversed(DRIVE_DISTANCE, isMoving);
    } else if (actions[currentAction] == E) {
      spin_around(SPIN_DISTANCE, isMoving);
    }
    if (*isMoving == false) {
      xil_printf("action %d done, moving to next\n\n", currentAction);
      reset_timer(3);
      state = WAIT_TIMER;
    }
    break;


  case WAIT_TIMER:
    if (get_timer_value_us(3) >= 3000000) {
      currentAction++;
      *isMoving = true;
      state = RUN_ACTION;
      xil_printf("timer done, moving to next\n\n");
    }
    break;


  case DONE:
    *isMoving = false;
    *started = false;
    currentAction = 0;
    state = RUN_ACTION;
    turn_off_left_motor();
    turn_off_right_motor();
    xil_printf("All Done\n");
    break;
  }
}


void spin_around(uint16_t distance, _Bool *isMoving) {
  static _Bool started = false;
  uint32_t left = read_L1_quad_enc(false);
  uint32_t right = read_R1_quad_enc(false);
  if (!started) {
    left = read_L1_quad_enc(true);
    right = read_R1_quad_enc(true);
    JC |= (1 << LEFT1_OFFSET);
    JC &= ~(1 << LEFT2_OFFSET);
    JC |= (1 << RIGHT1_OFFSET);
    JC &= ~(1 << RIGHT2_OFFSET);
    started = true;
  }


  uint32_t targetValue = distance / GoodRotation;
  uint32_t avgEncoder = (left + right) / 2;


  move_left_motor(NORMAL_DUTY_CYCLE);
  move_right_motor(NORMAL_DUTY_CYCLE);
  // Stop condition
  if (avgEncoder > targetValue) {
    turn_off_left_motor();
    turn_off_right_motor();
    *isMoving = false;
    started = false;
    return;
  }
}


void turn_right(uint16_t distance, _Bool *isMoving) {
  static _Bool started = false;
  uint32_t left = read_L1_quad_enc(false);
  uint32_t right = read_R1_quad_enc(false);
  if (!started) {
    left = read_L1_quad_enc(true);
    right = read_R1_quad_enc(true);
    configure_right();
    started = true;
  }


  uint32_t targetValue = distance / GoodRotation;
  uint32_t avgEncoder = (left + right) / 2;


  move_left_motor(NORMAL_DUTY_CYCLE);
  move_right_motor(NORMAL_DUTY_CYCLE);
  // Stop condition
  if (avgEncoder > targetValue + TURN_OFFSET) {
    turn_off_left_motor();
    turn_off_right_motor();
    *isMoving = false;
    started = false;
    return;
  }
}


void turn_left(uint16_t distance, _Bool *isMoving) {
  static _Bool started = false;
  uint32_t left = read_L1_quad_enc(false);
  uint32_t right = read_R1_quad_enc(false);
  if (!started) {
    left = read_L1_quad_enc(true);
    right = read_R1_quad_enc(true);
    configure_left();
    started = true;
  }


  uint32_t targetValue = distance / GoodRotation;
  uint32_t avgEncoder = (left + right) / 2;


  move_left_motor(NORMAL_DUTY_CYCLE);
  move_right_motor(NORMAL_DUTY_CYCLE);
  // Stop condition
  if (avgEncoder > targetValue + TURN_OFFSET) {
    turn_off_left_motor();
    turn_off_right_motor();
    *isMoving = false;
    started = false;
    return;
  }
}


void drive_reversed(uint16_t distance, _Bool *isMoving) {
  static _Bool started = false;
  uint32_t left = read_L1_quad_enc(false);
  uint32_t right = read_R1_quad_enc(false);
  if (!started) {
    left = read_L1_quad_enc(true);
    right = read_R1_quad_enc(true);
    reverse_motors();
    started = true;
  }
  uint32_t targetValue = distance / GoodRotation;
  uint32_t avgEncoder = (left + right) / 2;
  move_both_motors(NORMAL_DUTY_CYCLE, left, right);


  // Stop condition
  if (avgEncoder > targetValue) {
    turn_off_left_motor();
    turn_off_right_motor();
    *isMoving = false;
    started = false;
    return;
  }
}
void drive_straight(uint16_t distance, _Bool *isMoving) {
  static _Bool started = false;
  uint32_t left = read_L1_quad_enc(false);
  uint32_t right = read_R1_quad_enc(false);
  if (!started) {
    left = read_L1_quad_enc(true);
    right = read_R1_quad_enc(true);
    configure_motors();
    started = true;
  }


  uint32_t targetValue = distance / GoodRotation;
  uint32_t avgEncoder = (left + right) / 2;


  move_both_motors(NORMAL_DUTY_CYCLE, left, right);
  // Stop condition
  if (avgEncoder > targetValue) {
    turn_off_left_motor();
    turn_off_right_motor();
    *isMoving = false;
    started = false;
    return;
  }
}


void move_both_motors(uint8_t duty_cycle, uint32_t left_quad_enc_value,
                      uint32_t right_quad_enc_value) {
  int32_t correction =
      ((int32_t)left_quad_enc_value - (int32_t)right_quad_enc_value) / 2;


  int32_t left_duty_cycle = duty_cycle - correction;
  int32_t right_duty_cycle = duty_cycle + correction;


  left_duty_cycle = duty_cycle - correction;
  right_duty_cycle = duty_cycle + correction;


  if (left_duty_cycle > 100) {
    left_duty_cycle = 100;
  }
  if (right_duty_cycle > 100) {
    right_duty_cycle = 100;
  }
  if (left_duty_cycle < 0) {
    left_duty_cycle = 0;
  }
  if (right_duty_cycle < 0) {
    right_duty_cycle = 0;
  }
  move_left_motor((uint8_t)left_duty_cycle);
  move_right_motor((uint8_t)right_duty_cycle);
}


void configure_ultrasonic_sensor() {
  JB_DDR &= ~(1 << TRIG_OFFSET);
  JB_DDR |= (1 << ECHO_OFFSET);
}


void set_trig_pin() { JB |= (1 << TRIG_OFFSET); }
void clear_trig_pin() { JB &= ~(1 << TRIG_OFFSET); }
_Bool read_echo_pin() { return JB & (1 << ECHO_OFFSET); }


uint16_t read_ultrasonic_sensor() {


  static uint16_t distance = 0;


  static enum { SEND_TRIG, WAIT_FOR_ECHO, COUNT_ECHO_DURATION, COOLDOWN } state;


  switch (state) {
  case SEND_TRIG:
    //—---------------ENTER CODE HERE—----------------
    // Generate a 10 us pulse on the trigger pin,
    // then switch to the WAIT_FOR_ECHO state
    //—-----------------------------------------------
    set_trig_pin();
    reset_timer(0);
    while (get_timer_value_us(0) < 10) {
    };
    clear_trig_pin();
    reset_timer(0);
    state = WAIT_FOR_ECHO;
    break;


  case WAIT_FOR_ECHO:
    //—---------------ENTER CODE HERE—----------------
    // If the echo signal goes high, reset a timer
    // and move to the COUNT_ECHO_DURATION state.
    // If timeout is reached, go to the COOLDOWN state.
    // Otherwise, stay in this state.
    //—-----------------------------------------------
    if (read_echo_pin() == 1) {
      reset_timer(0);
      state = COUNT_ECHO_DURATION;
    } else if (get_timer_value_us(0) >= TIMEOUT) {
      state = COOLDOWN;
    } else {
      state = WAIT_FOR_ECHO;
    }
    break;


  case COUNT_ECHO_DURATION:
    //—---------------ENTER CODE HERE—----------------
    // If the echo pin goes low, calculate the distance
    // in inches using the formula from the datasheet,
    // update the distance variable, then go to COOLDOWN.
    // If timeout is reached, just go to COOLDOWN.
    // Otherwise, stay in this state.
    //—-----------------------------------------------
    if (read_echo_pin() == 0) {
      distance = get_timer_value_us(0) / 148;
      state = COOLDOWN;
    } else if (get_timer_value_us(0) >= TIMEOUT) {
      state = COOLDOWN;
    } else {
      state = COUNT_ECHO_DURATION;
    }
    break;


  case COOLDOWN:
    // stay in this state for the remainder of the 100 ms measurement cycle
    if (get_timer_value_us(7) >= 100000) {
      state = SEND_TRIG;
      reset_timer(7);
    }
    break;
  }


  return distance;
}


void update_sseg(uint8_t segment_data[4]) {
  static uint8_t anode_count;


  anode_count++;
  if (anode_count == 4) {
    anode_count = 0;
  }


  switch (anode_count) {
  case 0:
    SEVEN_SEG = segment_data[0];
    ANODES = 0b1110;
    break;
  case 1:
    SEVEN_SEG = segment_data[1];
    ANODES = 0b1101;
    break;
  case 2:
    SEVEN_SEG = segment_data[2];
    ANODES = 0b1011;
    break;
  case 3:
    SEVEN_SEG = segment_data[3];
    ANODES = 0b0111;
    break;
  }
}


void configure_timers() {
  // Configure all timer Control and Status Registers and initialize
  // their counters to 0
  for (int timer_number = 0; timer_number < 8; timer_number++) {
    uint32_t *timer_base_address = ITP(TIMERS[timer_number]);
    uint32_t *tlr = timer_base_address + TLR_OFFSET;
    uint32_t *tcsr = timer_base_address + TCSR_OFFSET;
    *(tlr) = 0x00000000;
    *(tcsr) = 0b010010010001;
  }
}


void reset_timer(uint8_t timer_number) {
  // Configure the Control and Status Register to reset the specified timer
  if (timer_number > 7) {
    return;
  }
  uint32_t *timer_base_address = ITP(TIMERS[timer_number]);
  volatile uint32_t *tcsr = timer_base_address + TCSR_OFFSET;


  *tcsr &= ~(1 << 7);
  *tcsr |= 1 << 5;
  *tcsr &= ~(1 << 5);
  *tcsr |= 1 << 7;
}


uint32_t get_timer_value_us(uint8_t timer_number) {
  // Get the value in the Timer Counter Register and convert to microseconds
  if (timer_number > 7) {
    return 0;
  }
  uint32_t *timer_base_address = ITP(TIMERS[timer_number]);
  volatile uint32_t *tcr = timer_base_address + TCR_OFFSET;
  return (*tcr) / 100;
}


//—---------------FROM LAB 6—----------------


void configure_motors() {
  //—---------------enter code here—----------------
  // Set PMOD JC to be all output
  // Set PMOD JA to be all input
  //—-----------------------------------------------
  JC_DDR = 0x00;
  JA_DDR = 0xFF;
  // Set the left motor to move the robot forward
  // (the wheels are at the back)
  JC |= (1 << LEFT1_OFFSET);
  JC &= ~(1 << LEFT2_OFFSET);


  //—---------------enter code here—----------------
  // Set the right motor to also move the robot forward
  //—-----------------------------------------------
  JC |= (1 << RIGHT2_OFFSET);
  JC &= ~(1 << RIGHT1_OFFSET);
}
void configure_left() {
  JC |= (1 << LEFT1_OFFSET);
  JC &= ~(1 << LEFT2_OFFSET);
  JC |= (1 << RIGHT1_OFFSET);
  JC &= ~(1 << RIGHT2_OFFSET);
}


void configure_right() {
  JC |= (1 << LEFT2_OFFSET);
  JC &= ~(1 << LEFT1_OFFSET);
  JC |= (1 << RIGHT2_OFFSET);
  JC &= ~(1 << RIGHT1_OFFSET);
}


void reverse_motors() {
  // Set the motors to move the robot backward
  // (the wheels are at the back)
  JC |= (1 << LEFT2_OFFSET);
  JC &= ~(1 << LEFT1_OFFSET);


  JC |= (1 << RIGHT1_OFFSET);
  JC &= ~(1 << RIGHT2_OFFSET);
}


void turn_on_left_motor() { JC |= (1 << L_PWM_OFFSET); }


void turn_off_left_motor() {
  //—---------------enter code here—----------------
  // Set the left PWM pin low
  //—-----------------------------------------------
  JC &= ~(1 << L_PWM_OFFSET);
}


void turn_on_right_motor() {
  //—---------------enter code here—----------------
  // Set the right PWM pin high
  //—-----------------------------------------------
  JC |= (1 << R_PWM_OFFSET);
}


void turn_off_right_motor() {
  //—---------------enter code here—----------------
  // Set the right PWM pin low
  //—-----------------------------------------------
  JC &= ~(1 << R_PWM_OFFSET);
}


void move_motors_with_pwm(uint8_t duty_cycle) {
  static uint8_t pwm_counter = 0;


  //—---------------enter code here—----------------
  // Increment the PWM counter and reset it
  // when it reaches DUTY_CYCLE_MAX.
  //
  // If the PWM counter is less than the duty cycle,
  // turn the motors on.
  // Otherwise turn the motors off.
  //—-----------------------------------------------
  if (pwm_counter < DUTY_CYCLE_MAX) {
    pwm_counter++;
  } else {
    pwm_counter = 0;
  }


  if (pwm_counter < duty_cycle) {
    turn_on_left_motor();
    turn_on_right_motor();
  } else {
    turn_off_left_motor();
    turn_off_right_motor();
  }
}
void move_right_motor(uint8_t duty_cycle) {
  static uint8_t pwm_counter = 0;


  if (pwm_counter < DUTY_CYCLE_MAX) {
    pwm_counter++;
  } else {
    pwm_counter = 0;
  }


  if (pwm_counter < duty_cycle) {
    turn_on_right_motor();
  } else {
    turn_off_right_motor();
  }
}
void move_left_motor(uint8_t duty_cycle) {
  static uint8_t pwm_counter = 0;


  if (pwm_counter < DUTY_CYCLE_MAX) {
    pwm_counter++;
  } else {
    pwm_counter = 0;
  }


  if (pwm_counter < duty_cycle) {
    turn_on_left_motor();
  } else {
    turn_off_left_motor();
  }
}
uint32_t read_L1_quad_enc(_Bool reset) {
  static uint32_t cnt = 0;
  static _Bool quad_enc_last_state = 0;
  if (reset) {
    cnt = 0;
  }
  if ((quad_enc_last_state == 0) && (JA & (1 << L1_QUAD_ENC_OFFSET))) {
    cnt++;
  }
  quad_enc_last_state = JA & (1 << L1_QUAD_ENC_OFFSET);
  return cnt;
}


uint32_t read_R1_quad_enc(_Bool reset) {
  static uint32_t cnt = 0;
  static _Bool quad_enc_last_state = 0;
  if (reset) {
    cnt = 0;
  }
  if ((quad_enc_last_state == 0) && (JA & (1 << R1_QUAD_ENC_OFFSET))) {
    cnt++;
  }
  quad_enc_last_state = JA & (1 << R1_QUAD_ENC_OFFSET);
  return cnt;
}


// Software delay functions


void delay_ms(uint32_t ms) {
  const uint32_t ONE_MS_TOP = 7700;
  for (volatile uint32_t t = 0; t < ms; t++) {
    for (volatile uint32_t count = 0; count < ONE_MS_TOP; count++)
      ;
  }
}


void delay_us(uint32_t us) {
  const uint32_t ONE_US_TOP = 8;
  for (volatile uint32_t t = 0; t < us; t++) {
    for (volatile uint32_t count = 0; count < ONE_US_TOP; count++)
      ;
  }
}


// Functions to interface with buttons


_Bool btnU_is_pressed() {
  static _Bool current_value = false, previous_value = false;
  previous_value = current_value;
  current_value = BUTTONS & (1 << BTNU_OFFSET);
  return (current_value && !previous_value);
}


_Bool btnD_is_pressed() {
  //—---------------enter code here—----------------
  // Detect when the down button is pressed, using a pulser
  //—-----------------------------------------------
  static _Bool current_value = false, previous_value = false;
  previous_value = current_value;
  current_value = BUTTONS & (1 << BTND_OFFSET);
  return (current_value && !previous_value);
}


_Bool btnL_is_pressed() {
  //—---------------enter code here—----------------
  // Detect when the left button is pressed, using a pulser
  //—-----------------------------------------------
  static _Bool current_value = false, previous_value = false;
  previous_value = current_value;
  current_value = BUTTONS & (1 << BTNL_OFFSET);
  return (current_value && !previous_value);
}


_Bool btnR_is_pressed() {
  //—---------------enter code here—----------------
  // Detect when the right button is pressed, using a pulser
  //—-----------------------------------------------
  static _Bool current_value = false, previous_value = false;
  previous_value = current_value;
  current_value = BUTTONS & (1 << BTNR_OFFSET);
  return (current_value && !previous_value);
}


_Bool btnC_is_pressed() {
  //—---------------enter code here—----------------
  // Detect when the center button is pressed, using a pulser
  //—-----------------------------------------------
  static _Bool current_value = false, previous_value = false;
  previous_value = current_value;
  current_value = BUTTONS & (1 << BTNC_OFFSET);
  return (current_value && !previous_value);
}
