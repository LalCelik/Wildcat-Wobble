// Sound effects on the micro:bit speaker: scream when pushed, power down when it falls
#pragma once

#include <stdint.h>

// Set up PWM1 on the built-in speaker to play the clips in sound_clips.c (starts silent)
// Call once in main before the timers start
void sound_init(void);

// Update the sound, call every control loop tick (every 5 ms)
//   pushed (sudden tilt rate or jolt) -> robot scream
//   fallen over (past 30 deg)         -> funny power down, then quiet while it lies down
//   otherwise                         -> quiet
//
// theta     - filtered tilt angle in degrees
// theta_dot - tilt rate in degrees per second
// accel_g   - total acceleration in g (about 1 when sitting still)
void tilt_sound(float theta, float theta_dot, float accel_g);
