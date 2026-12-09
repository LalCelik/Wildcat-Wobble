// Sound effects on the micro:bit speaker
//   pushed -> robot scream
//   falls  -> funny power down
//   else   -> quiet
//
// Plays real sound clips (converted by convert_sounds.py into sound_clips.c).
// The speaker is driven by PWM1 (the motors use PWM0):
//   - the PWM runs at 62.5 kHz (too high to hear), and its duty cycle is the
//     audio sample, so the speaker follows the average = the sound wave
//   - each sample is held for 4 PWM periods -> 15625 samples per second
//   - the PWM can only read from RAM, so it plays two RAM buffers back to back
//     forever, and every time it finishes one we refill it with the next
//     samples of the clip (or silence) in the PWM interrupt
// Nothing here blocks the control loop.

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "nrfx_pwm.h"
#include "microbit_v2.h"
#include "sound.h"
#include "sound_clips.h"

// ---------- tuning ----------

// Angle the robot balances at (theta_goal in pid.c), tilt is measured from here
#define UPRIGHT_ANGLE 2.0f
// Counted as upright again (after falling) once it's within this many degrees
#define UPRIGHT_RANGE 5.0f

// Fallen over: the motors give up at 30 deg in main.c, so power down there too
#define FALL_ANGLE 30.0f

// Pushed: tilting faster than this (deg/s)...
#define PUSH_RATE 80.0f
// ...or a jolt: total acceleration this far from the normal 1 g (in g)
#define PUSH_ACCEL 0.4f
// ...for this many ticks in a row (one noisy reading isn't a push)
#define PUSH_TICKS 2 // 10 ms

// Don't listen for pushes for this long after standing up or after a scream,
// so being stood up / the same push doesn't set it off again
#define ARM_TICKS 200 // 1 s

// 256 is full volume, 128 is half, ...
#define VOLUME 256

// ---------- PWM audio player ----------

// 16 MHz / 256 = 62.5 kHz PWM, duty 0..256
#define PWM_TOP 256
#define PWM_MID (PWM_TOP / 2) // duty of a "zero" audio sample
// Each sample is played 1 + 3 times -> 62.5 kHz / 4 = 15625 Hz (matches CLIP_SAMPLE_RATE)
#define SAMPLE_REPEATS 3
// 256 samples = 16 ms per buffer
#define BUFFER_LEN 256
// Same trick as motor.c: bit 15 set means the output is high for the first `value` ticks
#define PWM_POLARITY (1 << 15)
// Higher priority (lower number) than app_timer (6), so slow OLED / printf work
// in the timer callbacks can't make us refill a buffer late and glitch
#define SOUND_IRQ_PRIORITY 5

typedef enum {
  CLIP_NONE = 0,
  CLIP_SCREAM,
  CLIP_POWER_DOWN,
  NUM_CLIPS,
} clip_id_t;

typedef struct {
  const int8_t* samples;
  uint32_t length;
} clip_t;

static const clip_t clips[NUM_CLIPS] = {
  [CLIP_SCREAM] = {clip_scream, CLIP_SCREAM_LENGTH},
  [CLIP_POWER_DOWN] = {clip_power_down, CLIP_POWER_DOWN_LENGTH},
};

static const nrfx_pwm_t SPEAKER_PWM = NRFX_PWM_INSTANCE(1);

// Must live in RAM, the PWM reads it with DMA
static nrf_pwm_values_common_t buffers[2][BUFFER_LEN];

static nrf_pwm_sequence_t sequences[2] = {
  {.values.p_common = buffers[0], .length = BUFFER_LEN, .repeats = SAMPLE_REPEATS, .end_delay = 0},
  {.values.p_common = buffers[1], .length = BUFFER_LEN, .repeats = SAMPLE_REPEATS, .end_delay = 0},
};

// Talking between tilt_sound (timer) and the PWM interrupt, which can interrupt it.
// Each side only writes its own 32-bit word (one write, can't be half-done):
//   command = (id << 8) | clip   written by tilt_sound, a new id = "do this now"
//   status  = (id << 8) | clip   written by the interrupt, what it's playing for command id
static volatile uint32_t command = 0;
static volatile uint32_t status = 0;
static uint32_t next_id = 0;

// Interrupt only
static uint32_t seen_id = 0;
static clip_id_t playing = CLIP_NONE;
static uint32_t pos = 0; // next sample of the playing clip
static int32_t dc = 0;   // average duty, slides 0 <-> PWM_MID so starting/stopping doesn't click

static void fill_buffer(nrf_pwm_values_common_t* buf) {
  uint32_t cmd = command;
  if ((cmd >> 8) != seen_id) {
    seen_id = cmd >> 8;
    playing = (clip_id_t)(cmd & 0xFF);
    pos = 0;
  }

  for (int i = 0; i < BUFFER_LEN; i++) {
    // silence = pin low (no current through the speaker), sound = wave around 50% duty
    int32_t target = (playing == CLIP_NONE) ? 0 : PWM_MID;
    if (dc < target) dc++;
    else if (dc > target) dc--;

    int32_t out = dc;
    if (playing != CLIP_NONE) {
      out += (int32_t)clips[playing].samples[pos] * VOLUME / 256;
      if (++pos >= clips[playing].length) {
        playing = CLIP_NONE; // clips play once
      }
    }

    if (out < 0) out = 0;
    if (out > PWM_TOP) out = PWM_TOP;
    buf[i] = (uint16_t)out | PWM_POLARITY;
  }

  status = (seen_id << 8) | playing;
}

static void pwm_handler(nrfx_pwm_evt_type_t event) {
  // the PWM just finished this buffer and moved on to the other one
  if (event == NRFX_PWM_EVT_END_SEQ0) {
    fill_buffer(buffers[0]);
  } else if (event == NRFX_PWM_EVT_END_SEQ1) {
    fill_buffer(buffers[1]);
  }
}

// Start playing a clip from the top (CLIP_NONE = stop), takes effect within 16 ms
static void play(clip_id_t clip) {
  next_id = (next_id + 1) & 0xFFFFFF;
  command = (next_id << 8) | clip;
}

// True once the interrupt has picked up the last play() and that clip is over
static bool clip_finished(void) {
  return status == ((next_id << 8) | CLIP_NONE);
}

// ---------- sound state ----------

typedef enum {
  SOUND_QUIET,  // standing, listening for pushes
  SOUND_SCREAM, // got pushed, screaming
  SOUND_DOWN,   // fell over, power down plays once, then quiet until stood back up
} sound_state_t;

// Start as DOWN (without playing anything) so it stays quiet if it's switched
// on lying down, it starts listening once it's held upright
static sound_state_t state = SOUND_DOWN;
static int arm_ticks = 0;  // ticks since standing up / last scream
static int push_ticks = 0; // ticks in a row that look like a push

void sound_init(void) {
  nrfx_pwm_config_t config = {
    .output_pins = {SPEAKER_OUT, NRFX_PWM_PIN_NOT_USED, NRFX_PWM_PIN_NOT_USED, NRFX_PWM_PIN_NOT_USED},
    .irq_priority = SOUND_IRQ_PRIORITY,
    .base_clock = NRF_PWM_CLK_16MHz,
    .count_mode = NRF_PWM_MODE_UP,
    .top_value = PWM_TOP,
    .load_mode = NRF_PWM_LOAD_COMMON,
    .step_mode = NRF_PWM_STEP_AUTO,
  };
  nrfx_pwm_init(&SPEAKER_PWM, &config, pwm_handler);

  fill_buffer(buffers[0]);
  fill_buffer(buffers[1]);

  // play buffer 0, buffer 1, 0, 1, ... forever, telling us each time one finishes
  nrfx_pwm_complex_playback(&SPEAKER_PWM, &sequences[0], &sequences[1], 1,
                            NRFX_PWM_FLAG_LOOP | NRFX_PWM_FLAG_SIGNAL_END_SEQ0 |
                            NRFX_PWM_FLAG_SIGNAL_END_SEQ1 | NRFX_PWM_FLAG_NO_EVT_FINISHED);
}

void tilt_sound(float theta, float theta_dot, float accel_g) {
  float tilt = fabsf(theta - UPRIGHT_ANGLE);
  bool fallen = tilt >= FALL_ANGLE;

  bool jolt = (fabsf(theta_dot) > PUSH_RATE) || (fabsf(accel_g - 1.0f) > PUSH_ACCEL);
  push_ticks = jolt ? push_ticks + 1 : 0;

  switch (state) {
    case SOUND_QUIET:
      if (fallen) {
        state = SOUND_DOWN;
        play(CLIP_POWER_DOWN);
      } else if (arm_ticks < ARM_TICKS) {
        arm_ticks++; // still settling, ignore pushes
      } else if (push_ticks >= PUSH_TICKS) {
        state = SOUND_SCREAM;
        play(CLIP_SCREAM);
      }
      break;

    case SOUND_SCREAM:
      if (fallen) {
        // pushed over, cut the scream and power down
        state = SOUND_DOWN;
        play(CLIP_POWER_DOWN);
      } else if (clip_finished()) {
        state = SOUND_QUIET;
        arm_ticks = 0;
      }
      break;

    case SOUND_DOWN:
      // power down plays to the end, then quiet while it's lying there,
      // until someone stands it back up
      if (tilt < UPRIGHT_RANGE) {
        state = SOUND_QUIET;
        arm_ticks = 0;
        play(CLIP_NONE);
      }
      break;
  }
}
