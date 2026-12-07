// OLED Driver
//
// SparkFun Qwiic OLED 1.3in: 128x64 pixels with an SSD1306 controller
// Draws eyes that react to the light level

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "oled.h"

// Screen size in pixels. The SSD1306 splits the screen into 8 pages,
// each page is a strip 8 pixels tall across the whole screen (datasheet 8.7)
#define OLED_WIDTH   128
#define OLED_HEIGHT  64
#define OLED_PAGES   8

// The first byte of every I2C write tells the SSD1306 what the rest of the bytes are (datasheet 8.1.5.2)
#define CONTROL_CMD   0x00  // commands
#define CONTROL_DATA  0x40  // pixels for the screen

// Light levels (lux) where the eyes change. Tune these using the printed light values
#define BRIGHT_LUX      1000.0f   // brighter than this -> eyes slightly closed
#define TOO_BRIGHT_LUX  10000.0f  // brighter than this -> eyes squeezed shut

// Where the eyes are drawn on the screen
#define LEFT_EYE_X   32
#define RIGHT_EYE_X  96
#define EYE_Y        32
#define EYE_RADIUS   24

#define EYE_PIXELS_PER_UNIT  3.0f
#define EYE_MAX_SHIFT        8

static int eye_dy = 0;

extern float theta;

// Eye expressions
typedef enum {
  EYES_OPEN,    // dark or regular light
  EYES_SQUINT,  // bright
  EYES_CLOSED,  // too bright
} eyes_t;

// Pointer to an initialized I2C instance to use for transactions
static const nrf_twi_mngr_t* i2c_manager = NULL;

// Copy of the screen's pixels. We draw here first, then send it to the OLED.
// Each byte is a column of 8 pixels in a page, bit 0 is the top pixel (datasheet 8.7)
static uint8_t screen[OLED_PAGES][OLED_WIDTH];

// Eyes currently on the screen
static eyes_t current_eyes;

// Helper function to send bytes to the OLED in one I2C write
// The first byte must be CONTROL_CMD or CONTROL_DATA. Returns false if the write failed
static bool i2c_write(uint8_t* data, uint8_t len) {
  nrf_twi_mngr_transfer_t const write_transfer[] = {
    NRF_TWI_MNGR_WRITE(OLED_ADDRESS, data, len, 0),
  };
  ret_code_t result = nrf_twi_mngr_perform(i2c_manager, NULL, write_transfer, 1, NULL);
  if (result != NRF_SUCCESS) {
    printf("OLED I2C write failed! Error: %lX\n", result);
    return false;
  }
  return true;
}

// Send the screen copy to the OLED, one page at a time
// Takes about 25 ms, so only call it when the picture changes
static void send_screen(void) {
  for (uint8_t page = 0; page < OLED_PAGES; page++) {
    // Move the OLED's write position to the start of this page:
    // 0xB0 + page picks the page, 0x00 and 0x10 set the column to 0 (datasheet 10.1.1, 10.1.2, 10.1.13)
    uint8_t position[] = {CONTROL_CMD, 0xB0 + page, 0x00, 0x10};
    if (!i2c_write(position, sizeof(position))) {
      return;  // OLED isn't answering, stop so error prints don't hold up the balance loop
    }

    // Send the 128 bytes of pixels for this page
    uint8_t pixels[OLED_WIDTH + 1];
    pixels[0] = CONTROL_DATA;
    memcpy(&pixels[1], screen[page], OLED_WIDTH);
    i2c_write(pixels, sizeof(pixels));
  }
}

// Turn one pixel on or off in the screen copy
static void set_pixel(int x, int y, bool on) {
  if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT) {
    return;  // off the screen
  }
  if (on) {
    screen[y / 8][x] |= (1 << (y % 8));
  } else {
    screen[y / 8][x] &= ~(1 << (y % 8));
  }
}

// Draw a filled circle centered at (cx, cy)
static void fill_circle(int cx, int cy, int r, bool on) {
  for (int y = -r; y <= r; y++) {
    for (int x = -r; x <= r; x++) {
      // "+ r" rounds off the edge so the circle has no single-pixel bumps
      if (x * x + y * y <= r * r + r) {
        set_pixel(cx + x, cy + y, on);
      }
    }
  }
}

// Draw a filled rectangle with its top left corner at (x0, y0)
static void fill_rect(int x0, int y0, int width, int height, bool on) {
  for (int y = y0; y < y0 + height; y++) {
    for (int x = x0; x < x0 + width; x++) {
      set_pixel(x, y, on);
    }
  }
}

// Draw a thick line from (x0, y0) to (x1, y1) by drawing a dot at every step along it
// (dots of radius 3 make the line 7 pixels thick)
static void draw_line(int x0, int y0, int x1, int y1) {
  int steps = abs(x1 - x0) > abs(y1 - y0) ? abs(x1 - x0) : abs(y1 - y0);
  for (int i = 0; i <= steps; i++) {
    fill_circle(x0 + (x1 - x0) * i / steps, y0 + (y1 - y0) * i / steps, 3, true);
  }
}

// Draw a big round eye with a shine on it
static void draw_round_eye(int x,int y) {
  fill_circle(x,y,EYE_RADIUS,true);

  // Two dark spots that look like light reflecting off the eye
  fill_circle(x + 8,y - 8,7,false);
  fill_circle(x - 9,y + 9,3,false);
}

// Clear the screen copy and draw the eyes into it
static void draw_eyes(eyes_t eyes) {
  memset(screen, 0, sizeof(screen));

  int y = EYE_Y + eye_dy;

  if (eyes == EYES_OPEN) {
    draw_round_eye(LEFT_EYE_X,y);
    draw_round_eye(RIGHT_EYE_X,y);
  } else if (eyes == EYES_SQUINT) {
    // Round eyes with eyelids covering the top half
    draw_round_eye(LEFT_EYE_X,y);
    draw_round_eye(RIGHT_EYE_X,y);
    fill_rect(0,0,OLED_WIDTH,y,false);
  } else {
    // Eyes squeezed shut, drawn as "> <"
    draw_line(LEFT_EYE_X - 12,y - 12,LEFT_EYE_X + 12,y);
    draw_line(LEFT_EYE_X - 12,y + 12,LEFT_EYE_X + 12,y);
    draw_line(RIGHT_EYE_X + 12,y - 12,RIGHT_EYE_X - 12,y);
    draw_line(RIGHT_EYE_X + 12,y + 12,RIGHT_EYE_X - 12,y);
  }
}

// i2c - pointer to already initialized and enabled twim instance
void oled_init(const nrf_twi_mngr_t* i2c) {
  i2c_manager = i2c;

  // Setup commands from the SSD1306 datasheet (Software Initialization Flow Chart in the app note).
  // The values for this 128x64 screen are the ones SparkFun's library uses for this board.
  // If the eyes show up upside down on the robot, change 0xA1 to 0xA0 and 0xC8 to 0xC0
  uint8_t setup[] = {
    CONTROL_CMD,
    0xAE,        // display off while we set it up
    0xD5, 0x80,  // display clock divide ratio / oscillator frequency
    0xA8, 0x3F,  // multiplex ratio: 64 rows
    0xD3, 0x00,  // display offset: none
    0x40,        // display start line: 0
    0x8D, 0x14,  // turn on the charge pump (makes the high voltage the OLED needs)
    0x20, 0x02,  // page addressing mode
    0xA6,        // normal display: a 1 bit turns a pixel on
    0xA4,        // show what is in the screen memory
    0xA1,        // flip left/right
    0xC8,        // flip up/down
    0xDA, 0x12,  // COM pins setup for this 128x64 screen
    0x81, 0xCF,  // contrast (brightness)
    0xD9, 0xF1,  // pre-charge period
    0xDB, 0x40,  // VCOMH deselect level
    0x2E,        // scrolling off
    0xAF,        // display on
  };
  i2c_write(setup, sizeof(setup));

  // Start with the open eyes
  current_eyes = EYES_OPEN;
  draw_eyes(current_eyes);
  send_screen();
}

void oled_update_eyes(float lux) {
  // Pick the eyes for this light level
  eyes_t eyes = EYES_OPEN;
  if (lux > TOO_BRIGHT_LUX) {
    eyes = EYES_CLOSED;
  } else if (lux > BRIGHT_LUX) {
    eyes = EYES_SQUINT;
  }

  int shift = (int)(theta * EYE_PIXELS_PER_UNIT);
  if (shift > EYE_MAX_SHIFT) shift = EYE_MAX_SHIFT;
  if (shift < -EYE_MAX_SHIFT) shift = -EYE_MAX_SHIFT;

  if (eyes == current_eyes && shift == eye_dy) {
    return;
  }

  // Only redraw when the eyes change, since sending the screen holds up the balance loop for ~25 ms
  // if (eyes == current_eyes) {
  //   return;
  // }

  current_eyes = eyes;
  eye_dy = shift;
  draw_eyes(eyes);
  send_screen();
}