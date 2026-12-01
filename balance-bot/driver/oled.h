#pragma once

#include "stdint.h"
#include "nrf_twi_mngr.h"


// I2C address for the OLED (0x3D by default, 0x3C if the address jumper on the back is soldered)
static const uint8_t OLED_ADDRESS = 0x3D;

// Set up the OLED and show the open eyes
//
// i2c - pointer to already initialized and enabled twim instance
void oled_init(const nrf_twi_mngr_t* i2c);

// Show eyes that react to the light level (lux from light_read_lux)
//   dark or regular -> big round eyes
//   bright          -> eyes slightly closed
//   too bright      -> eyes squeezed shut
void oled_update_eyes(float lux);
