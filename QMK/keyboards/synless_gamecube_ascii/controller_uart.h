#pragma once

#include <stdbool.h>
#include <stdint.h>

void controller_uart_init(void);
void controller_uart_task(void);
void controller_uart_set_fn(bool pressed);
void controller_uart_request_state(void);

// Synchronized JOY_BTN state in QMK mode; mapped to middle mouse click.
bool controller_uart_joy_button_pressed(void);
bool controller_uart_key_pressed(uint16_t keycode);
void controller_uart_physical_key_event(uint16_t keycode, bool pressed);

void controller_uart_toggle_mode(void);
// Request the Arduino / U1 Caterina bootloader over Serial1 UART.
void controller_uart_request_u1_bootloader(void);

// Startup/restart synchronization uses GET,MODE and MODE,ACK internally.
// Both MCUs must run matching 115200-baud firmware.
