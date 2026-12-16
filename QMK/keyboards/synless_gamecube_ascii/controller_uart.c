#include "controller_uart.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "quantum.h"
#include "host.h"
#include "uart.h"

#define CONTROLLER_BAUD 500000UL
#define CONTROLLER_LINE_SIZE 32
#define CONTROLLER_SNAPSHOT_TIMEOUT_MS 250
#define CONTROLLER_SNAPSHOT_RETRY_MS 1000
#define CONTROLLER_MODE_SYNC_INTERVAL_MS 1000
#define CONTROLLER_FN_SYNC_INTERVAL_MS 100

// Left joystick mouse (QMK mode only).
#define CONTROLLER_MOUSE_INTERVAL_MS 10
#define CONTROLLER_MOUSE_DEADZONE 60
#define CONTROLLER_MOUSE_MAX_INPUT 512
#define CONTROLLER_MOUSE_MAX_STEP 30
#define CONTROLLER_MOUSE_STALE_MS 250

// C-stick analog scrolling (QMK mode only).
#define CONTROLLER_SCROLL_INTERVAL_MS 80
#define CONTROLLER_SCROLL_DEADZONE 40
#define CONTROLLER_SCROLL_MAX_INPUT 511
#define CONTROLLER_SCROLL_MAX_STEP 3

// U2 is authoritative for the controller operating mode.
typedef enum {
    CONTROLLER_MODE_QMK = 0,
    CONTROLLER_MODE_XINPUT
} controller_mode_t;

static controller_mode_t controller_mode = CONTROLLER_MODE_QMK;
static bool controller_mode_sync_pending = true;
static uint32_t controller_mode_last_sync_at = 0;
static bool controller_fn_last_state = false;
static bool controller_fn_sync_pending = true;
static uint32_t controller_fn_last_sync_at = 0;
static int16_t mouse_lx = 0;
static int16_t mouse_ly = 0;
static uint32_t mouse_last_sample_at = 0;
static uint32_t mouse_last_report_at = 0;
static bool mouse_has_sample = false;
// HID buttons for GameCube A/B/X/Y (only sent by U2 in QMK mode).
static uint8_t controller_mouse_buttons = 0;
// U1 reports joystick values only when they change. Keep the last C-stick
// position so scrolling continues until the stick returns to center.
static int16_t scroll_rx = 0;
static int16_t scroll_ry = 0;
static uint32_t scroll_last_report_at = 0;

static char line_buffer[CONTROLLER_LINE_SIZE];
static uint8_t line_length = 0;
static bool discard_line = false;

typedef struct {
    const char *name;
    uint16_t keycode;
    bool pressed;
    bool physical_pressed;
} controller_button_t;

static controller_button_t controller_buttons[] = {
    {"UP", KC_UP, false, false},
    {"DOWN", KC_DOWN, false, false},
    {"LEFT", KC_LEFT, false, false},
    {"RIGHT", KC_RGHT, false, false},
    {"START", KC_MPLY, false, false},
    {"A", KC_A, false, false},
    {"B", KC_B, false, false},
    {"X", KC_X, false, false},
    {"Y", KC_Y, false, false},
    {"Z", KC_Z, false, false},
    {"L", KC_L, false, false},
    {"R", KC_R, false, false},
};

#define CONTROLLER_BUTTON_COUNT (sizeof(controller_buttons) / sizeof(controller_buttons[0]))
#define CONTROLLER_ALL_BUTTONS_MASK ((uint16_t)((1UL << CONTROLLER_BUTTON_COUNT) - 1UL))

static const char *const controller_analog_names[] = {
    "LX", "LY", "RX", "RY", "LT", "RT"
};

#define CONTROLLER_ANALOG_COUNT (sizeof(controller_analog_names) / sizeof(controller_analog_names[0]))
#define CONTROLLER_ALL_ANALOG_MASK ((uint8_t)((1UL << CONTROLLER_ANALOG_COUNT) - 1UL))

static bool snapshot_active = false;
static bool snapshot_buttons[CONTROLLER_BUTTON_COUNT];
static uint16_t snapshot_received_mask = 0;
static uint8_t snapshot_analog_received_mask = 0;
static uint32_t snapshot_started_at = 0;
static uint32_t snapshot_last_request_at = 0;
static bool snapshot_request_pending = true;
static bool snapshot_request_in_flight = false;
static bool snapshot_ignored = false;
static uint32_t snapshot_ignored_at = 0;
static bool snapshot_synchronized = false;

// Declared before controller_uart_task(), where it is called.
static void controller_uart_send_mode(void);

// Parse U1's signed calibrated left-stick and C-stick axes (-512..+511).
static void controller_mouse_receive_analog(const char *line) {
    const bool is_lx = strncmp(line, "ANA,LX,", 7) == 0;
    const bool is_ly = strncmp(line, "ANA,LY,", 7) == 0;
    const bool is_rx = strncmp(line, "ANA,RX,", 7) == 0;
    const bool is_ry = strncmp(line, "ANA,RY,", 7) == 0;
    if (!is_lx && !is_ly && !is_rx && !is_ry) return;

    const char *value_text = line + 7;
    char *end = NULL;
    const long value = strtol(value_text, &end, 10);
    if (end == value_text || *end != '\0' || value < -512 || value > 511) return;

    if (controller_mode != CONTROLLER_MODE_QMK) return;
    if (is_lx || is_ly) {
        if (is_lx) mouse_lx = (int16_t)value;
        else mouse_ly = (int16_t)value;
        mouse_last_sample_at = timer_read32();
        mouse_has_sample = true;
    } else {
        if (is_rx) scroll_rx = (int16_t)value;
        else scroll_ry = (int16_t)value;
    }
}

// Preserve the user's stronger S-curve, shifted to 60% travel.
static int8_t controller_mouse_step(int16_t value) {
    int16_t magnitude = value < 0 ? -value : value;
    if (magnitude <= CONTROLLER_MOUSE_DEADZONE) return 0;
    if (magnitude > CONTROLLER_MOUSE_MAX_INPUT) magnitude = CONTROLLER_MOUSE_MAX_INPUT;

    uint16_t t = (uint32_t)(magnitude - CONTROLLER_MOUSE_DEADZONE) * 256 /
                 (CONTROLLER_MOUSE_MAX_INPUT - CONTROLLER_MOUSE_DEADZONE);
    uint16_t u = (uint32_t)t * 512 / (768 - t);
    uint32_t cubic = (uint32_t)u * u * u / 65536UL;
    uint32_t factor = 2560UL - 15UL * u + 6UL * u * u / 256UL;
    uint16_t curved = cubic * factor / 256UL;
    int16_t step = 1 + (uint32_t)curved *
                   (CONTROLLER_MOUSE_MAX_STEP - 1) / 256;
    if (step > CONTROLLER_MOUSE_MAX_STEP) step = CONTROLLER_MOUSE_MAX_STEP;
    return (int8_t)(value < 0 ? -step : step);
}

// Integer square root for a radial joystick magnitude (no AVR floating point).
// Input is LX^2 + LY^2 and never exceeds 2 * 512^2.
static uint16_t controller_isqrt32(uint32_t n) {
    uint32_t result = 0;
    uint32_t bit = 1UL << 30;
    while (bit > n) bit >>= 2;
    while (bit != 0) {
        if (n >= result + bit) {
            n -= result + bit;
            result = (result >> 1) + bit;
        } else {
            result >>= 1;
        }
        bit >>= 2;
    }
    return (uint16_t)result;
}

// Apply the same S-curve to the radial magnitude rather than separately
// to LX and LY, then split the speed back into X/Y components.
// This keeps the overall cursor speed consistent at different angles.
static void controller_mouse_vector(int16_t lx, int16_t ly,
                                    int8_t *dx, int8_t *dy) {
    *dx = *dy = 0;
    // Keep the original per-axis deadzone to avoid new center drift.
    if (lx >= -CONTROLLER_MOUSE_DEADZONE && lx <= CONTROLLER_MOUSE_DEADZONE) lx = 0;
    if (ly >= -CONTROLLER_MOUSE_DEADZONE && ly <= CONTROLLER_MOUSE_DEADZONE) ly = 0;
    if (lx == 0 && ly == 0) return;

    const uint32_t r2 = (uint32_t)((int32_t)lx * lx + (int32_t)ly * ly);
    const uint16_t radius = controller_isqrt32(r2);
    if (radius == 0) return;

    const uint16_t limited_radius = radius > CONTROLLER_MOUSE_MAX_INPUT
                                        ? CONTROLLER_MOUSE_MAX_INPUT : radius;
    const int8_t speed = controller_mouse_step((int16_t)limited_radius);
    if (speed == 0) return;

    // Keep signed intermediate calculations wide, and invert Y as before.
    // Round toward nearest pixel; no smoothing, drift, or momentum.
    int32_t px = (int32_t)speed * lx;
    int32_t py = -(int32_t)speed * ly;
    px += (px >= 0 ? (int32_t)radius / 2 : -((int32_t)radius / 2));
    py += (py >= 0 ? (int32_t)radius / 2 : -((int32_t)radius / 2));
    *dx = (int8_t)(px / radius);
    *dy = (int8_t)(py / radius);
}

static int8_t controller_scroll_step(int16_t value) {
    const int16_t magnitude = value < 0 ? -value : value;
    if (magnitude <= CONTROLLER_SCROLL_DEADZONE) return 0;

    // 1..3 wheel notches per 80 ms, proportional to C-stick deflection.
    int16_t step = 1 + (int32_t)(magnitude - CONTROLLER_SCROLL_DEADZONE) *
                           (CONTROLLER_SCROLL_MAX_STEP - 1) /
                           (CONTROLLER_SCROLL_MAX_INPUT - CONTROLLER_SCROLL_DEADZONE);
    if (step > CONTROLLER_SCROLL_MAX_STEP) step = CONTROLLER_SCROLL_MAX_STEP;
    return (int8_t)(value < 0 ? -step : step);
}

static void controller_mouse_task(void) {
    if (controller_mode != CONTROLLER_MODE_QMK) return;

    const uint32_t now = timer_read32();
    report_mouse_t report = {0};
    report.buttons = controller_mouse_buttons; // Never release a held click on motion/scroll.

    // Move the cursor using radial speed normalization (30 px/10 ms max).
    if (mouse_has_sample) {
        if (timer_elapsed32(mouse_last_sample_at) >= CONTROLLER_MOUSE_STALE_MS) {
            mouse_lx = mouse_ly = 0;
            mouse_has_sample = false;
        } else if ((uint32_t)(now - mouse_last_report_at) >= CONTROLLER_MOUSE_INTERVAL_MS) {
            mouse_last_report_at = now;
            controller_mouse_vector(mouse_lx, mouse_ly, &report.x, &report.y);
        }
    }

    // U1 sends RX/RY only on change: use the stored position every interval.
    if ((uint32_t)(now - scroll_last_report_at) >= CONTROLLER_SCROLL_INTERVAL_MS) {
        scroll_last_report_at = now;
        report.v = controller_scroll_step(scroll_ry);
        report.h = controller_scroll_step(scroll_rx);
    }

    if (report.x || report.y || report.v || report.h) {
        host_mouse_send(&report);
    }
}

// QMK-mode GameCube A/B/X/Y/Z buttons become USB mouse buttons.
// Windows/browser standard: button 4 = Back; button 5 = Forward.
// Physical keyboard A/B/X/Y/Z remain ordinary letter keys in keymap.c.
static uint8_t controller_gamecube_mouse_button(uint16_t keycode) {
    switch (keycode) {
        case KC_A: return MOUSE_BTN1; // GameCube A = left click
        case KC_B: return MOUSE_BTN2; // GameCube B = right click
        case KC_Z: return MOUSE_BTN3; // GameCube Z = middle click
        case KC_Y: return MOUSE_BTN4; // GameCube Y = Back
        case KC_X: return MOUSE_BTN5; // GameCube X = Forward
        default: return 0;
    }
}

static void controller_update_usb_key(controller_button_t *button, bool was_pressed) {
    const bool is_pressed = button->pressed || button->physical_pressed;
    if (was_pressed == is_pressed) return;

    const uint8_t mouse_button = controller_gamecube_mouse_button(button->keycode);
    if (mouse_button != 0) {
        if (is_pressed) controller_mouse_buttons |= mouse_button;
        else controller_mouse_buttons &= (uint8_t)~mouse_button;

        // Send on both edges; subsequent motion and scroll packets must
        // continue carrying the held buttons for click-and-drag.
        report_mouse_t report = {0};
        report.buttons = controller_mouse_buttons;
        host_mouse_send(&report);
        return;
    }

    // Start (KC_MPLY), D-pad, L and R retain their existing behavior.
    if (is_pressed) register_code16(button->keycode);
    else unregister_code16(button->keycode);
}

static void controller_snapshot_begin(void) {
    if (!snapshot_request_in_flight || controller_mode != CONTROLLER_MODE_QMK) {
        // An unsolicited or stale snapshot must not generate key events.
        snapshot_ignored = true;
        snapshot_ignored_at = timer_read32();
        snapshot_active = false;
        return;
    }

    snapshot_request_in_flight = false;
    snapshot_active = true;
    snapshot_received_mask = 0;
    snapshot_analog_received_mask = 0;
    snapshot_started_at = timer_read32();
    memset(snapshot_buttons, 0, sizeof(snapshot_buttons));
}

static bool controller_snapshot_store_button(size_t index, bool pressed) {
    if (!snapshot_active || index >= CONTROLLER_BUTTON_COUNT) {
        return false;
    }
    snapshot_buttons[index] = pressed;
    snapshot_received_mask |= (uint16_t)(1U << index);
    return true;
}

static bool controller_snapshot_store_analog(const char *line) {
    if (!snapshot_active) {
        return false;
    }

    const char *name = line + 4;
    const char *comma = strchr(name, ',');
    if (comma == NULL) {
        return false;
    }

    const size_t name_length = (size_t)(comma - name);
    const char *value = comma + 1;
    if (*value == '-') {
        value++;
    }
    if (*value == '\0') {
        return false;
    }
    while (*value != '\0') {
        if (*value < '0' || *value > '9') {
            return false;
        }
        value++;
    }

    for (size_t i = 0; i < CONTROLLER_ANALOG_COUNT; i++) {
        if (strlen(controller_analog_names[i]) == name_length &&
            strncmp(controller_analog_names[i], name, name_length) == 0) {
            snapshot_analog_received_mask |= (uint8_t)(1U << i);
            return true;
        }
    }
    return false;
}

static void controller_snapshot_end(void) {
    if (!snapshot_active) {
        return;
    }

    snapshot_active = false;
    if (controller_mode != CONTROLLER_MODE_QMK ||
        timer_elapsed32(snapshot_started_at) >= CONTROLLER_SNAPSHOT_TIMEOUT_MS ||
        snapshot_received_mask != CONTROLLER_ALL_BUTTONS_MASK ||
        snapshot_analog_received_mask != CONTROLLER_ALL_ANALOG_MASK) {
        snapshot_received_mask = 0;
        snapshot_analog_received_mask = 0;
        return;
    }

    for (size_t i = 0; i < CONTROLLER_BUTTON_COUNT; i++) {
        controller_button_t *button = &controller_buttons[i];
        const bool pressed = snapshot_buttons[i];
        if (button->pressed == pressed) {
            continue;
        }
        const bool was_pressed = button->pressed || button->physical_pressed;
        button->pressed = pressed;
        controller_update_usb_key(button, was_pressed);
    }
    snapshot_synchronized = true;
}

static void controller_process_line(const char *line) {
    if (snapshot_ignored) {
        if (strcmp(line, "STATE,END") == 0) {
            snapshot_ignored = false;
        }
        return;
    }

    if (strcmp(line, "STATE,BEGIN") == 0) {
        controller_snapshot_begin();
        return;
    }
    if (strcmp(line, "STATE,END") == 0) {
        controller_snapshot_end();
        return;
    }

    if (strncmp(line, "BTN,", 4) == 0) {
        // Do not apply live button events before the first complete snapshot.
        if (controller_mode != CONTROLLER_MODE_QMK ||
            (!snapshot_active && !snapshot_synchronized)) {
            return;
        }

        const char *name = line + 4;
        const char *comma = strchr(name, ',');
        if (comma == NULL) {
            return;
        }
        const char *state = comma + 1;
        if (!((state[0] == '0' || state[0] == '1') && state[1] == '\0')) {
            return;
        }
        const bool pressed = (state[0] == '1');
        const size_t name_length = (size_t)(comma - name);

        for (size_t i = 0; i < CONTROLLER_BUTTON_COUNT; i++) {
            controller_button_t *button = &controller_buttons[i];
            if (strlen(button->name) != name_length ||
                strncmp(button->name, name, name_length) != 0) {
                continue;
            }

            if (snapshot_active) {
                controller_snapshot_store_button(i, pressed);
                return;
            }
            if (button->pressed != pressed) {
                const bool was_pressed = button->pressed || button->physical_pressed;
                button->pressed = pressed;
                controller_update_usb_key(button, was_pressed);
            }
            return;
        }
        return;
    }

    if (strncmp(line, "ANA,", 4) == 0) {
        if (snapshot_active) {
            controller_snapshot_store_analog(line);
        }
        // Live and snapshot analog values may update mouse and scroll axes.
        if (controller_mode == CONTROLLER_MODE_QMK &&
            (snapshot_active || snapshot_synchronized)) {
            controller_mouse_receive_analog(line);
        }
    }
}

void controller_uart_init(void) {
    controller_mode = CONTROLLER_MODE_QMK;
    controller_mode_sync_pending = true;
    controller_mode_last_sync_at = 0;
    controller_fn_last_state = false;
    controller_fn_sync_pending = true;
    controller_fn_last_sync_at = 0;
    mouse_lx = mouse_ly = 0;
    mouse_last_sample_at = 0;
    mouse_last_report_at = 0;
    mouse_has_sample = false;
    controller_mouse_buttons = 0;
    scroll_rx = scroll_ry = 0;
    scroll_last_report_at = 0;
    line_length = 0;
    discard_line = false;

    for (size_t i = 0; i < CONTROLLER_BUTTON_COUNT; i++) {
        controller_buttons[i].pressed = false;
        controller_buttons[i].physical_pressed = false;
    }

    snapshot_active = false;
    snapshot_synchronized = false;
    snapshot_request_pending = true;
    snapshot_request_in_flight = false;
    snapshot_ignored = false;
    snapshot_ignored_at = 0;
    snapshot_last_request_at = 0;
    snapshot_received_mask = 0;
    snapshot_analog_received_mask = 0;

    uart_init(CONTROLLER_BAUD);
}

void controller_uart_set_fn(bool pressed) {
    // Send changes immediately and refresh both states to recover a lost line
    // or a reset of U1. This also works while the controller is in QMK mode.
    if (!controller_fn_sync_pending && pressed == controller_fn_last_state &&
        timer_elapsed32(controller_fn_last_sync_at) < CONTROLLER_FN_SYNC_INTERVAL_MS) {
        return;
    }
    const char *command = pressed ? "FN,1\r\n" : "FN,0\r\n";
    for (const char *p = command; *p != '\0'; p++) {
        uart_write((uint8_t)*p);
    }
    controller_fn_last_state = pressed;
    controller_fn_last_sync_at = timer_read32();
    controller_fn_sync_pending = false;
}

void controller_uart_task(void) {
    if (controller_mode_sync_pending ||
        timer_elapsed32(controller_mode_last_sync_at) >= CONTROLLER_MODE_SYNC_INTERVAL_MS) {
        controller_uart_send_mode();
    }

    while (uart_available()) {
        const char c = (char)uart_read();
        if (c == '\n') {
            if (!discard_line && line_length > 0) {
                line_buffer[line_length] = '\0';
                controller_process_line(line_buffer);
            }
            line_length = 0;
            discard_line = false;
            continue;
        }
        if (c == '\r' || discard_line) {
            continue;
        }
        if (line_length < CONTROLLER_LINE_SIZE - 1) {
            line_buffer[line_length++] = c;
        } else {
            line_length = 0;
            discard_line = true;
        }
    }

    controller_mouse_task();

    if (snapshot_active &&
        timer_elapsed32(snapshot_started_at) >= CONTROLLER_SNAPSHOT_TIMEOUT_MS) {
        snapshot_active = false;
        snapshot_received_mask = 0;
        snapshot_analog_received_mask = 0;
        snapshot_ignored = true;
        snapshot_ignored_at = timer_read32();
    }

    // Recover if a stale STATE,END never arrives.
    if (snapshot_ignored &&
        timer_elapsed32(snapshot_ignored_at) >= CONTROLLER_SNAPSHOT_RETRY_MS) {
        snapshot_ignored = false;
    }

    if (controller_mode == CONTROLLER_MODE_QMK &&
        !snapshot_synchronized && !snapshot_active && !snapshot_ignored &&
        (snapshot_request_pending ||
         timer_elapsed32(snapshot_last_request_at) >= CONTROLLER_SNAPSHOT_RETRY_MS)) {
        controller_uart_request_state();
        snapshot_last_request_at = timer_read32();
        snapshot_request_pending = false;
        snapshot_request_in_flight = true;
    }
}

bool controller_uart_key_pressed(uint16_t keycode) {
    if (controller_mode != CONTROLLER_MODE_QMK) {
        return false;
    }
    for (size_t i = 0; i < CONTROLLER_BUTTON_COUNT; i++) {
        if (controller_buttons[i].keycode == keycode) {
            return controller_buttons[i].pressed;
        }
    }
    return false;
}

void controller_uart_physical_key_event(uint16_t keycode, bool pressed) {
    for (size_t i = 0; i < CONTROLLER_BUTTON_COUNT; i++) {
        controller_button_t *button = &controller_buttons[i];
        if (button->keycode != keycode || button->physical_pressed == pressed) {
            continue;
        }
        const bool was_pressed = button->pressed || button->physical_pressed;
        button->physical_pressed = pressed;
        controller_update_usb_key(button, was_pressed);
        return;
    }
}

static void controller_uart_send_mode(void) {
    const char *command = (controller_mode == CONTROLLER_MODE_XINPUT)
                              ? "MODE,XINPUT\r\n"
                              : "MODE,QMK\r\n";
    for (const char *p = command; *p != '\0'; p++) {
        uart_write((uint8_t)*p);
    }
    controller_mode_last_sync_at = timer_read32();
    controller_mode_sync_pending = false;
}

void controller_uart_toggle_mode(void) {
    // Preserve the discard state if a snapshot was in progress or expected.
    const bool stale_snapshot = snapshot_active || snapshot_request_in_flight || snapshot_ignored;
    if (stale_snapshot) {
        snapshot_ignored = true;
        snapshot_ignored_at = timer_read32();
    }

    if (controller_mode == CONTROLLER_MODE_QMK) {
        controller_mode = CONTROLLER_MODE_XINPUT;
        for (size_t i = 0; i < CONTROLLER_BUTTON_COUNT; i++) {
            controller_button_t *button = &controller_buttons[i];
            const bool was_pressed = button->pressed || button->physical_pressed;
            button->pressed = false;
            controller_update_usb_key(button, was_pressed);
        }
        snapshot_request_pending = false;
    } else {
        controller_mode = CONTROLLER_MODE_QMK;
        snapshot_request_pending = true;
    }

    snapshot_active = false;
    snapshot_synchronized = false;
    snapshot_request_in_flight = false;
    snapshot_received_mask = 0;
    snapshot_analog_received_mask = 0;
    snapshot_last_request_at = 0;

    // Do not carry held mouse or scroll directions across a mode switch.
    mouse_lx = mouse_ly = 0;
    mouse_has_sample = false;
    mouse_last_report_at = timer_read32();
    controller_mouse_buttons = 0; // button releases were sent during mode change
    scroll_rx = scroll_ry = 0;
    scroll_last_report_at = timer_read32();

    // Send mode before the next GET,STATE request.
    controller_mode_sync_pending = true;
    controller_uart_send_mode();
}

void controller_uart_request_state(void) {
    static const char request[] = "GET,STATE\r\n";
    for (size_t i = 0; i < sizeof(request) - 1; i++) {
        uart_write((uint8_t)request[i]);
    }
}

// Fn + Katakana/Hiragana: request U1's Caterina bootloader via UART.
// This does not reset U2 or flash either controller.
void controller_uart_request_u1_bootloader(void) {
    static const char command[] = "BOOT,U1\r\n";
    for (size_t i = 0; i < sizeof(command) - 1; ++i) {
        uart_write((uint8_t)command[i]);
    }
}