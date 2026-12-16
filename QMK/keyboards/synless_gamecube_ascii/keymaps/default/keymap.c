#include QMK_KEYBOARD_H
#include "controller_uart.h"
#include <avr/io.h>
#include <avr/interrupt.h>

enum layers
{
    _BASE,
    _FN
};

// Only usable while holding Fn. Does not change the ordinary key mappings.
enum custom_keycodes
{
    U1_BOOT = SAFE_RANGE
};

const uint16_t PROGMEM keymaps[][MATRIX_ROWS][MATRIX_COLS] =
{
    [_BASE] = LAYOUT(
        // GPA0
        MO(_FN), KC_NO,   KC_NO,   KC_NO,   KC_NO,   KC_NO,   KC_NO,   KC_NO,
        // GPA1
        KC_NO,   KC_RSFT, KC_LCTL, KC_LSFT, KC_NO,   KC_NO,   KC_NO,   KC_NO,
        // GPA2
        KC_NO,   KC_RSFT, KC_LCTL, KC_LSFT, KC_NO,   KC_NO,   KC_NO,   KC_NO,
        // GPA3
        KC_NO,   KC_C,    KC_F2,   KC_F3,   KC_3,    KC_E,    KC_D,    KC_F4,
        // GPA4
        KC_B,    KC_V,    KC_5,    KC_T,    KC_4,    KC_R,    KC_F,    KC_G,
        // GPA5
        KC_NO,   KC_X,    KC_F1,   KC_CAPS, KC_2,    KC_W,    KC_S,    KC_NO,
        // GPA6
        KC_LGUI, KC_Z,    KC_GRV,  KC_TAB,  KC_1,    KC_Q,    KC_A,    KC_ESC,
        // GPA7: column 1 is Katakana/Hiragana key, normally Application Menu
        KC_APP,  KC_NO,   KC_NO,   KC_NO,   KC_NO,   KC_NO,   KC_NO,   KC_LALT,

        // GPB0
        KC_UP,   KC_NO,   KC_NO,   KC_NO,   KC_NO,   KC_NO,   KC_NO,   KC_LEFT,
        // GPB1
        KC_N,    KC_M,    KC_6,    KC_Y,    KC_7,    KC_U,    KC_J,    KC_H,
        // GPB2
        KC_SLSH, KC_NUBS, KC_MINS, KC_LBRC, KC_0,    KC_P,    KC_SCLN, KC_QUOT,
        // GPB3
        KC_BSLS, KC_COMM, KC_EQL,  KC_RBRC, KC_8,    KC_I,    KC_K,    KC_F6,
        // GPB4
        KC_SPC,  KC_ENT,  KC_F9,   KC_BSPC, KC_F10,  KC_BSLS, KC_NO,   KC_F5,
        // GPB5: column 8 is Henkan key, normally Right Alt
        KC_NO,   KC_DOT,  KC_F8,   KC_F7,   KC_9,    KC_O,    KC_L,    KC_RALT,
        // GPB6
        KC_RGHT, KC_NO,   KC_INS,  KC_NO,   KC_F12,  KC_NO,   KC_NO,   KC_NO,
        // GPB7
        KC_DOWN, KC_NO,   KC_DEL,  KC_NO,   KC_F11,  KC_NO,   KC_NO,   KC_NO
    ),

    [_FN] = LAYOUT(
        // GPA0
        KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS,
        // GPA1
        KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS,
        // GPA2
        KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS,
        // GPA3: F2, F3, F4
        KC_TRNS, KC_TRNS, KC_VOLD, KC_VOLU, KC_TRNS, KC_TRNS, KC_TRNS, KC_MPRV,
        // GPA4
        KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS,
        // GPA5: F1
        KC_TRNS, KC_TRNS, KC_MUTE, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS,
        // GPA6
        KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS,
        // GPA7: Fn + Katakana/Hiragana -> enter U1 bootloader via UART
        U1_BOOT, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS,

        // GPB0: Up -> Home, Left -> Page Up
        KC_HOME, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_PGUP,
        // GPB1
        KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS,
        // GPB2
        KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS,
        // GPB3: F6
        KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_TRNS, KC_MNXT,
        // GPB4: F9, F10, F5
        KC_TRNS, KC_TRNS, KC_BRIU, KC_TRNS, KC_CALC, KC_TRNS, KC_TRNS, KC_MPLY,
        // GPB5: Fn + Henkan -> enter QMK / U2 bootloader
        KC_TRNS, KC_TRNS, KC_BRID, KC_MSTP, KC_TRNS, KC_TRNS, KC_TRNS, QK_BOOT,
        // GPB6: Right -> End, Insert -> Scroll Lock, F12 -> wheel-up (existing test)
        KC_END,  KC_TRNS, KC_SCRL, KC_TRNS, MS_WHLU, KC_TRNS, KC_TRNS, KC_TRNS,
        // GPB7: Down -> Page Down, F11
        KC_PGDN, KC_TRNS, KC_TRNS, KC_TRNS, KC_WHOM, KC_TRNS, KC_TRNS, KC_TRNS
    )
};

// All six Port F analog nets are shared with U1. U2 must never
// drive them, including through the JTAG alternate pin functions.
void keyboard_pre_init_user(void)
{
    const uint8_t saved_sreg = SREG;
    cli();

    const uint8_t value = MCUCR | _BV(JTD);
    __asm__ __volatile__(
        "out %0, %1\n\t"
        "out %0, %1\n\t"
        :
        : "I" (_SFR_IO_ADDR(MCUCR)), "r" (value)
        : "memory");

    const uint8_t analog_mask =
        _BV(PF0) | _BV(PF1) | _BV(PF4) |
        _BV(PF5) | _BV(PF6) | _BV(PF7);
    DDRF &= (uint8_t)~analog_mask;
    PORTF &= (uint8_t)~analog_mask;

    // These shared nets carry analog voltages, never digital inputs.
    DIDR0 |= _BV(ADC0D) | _BV(ADC1D) | _BV(ADC4D) |
             _BV(ADC5D) | _BV(ADC6D) | _BV(ADC7D);

    SREG = saved_sreg;
}

void keyboard_post_init_user(void)
{
    controller_uart_init();
}

void housekeeping_task_user(void)
{
    controller_uart_set_fn(layer_state_is(_FN));
    controller_uart_task();
}

bool process_record_user(uint16_t keycode, keyrecord_t *record)
{
    // Custom U1 bootloader shortcut: it only sends an UART request.
    if (keycode == U1_BOOT)
    {
        if (record->event.pressed)
        {
            controller_uart_request_u1_bootloader();
        }
        return false;
    }

    // Remember whether CapsLock was used for mode switching.
    static bool caps_mode_toggle_active = false;
    if (keycode == KC_CAPS)
    {
        if (record->event.pressed)
        {
            if (layer_state_is(_FN))
            {
                caps_mode_toggle_active = true;
                // Send Fn state before switching to XInput.
                controller_uart_set_fn(true);
                controller_uart_toggle_mode();
                return false;
            }
        }
        else if (caps_mode_toggle_active)
        {
            caps_mode_toggle_active = false;
            return false;
        }
    }

    switch (keycode)
    {
        // These keys merge a physical keypress with a button event received
        // over UART. GameCube A/B/X/Y are handled as MOUSE buttons in U2;
        // physical keyboard A/B/X/Y/Z continue typing normally.
        case KC_UP:
        case KC_DOWN:
        case KC_LEFT:
        case KC_RGHT:
        case KC_MPLY:
        case KC_L:
        case KC_R:
            controller_uart_physical_key_event(keycode, record->event.pressed);
            return false;
        default:
            return true;
    }
}