#include <Arduino.h>
#include <avr/wdt.h>
#include <avr/interrupt.h>
#include <XInput.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// ============================================================
// GAMECUBE ASCII CONTROLLER - U1
// ATmega32U4
//
// USB: XInput (Xbox 360 compatible)
// UART to U2: Serial1, 500000 baud
//
// Modes controlled by U2:
//   MODE,QMK
//   MODE,XINPUT
//
// Right rumble motor (PB7): mode-change feedback only.
// Left rumble motor (PE6): always OFF; no game-controlled rumble.

// ============================================================
// ============================================================
// CONFIGURATION
// ============================================================

constexpr uint32_t UART_BAUD = 500000;
constexpr uint16_t BUTTON_DEBOUNCE_MS = 5;
constexpr uint16_t ANALOG_SAMPLE_MS = 10;
// Keep U2's 250 ms mouse-data timeout alive while the left stick is held.
constexpr uint16_t LEFT_JOYSTICK_REFRESH_MS = 100;
constexpr int16_t JOYSTICK_DEADZONE = 50;
constexpr int16_t JOYSTICK_REPORT_STEP = 4;
constexpr uint16_t TRIGGER_DEADZONE = 12;
constexpr uint16_t TRIGGER_REPORT_STEP = 4;
constexpr uint16_t XINPUT_REPORT_MS = 10;

// One-shot mode-change haptics (full strength).
constexpr uint16_t RUMBLE_XINPUT_ON1_MS = 50;
constexpr uint16_t RUMBLE_XINPUT_GAP_MS = 40;
constexpr uint16_t RUMBLE_XINPUT_ON2_MS = 50;
constexpr uint16_t RUMBLE_QMK_ON_MS = 75;

// ADC: 10-bit values

constexpr int32_t ADC_MAX = 1023;

// Fixed, measured calibration for both joysticks (millivolts).
// The AVR ADC uses AVCC as its reference (analogReference(DEFAULT)).
// ADC thresholds assume the same 4.86 V supply/reference as the measurements.
// Neither joystick learns its center at startup.
constexpr uint16_t JOYSTICK_CALIBRATION_AVCC_MV = 4860;

// Main joystick (LEFT_X/LEFT_Y in the UART/XInput protocol).
constexpr uint16_t MAIN_X_MIN_MV    = 600;
constexpr uint16_t MAIN_X_CENTER_MV = 2760;
constexpr uint16_t MAIN_X_MAX_MV    = 4270;
constexpr uint16_t MAIN_Y_MIN_MV    = 1080;
constexpr uint16_t MAIN_Y_CENTER_MV = 2900;
constexpr uint16_t MAIN_Y_MAX_MV    = 4600;

// C-stick (RIGHT_X/RIGHT_Y); previously measured values unchanged.
constexpr uint16_t CSTICK_X_MIN_MV    = 1300;
constexpr uint16_t CSTICK_X_CENTER_MV = 3000;
constexpr uint16_t CSTICK_X_MAX_MV    = 4350;
constexpr uint16_t CSTICK_Y_MIN_MV    = 800;
constexpr uint16_t CSTICK_Y_CENTER_MV = 2350;
constexpr uint16_t CSTICK_Y_MAX_MV    = 4100;

constexpr uint16_t joystickVoltageToAdc(uint16_t voltageMv)
{
    return ((uint32_t)voltageMv * ADC_MAX + JOYSTICK_CALIBRATION_AVCC_MV / 2) /
           JOYSTICK_CALIBRATION_AVCC_MV;
}

constexpr uint16_t MAIN_X_MIN_ADC    = joystickVoltageToAdc(MAIN_X_MIN_MV);
constexpr uint16_t MAIN_X_CENTER_ADC = joystickVoltageToAdc(MAIN_X_CENTER_MV);
constexpr uint16_t MAIN_X_MAX_ADC    = joystickVoltageToAdc(MAIN_X_MAX_MV);
constexpr uint16_t MAIN_Y_MIN_ADC    = joystickVoltageToAdc(MAIN_Y_MIN_MV);
constexpr uint16_t MAIN_Y_CENTER_ADC = joystickVoltageToAdc(MAIN_Y_CENTER_MV);
constexpr uint16_t MAIN_Y_MAX_ADC    = joystickVoltageToAdc(MAIN_Y_MAX_MV);
constexpr uint16_t CSTICK_X_MIN_ADC    = joystickVoltageToAdc(CSTICK_X_MIN_MV);
constexpr uint16_t CSTICK_X_CENTER_ADC = joystickVoltageToAdc(CSTICK_X_CENTER_MV);
constexpr uint16_t CSTICK_X_MAX_ADC    = joystickVoltageToAdc(CSTICK_X_MAX_MV);
constexpr uint16_t CSTICK_Y_MIN_ADC    = joystickVoltageToAdc(CSTICK_Y_MIN_MV);
constexpr uint16_t CSTICK_Y_CENTER_ADC = joystickVoltageToAdc(CSTICK_Y_CENTER_MV);
constexpr uint16_t CSTICK_Y_MAX_ADC    = joystickVoltageToAdc(CSTICK_Y_MAX_MV);

// ============================================================
// OPERATING MODE
// ============================================================

enum OperatingMode : uint8_t
{
    MODE_QMK,
    MODE_XINPUT
};

// Default to keyboard mode after reset.
// U2 will eventually synchronize the selected mode.

OperatingMode operatingMode = MODE_QMK;
uint32_t lastXInputReport = 0;

// Explicit declaration prevents the Arduino IDE from auto-generating
// this prototype before the OperatingMode enum is defined.
void setOperatingMode(OperatingMode newMode);

// Mode-change feedback runs only on the right motor (PB7).
void startRightRumblePattern(OperatingMode newMode);
void updateRightRumble();

// ============================================================
// ANALOG INPUTS
// ============================================================

enum AnalogIndex : uint8_t 
{
    LEFT_X = 0,
    LEFT_Y,
    RIGHT_X,
    RIGHT_Y,
    TRIGGER_L,
    TRIGGER_R,
    ANALOG_COUNT
};

constexpr uint8_t JOYSTICK_COUNT = 4;

const uint8_t analogPins[ANALOG_COUNT] =
{
    A0, // LX - PF7
    A1, // LY - PF6
    A3, // RX - PF4
    A4, // RY - PF1
    A2, // LT - PF5
    A5  // RT - PF0
};

const char* const analogNames[ANALOG_COUNT] =
{
    "LX", "LY", "RX", "RY", "LT", "RT"
};

uint16_t analogRaw[ANALOG_COUNT] = {};

int16_t analogOutput[ANALOG_COUNT] = {};

int16_t lastReportedAnalog[ANALOG_COUNT] = {};

uint16_t joystickNeutral[JOYSTICK_COUNT] = {};

uint16_t triggerMinimum[2] = {};

// ============================================================
// DIGITAL BUTTONS
//
// GC_ prefix avoids collisions with XInput constants.
// ============================================================

enum GameCubeButton : uint8_t
{

    GC_DPAD_UP = 0,
    GC_DPAD_DOWN,
    GC_DPAD_LEFT,
    GC_DPAD_RIGHT,
    GC_START,
    GC_A,
    GC_B,
    GC_X,
    GC_Y,
    GC_Z,
    GC_L,
    GC_R,
    GC_BUTTON_COUNT
};

const char* const buttonNames[GC_BUTTON_COUNT] =
{
    "UP",
    "DOWN",
    "LEFT",
    "RIGHT",
    "START",
    "A",
    "B",
    "X",
    "Y",
    "Z",
    "L",
    "R"
};

struct ButtonState
{
    bool raw;
    bool stable;
    uint32_t changedAt;
};

ButtonState buttons[GC_BUTTON_COUNT] = {};
uint16_t buttonMask = 0;
uint32_t lastAnalogSample = 0;
uint32_t lastLeftJoystickRefresh = 0;

// ============================================================
// UART OUTPUT
// ============================================================

void sendLine(const char* message)
{
    Serial1.println(message);
}

void sendAnalog(uint8_t index, int16_t value)
{
    char message[32];
    snprintf(message,sizeof(message),"ANA,%s,%d",analogNames[index],(int)value);
    sendLine(message);
}

void sendButton(uint8_t index, bool pressed)
{
    char message[32];
    snprintf(message,sizeof(message),"BTN,%s,%u",buttonNames[index],pressed ? 1U : 0U);
    sendLine(message);
}

// ============================================================
// XINPUT REPORTING
// ============================================================

void setNeutralXInputState()
{
    XInput.releaseAll();
    XInput.setDpad(false, false, false, false);
    XInput.setJoystick(JOY_LEFT, 0, 0);
    XInput.setJoystick(JOY_RIGHT, 0, 0);
    XInput.setTrigger(TRIGGER_LEFT, 0);
    XInput.setTrigger(TRIGGER_RIGHT, 0);
}

void updateXInputState()
{
    if (operatingMode != MODE_XINPUT) 
    {
        return;
    }

    XInput.setDpad(buttons[GC_DPAD_UP].stable,buttons[GC_DPAD_DOWN].stable,buttons[GC_DPAD_LEFT].stable,buttons[GC_DPAD_RIGHT].stable);

    XInput.setButton(BUTTON_START, buttons[GC_START].stable);
    XInput.setButton(BUTTON_A, buttons[GC_A].stable);
    XInput.setButton(BUTTON_B, buttons[GC_B].stable);
    XInput.setButton(BUTTON_X, buttons[GC_X].stable);
    XInput.setButton(BUTTON_Y, buttons[GC_Y].stable);

    // GameCube Z maps to Xbox RB.

    XInput.setButton(BUTTON_RB, buttons[GC_Z].stable);

    // GameCube L and R map to Xbox LB and RB respectively,
    // except that Z already occupies RB.
    // Use Xbox left-stick click for GameCube L and
    // right-stick click for GameCube R to retain distinct inputs.

    XInput.setButton(BUTTON_L3, buttons[GC_L].stable);
    XInput.setButton(BUTTON_R3, buttons[GC_R].stable);

    // XInput joystick range is calibrated relative to center:
    // approximately -512 to +511.

    XInput.setJoystick(JOY_LEFT,analogOutput[LEFT_X],analogOutput[LEFT_Y]);
    XInput.setJoystick(JOY_RIGHT,analogOutput[RIGHT_X],analogOutput[RIGHT_Y]);
    XInput.setTrigger(TRIGGER_LEFT,analogOutput[TRIGGER_L]);
    XInput.setTrigger(TRIGGER_RIGHT,analogOutput[TRIGGER_R]);
}

void sendXInputReport()
{
    const uint32_t now = millis();

    if ((uint32_t)(now - lastXInputReport) < XINPUT_REPORT_MS)
    {
        return;
    }

    lastXInputReport = now;

    if (operatingMode == MODE_XINPUT)
    {
        updateXInputState();

    }
    else
    {
        setNeutralXInputState();
    }

    XInput.send();
}

// ============================================================
// MODE MANAGEMENT
// ============================================================

void setOperatingMode(OperatingMode newMode)
{
    if (operatingMode == newMode)
    {
        return;
    }

    operatingMode = newMode;
    // One-shot tactile confirmation on the right motor only.
    startRightRumblePattern(newMode);

    if (operatingMode == MODE_QMK)
    {
        // Immediately release all XInput controls.
        setNeutralXInputState();

    }
    else
    {
        // Immediately synchronize held controller inputs.
        updateXInputState();
    }

    XInput.send();
    lastXInputReport = millis();
}

// ============================================================
// UART COMMANDS
// ============================================================

constexpr uint8_t UART_COMMAND_SIZE = 32;
char uartCommand[UART_COMMAND_SIZE];
uint8_t uartCommandLength = 0;
bool uartCommandOverflow = false;

// Capture a coherent snapshot before transmitting its fields.

// Preserve the original 10 ms UART pacing while servicing timed rumble patterns.
void snapshotPacingDelay()
{
    const uint32_t start = millis();
    while ((uint32_t)(millis() - start) < 10UL)
    {
        updateRightRumble();
        delay(1);
    }
}

void sendFullState()
{
    bool buttonSnapshot[GC_BUTTON_COUNT];
    int16_t analogSnapshot[ANALOG_COUNT];

    for (uint8_t i = 0; i < GC_BUTTON_COUNT; i++)
    {
        buttonSnapshot[i] = buttons[i].stable;
    }

    for (uint8_t i = 0; i < ANALOG_COUNT; i++)
    {
        analogSnapshot[i] = analogOutput[i];
    }

    // Snapshots are sent only to U2.
    // Preserve pacing to avoid UART RX buffer overflow.

    Serial1.println(F("STATE,BEGIN"));

    snapshotPacingDelay();

    char message[32];

    for (uint8_t i = 0; i < GC_BUTTON_COUNT; i++)
    {
        snprintf(message,sizeof(message),"BTN,%s,%u",buttonNames[i],buttonSnapshot[i] ? 1U : 0U);
        Serial1.println(message);
        snapshotPacingDelay();
    }

    for (uint8_t i = 0; i < ANALOG_COUNT; i++)
    {
        snprintf(message,sizeof(message),"ANA,%s,%d",analogNames[i],(int)analogSnapshot[i]);
        Serial1.println(message);
        snapshotPacingDelay();

    }

    Serial1.println(F("STATE,END"));
}

// Enter the Caterina/Leonardo bootloader on U1.
// Only callable via the explicit BOOT,U1 UART command from U2.
// The standard Caterina bootloader recognizes the magic key at 0x0800
// after a watchdog reset (verify your hardware uses Caterina before flashing).
void enterU1Bootloader()
{
    cli();
    // Keep both rumble motors OFF when entering the bootloader.
    PORTB &= (uint8_t)~_BV(PB7);
    PORTE &= (uint8_t)~_BV(PE6);

    *(volatile uint16_t *)0x0800 = 0x7777;
    wdt_enable(WDTO_120MS);
    while (true) { } // Watchdog resets into bootloader.
}

void processUartCommand(const char* command)
{
    if (strcmp(command, "BOOT,U1") == 0)
    {
        enterU1Bootloader();
    }
    else if (strcmp(command, "GET,STATE") == 0)
    {
        sendFullState();
    }
    else if (strcmp(command, "MODE,QMK") == 0)
    {
        setOperatingMode(MODE_QMK);
    }
    else if (strcmp(command, "MODE,XINPUT") == 0)
    {
        setOperatingMode(MODE_XINPUT);
    }
}

void receiveUartCommands()
{
    while (Serial1.available() > 0)
    {
        char c = (char)Serial1.read();

        if (c == '\n')
        {

            if (!uartCommandOverflow && uartCommandLength > 0)
            {
                uartCommand[uartCommandLength] = '\0';
                processUartCommand(uartCommand);
            }

            uartCommandLength = 0;
            uartCommandOverflow = false;
            continue;
        }

        if (c == '\r')
        {
            continue;
        }

        if (uartCommandOverflow)
        {
            continue;
        }

        if (uartCommandLength < UART_COMMAND_SIZE - 1)
        {
            uartCommand[uartCommandLength++] = c;

        }
        else
        {
            uartCommandLength = 0;
            uartCommandOverflow = true;
        }
    }
}

// ============================================================
// BUTTON INPUT CONFIGURATION
// ============================================================

void configureButtons()
{
    // PB0 = R
    // PB4 = D-pad Down
    // PB5 = D-pad Left
    // PB6 = D-pad Up
    //
    // PB7 = right rumble motor (configured separately as an output).

    const uint8_t maskB =
        _BV(PB0) |
        _BV(PB4) |
        _BV(PB5) |
        _BV(PB6);

    DDRB &= ~maskB;
    PORTB |= maskB;

    // PC6 = L
    // PC7 = Start

    const uint8_t maskC =
        _BV(PC6) |
        _BV(PC7);

    DDRC &= ~maskC;
    PORTC |= maskC;

    // PD0 = Z
    // PD1 = Y
    // PD4 = B
    // PD5 = X
    // PD6 = A
    // PD7 = D-pad Right
    //
    // PD2 / PD3 reserved for UART1.

    const uint8_t maskD =

        _BV(PD0) |
        _BV(PD1) |
        _BV(PD4) |
        _BV(PD5) |
        _BV(PD6) |
        _BV(PD7);

    DDRD &= ~maskD;
    PORTD |= maskD;
}

// ============================================================
// ANALOG INPUT CONFIGURATION
// ============================================================

void configureAnalog()
{
    const uint8_t maskF =
        _BV(PF0) |
        _BV(PF1) |
        _BV(PF4) |
        _BV(PF5) |
        _BV(PF6) |
        _BV(PF7);

    DDRF &= ~maskF;
    PORTF &= ~maskF;

    analogReference(DEFAULT);
}

// ============================================================
// READ DIGITAL BUTTONS
// ============================================================

bool readButton(uint8_t index)
{
    switch (index)
    {
        case GC_DPAD_UP:
            return !(PINB & _BV(PB6));
        case GC_DPAD_DOWN:
            return !(PINB & _BV(PB4));
        case GC_DPAD_LEFT:
            return !(PINB & _BV(PB5));
        case GC_DPAD_RIGHT:
            return !(PIND & _BV(PD7));
        case GC_START:
            return !(PINC & _BV(PC7));
        case GC_A:
            return !(PIND & _BV(PD6));
        case GC_B:
            return !(PIND & _BV(PD4));
        case GC_X:
            return !(PIND & _BV(PD5));
        case GC_Y:
            return !(PIND & _BV(PD1));
        case GC_Z:
            return !(PIND & _BV(PD0));
        case GC_L:
            return !(PINC & _BV(PC6));
        case GC_R:
            return !(PINB & _BV(PB0));
        default:
            return false;
    }
}

// ============================================================
// BUTTON DEBOUNCE
// ============================================================

void updateButton(uint8_t index, bool pressed)
{
    ButtonState& button = buttons[index];
    const uint32_t now = millis();

    if (pressed != button.raw)
    {
        button.raw = pressed;
        button.changedAt = now;
    }

    if (button.raw != button.stable &&(uint32_t)(now - button.changedAt) >= BUTTON_DEBOUNCE_MS)
    {
        button.stable = button.raw;
        const uint16_t bit = (uint16_t)1U << index;

        if (pressed)
        {
            buttonMask |= bit;
        }
        else
        {
            buttonMask &= (uint16_t)~bit;
        }

        sendButton(index, pressed);
    }
}

void scanButtons()
{
    for (uint8_t i = 0; i < GC_BUTTON_COUNT; i++)
    {
        updateButton(i, readButton(i));
    }
}

// ============================================================
// JOYSTICK CALIBRATION
// ============================================================

// Piecewise mapping accounts for different travel on each side of center.
// Any reading outside the measured range is clamped to its endpoint.
int16_t calculateCalibratedStick(uint16_t raw, uint16_t minimum,
                        uint16_t center, uint16_t maximum)
{
    if (raw <= minimum) return -512;
    if (raw >= maximum) return 511;

    int16_t value;
    if (raw < center)
    {
        value = -(int16_t)((uint32_t)(center - raw) * 512 / (center - minimum));
    }
    else
    {
        value = (int16_t)((uint32_t)(raw - center) * 511 / (maximum - center));
    }

    if (abs((int)value) <= JOYSTICK_DEADZONE) return 0;
    return value;
}

int16_t calculateJoystick(uint8_t index, uint16_t raw)
{
    if (index == LEFT_X)
    {
        return calculateCalibratedStick(raw, MAIN_X_MIN_ADC,
                                        MAIN_X_CENTER_ADC, MAIN_X_MAX_ADC);
    }
    if (index == LEFT_Y)
    {
        return calculateCalibratedStick(raw, MAIN_Y_MIN_ADC,
                                        MAIN_Y_CENTER_ADC, MAIN_Y_MAX_ADC);
    }
    if (index == RIGHT_X)
    {
        return calculateCalibratedStick(raw, CSTICK_X_MIN_ADC,
                               CSTICK_X_CENTER_ADC, CSTICK_X_MAX_ADC);
    }
    if (index == RIGHT_Y)
    {
        return calculateCalibratedStick(raw, CSTICK_Y_MIN_ADC,
                               CSTICK_Y_CENTER_ADC, CSTICK_Y_MAX_ADC);
    }

    return 0; // Unused axis index; both joysticks have fixed calibration.
}

// ============================================================
// TRIGGER CALIBRATION
// ============================================================

int16_t calculateTrigger(uint8_t triggerIndex, uint16_t raw)
{
    if (raw < triggerMinimum[triggerIndex])
    {
        triggerMinimum[triggerIndex] = raw;
    }

    const uint16_t offset = raw - triggerMinimum[triggerIndex];

    if (offset <= TRIGGER_DEADZONE)
    {
        return 0;
    }

    return (int16_t)offset;
}

// ============================================================
// ANALOG REPORT FILTER
// ============================================================

bool shouldReportAnalog(uint8_t index, int16_t value)
{
    const int16_t previous = lastReportedAnalog[index];

    if (value == 0 && previous == 0)
    {
        return false;
    }

    if (value == 0 || previous == 0)
    {
        return true;
    }

    const int16_t threshold = (index < JOYSTICK_COUNT) ? JOYSTICK_REPORT_STEP : TRIGGER_REPORT_STEP;
    const int difference = (int)value - (int)previous;

    return abs(difference) >= threshold;
}

// ============================================================
// ANALOG SCANNER
// ============================================================

void scanAnalog()
{
    const uint32_t now = millis();

    if ((uint32_t)(now - lastAnalogSample) < ANALOG_SAMPLE_MS)
    {
        return;
    }

    lastAnalogSample = now;
    const bool refreshLeftJoystick =
        (uint32_t)(now - lastLeftJoystickRefresh) >= LEFT_JOYSTICK_REFRESH_MS;

    for (uint8_t i = 0; i < ANALOG_COUNT; i++)
    {
        const uint16_t raw = analogRead(analogPins[i]);
        analogRaw[i] = raw;
        int16_t value = 0;

        if (i < JOYSTICK_COUNT)
        {
            value = calculateJoystick(i, raw);
        }
        else
        {
            value = calculateTrigger(i - JOYSTICK_COUNT,raw);
        }

        analogOutput[i] = value;

        // Send changes immediately. Also refresh BOTH left-stick axes
        // every 100 ms so a held position cannot expire in U2.
        if (shouldReportAnalog(i, value) ||
            (refreshLeftJoystick && (i == LEFT_X || i == LEFT_Y)))
        {
            sendAnalog(i, value);
            lastReportedAnalog[i] = value;
        }
    }

    if (refreshLeftJoystick)
    {
        lastLeftJoystickRefresh = now;
    }
}

// ============================================================
// INITIAL CALIBRATION
// ============================================================

void initializeState()
{
    const uint32_t now = millis();
    lastLeftJoystickRefresh = now;

    for (uint8_t i = 0; i < ANALOG_COUNT; i++)
    {
        analogRaw[i] = analogRead(analogPins[i]);
    }

    for (uint8_t i = 0; i < JOYSTICK_COUNT; i++)
    {
        // Both joysticks use fixed measured centers, not startup readings.
        joystickNeutral[i] = (i == LEFT_X) ? MAIN_X_CENTER_ADC
                           : (i == LEFT_Y) ? MAIN_Y_CENTER_ADC
                           : (i == RIGHT_X) ? CSTICK_X_CENTER_ADC
                           : CSTICK_Y_CENTER_ADC;
        analogOutput[i] = 0;
        lastReportedAnalog[i] = 0;
    }

    triggerMinimum[0] = analogRaw[TRIGGER_L];
    triggerMinimum[1] = analogRaw[TRIGGER_R];
    analogOutput[TRIGGER_L] = 0;
    analogOutput[TRIGGER_R] = 0;
    lastReportedAnalog[TRIGGER_L] = 0;
    lastReportedAnalog[TRIGGER_R] = 0;
    buttonMask = 0;

    for (uint8_t i = 0; i < GC_BUTTON_COUNT; i++)
    {
        const bool pressed = readButton(i);
        buttons[i].raw = pressed;
        buttons[i].stable = pressed;
        buttons[i].changedAt = now;

        if (pressed)
        {
            buttonMask |= (uint16_t)1U << i;
        }
    }

    lastAnalogSample = now;
}

// ============================================================
// SK6805-EC10 LEDS - PE2, 16 MHz, 800 kHz GRB
// Four LEDs blink red (32/255) at 400 ms ON / 400 ms OFF.
// The 120 us wire transfer briefly masks interrupts.
// ============================================================

#if F_CPU != 16000000UL
#error "PE2 LED driver requires F_CPU = 16000000UL"
#endif

constexpr uint8_t LED_COUNT = 4;
constexpr uint8_t LED_RED = 32;
constexpr uint32_t LED_PHASE_MS = 400;

uint32_t lastLedChange = 0;
bool ledsOn = true;

// GRB order; extra byte provides safe lookahead for the AVR assembly.
uint8_t ledFrame[LED_COUNT * 3 + 1] = {};

void sendLedFrame()
{
    volatile uint8_t* port = &PORTE;
    const uint8_t pinMask = _BV(PE2);
    // Snapshot the entire port with interrupts masked to preserve
    // timing and the state of other PORTE pins.
    const uint8_t savedSreg = SREG;
    cli();
    const uint8_t hi = PORTE | pinMask;
    const uint8_t lo = PORTE & (uint8_t)~pinMask;
    const uint8_t* ptr = ledFrame;
    uint16_t count = LED_COUNT * 3;
    uint8_t byte = *ptr++;
    uint8_t next = lo;
    uint8_t bit = 8;

    // Timing sequence adapted from the Adafruit NeoPixel AVR 16 MHz
    // 800 kHz driver. 20 CPU cycles per bit, including byte boundaries.
    asm volatile(
        "head20%=:\n\t"
        "st   %a[port], %[hi]\n\t"
        "sbrc %[byte], 7\n\t"
        "mov  %[next], %[hi]\n\t"
        "dec  %[bit]\n\t"
        "st   %a[port], %[next]\n\t"
        "mov  %[next], %[lo]\n\t"
        "breq nextbyte20%=\n\t"
        "rol  %[byte]\n\t"
        "rjmp .+0\n\t"
        "nop\n\t"
        "st   %a[port], %[lo]\n\t"
        "nop\n\t"
        "rjmp .+0\n\t"
        "rjmp head20%=\n\t"
        "nextbyte20%=:\n\t"
        "ldi  %[bit], 8\n\t"
        "ld   %[byte], %a[ptr]+\n\t"
        "st   %a[port], %[lo]\n\t"
        "nop\n\t"
        "sbiw %[count], 1\n\t"
        "brne head20%=\n\t"
        : [port] "+e"(port), [byte] "+r"(byte),
          [bit] "+r"(bit), [next] "+r"(next),
          [count] "+w"(count)
        : [ptr] "e"(ptr), [hi] "r"(hi), [lo] "r"(lo)
        : "memory"
    );
    SREG = savedSreg;
}

void setLedState(bool on)
{
    for (uint8_t i = 0; i < LED_COUNT; ++i)
    {
        ledFrame[i * 3 + 0] = 0;                // Green
        ledFrame[i * 3 + 1] = on ? LED_RED : 0; // Red
        ledFrame[i * 3 + 2] = 0;                // Blue
    }
    sendLedFrame();
}

void initializeLeds()
{
    PORTE &= (uint8_t)~_BV(PE2);
    DDRE |= _BV(PE2);
    // Startup low interval provides the LED reset/latch time.
    delayMicroseconds(300);
    ledsOn = true;
    setLedState(ledsOn);
    lastLedChange = millis();
}

void updateLeds()
{
    const uint32_t now = millis();
    if ((uint32_t)(now - lastLedChange) < LED_PHASE_MS)
    {
        return;
    }
    lastLedChange = now;
    ledsOn = !ledsOn;
    setLedState(ledsOn);
}

// ============================================================
// RIGHT RUMBLE: MODE-CHANGE FEEDBACK ONLY (PB7)
// ============================================================
// Right motor transistor: PB7 HIGH = ON, LOW = OFF.
// The left motor (PE6) stays OFF. No USB/XInput rumble callback.
// Pulse timing is non-blocking and also runs during UART snapshots.

enum RumblePattern : uint8_t
{
    RUMBLE_PATTERN_NONE,
    RUMBLE_PATTERN_TO_QMK,
    RUMBLE_PATTERN_TO_XINPUT
};

RumblePattern rightRumblePattern = RUMBLE_PATTERN_NONE;
uint32_t rightRumblePhaseStartedAt = 0;

void initializeRightRumble()
{
    // Turn both motors OFF before configuring their GPIO directions.
    PORTB &= (uint8_t)~_BV(PB7);
    DDRB |= _BV(PB7);
    PORTE &= (uint8_t)~_BV(PE6);
    DDRE |= _BV(PE6);
    rightRumblePattern = RUMBLE_PATTERN_NONE;
}

void startRightRumblePattern(OperatingMode newMode)
{
    rightRumblePattern = (newMode == MODE_XINPUT)
        ? RUMBLE_PATTERN_TO_XINPUT
        : RUMBLE_PATTERN_TO_QMK;
    rightRumblePhaseStartedAt = millis();
    updateRightRumble();
}

void updateRightRumble()
{
    const uint32_t elapsed = (uint32_t)(millis() - rightRumblePhaseStartedAt);
    bool motorOn = false;

    if (rightRumblePattern == RUMBLE_PATTERN_TO_QMK)
    {
        motorOn = elapsed < RUMBLE_QMK_ON_MS;
        if (!motorOn)
        {
            rightRumblePattern = RUMBLE_PATTERN_NONE;
        }
    }
    else if (rightRumblePattern == RUMBLE_PATTERN_TO_XINPUT)
    {
        const uint32_t gapEnd = RUMBLE_XINPUT_ON1_MS + RUMBLE_XINPUT_GAP_MS;
        const uint32_t lastPulseEnd = gapEnd + RUMBLE_XINPUT_ON2_MS;

        motorOn = elapsed < RUMBLE_XINPUT_ON1_MS ||
                  (elapsed >= gapEnd && elapsed < lastPulseEnd);
        if (elapsed >= lastPulseEnd)
        {
            rightRumblePattern = RUMBLE_PATTERN_NONE;
        }
    }

    if (motorOn)
    {
        PORTB |= _BV(PB7);
    }
    else
    {
        PORTB &= (uint8_t)~_BV(PB7);
    }
}

// ============================================================
// SETUP
// ============================================================

void setup()
{
    // Ensure both motors are OFF at the earliest opportunity.
    initializeRightRumble();

    // Physical UART to U2.

    Serial1.begin(UART_BAUD);
    configureButtons();
    configureAnalog();
    initializeState();

    // Calibrated joystick offsets:
    // -512 through +511.

    XInput.setJoystickRange(-512, 511);

    // Calibrated analog triggers:
    // 0 through 1023.

    XInput.setTriggerRange(0, ADC_MAX);

    // Build one complete report before sending.

    XInput.setAutoSend(false);
    XInput.begin();

    // Safe startup: neutral XInput state.

    setNeutralXInputState();
    XInput.send();
    operatingMode = MODE_QMK;
    lastXInputReport = millis();
    initializeLeds();
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop()
{
    updateLeds();
    updateRightRumble();
    scanButtons();
    scanAnalog();

    // Receive GET,STATE and MODE commands from U2.

    receiveUartCommands();

    // Report current gamepad state or neutral state.

    sendXInputReport();
}
