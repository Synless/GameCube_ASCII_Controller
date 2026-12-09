
#include <Arduino.h>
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
// Rumble functionality removed.
// ============================================================

// ============================================================
// CONFIGURATION
// ============================================================

constexpr uint32_t UART_BAUD = 500000;

constexpr uint16_t BUTTON_DEBOUNCE_MS = 5;
constexpr uint16_t ANALOG_SAMPLE_MS = 10;

constexpr int16_t JOYSTICK_DEADZONE = 12;
constexpr int16_t JOYSTICK_REPORT_STEP = 4;

constexpr uint16_t TRIGGER_DEADZONE = 12;
constexpr uint16_t TRIGGER_REPORT_STEP = 4;

constexpr uint16_t XINPUT_REPORT_MS = 10;

// ADC: 10-bit values
constexpr int32_t ADC_MAX = 1023;

// ============================================================
// OPERATING MODE
// ============================================================

enum OperatingMode : uint8_t {
    MODE_QMK,
    MODE_XINPUT
};

// Default to keyboard mode after reset.
// U2 will eventually synchronize the selected mode.
OperatingMode operatingMode = MODE_QMK;

uint32_t lastXInputReport = 0;

// ============================================================
// ANALOG INPUTS
// ============================================================

enum AnalogIndex : uint8_t {
    LEFT_X = 0,
    LEFT_Y,
    RIGHT_X,
    RIGHT_Y,
    TRIGGER_L,
    TRIGGER_R,
    ANALOG_COUNT
};

constexpr uint8_t JOYSTICK_COUNT = 4;

const uint8_t analogPins[ANALOG_COUNT] = {
    A0, // LX - PF7 / ADC7
    A1, // LY - PF6 / ADC6
    A5, // RX - PF0 / ADC0
    A4, // RY - PF1 / ADC1
    A3, // LT - PF4 / ADC4
    A2  // RT - PF5 / ADC5
};

const char* const analogNames[ANALOG_COUNT] = {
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

enum GameCubeButton : uint8_t {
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

const char* const buttonNames[GC_BUTTON_COUNT] = {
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

struct ButtonState {
    bool raw;
    bool stable;
    uint32_t changedAt;
};

ButtonState buttons[GC_BUTTON_COUNT] = {};

uint16_t buttonMask = 0;
uint32_t lastAnalogSample = 0;

// ============================================================
// UART OUTPUT
// ============================================================

void sendLine(const char* message) {
    Serial1.println(message);
}

void sendAnalog(uint8_t index, int16_t value) {
    char message[32];

    snprintf(
        message,
        sizeof(message),
        "ANA,%s,%d",
        analogNames[index],
        (int)value
    );

    sendLine(message);
}

void sendButton(uint8_t index, bool pressed) {
    char message[32];

    snprintf(
        message,
        sizeof(message),
        "BTN,%s,%u",
        buttonNames[index],
        pressed ? 1U : 0U
    );

    sendLine(message);
}

// ============================================================
// XINPUT REPORTING
// ============================================================

void setNeutralXInputState() {
    XInput.releaseAll();

    XInput.setDpad(false, false, false, false);

    XInput.setJoystick(JOY_LEFT, 0, 0);
    XInput.setJoystick(JOY_RIGHT, 0, 0);

    XInput.setTrigger(TRIGGER_LEFT, 0);
    XInput.setTrigger(TRIGGER_RIGHT, 0);
}

void updateXInputState() {
    if (operatingMode != MODE_XINPUT) {
        return;
    }

    XInput.setDpad(
        buttons[GC_DPAD_UP].stable,
        buttons[GC_DPAD_DOWN].stable,
        buttons[GC_DPAD_LEFT].stable,
        buttons[GC_DPAD_RIGHT].stable
    );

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
    XInput.setJoystick(
        JOY_LEFT,
        analogOutput[LEFT_X],
        analogOutput[LEFT_Y]
    );

    XInput.setJoystick(
        JOY_RIGHT,
        analogOutput[RIGHT_X],
        analogOutput[RIGHT_Y]
    );

    XInput.setTrigger(
        TRIGGER_LEFT,
        analogOutput[TRIGGER_L]
    );

    XInput.setTrigger(
        TRIGGER_RIGHT,
        analogOutput[TRIGGER_R]
    );
}

void sendXInputReport() {
    const uint32_t now = millis();

    if ((uint32_t)(now - lastXInputReport) < XINPUT_REPORT_MS) {
        return;
    }

    lastXInputReport = now;

    if (operatingMode == MODE_XINPUT) {
        updateXInputState();
    } else {
        setNeutralXInputState();
    }

    XInput.send();
}

// ============================================================
// MODE MANAGEMENT
// ============================================================

void setOperatingMode(OperatingMode newMode) {
    if (operatingMode == newMode) {
        return;
    }

    operatingMode = newMode;

    if (operatingMode == MODE_QMK) {
        // Immediately release all XInput controls.
        setNeutralXInputState();
    } else {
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
void sendFullState() {
    bool buttonSnapshot[GC_BUTTON_COUNT];
    int16_t analogSnapshot[ANALOG_COUNT];

    for (uint8_t i = 0; i < GC_BUTTON_COUNT; i++) {
        buttonSnapshot[i] = buttons[i].stable;
    }

    for (uint8_t i = 0; i < ANALOG_COUNT; i++) {
        analogSnapshot[i] = analogOutput[i];
    }

    // Snapshots are sent only to U2.
    // Preserve pacing to avoid UART RX buffer overflow.
    Serial1.println(F("STATE,BEGIN"));
    delay(10);

    char message[32];

    for (uint8_t i = 0; i < GC_BUTTON_COUNT; i++) {
        snprintf(
            message,
            sizeof(message),
            "BTN,%s,%u",
            buttonNames[i],
            buttonSnapshot[i] ? 1U : 0U
        );

        Serial1.println(message);
        delay(10);
    }

    for (uint8_t i = 0; i < ANALOG_COUNT; i++) {
        snprintf(
            message,
            sizeof(message),
            "ANA,%s,%d",
            analogNames[i],
            (int)analogSnapshot[i]
        );

        Serial1.println(message);
        delay(10);
    }

    Serial1.println(F("STATE,END"));
}

void processUartCommand(const char* command) {
    if (strcmp(command, "GET,STATE") == 0) {
        sendFullState();
    } else if (strcmp(command, "MODE,QMK") == 0) {
        setOperatingMode(MODE_QMK);
    } else if (strcmp(command, "MODE,XINPUT") == 0) {
        setOperatingMode(MODE_XINPUT);
    }
}

void receiveUartCommands() {
    while (Serial1.available() > 0) {
        char c = (char)Serial1.read();

        if (c == '\n') {
            if (!uartCommandOverflow && uartCommandLength > 0) {
                uartCommand[uartCommandLength] = '\0';
                processUartCommand(uartCommand);
            }

            uartCommandLength = 0;
            uartCommandOverflow = false;
            continue;
        }

        if (c == '\r') {
            continue;
        }

        if (uartCommandOverflow) {
            continue;
        }

        if (uartCommandLength < UART_COMMAND_SIZE - 1) {
            uartCommand[uartCommandLength++] = c;
        } else {
            uartCommandLength = 0;
            uartCommandOverflow = true;
        }
    }
}

// ============================================================
// BUTTON INPUT CONFIGURATION
// ============================================================

void configureButtons() {
    // PB0 = R
    // PB4 = D-pad Down
    // PB5 = D-pad Left
    // PB6 = D-pad Up
    //
    // PB7 remains unused.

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

void configureAnalog() {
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

bool readButton(uint8_t index) {
    switch (index) {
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

void updateButton(uint8_t index, bool pressed) {
    ButtonState& button = buttons[index];
    const uint32_t now = millis();

    if (pressed != button.raw) {
        button.raw = pressed;
        button.changedAt = now;
    }

    if (
        button.raw != button.stable &&
        (uint32_t)(now - button.changedAt) >= BUTTON_DEBOUNCE_MS
    ) {
        button.stable = button.raw;

        const uint16_t bit = (uint16_t)1U << index;

        if (pressed) {
            buttonMask |= bit;
        } else {
            buttonMask &= (uint16_t)~bit;
        }

        sendButton(index, pressed);
    }
}

void scanButtons() {
    for (uint8_t i = 0; i < GC_BUTTON_COUNT; i++) {
        updateButton(i, readButton(i));
    }
}

// ============================================================
// JOYSTICK CALIBRATION
// ============================================================

int16_t calculateJoystick(uint8_t index, uint16_t raw) {
    const int16_t offset =
        (int16_t)raw -
        (int16_t)joystickNeutral[index];

    if (abs((int)offset) <= JOYSTICK_DEADZONE) {
        return 0;
    }

    return offset;
}

// ============================================================
// TRIGGER CALIBRATION
// ============================================================

int16_t calculateTrigger(uint8_t triggerIndex, uint16_t raw) {
    if (raw < triggerMinimum[triggerIndex]) {
        triggerMinimum[triggerIndex] = raw;
    }

    const uint16_t offset =
        raw - triggerMinimum[triggerIndex];

    if (offset <= TRIGGER_DEADZONE) {
        return 0;
    }

    return (int16_t)offset;
}

// ============================================================
// ANALOG REPORT FILTER
// ============================================================

bool shouldReportAnalog(uint8_t index, int16_t value) {
    const int16_t previous = lastReportedAnalog[index];

    if (value == 0 && previous == 0) {
        return false;
    }

    if (value == 0 || previous == 0) {
        return true;
    }

    const int16_t threshold =
        (index < JOYSTICK_COUNT)
            ? JOYSTICK_REPORT_STEP
            : TRIGGER_REPORT_STEP;

    const int difference =
        (int)value - (int)previous;

    return abs(difference) >= threshold;
}

// ============================================================
// ANALOG SCANNER
// ============================================================

void scanAnalog() {
    const uint32_t now = millis();

    if (
        (uint32_t)(now - lastAnalogSample) <
        ANALOG_SAMPLE_MS
    ) {
        return;
    }

    lastAnalogSample = now;

    for (uint8_t i = 0; i < ANALOG_COUNT; i++) {
        const uint16_t raw = analogRead(analogPins[i]);

        analogRaw[i] = raw;

        int16_t value = 0;

        if (i < JOYSTICK_COUNT) {
            value = calculateJoystick(i, raw);
        } else {
            value = calculateTrigger(
                i - JOYSTICK_COUNT,
                raw
            );
        }

        analogOutput[i] = value;

        if (shouldReportAnalog(i, value)) {
            sendAnalog(i, value);
            lastReportedAnalog[i] = value;
        }
    }
}

// ============================================================
// INITIAL CALIBRATION
// ============================================================

void initializeState() {
    const uint32_t now = millis();

    for (uint8_t i = 0; i < ANALOG_COUNT; i++) {
        analogRaw[i] = analogRead(analogPins[i]);
    }

    for (uint8_t i = 0; i < JOYSTICK_COUNT; i++) {
        joystickNeutral[i] = analogRaw[i];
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

    for (uint8_t i = 0; i < GC_BUTTON_COUNT; i++) {
        const bool pressed = readButton(i);

        buttons[i].raw = pressed;
        buttons[i].stable = pressed;
        buttons[i].changedAt = now;

        if (pressed) {
            buttonMask |= (uint16_t)1U << i;
        }
    }

    lastAnalogSample = now;
}

// ============================================================
// SETUP
// ============================================================

void setup() {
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
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {
    scanButtons();
    scanAnalog();

    // Receive GET,STATE and MODE commands from U2.
    receiveUartCommands();

    // Report current gamepad state or neutral state.
    sendXInputReport();
}
