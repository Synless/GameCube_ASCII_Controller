#include <Arduino.h>
#include <avr/wdt.h>
#include <avr/interrupt.h>
#include <XInput.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// The ATmega32U4 retains an enabled watchdog after a watchdog reset.
// Clear WDRF and disable it before the Arduino core starts.
static void earlyWatchdogOff(void) __attribute__((used, naked, section(".init3")));
static void earlyWatchdogOff(void)
{
    MCUSR = 0;
    wdt_disable();
}

// ============================================================
// GAMECUBE ASCII CONTROLLER - U1
// ATmega32U4
//
// USB: XInput (Xbox 360 compatible)
// UART to U2: Serial1, 115200 baud, 8N1, acknowledged mode negotiation
//
// Modes controlled by U2:
//   MODE,QMK
//   MODE,XINPUT
//
// Both motors provide mode-change feedback and host-controlled XInput rumble.
// Right (PB7): Timer1 PWM, capped at 7% duty cycle to balance the motors.
// Left (PE6): Timer3 software PWM, up to full power.
// Mode-change pulses take priority; host rumble works only in XInput mode.

// ============================================================
// ============================================================
// CONFIGURATION
// ============================================================

// Standard 115200 baud; both MCUs must use the same AVR UART divisor.
// At 16 MHz, U2X=1 and UBRR=16 produce about 117647 actual baud (+2.12%
// relative to nominal). Both 16 MHz MCUs use this identical setting.
constexpr uint32_t UART_BAUD = 115200UL;
static_assert(F_CPU == 16000000UL, "Both controllers must use 16 MHz builds");
constexpr uint16_t UART_DOUBLE_DIVISOR =
    (F_CPU + 4UL * UART_BAUD) / (8UL * UART_BAUD) - 1UL;
constexpr uint16_t BUTTON_DEBOUNCE_MS = 5;
constexpr uint16_t ANALOG_SAMPLE_MS = 10;
constexpr uint16_t UART_LIVE_PACE_MS = 6;
constexpr uint16_t BUTTON_STATE_REFRESH_MS = 1000;
constexpr uint16_t ANALOG_STATE_REFRESH_MS = 100;
constexpr int16_t JOYSTICK_DEADZONE = 50; // Existing per-axis deadzone for QMK/UART.
// Circular inner deadzones in calibrated XInput units (0 = disabled).
constexpr uint16_t XINPUT_LEFT_RADIAL_DEADZONE = 10; // Left TMR stick, approximately 2%.
constexpr uint16_t XINPUT_RIGHT_RADIAL_DEADZONE = 50;
constexpr uint16_t XINPUT_RADIAL_OUTER_RADIUS = 511;
static_assert(XINPUT_LEFT_RADIAL_DEADZONE < XINPUT_RADIAL_OUTER_RADIUS,
              "Left radial deadzone must be smaller than the outer radius");
static_assert(XINPUT_RIGHT_RADIAL_DEADZONE < XINPUT_RADIAL_OUTER_RADIUS,
              "Right radial deadzone must be smaller than the outer radius");
constexpr int16_t JOYSTICK_REPORT_STEP = 4;
constexpr uint16_t TRIGGER_DEADZONE = 12;
constexpr uint16_t TRIGGER_REPORT_STEP = 4;
constexpr uint16_t XINPUT_REPORT_MS = 10;
// Preserve the working 10 ms gamepad reports; back off only on USB errors.
constexpr uint16_t XINPUT_ERROR_RETRY_MS = 100;
// U2 is authoritative: actively ask until the selected mode arrives.
constexpr uint16_t MODE_REQUEST_RETRY_MS = 250;
constexpr uint16_t MODE_LINK_TIMEOUT_MS = 2500;
constexpr uint16_t STATE_SNAPSHOT_PACE_MS = 10;
// Main-stick gain in XInput only, after the radial deadzone.
constexpr uint16_t XINPUT_LEFT_STICK_GAIN_PERCENT = 115;

// New left TMR gate, measured from the 2026-12-31 recording.
// Radii are in calibrated XInput units, after the 10-unit radial deadzone.
// 16 directions, counter-clockwise from right (+X), with +Y up.
// Gain is unity; the lower-right sector receives its own radial correction.
constexpr bool XINPUT_LEFT_TMR_CIRCULARITY_ENABLED = true;
constexpr uint16_t XINPUT_LEFT_TMR_GATE_RADIUS[16] =
{
    509, 486, 472, 489,
    510, 485, 472, 502,
    511, 488, 464, 449,
    482, 395, 435, 432
};
// Independent C-stick gate profile, fitted to the 2026-12-29 recording.
// Same angle convention as the main stick; measured after the right
// XInput radial deadzone. Preserve its existing ADC calibration and QMK mode.
constexpr uint16_t XINPUT_RIGHT_CSTICK_GATE_RADIUS[16] =
{
    480, 481, 537, 523,
    506, 522, 554, 524,
    496, 458, 463, 410,
    450, 420, 468, 449
};
// U2 refreshes the Fn state every 100 ms, including releases.
constexpr uint16_t FN_STATE_TIMEOUT_MS = 350;

// One-shot mode-change haptics.
constexpr uint8_t RIGHT_RUMBLE_POWER_PERCENT = 7; // Tested balance: right at 7%, left at 100%.
// Timer3: 16 MHz / 8 / (2047 + 1) = ~977 Hz software PWM on PE6.
constexpr uint16_t LEFT_RUMBLE_PWM_TOP = 2047;
// PB7/OC1C also runs at ~977 Hz (Timer1 Fast PWM, 8-bit, prescaler 64).
constexpr uint8_t RIGHT_RUMBLE_MAX_DUTY = (256UL * RIGHT_RUMBLE_POWER_PERCENT) / 100UL;
constexpr uint16_t RUMBLE_XINPUT_ON1_MS = 50;
constexpr uint16_t RUMBLE_XINPUT_GAP_MS = 40;
constexpr uint16_t RUMBLE_XINPUT_ON2_MS = 50;
constexpr uint16_t RUMBLE_QMK_ON_MS = 75;

// ADC: 10-bit values

constexpr int32_t ADC_MAX = 1023;

// Fixed joystick calibration; neither stick learns its center at startup.
// The AVR ADC uses AVCC as its reference (analogReference(DEFAULT)).
// The original C-stick calibration uses the measured 4.86 V AVCC reference.
// The left TMR stick is calibrated directly in ADC counts.
constexpr uint16_t JOYSTICK_CALIBRATION_AVCC_MV = 4860;

// C-stick (RIGHT_X/RIGHT_Y in the UART/XInput protocol).
constexpr uint16_t CSTICK_X_MIN_MV    = 1000;
constexpr uint16_t CSTICK_X_CENTER_MV = 2600;
constexpr uint16_t CSTICK_X_MAX_MV    = 4200;
constexpr uint16_t CSTICK_Y_MIN_MV    = 700;
constexpr uint16_t CSTICK_Y_CENTER_MV = 2320;
constexpr uint16_t CSTICK_Y_MAX_MV    = 4100;

constexpr uint16_t joystickVoltageToAdc(uint16_t voltageMv)
{
    return ((uint32_t)voltageMv * ADC_MAX + JOYSTICK_CALIBRATION_AVCC_MV / 2) /
           JOYSTICK_CALIBRATION_AVCC_MV;
}

// Left main TMR joystick (LEFT_X/LEFT_Y): calibrated 2026-12-31.
// Fixed 10-bit ADC center and asymmetric endpoints; no startup recentering.
constexpr uint16_t MAIN_X_MIN_ADC    = 217;
constexpr uint16_t MAIN_X_CENTER_ADC = 534;
constexpr uint16_t MAIN_X_MAX_ADC    = 885;
constexpr uint16_t MAIN_Y_MIN_ADC    = 207;
constexpr uint16_t MAIN_Y_CENTER_ADC = 500;
constexpr uint16_t MAIN_Y_MAX_ADC    = 829;
static_assert(MAIN_X_MIN_ADC < MAIN_X_CENTER_ADC && MAIN_X_CENTER_ADC < MAIN_X_MAX_ADC && MAIN_X_MAX_ADC <= ADC_MAX,
              "Invalid main TMR X calibration");
static_assert(MAIN_Y_MIN_ADC < MAIN_Y_CENTER_ADC && MAIN_Y_CENTER_ADC < MAIN_Y_MAX_ADC && MAIN_Y_MAX_ADC <= ADC_MAX,
              "Invalid main TMR Y calibration");

// Original C-stick ADC calibration (unchanged).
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
bool modeSynchronized = false;
bool uartStarted = false;
uint32_t lastModeRequestAt = 0;
uint32_t lastModeReceivedAt = 0;
uint32_t lastXInputReport = 0;
uint16_t nextXInputReportInterval = XINPUT_REPORT_MS;

// Fn is scanned by U2, not by this microcontroller.
bool fnHeld = false;
uint32_t lastFnStateAt = 0;
// Latch the mapping on each press until the physical button is released.
bool startWasPressed = false;
bool startShifted = false;
bool zWasPressed = false;
bool zShifted = false;

// Explicit declaration prevents the Arduino IDE from auto-generating
// this prototype before the OperatingMode enum is defined.
void setOperatingMode(OperatingMode newMode);
void cancelStateSnapshot();

// Both motors support mode-change feedback and XInput host rumble.
void startModeRumblePattern(OperatingMode newMode);
void updateModeRumble();
void stopModeRumble();
void onXInputReceive(uint8_t packetType);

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

// Pre-deadzone calibrated stick values for XInput (both axes must be intact).
int16_t joystickCalibrated[JOYSTICK_COUNT] = {};
// Preserve the existing per-axis filtered values for the UART/QMK path.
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
    GC_JOY_BTN, // PE2 (physical pin 33), left-stick click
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
    "R",
    "JOY_BTN"
};

struct ButtonState
{
    bool raw;
    bool stable;
    uint32_t changedAt;
};

ButtonState buttons[GC_BUTTON_COUNT] = {};
static_assert(GC_BUTTON_COUNT <= 16, "Button mask must fit in 16 bits");
uint16_t buttonMask = 0;
uint32_t lastAnalogSample = 0;
// Bound live UART traffic so the QMK matrix task can keep up.
bool liveStateReady = false;
bool lastReportedButton[GC_BUTTON_COUNT];
uint32_t lastButtonSentAt[GC_BUTTON_COUNT] = {};
uint32_t lastAnalogSentAt[ANALOG_COUNT] = {};
uint32_t lastLiveFieldAt = 0;
uint8_t nextButton = 0;
uint8_t nextAnalog = 0;

// A snapshot is paced from loop(), rather than blocking U1 for ~200 ms.
bool snapshotActive = false;
bool snapshotButtons[GC_BUTTON_COUNT];
int16_t snapshotAnalog[ANALOG_COUNT];
uint8_t snapshotField = 0;
uint32_t snapshotLastAt = 0;

// ============================================================
// UART OUTPUT
// ============================================================

void sendLine(const char* message)
{
    if (uartStarted) Serial1.println(message);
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
    startWasPressed = startShifted = false;
    zWasPressed = zShifted = false;
    XInput.releaseAll();
    XInput.setDpad(false, false, false, false);
    XInput.setJoystick(JOY_LEFT, 0, 0);
    XInput.setJoystick(JOY_RIGHT, 0, 0);
    XInput.setTrigger(TRIGGER_LEFT, 0);
    XInput.setTrigger(TRIGGER_RIGHT, 0);
}

// Integer square root: avoids floating-point math on the ATmega32U4.
uint16_t stickIntegerSqrt(uint32_t value)
{
    uint32_t root = 0;
    uint32_t bit = 1UL << 18; // Maximum squared radius is 2 * 512^2.
    while (bit > value) bit >>= 2;
    while (bit != 0)
    {
        if (value >= root + bit)
        {
            value -= root + bit;
            root = (root >> 1) + bit;
        }
        else
        {
            root >>= 1;
        }
        bit >>= 2;
    }
    return (uint16_t)root;
}

// Scaled radial deadzone: zero inside the circular inner boundary, then
// smoothly remap the radius from [deadzone, 511] to [0, 511].
// Leave vectors at or beyond radius 511 unchanged, preserving diagonal
// reach, the full per-axis extrema, and the existing clipped-square gain.
void applyXInputRadialDeadzone(int16_t &x, int16_t &y, uint16_t deadzone)
{
    if (deadzone == 0) return;

    const uint32_t radiusSquared = (int32_t)x * x + (int32_t)y * y;
    if (radiusSquared <= (uint32_t)deadzone * deadzone)
    {
        x = y = 0;
        return;
    }

    const uint16_t outer = XINPUT_RADIAL_OUTER_RADIUS;
    if (radiusSquared >= (uint32_t)outer * outer) return;

    const uint16_t radius = stickIntegerSqrt(radiusSquared);
    if (radius <= deadzone)
    {
        x = y = 0;
        return;
    }

    const int32_t numerator = (int32_t)(radius - deadzone) * outer;
    const int32_t denominator = (int32_t)radius * (outer - deadzone);
    x = (int16_t)((int32_t)x * numerator / denominator);
    y = (int16_t)((int32_t)y * numerator / denominator);
}

// Interpolate the measured 16-direction radius without atan2 or floating point.
// Within each quadrant, the L1 quotient at 0, 22.5, 45, 67.5 and 90 degrees
// is approximately 0, 300, 512, 724 and 1024, respectively.
uint16_t getStickGateRadius(int16_t x, int16_t y, const uint16_t *gateRadius)
{
    const uint16_t ax = x < 0 ? (uint16_t)(-(int32_t)x) : (uint16_t)x;
    const uint16_t ay = y < 0 ? (uint16_t)(-(int32_t)y) : (uint16_t)y;
    const uint16_t sum = ax + ay;
    if (sum == 0) return XINPUT_RADIAL_OUTER_RADIUS;

    const uint8_t quadrant = (y >= 0) ? ((x >= 0) ? 0U : 1U)
                                      : ((x < 0) ? 2U : 3U);
    const uint16_t component = (quadrant & 1U) ? ax : ay;
    const uint16_t q = (uint16_t)(((uint32_t)component * 1024U + sum / 2U) / sum);

    uint8_t sector;
    uint16_t start, end;
    if (q < 300U)
    {
        sector = 0; start = 0; end = 300;
    }
    else if (q < 512U)
    {
        sector = 1; start = 300; end = 512;
    }
    else if (q < 724U)
    {
        sector = 2; start = 512; end = 724;
    }
    else
    {
        sector = 3; start = 724; end = 1024;
    }

    const uint8_t i = (uint8_t)(quadrant * 4U + sector);
    const uint8_t j = (i + 1U) & 15U;
    const uint16_t span = end - start;
    const uint16_t offset = q - start;

    // Weighted interpolation stays positive and is continuous across wraparound.
    return (uint16_t)(((uint32_t)gateRadius[i] * (span - offset) +
                       (uint32_t)gateRadius[j] * offset +
                       span / 2U) / span);
}

// Rescale a stick radius against its own measured gate boundary.
// The same directional radial scale is used at every deflection, not just
// full travel. Clamp unexpected overtravel to the ideal circular boundary.
// The asymmetric signed output endpoints preserve full XInput cardinal reach.
void applyStickCircularity(int16_t &x, int16_t &y, const uint16_t *gateRadius)
{
    if (x == 0 && y == 0) return;

    const uint16_t boundary = getStickGateRadius(x, y, gateRadius);
    const uint32_t radiusSquared = (int32_t)x * x + (int32_t)y * y;
    uint16_t radius = stickIntegerSqrt(radiusSquared);
    // Round the radius upward for safe clamping even between integer radii.
    if ((uint32_t)radius * radius < radiusSquared) ++radius;

    const uint16_t denominator = radius > boundary ? radius : boundary;
    const int16_t targetX = x < 0 ? 512 : XINPUT_RADIAL_OUTER_RADIUS;
    const int16_t targetY = y < 0 ? 512 : XINPUT_RADIAL_OUTER_RADIUS;
    x = (int16_t)((int32_t)x * targetX / denominator);
    y = (int16_t)((int32_t)y * targetY / denominator);
}

// Separate profiles ensure that C-stick tuning cannot change main-stick output.
void applyLeftTmrCircularity(int16_t &x, int16_t &y)
{
    if (XINPUT_LEFT_TMR_CIRCULARITY_ENABLED)
        applyStickCircularity(x, y, XINPUT_LEFT_TMR_GATE_RADIUS);
}

void applyRightCstickCircularity(int16_t &x, int16_t &y)
{
    applyStickCircularity(x, y, XINPUT_RIGHT_CSTICK_GATE_RADIUS);
}

// Amplify the signed center-relative displacement, then clamp each axis.
int16_t applyXInputLeftStickGain(int16_t value)
{
    const int32_t scaled = (int32_t)value * XINPUT_LEFT_STICK_GAIN_PERCENT / 100;
    if (scaled < -512) return -512;
    if (scaled > 511) return 511;
    return (int16_t)scaled;
}

void updateXInputState()
{
    if (operatingMode != MODE_XINPUT) 
    {
        return;
    }

    XInput.setDpad(buttons[GC_DPAD_UP].stable,buttons[GC_DPAD_DOWN].stable,buttons[GC_DPAD_LEFT].stable,buttons[GC_DPAD_RIGHT].stable);

    const bool fnActive = fnHeld &&
        (uint32_t)(millis() - lastFnStateAt) < FN_STATE_TIMEOUT_MS;
    const bool startPressed = buttons[GC_START].stable;
    const bool zPressed = buttons[GC_Z].stable;

    if (startPressed && !startWasPressed) startShifted = fnActive;
    if (zPressed && !zWasPressed) zShifted = fnActive;
    startWasPressed = startPressed;
    zWasPressed = zPressed;

    // Fn + Start = Xbox Back (Select). Never report both at once.
    XInput.setButton(BUTTON_START, startPressed && !startShifted);
    XInput.setButton(BUTTON_BACK, startPressed && startShifted);
    XInput.setButton(BUTTON_A, buttons[GC_A].stable);
    XInput.setButton(BUTTON_B, buttons[GC_B].stable);
    XInput.setButton(BUTTON_X, buttons[GC_X].stable);
    XInput.setButton(BUTTON_Y, buttons[GC_Y].stable);

    // GameCube Z = Xbox RB; Fn + Z = Xbox LB.
    XInput.setButton(BUTTON_RB, zPressed && !zShifted);
    XInput.setButton(BUTTON_LB, zPressed && zShifted);

    // Only the dedicated PE2 left-stick click activates L3.
    // Digital L/R trigger end-stop switches remain available to QMK,
    // but have no XInput button mapping. Analog LT/RT remain unchanged.
    XInput.setButton(BUTTON_L3, buttons[GC_JOY_BTN].stable);
    XInput.setButton(BUTTON_R3, false);

    // XInput joystick range is calibrated relative to center:
    // approximately -512 to +511.

    int16_t lx = joystickCalibrated[LEFT_X];
    int16_t ly = joystickCalibrated[LEFT_Y];
    int16_t rx = joystickCalibrated[RIGHT_X];
    int16_t ry = joystickCalibrated[RIGHT_Y];

    applyXInputRadialDeadzone(lx, ly, XINPUT_LEFT_RADIAL_DEADZONE);
    applyLeftTmrCircularity(lx, ly);
    applyXInputRadialDeadzone(rx, ry, XINPUT_RIGHT_RADIAL_DEADZONE);
    applyRightCstickCircularity(rx, ry);

    XInput.setJoystick(JOY_LEFT,
                       applyXInputLeftStickGain(lx),
                       applyXInputLeftStickGain(ly));
    XInput.setJoystick(JOY_RIGHT, rx, ry);
    XInput.setTrigger(TRIGGER_LEFT,analogOutput[TRIGGER_L]);
    XInput.setTrigger(TRIGGER_RIGHT,analogOutput[TRIGGER_R]);
}

void sendXInputReport()
{
    // As in the working firmware, report both the active and neutral states.
    // Never wait for a USB host connection in the UART/control loop.
    if (!XInput.connected())
        return;
    const uint32_t now = millis();
    if ((uint32_t)(now - lastXInputReport) < nextXInputReportInterval)
        return;

    if (modeSynchronized && operatingMode == MODE_XINPUT)
        updateXInputState();
    else
        setNeutralXInputState();

    const int result = XInput.send();
    lastXInputReport = millis();
    nextXInputReportInterval = result < 0 ? XINPUT_ERROR_RETRY_MS : XINPUT_REPORT_MS;
}

// ============================================================
// MODE MANAGEMENT
// ============================================================

void setOperatingMode(OperatingMode newMode)
{
    const bool firstSync = !modeSynchronized;
    modeSynchronized = true;
    lastModeReceivedAt = millis();
    // ACK every valid mode frame, even an unchanged periodic refresh.
    sendLine(newMode == MODE_XINPUT ? "MODE,ACK,XINPUT" : "MODE,ACK,QMK");
    if (operatingMode == newMode)
        return;

    operatingMode = newMode;

    liveStateReady = false;
    if (operatingMode == MODE_XINPUT)
        cancelStateSnapshot();

    // The first MODE message is synchronization, not a user mode change.
    // Avoid a full-power motor pulse while USB power is still settling.
    if (!firstSync)
        startModeRumblePattern(newMode);

    if (operatingMode == MODE_QMK)
        setNeutralXInputState();
    else
        updateXInputState();

    // Expedite the next ordinary USB report; keep UART callbacks non-blocking.
    nextXInputReportInterval = XINPUT_REPORT_MS;
    lastXInputReport = millis() - XINPUT_REPORT_MS;
}

// ============================================================
// UART COMMANDS
// ============================================================

constexpr uint8_t UART_COMMAND_SIZE = 32;
char uartCommand[UART_COMMAND_SIZE];
uint8_t uartCommandLength = 0;
bool uartCommandOverflow = false;

// The UART link is not allowed to depend on either MCU's boot order.
// A leading delimiter clears a partial frame left over from a brownout.
void sendModeRequest()
{
    Serial1.println();
    Serial1.println(F("GET,MODE"));
    lastModeRequestAt = millis();
}

void initializeUartLink()
{
    // Establish UART idle HIGH before enabling the hardware peripheral.
    // 32U4 USART1: PD2 = RXD, PD3 = TXD.
    DDRD &= (uint8_t)~_BV(PD2);
    PORTD |= _BV(PD2);
    PORTD |= _BV(PD3);
    DDRD |= _BV(PD3);
    Serial1.begin(UART_BAUD, SERIAL_8N1);

    // Match U2's explicit 115200 configuration. Use asynchronous
    // double-speed (8 samples/bit), with the same rounded divisor as
    // both 16 MHz drivers, retaining the interrupt/ring-buffer setup.
    const uint8_t savedSreg = SREG;
    cli();
    UCSR1A = _BV(U2X1);  // U2X1=1, MPCM1=0
    UBRR1H = (uint8_t)(UART_DOUBLE_DIVISOR >> 8);
    UBRR1L = (uint8_t)UART_DOUBLE_DIVISOR;
    UCSR1C = _BV(UCSZ11) | _BV(UCSZ10);
    UCSR1B &= (uint8_t)~_BV(UCSZ12);
    SREG = savedSreg;

    // Begin with an empty command parser.
    uartCommandLength = 0;
    uartCommandOverflow = false;
    uartStarted = true;
    sendModeRequest();
}

void serviceUartLink()
{
    const uint32_t now = millis();

    // A valid periodic MODE is the lease on U2's selected mode.
    // Recover at protocol level only; no automatic hardware or USB resets.
    if (modeSynchronized &&
        (uint32_t)(now - lastModeReceivedAt) >= MODE_LINK_TIMEOUT_MS)
    {
        modeSynchronized = false;
        operatingMode = MODE_QMK;
        fnHeld = false;
        liveStateReady = false;
        stopModeRumble();
        cancelStateSnapshot();
        setNeutralXInputState();
        nextXInputReportInterval = XINPUT_REPORT_MS;
        lastXInputReport = now - XINPUT_REPORT_MS;
        sendModeRequest();
        return;
    }

    if (!modeSynchronized &&
        (uint32_t)(now - lastModeRequestAt) >= MODE_REQUEST_RETRY_MS)
        sendModeRequest();
}

// Capture a coherent state, but transmit at most one paced field per
// iteration. No USB or UART command handling is paused during a snapshot.
void sendFullState()
{
    if (!modeSynchronized || operatingMode != MODE_QMK || snapshotActive)
        return;

    for (uint8_t i = 0; i < GC_BUTTON_COUNT; ++i)
        snapshotButtons[i] = buttons[i].stable;
    for (uint8_t i = 0; i < ANALOG_COUNT; ++i)
        snapshotAnalog[i] = analogOutput[i];

    snapshotField = 0;
    snapshotActive = true;
    liveStateReady = false;
    sendLine("STATE,BEGIN");
    snapshotLastAt = millis();
}

void cancelStateSnapshot()
{
    if (!snapshotActive)
        return;
    snapshotActive = false;
    liveStateReady = false;
    // Let U2 close a discarded partial snapshot immediately.
    sendLine("STATE,END");
}

void serviceStateSnapshot()
{
    if (!snapshotActive ||
        (uint32_t)(millis() - snapshotLastAt) < STATE_SNAPSHOT_PACE_MS)
        return;

    if (snapshotField < GC_BUTTON_COUNT)
    {
        sendButton(snapshotField, snapshotButtons[snapshotField]);
        ++snapshotField;
    }
    else if (snapshotField < GC_BUTTON_COUNT + ANALOG_COUNT)
    {
        const uint8_t i = snapshotField - GC_BUTTON_COUNT;
        sendAnalog(i, snapshotAnalog[i]);
        ++snapshotField;
    }
    else
    {
        sendLine("STATE,END");
        snapshotActive = false;

        // The captured state is now U2's baseline. Reconcile current
        // samples through paced live reporting (never burst a whole state).
        const uint32_t now = millis();
        for (uint8_t i = 0; i < GC_BUTTON_COUNT; ++i)
        {
            lastReportedButton[i] = snapshotButtons[i];
            lastButtonSentAt[i] = now;
        }
        for (uint8_t i = 0; i < ANALOG_COUNT; ++i)
        {
            lastReportedAnalog[i] = snapshotAnalog[i];
            lastAnalogSentAt[i] = now;
        }
        lastLiveFieldAt = now;
        nextButton = nextAnalog = 0;
        liveStateReady = true;
    }
    snapshotLastAt = millis();
}

// Enter the Caterina/Leonardo bootloader on U1.
// Only callable via the explicit BOOT,U1 UART command from U2.
// The standard Caterina bootloader recognizes the magic key at 0x0800
// after a watchdog reset (verify your hardware uses Caterina before flashing).
void enterU1Bootloader()
{
    cli();
    // Disconnect hardware PWM first so PB7 can be driven LOW.
    TCCR1A &= (uint8_t)~(_BV(COM1C1) | _BV(COM1C0));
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
    else if (strcmp(command, "FN,0") == 0 || strcmp(command, "FN,1") == 0)
    {
        fnHeld = command[3] == '1';
        lastFnStateAt = millis();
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

    // PE2 / HWB (physical pin 33) is now the joystick button, wired to GND.
    // The former LED driver has been removed. Never configure PE2 as output.
    DDRE &= (uint8_t)~_BV(PE2);
    PORTE |= _BV(PE2); // Internal pull-up: released HIGH, pressed LOW.
}

// ============================================================
// ANALOG INPUT CONFIGURATION
// ============================================================

// PF4-PF7 are also the ATmega32U4 JTAG pins. JTAG can override
// the GPIO direction and drive PF6 (main-stick Y) as TDO.
// JTD must be written twice within four CPU cycles. Two consecutive
// OUT instructions meet that requirement independently of optimization.
static void disableJtag()
{
    const uint8_t savedSreg = SREG;
    cli();
    const uint8_t value = MCUCR | _BV(JTD);
    __asm__ __volatile__(
        "out %0, %1\n\t"
        "out %0, %1\n\t"
        :
        : "I" (_SFR_IO_ADDR(MCUCR)), "r" (value)
        : "memory");
    SREG = savedSreg;
}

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

    // Disable the digital input buffers on the six analog-only pins.
    // The ADC itself remains enabled and analogRead() is unchanged.
    DIDR0 |= _BV(ADC0D) | _BV(ADC1D) | _BV(ADC4D) |
             _BV(ADC5D) | _BV(ADC6D) | _BV(ADC7D);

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
        case GC_JOY_BTN:
            return !(PINE & _BV(PE2));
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

    // Do not apply an axis deadzone here: XInput needs both calibrated axes.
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
    for (uint8_t i = 0; i < ANALOG_COUNT; i++)
    {
        // Discard the first conversion after switching ADC channels.
        (void)analogRead(analogPins[i]);
        const uint16_t raw = analogRead(analogPins[i]);
        analogRaw[i] = raw;
        int16_t value = 0;

        if (i < JOYSTICK_COUNT)
        {
            const int16_t calibrated = calculateJoystick(i, raw);
            joystickCalibrated[i] = calibrated;
            // Keep existing keyboard/mouse and scrolling behavior on U2.
            value = (abs((int)calibrated) <= JOYSTICK_DEADZONE) ? 0 : calibrated;
        }
        else
        {
            value = calculateTrigger(i - JOYSTICK_COUNT,raw);
        }

        analogOutput[i] = value;

    }
}

// Prefer changed button states, then refresh held/released buttons, then
// report changed/periodic axes round-robin. Periodic refresh repairs a lost
// release or scroll-center update without requiring a new mode switch.
void serviceLiveState()
{
    if (!modeSynchronized || operatingMode != MODE_QMK || snapshotActive ||
        !liveStateReady)
        return;

    const uint32_t now = millis();
    if ((uint32_t)(now - lastLiveFieldAt) < UART_LIVE_PACE_MS)
        return;

    for (uint8_t pass = 0; pass < 2; ++pass)
    {
        for (uint8_t n = 0; n < GC_BUTTON_COUNT; ++n)
        {
            const uint8_t i = (nextButton + n) % GC_BUTTON_COUNT;
            const bool changed = buttons[i].stable != lastReportedButton[i];
            const bool refresh = (uint32_t)(now - lastButtonSentAt[i]) >= BUTTON_STATE_REFRESH_MS;
            if ((pass == 0 && changed) || (pass == 1 && refresh))
            {
                sendButton(i, buttons[i].stable);
                lastReportedButton[i] = buttons[i].stable;
                lastButtonSentAt[i] = now;
                nextButton = (i + 1) % GC_BUTTON_COUNT;
                lastLiveFieldAt = now;
                return;
            }
        }
    }

    for (uint8_t n = 0; n < ANALOG_COUNT; ++n)
    {
        const uint8_t i = (nextAnalog + n) % ANALOG_COUNT;
        if (shouldReportAnalog(i, analogOutput[i]) ||
            (uint32_t)(now - lastAnalogSentAt[i]) >= ANALOG_STATE_REFRESH_MS)
        {
            sendAnalog(i, analogOutput[i]);
            lastReportedAnalog[i] = analogOutput[i];
            lastAnalogSentAt[i] = now;
            nextAnalog = (i + 1) % ANALOG_COUNT;
            lastLiveFieldAt = now;
            return;
        }
    }
}

// ============================================================
// INITIAL CALIBRATION
// ============================================================

void initializeState()
{
    const uint32_t now = millis();

    for (uint8_t i = 0; i < ANALOG_COUNT; i++)
    {
        // Use the same ADC settling procedure for startup calibration.
        (void)analogRead(analogPins[i]);
        analogRaw[i] = analogRead(analogPins[i]);
    }

    for (uint8_t i = 0; i < JOYSTICK_COUNT; i++)
    {
        // Both joysticks use fixed measured centers, not startup readings.
        joystickNeutral[i] = (i == LEFT_X) ? MAIN_X_CENTER_ADC
                           : (i == LEFT_Y) ? MAIN_Y_CENTER_ADC
                           : (i == RIGHT_X) ? CSTICK_X_CENTER_ADC
                           : CSTICK_Y_CENTER_ADC;
        joystickCalibrated[i] = 0;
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
// BOTH RUMBLE MOTORS: MODE FEEDBACK + XINPUT HOST RUMBLE
// ============================================================
// Right PB7/OC1C: Timer1 hardware PWM, duty capped at 7%.
// Left PE6: Timer3 interrupt-driven software PWM, 0-255 intensity.
// The USB callback runs in an ISR and only saves host commands.
// No blocking delays; mode-change patterns override host rumble.

volatile uint8_t hostLeftRumble = 0;
volatile uint8_t hostRightRumble = 0;
volatile uint8_t leftRumbleDuty = 0;
uint8_t leftRumbleCycleDuty = 0;  // Timer3 ISR only.
uint8_t appliedRightRumbleDuty = 0;

enum RumblePattern : uint8_t
{
    RUMBLE_PATTERN_NONE,
    RUMBLE_PATTERN_TO_QMK,
    RUMBLE_PATTERN_TO_XINPUT
};

RumblePattern modeRumblePattern = RUMBLE_PATTERN_NONE;
uint32_t modeRumblePhaseStartedAt = 0;

// XInput invokes this from its USB receive ISR; never do motor control here.
void onXInputReceive(uint8_t packetType)
{
    if (packetType == (uint8_t)XInputReceiveType::Rumble)
    {
        hostLeftRumble = XInput.getRumbleLeft();
        hostRightRumble = XInput.getRumbleRight();
    }
}

// Timer3 Compare A starts each ~1 ms software PWM cycle for the left motor.
ISR(TIMER3_COMPA_vect)
{
    const uint8_t duty = leftRumbleDuty;
    leftRumbleCycleDuty = duty;
    if (duty == 0)
    {
        PORTE &= (uint8_t)~_BV(PE6);
    }
    else
    {
        PORTE |= _BV(PE6);
    }
    OCR3B = (uint16_t)duty << 3;  // 0..255 => 0..2040 ticks.
}

// Timer3 Compare B ends partial-duty ON pulses. Full-duty stays ON.
ISR(TIMER3_COMPB_vect)
{
    if (leftRumbleCycleDuty > 0 && leftRumbleCycleDuty < 255)
    {
        PORTE &= (uint8_t)~_BV(PE6);
    }
}

// Apply both motor strengths. PB7 is OC1C while PWM is active.
void setRumbleMotorDuty(uint8_t leftDuty, uint8_t rightDuty)
{
    leftRumbleDuty = leftDuty;  // 8-bit AVR store is atomic for Timer3.

    if (rightDuty != appliedRightRumbleDuty)
    {
        appliedRightRumbleDuty = rightDuty;
        if (rightDuty == 0)
        {
            // Disconnect OC1C so the GPIO output forces the right motor OFF.
            TCCR1A &= (uint8_t)~(_BV(COM1C1) | _BV(COM1C0));
            PORTB &= (uint8_t)~_BV(PB7);
        }
        else
        {
            // Existing 8-bit Timer1 Fast PWM: OCR1C = duty - 1.
            OCR1C = (uint16_t)(rightDuty - 1U);
            TCCR1A |= _BV(COM1C1);
        }
    }
}

void stopModeRumble()
{
    hostLeftRumble = 0;
    hostRightRumble = 0;
    modeRumblePattern = RUMBLE_PATTERN_NONE;
    setRumbleMotorDuty(0, 0);
}

void initializeModeRumble()
{
    // Drive the motor outputs LOW before making them outputs.
    PORTB &= (uint8_t)~_BV(PB7);
    DDRB |= _BV(PB7);
    PORTE &= (uint8_t)~_BV(PE6);
    DDRE |= _BV(PE6);

    hostLeftRumble = 0;
    hostRightRumble = 0;
    leftRumbleDuty = 0;
    leftRumbleCycleDuty = 0;
    appliedRightRumbleDuty = 0;
    modeRumblePattern = RUMBLE_PATTERN_NONE;

    // Timer1: 8-bit Fast PWM, prescaler 64, non-inverting OC1C on PB7.
    // The OC1C output stays disconnected until rightDuty becomes nonzero.
    TCCR1A = _BV(WGM10);
    TCCR1B = _BV(WGM12) | _BV(CS11) | _BV(CS10);
    OCR1C = 0;

    // Timer3: CTC mode, prescaler 8, OCR3A top = 2047.
    // Timer3 interrupts control the left motor without delaying UART/USB.
    TCCR3A = 0;
    TCCR3B = 0;
    TCNT3 = 0;
    OCR3A = LEFT_RUMBLE_PWM_TOP;
    OCR3B = 0;
    TIFR3 = _BV(OCF3A) | _BV(OCF3B);
    TIMSK3 = _BV(OCIE3A) | _BV(OCIE3B);
    TCCR3B = _BV(WGM32) | _BV(CS31);
}

void startModeRumblePattern(OperatingMode newMode)
{
    // Drop any game vibration command from the previous operating mode.
    hostLeftRumble = 0;
    hostRightRumble = 0;
    modeRumblePattern = (newMode == MODE_XINPUT)
        ? RUMBLE_PATTERN_TO_XINPUT
        : RUMBLE_PATTERN_TO_QMK;
    modeRumblePhaseStartedAt = millis();
    updateModeRumble();
}

void updateModeRumble()
{
    // The entire mode-change pattern takes precedence, including its gap.
    if (modeRumblePattern != RUMBLE_PATTERN_NONE)
    {
        const uint32_t elapsed = (uint32_t)(millis() - modeRumblePhaseStartedAt);
        bool motorOn = false;

        if (modeRumblePattern == RUMBLE_PATTERN_TO_QMK)
        {
            motorOn = elapsed < RUMBLE_QMK_ON_MS;
            if (!motorOn)
            {
                modeRumblePattern = RUMBLE_PATTERN_NONE;
            }
        }
        else // XInput: ON 50 ms, OFF 40 ms, ON 50 ms.
        {
            const uint32_t gapEnd = RUMBLE_XINPUT_ON1_MS + RUMBLE_XINPUT_GAP_MS;
            const uint32_t lastPulseEnd = gapEnd + RUMBLE_XINPUT_ON2_MS;
            motorOn = elapsed < RUMBLE_XINPUT_ON1_MS ||
                      (elapsed >= gapEnd && elapsed < lastPulseEnd);
            if (elapsed >= lastPulseEnd)
            {
                modeRumblePattern = RUMBLE_PATTERN_NONE;
            }
        }

        if (modeRumblePattern != RUMBLE_PATTERN_NONE)
        {
            setRumbleMotorDuty(motorOn ? 255 : 0,
                               motorOn ? RIGHT_RUMBLE_MAX_DUTY : 0);
            return;
        }
    }

    // Game rumble is accepted only while operating in XInput mode.
    // 0..255 host values map to 0..255 on PE6, but only 0..7% on PB7.
    if (operatingMode == MODE_XINPUT && XInput.connected())
    {
        const uint8_t left = hostLeftRumble;
        const uint8_t right = hostRightRumble;
        const uint8_t scaledRight =
            (uint8_t)(((uint16_t)right * RIGHT_RUMBLE_MAX_DUTY + 127U) / 255U);
        setRumbleMotorDuty(left, scaledRight);
    }
    else
    {
        setRumbleMotorDuty(0, 0);
    }
}

// ============================================================
// SETUP
// ============================================================

void setup()
{
    // Normal hardware startup; no debug reports, USB detach or boot delay.
    // Ensure both motors are OFF at the earliest opportunity.
    initializeModeRumble();
    disableJtag();

    configureButtons();
    configureAnalog();
    initializeState();

    XInput.setJoystickRange(-512, 511);
    XInput.setTriggerRange(0, ADC_MAX);
    XInput.setAutoSend(false);
    XInput.setReceiveCallback(onXInputReceive);
    XInput.begin();
    setNeutralXInputState();

    // Fail-safe default is QMK. U2's acknowledged choice overrides it.
    operatingMode = MODE_QMK;
    modeSynchronized = false;
    lastXInputReport = millis();
    initializeUartLink();
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop()
{
    // Service incoming commands before scanning or sending any report.
    receiveUartCommands();
    serviceUartLink();
    updateModeRumble();
    scanButtons();
    scanAnalog();
    serviceStateSnapshot();
    serviceLiveState();
    sendXInputReport();
}
