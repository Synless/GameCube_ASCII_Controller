# GameCube ASCII Controller

<img width="768" height="600" alt="logo_small" src="https://github.com/user-attachments/assets/ec5ddac0-b8ef-4f4f-8d58-f83e0091a84c" />


## 

Custom PCBs and firmware for a PC-compatible **GameCube ASCII Keyboard Controller** that combines a keyboard, mouse, and Xbox 360-compatible gamepad.

[Project page](https://synless.fr/gc_ascii_controller.html)

## Hardware

Two **ATmega32U4** microcontrollers share a USB connection through an onboard hub:

- **U1 - Arduino / XInput:** GameCube buttons, analog sticks, triggers, left rumble motor, GPIO expander for U2
- **U2 - QMK:** keyboard matrix (MCP23017 I²C expander), mouse controls, and mode switching.
- **U1 ↔ U2:** UART at **500,000 baud**.
- **USB connectivity:** USB-C connection through an onboard USB 2.0 hub, allowing both microcontrollers to communicate with the PC over a single cable.

The KiCad design comprises the main board (1), right-hand board (2), right joystick board (3), and USB board (4).

<img width="600" height="265" alt="pcbs_numbers_small" src="https://github.com/user-attachments/assets/e5dbd1a8-bac8-434c-938f-213583edf974" />

Some elements are retained from the original controllers such as the trigger boards and brackets.
I also repurposed the 47µF capacitor from the original PCB onto the new PCB, in the same position, mainly for aesthetic.

## Controls

The device starts in **QMK / mouse mode**.

| Control | QMK / Mouse mode | XInput mode |
| --- | --- | --- |
| Left stick | Mouse pointer | Xbox left stick |
| C-stick | Vertical / horizontal scrolling | Xbox right stick |
| GameCube A / B / Z | Left / right / middle mouse click | Xbox A / B / RB |
| GameCube X / Y | Browser forward / back | Xbox X / Y |
| GameCube Start | Play / pause | Xbox Start |
| D-pad | Arrow keys | Xbox D-pad |
| Analog triggers | — | Xbox left / right trigger |
| **Fn + Caps Lock** | Switch to XInput | Switch to QMK / mouse |
| **Fn + Henkan** (first key right of Space) | U2 / QMK bootloader | U2 / QMK bootloader |
| **Fn + Katakana/Hiragana** (second key right of Space) | U1 / Arduino bootloader | U1 / Arduino bootloader |

The physical keyboard continues to work in both modes.

## Firmware and flashing

**U2 — QMK:** Copy the keyboard folder into the QMK firmware `keyboards/` directory, then build or flash:

```sh
qmk compile -kb synless_gamecube_ascii -km default
qmk flash -kb synless_gamecube_ascii -km default
```

**U1 — Arduino:** Open the supplied `.ino` sketch in Arduino IDE, using the **Arduino Leonardo XInput** board package and [ArduinoXInput](https://github.com/dmadison/ArduinoXInput).

### Bootloader and fuses

The U2 ATmega32U4 uses the **Caterina bootloader**. For this tested board, the working fuse settings include:

| Fuse | Value | Note |
| --- | --- | --- |
| **High fuse** | **`0x98`** | BOOTRST enabled; required for Fn + Henkan software bootloader entry |
| Extended fuse | `0xF3` | Value read from the working U2 |

The original high-fuse value `0x99` caused the software bootloader shortcut to reset directly into QMK. Changing **only BOOTRST** (`0x99` → `0x98`) fixed it.

## Hardware files

Editable KiCad schematics and PCB layouts are provided for modification. Regenerate Gerber, drill, BOM, and assembly files from the latest design before manufacturing.
