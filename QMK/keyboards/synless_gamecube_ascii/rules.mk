# GameCube ASCII Keyboard - U2

# Custom MCP23017 matrix scanner
CUSTOM_MATRIX = lite
SRC += matrix.c controller_uart.c

# Enable the AVR I2C driver for MCP23017
I2C_DRIVER_REQUIRED = yes

# U1 controller communication over USART1
UART_DRIVER_REQUIRED = yes

MOUSEKEY_ENABLE = yes
EXTRAKEY_ENABLE = yes

# U2 Arduino Leonardo / Caterina bootloader
BOOTLOADER = caterina