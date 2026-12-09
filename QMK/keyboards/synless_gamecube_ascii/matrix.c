#include "quantum.h"
#include "i2c_master.h"

#define MCP23017_ADDR 0x40

#define MCP_IODIRA 0x00
#define MCP_IODIRB 0x01
#define MCP_GPPUA  0x0C
#define MCP_GPPUB  0x0D
#define MCP_OLATA  0x14
#define MCP_OLATB  0x15

#define MCP_TIMEOUT_MS 10

static const pin_t column_pins[MATRIX_COLS] = {
    D5, D4, D6, D7, B4, B5, B6, C6
};

static bool mcp_write(uint8_t reg, uint8_t value) {
    return i2c_write_register(
        MCP23017_ADDR,
        reg,
        &value,
        1,
        MCP_TIMEOUT_MS
    ) == I2C_STATUS_SUCCESS;
}

static bool release_all_rows(void) {
    bool ok = true;

    ok &= mcp_write(MCP_IODIRA, 0xFF);
    ok &= mcp_write(MCP_IODIRB, 0xFF);

    return ok;
}

void matrix_init_custom(void) {
    for (uint8_t col = 0; col < MATRIX_COLS; col++) {
        setPinInputHigh(column_pins[col]);
    }

    i2c_init();

    // Keep output latches LOW before enabling any row output.
    mcp_write(MCP_OLATA, 0x00);
    mcp_write(MCP_OLATB, 0x00);

    // All rows initially high-impedance.
    release_all_rows();

    // Enable MCP23017 internal pull-ups.
    mcp_write(MCP_GPPUA, 0xFF);
    mcp_write(MCP_GPPUB, 0xFF);
}

bool matrix_scan_custom(matrix_row_t current_matrix[]) {
    bool changed = false;

    for (uint8_t row = 0; row < MATRIX_ROWS; row++) {
        uint8_t bank = row / 8;
        uint8_t bit  = row % 8;

        // Release every row before selecting the next one.
        if (!release_all_rows()) {
            continue;
        }

        // Configure exactly one row as OUTPUT LOW.
        uint8_t direction = (uint8_t)~(1U << bit);
        uint8_t reg = bank == 0 ? MCP_IODIRA : MCP_IODIRB;

        if (!mcp_write(reg, direction)) {
            continue;
        }

        matrix_row_t row_state = 0;

        for (uint8_t col = 0; col < MATRIX_COLS; col++) {
            if (!readPin(column_pins[col])) {
                row_state |= ((matrix_row_t)1 << col);
            }
        }

        if (current_matrix[row] != row_state) {
            current_matrix[row] = row_state;
            changed = true;
        }
    }

    release_all_rows();

    return changed;
}
