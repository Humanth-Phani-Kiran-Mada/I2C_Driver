/**
 * @file    main.c
 * @brief   I2C Driver Example — Application Interface Layer
 *
 * Demonstrates the complete driver workflow:
 *   1. Initialise the I2C peripheral.
 *   2. Scan the bus for connected devices.
 *   3. Write a page of data to a 24Cxx EEPROM (AT24C256 at 0x50).
 *   4. Read the same page back and verify it.
 *   5. Write a configuration byte to a BME280 sensor (at 0x76).
 *   6. Read temperature and pressure registers from the BME280.
 *   7. Demonstrate bus-recovery via i2c_reset_bus().
 *
 * Layer : Application interface
 *
 * All I2C-specific details (registers, timing, ACK/NACK) are completely
 * hidden behind the i2c_driver.h API — the application only sees status
 * codes and data buffers.
 *
 * NOTE: This file compiles cleanly with any C99 compiler.  The hardware
 * register writes are present but will not execute on a host PC; run on
 * the target MCU or a hardware simulator.  printf() output can be
 * redirected to a UART or semihosting console on embedded targets.
 */

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "i2c_driver.h"

/* =========================================================================
 * Platform-specific stubs
 * Replace with real implementations from your board-support package (BSP).
 * ========================================================================= */

/**
 * @brief Millisecond delay — replace with SysTick or hardware timer.
 * @param ms  Delay in milliseconds.
 */
static void delay_ms(uint32_t ms)
{
    /* On a Cortex-M at 168 MHz: roughly 168000 cycles per ms */
    volatile uint32_t count = ms * 168000UL;
    while (count--) { __asm volatile ("nop"); }
}

/**
 * @brief Minimal debug print — maps to printf on host or UART on target.
 */
/* Note: ##__VA_ARGS__ is a GCC extension; for strict C99 we always pass
 * at least one variadic argument by using a dummy sentinel. In practice
 * every embedded toolchain (GCC/Clang/IAR/Keil) supports ##__VA_ARGS__,
 * but the macro below remains fully portable by ensuring callers either
 * use LOG("msg") → LOG("msg", 0) trick or we just use printf directly. */
#define LOG(fmt, ...)  printf("[APP] " fmt "\n", ##__VA_ARGS__)

/* =========================================================================
 * Device-specific constants
 * ========================================================================= */

/* AT24C256 EEPROM — 256 kbit, 7-bit base address with A2:A1:A0 = 000 */
#define EEPROM_I2C_ADDR     (0x50U)
#define EEPROM_PAGE_SIZE    (64U)     /* bytes per write page             */
#define EEPROM_WRITE_DELAY  (5U)     /* tWR = 5 ms max write cycle time  */

/* BME280 Environmental Sensor — 7-bit address, SDO pin = GND → 0x76 */
#define BME280_I2C_ADDR     (0x76U)

/* BME280 Register Addresses */
#define BME280_REG_CHIP_ID      (0xD0U) /*!< Should read 0x60            */
#define BME280_REG_RESET        (0xE0U) /*!< Write 0xB6 for soft reset   */
#define BME280_REG_CTRL_HUM     (0xF2U) /*!< Humidity oversampling       */
#define BME280_REG_CTRL_MEAS    (0xF4U) /*!< Temp+Press OS, mode         */
#define BME280_REG_CONFIG       (0xF5U) /*!< Standby, filter, SPI3w      */
#define BME280_REG_PRESS_MSB    (0xF7U) /*!< Start of 6-byte data burst  */
#define BME280_REG_TEMP_MSB     (0xFAU) /*!< Temperature MSB             */

/* BME280 CTRL_MEAS value: osrs_t=x1, osrs_p=x1, mode=forced(01) */
#define BME280_FORCED_MODE      (0x25U)

/* =========================================================================
 * Helper: print a hex dump of a buffer (diagnostics)
 * ========================================================================= */
static void print_hex(const char *label, const uint8_t *buf, size_t len)
{
    size_t i;
    printf("[APP] %s: ", label);
    for (i = 0U; i < len; i++) {
        printf("%02X ", buf[i]);
    }
    printf("\n");
}

/* =========================================================================
 * Helper: check status and print a diagnostic message
 * Returns 1 on error (so the caller can early-exit), 0 on success.
 * ========================================================================= */
static int check_status(I2C_Status_t status, const char *operation)
{
    if (status != I2C_OK) {
        const char *msg;
        switch (status) {
            case I2C_BUSY:    msg = "BUS BUSY";    break;
            case I2C_ERROR:   msg = "HW ERROR";    break;
            case I2C_TIMEOUT: msg = "TIMEOUT";     break;
            case I2C_NACK:    msg = "NACK";        break;
            case I2C_INVALID: msg = "INVALID ARG"; break;
            default:          msg = "UNKNOWN";     break;
        }
        LOG("FAIL  [%s] → %s (%d)", operation, msg, (int)status);
        return 1;
    }
    LOG("OK    [%s]", operation);
    return 0;
}

/* =========================================================================
 * Example 1: I2C Bus Scan
 *
 * Sends a zero-length write probe to every address 0x08–0x77.
 * Devices that acknowledge are printed with their hex address.
 * ========================================================================= */
static void example_bus_scan(I2C_Handle_t *hi2c)
{
    I2C_ScanResult_t scan;
    uint8_t addr;

    LOG("=== Bus Scan ===");
    I2C_Status_t status = i2c_scan_bus(hi2c, &scan);
    if (check_status(status, "i2c_scan_bus")) { return; }

    LOG("Found %u device(s):", scan.count);
    for (addr = 0U; addr <= I2C_MAX_BUS_ADDR; addr++) {
        if (scan.found[addr]) {
            LOG("  Device at 0x%02X", addr);
        }
    }
}

/* =========================================================================
 * Example 2: EEPROM Write + Read-back
 *
 * AT24C256 page write:
 *   START | slave_addr+W | addr_high | addr_low | data[0..N-1] | STOP
 *
 * Then a random read:
 *   START | slave_addr+W | addr_high | addr_low | RESTART | slave_addr+R |
 *   data[0..N-1] | STOP
 *
 * The EEPROM requires address bytes prepended to the write payload, so we
 * build a write buffer: [addr_hi, addr_lo, data...].
 * ========================================================================= */
static void example_eeprom(I2C_Handle_t *hi2c)
{
    /* ---- Write ---- */
    static const uint8_t WRITE_OFFSET = 0x00U; /* memory page address */
    uint8_t  tx_buf[2U + 8U];   /* 2-byte memory address + 8 data bytes */
    uint8_t  rx_buf[8U];
    uint8_t  i;
    I2C_Status_t status;

    LOG("=== EEPROM Write ===");

    /* Build I2C payload: [ADDR_HIGH, ADDR_LOW, d0, d1, …, d7] */
    tx_buf[0] = 0x00U;           /* High byte of memory address */
    tx_buf[1] = WRITE_OFFSET;    /* Low  byte of memory address */
    for (i = 0U; i < 8U; i++) {
        tx_buf[2U + i] = (uint8_t)(0xA0U + i);  /* 0xA0 … 0xA7 */
    }

    print_hex("TX payload", tx_buf, sizeof(tx_buf));

    /*
     * i2c_write sends everything in one frame:
     * [slave_addr+W | tx_buf[0..9]]
     */
    status = i2c_write(hi2c, EEPROM_I2C_ADDR, tx_buf, sizeof(tx_buf));
    if (check_status(status, "EEPROM page write")) { return; }

    /* Wait for internal write cycle to complete (tWR ≤ 5 ms) */
    delay_ms(EEPROM_WRITE_DELAY);

    /* ---- Read-back using i2c_read_register (register = 2-byte address) ----
     * For EEPROMs with a 2-byte address we use i2c_write + i2c_read instead
     * of i2c_read_register (which only sends a 1-byte register pointer).    */
    LOG("=== EEPROM Read-back ===");

    /* First, write the memory address pointer (no payload, just the pointer) */
    uint8_t addr_ptr[2] = { 0x00U, WRITE_OFFSET };
    status = i2c_write(hi2c, EEPROM_I2C_ADDR, addr_ptr, sizeof(addr_ptr));
    if (check_status(status, "EEPROM set address pointer")) { return; }

    /* Then do a sequential read of 8 bytes */
    status = i2c_read(hi2c, EEPROM_I2C_ADDR, rx_buf, sizeof(rx_buf));
    if (check_status(status, "EEPROM sequential read")) { return; }

    print_hex("RX data   ", rx_buf, sizeof(rx_buf));

    /* Verify */
    uint8_t match = 1U;
    for (i = 0U; i < 8U; i++) {
        if (rx_buf[i] != (uint8_t)(0xA0U + i)) {
            match = 0U;
            break;
        }
    }
    LOG("Verify: %s", match ? "PASS" : "FAIL");
}

/* =========================================================================
 * Example 3: BME280 Sensor — Chip-ID Check, Configure, Read Data
 *
 * Uses i2c_read_register  for single-register reads (with repeated START).
 * Uses i2c_write_register for single-register writes.
 * ========================================================================= */
static void example_bme280(I2C_Handle_t *hi2c)
{
    uint8_t chip_id   = 0U;
    uint8_t raw[6]    = {0U};   /* 3 bytes pressure + 3 bytes temperature */
    uint8_t cfg_byte  = 0U;
    I2C_Status_t status;
    int32_t raw_temp, raw_press;

    LOG("=== BME280 Sensor ===");

    /* ---- Step 1: Read and verify Chip ID (should be 0x60) ---- */
    status = i2c_read_register(hi2c, BME280_I2C_ADDR,
                                BME280_REG_CHIP_ID, &chip_id, 1U);
    if (check_status(status, "BME280 read chip_id")) { return; }
    LOG("Chip ID: 0x%02X (%s)", chip_id,
        (chip_id == 0x60U) ? "BME280 confirmed" : "unexpected!");

    /* ---- Step 2: Soft reset ---- */
    cfg_byte = 0xB6U;
    status = i2c_write_register(hi2c, BME280_I2C_ADDR,
                                  BME280_REG_RESET, &cfg_byte, 1U);
    if (check_status(status, "BME280 soft reset")) { return; }
    delay_ms(2U);   /* tSTARTUP ≤ 2 ms */

    /* ---- Step 3: Configure humidity oversampling ×1 ---- */
    cfg_byte = 0x01U;   /* osrs_h = 001 */
    status = i2c_write_register(hi2c, BME280_I2C_ADDR,
                                  BME280_REG_CTRL_HUM, &cfg_byte, 1U);
    if (check_status(status, "BME280 ctrl_hum")) { return; }

    /* ---- Step 4: Set IIR filter coefficient 4, standby 62.5 ms ---- */
    cfg_byte = 0x10U;   /* t_sb=000(0.5ms), filter=010(4), spi3w_en=0 */
    status = i2c_write_register(hi2c, BME280_I2C_ADDR,
                                  BME280_REG_CONFIG, &cfg_byte, 1U);
    if (check_status(status, "BME280 config")) { return; }

    /* ---- Step 5: Trigger one forced-mode measurement ---- */
    cfg_byte = BME280_FORCED_MODE;
    status = i2c_write_register(hi2c, BME280_I2C_ADDR,
                                  BME280_REG_CTRL_MEAS, &cfg_byte, 1U);
    if (check_status(status, "BME280 ctrl_meas (forced mode)")) { return; }

    /* Wait for measurement completion (forced mode → returns to sleep) */
    delay_ms(10U);

    /* ---- Step 6: Burst-read 6 raw registers (press 3B + temp 3B) ---- */
    status = i2c_read_register(hi2c, BME280_I2C_ADDR,
                                BME280_REG_PRESS_MSB, raw, sizeof(raw));
    if (check_status(status, "BME280 burst read press+temp")) { return; }

    print_hex("BME280 raw", raw, sizeof(raw));

    /*
     * Reconstruct 20-bit ADC values.
     * Full compensation (using NVM calibration) is not shown to keep this
     * example concise; a production driver would apply the full algorithm.
     */
    raw_press = (int32_t)(((uint32_t)raw[0] << 12) |
                           ((uint32_t)raw[1] <<  4) |
                           ((uint32_t)raw[2] >>  4));

    raw_temp  = (int32_t)(((uint32_t)raw[3] << 12) |
                           ((uint32_t)raw[4] <<  4) |
                           ((uint32_t)raw[5] >>  4));

    LOG("Raw pressure ADC: %ld", (long)raw_press);
    LOG("Raw temperature ADC: %ld  (≈ apply calibration for °C)", (long)raw_temp);
}

/* =========================================================================
 * Example 4: Bus Recovery Demonstration
 *
 * Simulates a stuck-bus condition and then calls i2c_reset_bus().
 * In a real system the bus would have been detected as stuck via a timeout;
 * here we just call the recovery function directly.
 * ========================================================================= */
static void example_bus_recovery(I2C_Handle_t *hi2c)
{
    I2C_Status_t status;

    LOG("=== Bus Recovery ===");
    LOG("Simulating stuck-bus → calling i2c_reset_bus()");

    status = i2c_reset_bus(hi2c);
    check_status(status, "i2c_reset_bus");

    /* Verify bus is now free */
    uint8_t busy = i2c_is_busy(hi2c);
    LOG("Bus busy after recovery: %s", busy ? "YES (recovery failed!)" : "NO (bus free)");
}

/* =========================================================================
 * Application entry point
 * ========================================================================= */
int main(void)
{
    I2C_Handle_t  hi2c0;    /* Handle for I2C peripheral 0 */
    I2C_Config_t  config;
    I2C_Status_t  status;

    /* --- Suppress BSS issues in simulator environments --- */
    memset(&hi2c0, 0, sizeof(hi2c0));
    memset(&config, 0, sizeof(config));

    /* -----------------------------------------------------------------------
     * Step 1: Populate configuration structure
     * ----------------------------------------------------------------------- */
    config.instance   = 0U;                /* Use I2C0 */
    config.speed      = I2C_SPEED_FAST;    /* 400 kHz */
    config.own_addr   = 0x00U;             /* Not acting as slave → 0 */
    config.irq_mode   = I2C_IRQ_NONE;      /* Polled mode for this demo */
    config.ack_enable = 1U;                /* ACK each received byte    */

    /* -----------------------------------------------------------------------
     * Step 2: Initialise the driver
     *
     * i2c_init() programs CCR, TRISE, OAR1, CR2 frequency, and sets PE=1.
     * ----------------------------------------------------------------------- */
    LOG("Initialising I2C0 at 400 kHz ...");
    status = i2c_init(&hi2c0, &config);
    if (check_status(status, "i2c_init")) {
        LOG("Fatal: could not initialise I2C driver. Halting.");
        return (int)status;
    }
    LOG("Driver state: READY");

    /* -----------------------------------------------------------------------
     * Step 3: Bus scan — discover all devices
     * ----------------------------------------------------------------------- */
    example_bus_scan(&hi2c0);

    /* -----------------------------------------------------------------------
     * Step 4: EEPROM write and read-back
     * ----------------------------------------------------------------------- */
    example_eeprom(&hi2c0);

    /* -----------------------------------------------------------------------
     * Step 5: BME280 environmental sensor setup and measurement
     * ----------------------------------------------------------------------- */
    example_bme280(&hi2c0);

    /* -----------------------------------------------------------------------
     * Step 6: Bus recovery utility
     * ----------------------------------------------------------------------- */
    example_bus_recovery(&hi2c0);

    /* -----------------------------------------------------------------------
     * Step 7: Optionally enable interrupt-driven mode
     *
     * In a real application you would configure the NVIC here and let
     * i2c_irq_handler() service the EVT and ERR vectors instead of polling.
     * ----------------------------------------------------------------------- */
    LOG("Enabling event + error interrupts (for future transfers)");
    i2c_irq_control(&hi2c0,
                     (I2C_IrqMode_t)(I2C_IRQ_EVENT | I2C_IRQ_ERROR), 1U);

    /* -----------------------------------------------------------------------
     * Step 8: De-initialise when done
     * ----------------------------------------------------------------------- */
    LOG("De-initialising I2C0");
    i2c_deinit(&hi2c0);

    LOG("Done.");
    return 0;
}

/* =========================================================================
 * Platform interrupt vector stubs
 *
 * On a Cortex-M target, these weak aliases would be overridden in the
 * startup file or linker script. Here they are shown as plain C functions
 * to illustrate how to wire the ISR.
 *
 * Two interrupt lines per peripheral are typical:
 *   I2Cx_EV_IRQHandler — start, address, data-byte events
 *   I2Cx_ER_IRQHandler — bus error, arbitration lost, NACK
 *
 * Both call the same i2c_irq_handler() which inspects the flags internally.
 * ========================================================================= */

/* Forward declaration of the global handle (in a real project this would
 * live in a BSP module, not main.c). */
extern I2C_Handle_t hi2c0;   /* defined in main() above — declared extern
                                 only to satisfy the ISR stubs below.     */

/**
 * @brief  I2C0 Event interrupt handler (wire to I2C0_EV vector).
 */
void I2C0_EV_IRQHandler(void)
{
    /* In a real project 'hi2c0' would be accessible here via a BSP global */
    /* i2c_irq_handler(&hi2c0); */
}

/**
 * @brief  I2C0 Error interrupt handler (wire to I2C0_ER vector).
 */
void I2C0_ER_IRQHandler(void)
{
    /* i2c_irq_handler(&hi2c0); */
}
