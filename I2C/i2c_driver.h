/**
 * @file    i2c_driver.h
 * @brief   I2C Master Driver — Public API Header
 *
 * Exposes the complete driver interface: configuration types, status codes,
 * and all function prototypes. Application code includes only this header;
 * it never touches i2c_registers.h directly.
 *
 * Layer : Driver API layer
 *
 * Design notes:
 *  - No dynamic memory (malloc/free) is used anywhere in this driver.
 *  - All public functions return an I2C_Status_t code.
 *  - The driver supports up to I2C_MAX_INSTANCES physical peripherals.
 *  - A single global ISR handler is provided; the application must wire it
 *    to the hardware vector table for the chosen peripheral.
 */

#ifndef I2C_DRIVER_H
#define I2C_DRIVER_H

#include <stdint.h>
#include <stddef.h>   /* size_t */
#include "i2c_registers.h"

/* =========================================================================
 * Driver-wide constants
 * ========================================================================= */
#define I2C_MAX_INSTANCES   (3U)   /*!< Number of physical I2C peripherals   */
#define I2C_MAX_BUS_ADDR    (127U) /*!< Highest valid 7-bit address          */
#define I2C_SCAN_FIRST_ADDR (0x08U)/*!< First address tested during bus scan */
#define I2C_SCAN_LAST_ADDR  (0x77U)/*!< Last  address tested during bus scan */

/* =========================================================================
 * Status / Error Codes
 * All driver functions return one of these values.
 * ========================================================================= */
typedef enum {
    I2C_OK        = 0,  /*!< Operation completed successfully          */
    I2C_BUSY      = 1,  /*!< Bus or peripheral is busy                 */
    I2C_ERROR     = 2,  /*!< Generic / unrecoverable hardware error     */
    I2C_TIMEOUT   = 3,  /*!< Operation did not complete within deadline */
    I2C_NACK      = 4,  /*!< No acknowledge received from slave        */
    I2C_INVALID   = 5   /*!< Invalid parameter passed to function       */
} I2C_Status_t;

/* =========================================================================
 * Bus Speed Selection
 * ========================================================================= */
typedef enum {
    I2C_SPEED_STANDARD = 0, /*!< 100 kHz — Standard Mode */
    I2C_SPEED_FAST     = 1  /*!< 400 kHz — Fast Mode     */
} I2C_Speed_t;

/* =========================================================================
 * Interrupt Enable Flags (bit-field, OR together as needed)
 * ========================================================================= */
typedef enum {
    I2C_IRQ_NONE   = 0x00, /*!< No interrupts                         */
    I2C_IRQ_EVENT  = 0x01, /*!< Event interrupts (SB, ADDR, BTF, …)  */
    I2C_IRQ_ERROR  = 0x02, /*!< Error interrupts (BERR, ARLO, AF, …) */
    I2C_IRQ_BUFFER = 0x04  /*!< Buffer interrupts (TXE, RXNE)         */
} I2C_IrqMode_t;

/* =========================================================================
 * Driver Operational State
 * Tracks what the ISR is currently doing (used for interrupt-driven flows).
 * ========================================================================= */
typedef enum {
    I2C_STATE_RESET   = 0, /*!< Not initialised          */
    I2C_STATE_READY   = 1, /*!< Idle, ready for transfer */
    I2C_STATE_TX      = 2, /*!< Transmit in progress     */
    I2C_STATE_RX      = 3, /*!< Receive  in progress     */
    I2C_STATE_ERROR   = 4  /*!< Error state              */
} I2C_State_t;

/* =========================================================================
 * Configuration Structure
 * Passed to i2c_init() to fully describe the desired peripheral setup.
 * ========================================================================= */
typedef struct {
    uint8_t       instance;   /*!< Peripheral index: 0 = I2C0, 1 = I2C1 …   */
    I2C_Speed_t   speed;      /*!< Bus speed: standard or fast               */
    uint8_t       own_addr;   /*!< 7-bit own address (slave role, 0=unused)  */
    I2C_IrqMode_t irq_mode;   /*!< Interrupt flags to enable at init         */
    uint8_t       ack_enable; /*!< 1 = enable ACK on received byte           */
} I2C_Config_t;

/* =========================================================================
 * Handle Structure
 * One instance per physical peripheral; holds live state and config.
 * Passed by pointer to every driver function so the API is reentrant across
 * different peripherals.
 * ========================================================================= */
typedef struct {
    I2C_RegDef_t  *reg;         /*!< Pointer to peripheral register block  */
    I2C_Config_t   config;      /*!< Configuration snapshot from i2c_init  */
    I2C_State_t    state;       /*!< Current operational state              */
    I2C_Status_t   last_error;  /*!< Most recent error code (ISR-set)       */

    /* Interrupt-driven transfer context */
    uint8_t       *tx_buf;      /*!< Transmit buffer pointer (ISR use)      */
    uint16_t       tx_len;      /*!< Bytes remaining to transmit            */
    uint8_t       *rx_buf;      /*!< Receive  buffer pointer (ISR use)      */
    uint16_t       rx_len;      /*!< Bytes remaining to receive             */
    uint8_t        slave_addr;  /*!< Active slave address (ISR use)         */
} I2C_Handle_t;

/* =========================================================================
 * Bus Scan Result
 * Returned by i2c_scan_bus(); caller supplies the storage array.
 * ========================================================================= */
typedef struct {
    uint8_t  found[I2C_MAX_BUS_ADDR + 1]; /*!< 1 if device at that address */
    uint8_t  count;                        /*!< Total devices detected       */
} I2C_ScanResult_t;

/* =========================================================================
 * Function Prototypes
 * ========================================================================= */

/* --- Initialisation & Control ------------------------------------------- */

/**
 * @brief  Initialise an I2C peripheral.
 *
 * Configures the clock divider, rise-time register, address register, and
 * interrupt enables. Must be called before any transfer function.
 *
 * @param  handle  Pointer to an uninitialised I2C_Handle_t (caller-allocated).
 * @param  config  Pointer to a fully populated I2C_Config_t.
 * @return I2C_OK on success; I2C_INVALID if pointers or instance are bad.
 */
I2C_Status_t i2c_init(I2C_Handle_t *handle, const I2C_Config_t *config);

/**
 * @brief  De-initialise an I2C peripheral (disable + reset).
 * @param  handle  Initialised handle.
 * @return I2C_OK always.
 */
I2C_Status_t i2c_deinit(I2C_Handle_t *handle);

/**
 * @brief  Enable or disable specific interrupt sources.
 * @param  handle   Initialised handle.
 * @param  irq_mode Bitmask of I2C_IrqMode_t values.
 * @param  enable   1 = enable, 0 = disable.
 * @return I2C_OK or I2C_INVALID.
 */
I2C_Status_t i2c_irq_control(I2C_Handle_t *handle, I2C_IrqMode_t irq_mode,
                               uint8_t enable);

/* --- Low-level Master Bus Control --------------------------------------- */

/**
 * @brief  Generate a START condition on the bus.
 * @param  handle  Initialised handle.
 * @return I2C_OK | I2C_TIMEOUT | I2C_BUSY.
 */
I2C_Status_t i2c_master_start(I2C_Handle_t *handle);

/**
 * @brief  Generate a STOP condition on the bus.
 * @param  handle  Initialised handle.
 * @return I2C_OK | I2C_TIMEOUT.
 */
I2C_Status_t i2c_master_stop(I2C_Handle_t *handle);

/**
 * @brief  Write one byte in master transmitter mode.
 *
 * Waits for TXE (Tx Data Register Empty) then loads the data register.
 * Also waits for BTF (Byte Transfer Finished) before returning.
 *
 * @param  handle  Initialised handle.
 * @param  byte    Byte to transmit.
 * @return I2C_OK | I2C_NACK | I2C_TIMEOUT | I2C_ERROR.
 */
I2C_Status_t i2c_master_write_byte(I2C_Handle_t *handle, uint8_t byte);

/**
 * @brief  Read one byte in master receiver mode.
 *
 * Manages ACK/NACK generation: sets NACK before the last byte so the slave
 * knows to release the bus.
 *
 * @param  handle  Initialised handle.
 * @param  byte    Pointer where the received byte is stored.
 * @param  last    1 if this is the final byte of the transfer (sends NACK).
 * @return I2C_OK | I2C_TIMEOUT | I2C_ERROR.
 */
I2C_Status_t i2c_master_read_byte(I2C_Handle_t *handle, uint8_t *byte,
                                    uint8_t last);

/* --- High-level Data Transfer APIs -------------------------------------- */

/**
 * @brief  Write a block of bytes to a slave device (blocking, polled).
 *
 * Generates START, sends the slave write address, transmits every byte in
 * the buffer, then generates STOP.
 *
 * @param  handle      Initialised handle.
 * @param  slave_addr  7-bit slave address (not shifted).
 * @param  data        Pointer to data buffer.
 * @param  length      Number of bytes to send.
 * @return I2C_OK | I2C_NACK | I2C_TIMEOUT | I2C_BUSY | I2C_ERROR.
 */
I2C_Status_t i2c_write(I2C_Handle_t *handle, uint8_t slave_addr,
                         const uint8_t *data, size_t length);

/**
 * @brief  Read a block of bytes from a slave device (blocking, polled).
 *
 * Generates START, sends the slave read address, receives every byte into
 * the buffer (with correct ACK/NACK sequencing), then generates STOP.
 *
 * @param  handle      Initialised handle.
 * @param  slave_addr  7-bit slave address.
 * @param  data        Pointer to receive buffer.
 * @param  length      Number of bytes to receive.
 * @return I2C_OK | I2C_NACK | I2C_TIMEOUT | I2C_BUSY | I2C_ERROR.
 */
I2C_Status_t i2c_read(I2C_Handle_t *handle, uint8_t slave_addr,
                        uint8_t *data, size_t length);

/**
 * @brief  Write to a specific register inside a slave device.
 *
 * Performs a single I2C write transaction: [START | slave_addr+W | reg_addr
 * | data[0] … data[length-1] | STOP].
 *
 * @param  handle      Initialised handle.
 * @param  slave_addr  7-bit slave address.
 * @param  reg_addr    Register address to write.
 * @param  data        Data buffer.
 * @param  length      Bytes to write (may be 1 for a single register).
 * @return I2C_OK or error code.
 */
I2C_Status_t i2c_write_register(I2C_Handle_t *handle, uint8_t slave_addr,
                                  uint8_t reg_addr, const uint8_t *data,
                                  size_t length);

/**
 * @brief  Read from a specific register inside a slave device.
 *
 * Performs a combined write-then-read: [START | slave_addr+W | reg_addr |
 * RESTART | slave_addr+R | data… | STOP].
 *
 * @param  handle      Initialised handle.
 * @param  slave_addr  7-bit slave address.
 * @param  reg_addr    Register address to read from.
 * @param  data        Receive buffer.
 * @param  length      Bytes to read.
 * @return I2C_OK or error code.
 */
I2C_Status_t i2c_read_register(I2C_Handle_t *handle, uint8_t slave_addr,
                                 uint8_t reg_addr, uint8_t *data,
                                 size_t length);

/* --- Interrupt Service Routine ------------------------------------------ */

/**
 * @brief  Unified ISR handler for I2C event and error interrupts.
 *
 * Wire this function to both the EVT and ERR interrupt vectors for the
 * chosen peripheral in your vector table (or call it from your platform's
 * IRQ handlers). It services all flags and advances the interrupt-driven
 * state machine.
 *
 * @param  handle  Handle of the peripheral that generated the interrupt.
 */
void i2c_irq_handler(I2C_Handle_t *handle);

/* --- Status & Diagnostics ----------------------------------------------- */

/**
 * @brief  Check whether the I2C bus is currently busy.
 * @param  handle  Initialised handle.
 * @return 1 if busy, 0 if free.
 */
uint8_t i2c_is_busy(const I2C_Handle_t *handle);

/**
 * @brief  Return the last error code recorded by the ISR.
 * @param  handle  Initialised handle.
 * @return Last I2C_Status_t error value.
 */
I2C_Status_t i2c_get_last_error(const I2C_Handle_t *handle);

/* --- Utility ------------------------------------------------------------ */

/**
 * @brief  Scan the I2C bus and record all responding device addresses.
 *
 * Sends a zero-length write to every address from I2C_SCAN_FIRST_ADDR to
 * I2C_SCAN_LAST_ADDR. A device is considered present when it ACKs the
 * address phase.
 *
 * @param  handle  Initialised handle.
 * @param  result  Caller-allocated I2C_ScanResult_t; filled by this function.
 * @return I2C_OK or I2C_INVALID.
 */
I2C_Status_t i2c_scan_bus(I2C_Handle_t *handle, I2C_ScanResult_t *result);

/**
 * @brief  Recover a stuck I2C bus (SCL/SDA locked low).
 *
 * Issues a software reset, clocks out up to 9 dummy cycles, then generates
 * a STOP condition so slaves release the bus.
 *
 * @param  handle  Initialised handle.
 * @return I2C_OK always (best-effort recovery).
 */
I2C_Status_t i2c_reset_bus(I2C_Handle_t *handle);

#endif /* I2C_DRIVER_H */
