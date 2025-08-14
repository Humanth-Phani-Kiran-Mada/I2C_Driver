/**
 * @file    i2c_driver.c
 * @brief   I2C Master Driver — Implementation
 *
 * Implements all functions declared in i2c_driver.h using direct register
 * access defined in i2c_registers.h. No HAL middleware, no RTOS primitives,
 * no dynamic memory.
 *
 * Layer : Driver Implementation layer
 *
 * Coding conventions:
 *  - Every public function validates its arguments and returns a status code.
 *  - Polling loops are guarded by a decrementing timeout counter.
 *  - Status register SR2 must be read after SR1 to clear the ADDR flag;
 *    this is captured in the helper i2c_clear_addr_flag().
 *  - The ISR handler updates handle->state and handle->last_error so the
 *    foreground can detect completion or failure.
 */

#include "i2c_driver.h"
#include "i2c_registers.h"
#include <string.h>   /* memset */

/* =========================================================================
 * Private helper prototypes (not exposed in the header)
 * ========================================================================= */
static I2C_RegDef_t *prv_get_reg(uint8_t instance);
static I2C_Status_t  prv_wait_flag(I2C_Handle_t *handle,
                                    volatile uint32_t *reg,
                                    uint32_t flag, uint8_t set);
static void          prv_clear_addr_flag(I2C_Handle_t *handle);
static I2C_Status_t  prv_send_addr(I2C_Handle_t *handle,
                                    uint8_t slave_addr, uint8_t read_write);
static I2C_Status_t  prv_check_errors(I2C_Handle_t *handle);
static void          prv_software_reset(I2C_Handle_t *handle);

/* =========================================================================
 * Private: map instance index → register block pointer
 *
 * Returns NULL for an invalid index, letting callers reject bad config.
 * ========================================================================= */
static I2C_RegDef_t *prv_get_reg(uint8_t instance)
{
    static I2C_RegDef_t * const i2c_instances[I2C_MAX_INSTANCES] = {
        I2C0, I2C1, I2C2
    };
    if (instance >= I2C_MAX_INSTANCES) {
        return NULL;
    }
    return i2c_instances[instance];
}

/* =========================================================================
 * Private: generic flag-wait with timeout
 *
 * Polls (*reg & flag). If 'set'==1 waits until the bit becomes 1 (set).
 * If 'set'==0 waits until the bit becomes 0 (cleared).
 * Checks for SR1 error flags on every iteration to abort early.
 *
 * @return I2C_OK, I2C_TIMEOUT, or an error discovered in SR1.
 * ========================================================================= */
static I2C_Status_t prv_wait_flag(I2C_Handle_t *handle,
                                   volatile uint32_t *reg,
                                   uint32_t flag, uint8_t set)
{
    uint32_t timeout = I2C_TIMEOUT_LOOPS;

    while (set ? ((*reg & flag) == 0U) : ((*reg & flag) != 0U)) {
        /* Check for hardware error flags while we wait */
        if (handle->reg->SR1 & I2C_SR1_ERR_MASK) {
            return prv_check_errors(handle);
        }
        if (--timeout == 0U) {
            handle->last_error = I2C_TIMEOUT;
            return I2C_TIMEOUT;
        }
    }
    return I2C_OK;
}

/* =========================================================================
 * Private: clear the ADDR flag (read SR1 then SR2)
 *
 * The ADDR flag in SR1 is cleared by a sequential read of SR1 followed by
 * SR2. Simply reading SR2 into a dummy variable is sufficient; the compiler
 * must not optimise it away — hence the volatile cast.
 * ========================================================================= */
static void prv_clear_addr_flag(I2C_Handle_t *handle)
{
    volatile uint32_t dummy;
    dummy = handle->reg->SR1;
    dummy = handle->reg->SR2;
    (void)dummy;   /* suppress unused-variable warning */
}

/* =========================================================================
 * Private: send slave address + direction bit after START
 *
 * After a START, writes the 7-bit address (shifted left, LSB = direction)
 * into DR, then waits for the ADDR flag indicating the address phase is done.
 *
 * @param read_write  0 = write direction, 1 = read direction.
 * @return I2C_OK | I2C_NACK | I2C_TIMEOUT.
 * ========================================================================= */
static I2C_Status_t prv_send_addr(I2C_Handle_t *handle,
                                   uint8_t slave_addr, uint8_t read_write)
{
    I2C_Status_t status;

    /* Load address into data register */
    if (read_write == 0U) {
        handle->reg->DR = I2C_WRITE_ADDR(slave_addr);
    } else {
        handle->reg->DR = I2C_READ_ADDR(slave_addr);
    }

    /* Wait for ADDR flag: address transmitted and ACK/NACK received */
    status = prv_wait_flag(handle, &handle->reg->SR1, I2C_SR1_ADDR, 1U);
    if (status != I2C_OK) {
        /* AF (Acknowledge Failure) set → slave not present or NACK */
        if (handle->reg->SR1 & I2C_SR1_AF) {
            handle->reg->SR1 &= ~I2C_SR1_AF;   /* clear AF flag */
            i2c_master_stop(handle);
            handle->last_error = I2C_NACK;
            return I2C_NACK;
        }
        return status;
    }

    /* ADDR flag cleared by reading SR1 then SR2 */
    prv_clear_addr_flag(handle);
    return I2C_OK;
}

/* =========================================================================
 * Private: inspect SR1 error flags and map to status codes
 *
 * Called whenever a polling loop detects an error bit.  Clears the flags
 * by writing 0 to them (some flags require writing 0; others are rc_w0).
 * ========================================================================= */
static I2C_Status_t prv_check_errors(I2C_Handle_t *handle)
{
    uint32_t sr1 = handle->reg->SR1;
    I2C_Status_t err = I2C_ERROR;

    if (sr1 & I2C_SR1_TIMEOUT) {
        err = I2C_TIMEOUT;
    } else if (sr1 & I2C_SR1_AF) {
        err = I2C_NACK;
    } else if (sr1 & I2C_SR1_ARLO) {
        err = I2C_ERROR;   /* arbitration lost — treated as generic error */
    } else if (sr1 & I2C_SR1_BERR) {
        err = I2C_ERROR;   /* bus error (misplaced START/STOP) */
    }

    /* Clear all error flags (write 0 to clear, write 1 has no effect) */
    handle->reg->SR1 &= ~I2C_SR1_ERR_MASK;
    handle->last_error = err;
    handle->state      = I2C_STATE_ERROR;
    return err;
}

/* =========================================================================
 * Private: assert then release software reset
 *
 * Sets SWRST in CR1 for ~2 µs (loop guard) then clears it, returning the
 * peripheral to a known idle state.  The peripheral must be re-enabled
 * (PE bit) by the caller if needed.
 * ========================================================================= */
static void prv_software_reset(I2C_Handle_t *handle)
{
    uint32_t i;

    handle->reg->CR1 |=  I2C_CR1_SWRST;
    for (i = 0U; i < 200U; i++) { __asm volatile ("nop"); }
    handle->reg->CR1 &= ~I2C_CR1_SWRST;
}

/* =========================================================================
 * PUBLIC FUNCTIONS
 * ========================================================================= */

/* -------------------------------------------------------------------------
 * i2c_init
 *
 * Steps:
 *  1. Validate parameters and resolve the register block pointer.
 *  2. Disable the peripheral (clear PE) before reconfiguring.
 *  3. Set FREQ field in CR2 from the APB1 clock.
 *  4. Compute and write CCR (clock control) and TRISE for the chosen speed.
 *  5. Set own address in OAR1 (7-bit mode).
 *  6. Enable ACK if requested.
 *  7. Configure interrupts per irq_mode.
 *  8. Enable the peripheral (set PE).
 * ------------------------------------------------------------------------- */
I2C_Status_t i2c_init(I2C_Handle_t *handle, const I2C_Config_t *config)
{
    if ((handle == NULL) || (config == NULL)) {
        return I2C_INVALID;
    }

    I2C_RegDef_t *reg = prv_get_reg(config->instance);
    if (reg == NULL) {
        return I2C_INVALID;
    }

    /* Zero-initialise the handle, then populate it */
    memset(handle, 0, sizeof(I2C_Handle_t));
    handle->reg        = reg;
    handle->config     = *config;
    handle->state      = I2C_STATE_RESET;
    handle->last_error = I2C_OK;

    /* --- Step 2: Disable peripheral before configuration --- */
    reg->CR1 &= ~I2C_CR1_PE;

    /* --- Step 3: Set peripheral clock frequency in CR2 --- */
    reg->CR2 &= ~I2C_CR2_FREQ_MASK;
    reg->CR2 |= (PCLK1_FREQ_MHZ & 0x3FU);

    /* --- Step 4: Clock control register & rise-time register --- */
    if (config->speed == I2C_SPEED_FAST) {
        /* Fast Mode 400 kHz, duty cycle 2:1 */
        reg->CCR  = I2C_CCR_FS | I2C_CCR_FM_400K;
        reg->TRISE = (uint32_t)I2C_TRISE_FM;
    } else {
        /* Standard Mode 100 kHz */
        reg->CCR  = (uint32_t)I2C_CCR_SM_100K;
        reg->TRISE = (uint32_t)I2C_TRISE_SM;
    }

    /* --- Step 5: Own address (7-bit, bit 14 must be kept 1 per spec) --- */
    reg->OAR1 = (1U << 14) | ((uint32_t)(config->own_addr & 0x7FU) << 1U);

    /* --- Step 6: Enable peripheral --- */
    reg->CR1 |= I2C_CR1_PE;

    /* --- Step 7: Enable ACK if requested --- */
    if (config->ack_enable) {
        reg->CR1 |= I2C_CR1_ACK;
    }

    /* --- Step 8: Configure interrupts --- */
    i2c_irq_control(handle, config->irq_mode, 1U);

    handle->state = I2C_STATE_READY;
    return I2C_OK;
}

/* -------------------------------------------------------------------------
 * i2c_deinit
 *
 * Disables the peripheral, clears all interrupt enables, and resets the
 * handle state to RESET so it cannot be accidentally reused.
 * ------------------------------------------------------------------------- */
I2C_Status_t i2c_deinit(I2C_Handle_t *handle)
{
    if (handle == NULL) { return I2C_INVALID; }

    /* Disable all interrupts first */
    i2c_irq_control(handle,
                    (I2C_IrqMode_t)(I2C_IRQ_EVENT | I2C_IRQ_ERROR | I2C_IRQ_BUFFER),
                    0U);

    /* Disable peripheral */
    handle->reg->CR1 &= ~I2C_CR1_PE;

    handle->state = I2C_STATE_RESET;
    return I2C_OK;
}

/* -------------------------------------------------------------------------
 * i2c_irq_control
 *
 * Sets or clears interrupt enable bits in CR2 based on the irq_mode bitmask.
 * Each bit of the bitmask maps to a CR2 enable bit:
 *   I2C_IRQ_EVENT  → ITEVTEN
 *   I2C_IRQ_ERROR  → ITERREN
 *   I2C_IRQ_BUFFER → ITBUFEN (meaningful only when ITEVTEN is set)
 * ------------------------------------------------------------------------- */
I2C_Status_t i2c_irq_control(I2C_Handle_t *handle,
                               I2C_IrqMode_t irq_mode, uint8_t enable)
{
    if (handle == NULL) { return I2C_INVALID; }

    if (enable) {
        if (irq_mode & I2C_IRQ_EVENT)  { handle->reg->CR2 |= I2C_CR2_ITEVTEN; }
        if (irq_mode & I2C_IRQ_ERROR)  { handle->reg->CR2 |= I2C_CR2_ITERREN; }
        if (irq_mode & I2C_IRQ_BUFFER) { handle->reg->CR2 |= I2C_CR2_ITBUFEN; }
    } else {
        if (irq_mode & I2C_IRQ_EVENT)  { handle->reg->CR2 &= ~I2C_CR2_ITEVTEN; }
        if (irq_mode & I2C_IRQ_ERROR)  { handle->reg->CR2 &= ~I2C_CR2_ITERREN; }
        if (irq_mode & I2C_IRQ_BUFFER) { handle->reg->CR2 &= ~I2C_CR2_ITBUFEN; }
    }
    return I2C_OK;
}

/* -------------------------------------------------------------------------
 * i2c_master_start
 *
 * 1. Verify the bus is not already busy (SR2.BUSY).
 * 2. Assert the START condition by setting CR1.START.
 * 3. Wait for SR1.SB (Start Bit) which confirms START was sent successfully.
 * ------------------------------------------------------------------------- */
I2C_Status_t i2c_master_start(I2C_Handle_t *handle)
{
    if (handle == NULL) { return I2C_INVALID; }

    /* Verify bus is free (unless this is a repeated START) */
    if (handle->state == I2C_STATE_READY) {
        if (handle->reg->SR2 & I2C_SR2_BUSY) {
            handle->last_error = I2C_BUSY;
            return I2C_BUSY;
        }
    }

    /* Assert START */
    handle->reg->CR1 |= I2C_CR1_START;

    /* Wait for SB flag: START condition generated and clock stretching ended */
    return prv_wait_flag(handle, &handle->reg->SR1, I2C_SR1_SB, 1U);
}

/* -------------------------------------------------------------------------
 * i2c_master_stop
 *
 * Sets CR1.STOP. The hardware clears the bit automatically after the STOP
 * condition is placed on the bus.  We then wait for the bus-busy flag to
 * de-assert so we know the STOP has actually propagated.
 * ------------------------------------------------------------------------- */
I2C_Status_t i2c_master_stop(I2C_Handle_t *handle)
{
    if (handle == NULL) { return I2C_INVALID; }

    handle->reg->CR1 |= I2C_CR1_STOP;

    /* Wait for BUSY flag to clear — bus free again */
    return prv_wait_flag(handle, &handle->reg->SR2, I2C_SR2_BUSY, 0U);
}

/* -------------------------------------------------------------------------
 * i2c_master_write_byte
 *
 * 1. Wait for TXE (Tx Data Register Empty) before writing to DR.
 * 2. Write the byte.
 * 3. Wait for BTF (Byte Transfer Finished) — shift register empty.
 * If at any point AF is set, the slave NACKed; clear and return I2C_NACK.
 * ------------------------------------------------------------------------- */
I2C_Status_t i2c_master_write_byte(I2C_Handle_t *handle, uint8_t byte)
{
    I2C_Status_t status;

    if (handle == NULL) { return I2C_INVALID; }

    /* Wait until DR is empty */
    status = prv_wait_flag(handle, &handle->reg->SR1, I2C_SR1_TXE, 1U);
    if (status != I2C_OK) { return status; }

    /* Check for NACK on previous byte before writing the next one */
    if (handle->reg->SR1 & I2C_SR1_AF) {
        handle->reg->SR1 &= ~I2C_SR1_AF;
        i2c_master_stop(handle);
        handle->last_error = I2C_NACK;
        return I2C_NACK;
    }

    /* Load byte into data register → transmission starts automatically */
    handle->reg->DR = byte;

    /* Wait for BTF (both DR and shift register are empty) */
    status = prv_wait_flag(handle, &handle->reg->SR1, I2C_SR1_BTF, 1U);
    return status;
}

/* -------------------------------------------------------------------------
 * i2c_master_read_byte
 *
 * Before reading the last byte, the driver must clear the ACK bit and set
 * STOP (or repeated START) *before* reading DR.  This is a hardware quirk:
 * the ACK decision for byte N is made while byte N is being received, so
 * NACK must be programmed while the previous (N-1) byte is in DR.
 *
 * For simplicity (and correctness for single-byte reads), the caller passes
 * 'last=1' on the final read so we disable ACK here.
 * ------------------------------------------------------------------------- */
I2C_Status_t i2c_master_read_byte(I2C_Handle_t *handle,
                                    uint8_t *byte, uint8_t last)
{
    I2C_Status_t status;

    if ((handle == NULL) || (byte == NULL)) { return I2C_INVALID; }

    if (last) {
        /* Disable ACK so the peripheral NACKs the incoming byte */
        handle->reg->CR1 &= ~I2C_CR1_ACK;
        /* Queue STOP *before* reading DR to avoid an extra clock */
        handle->reg->CR1 |= I2C_CR1_STOP;
    }

    /* Wait for RXNE (receive data register not empty) */
    status = prv_wait_flag(handle, &handle->reg->SR1, I2C_SR1_RXNE, 1U);
    if (status != I2C_OK) { return status; }

    *byte = (uint8_t)(handle->reg->DR & 0xFFU);

    /* Re-enable ACK for future transfers */
    if (last && handle->config.ack_enable) {
        handle->reg->CR1 |= I2C_CR1_ACK;
    }

    return I2C_OK;
}

/* -------------------------------------------------------------------------
 * i2c_write
 *
 * Full master-write transaction (polled):
 *   START → [addr+W] → byte[0] → … → byte[n-1] → STOP
 * ------------------------------------------------------------------------- */
I2C_Status_t i2c_write(I2C_Handle_t *handle, uint8_t slave_addr,
                         const uint8_t *data, size_t length)
{
    I2C_Status_t status;
    size_t i;

    if ((handle == NULL) || (data == NULL) || (length == 0U)) {
        return I2C_INVALID;
    }
    if (handle->state != I2C_STATE_READY) { return I2C_BUSY; }

    handle->state = I2C_STATE_TX;

    /* 1. START */
    status = i2c_master_start(handle);
    if (status != I2C_OK) { goto write_exit; }

    /* 2. Address phase (write direction) */
    status = prv_send_addr(handle, slave_addr, 0U);
    if (status != I2C_OK) { goto write_exit; }

    /* 3. Data phase */
    for (i = 0U; i < length; i++) {
        status = i2c_master_write_byte(handle, data[i]);
        if (status != I2C_OK) { goto write_exit; }
    }

    /* 4. STOP */
    status = i2c_master_stop(handle);

write_exit:
    handle->state = I2C_STATE_READY;
    return status;
}

/* -------------------------------------------------------------------------
 * i2c_read
 *
 * Full master-read transaction (polled):
 *   START → [addr+R] → byte[0] … byte[n-2] (ACK each) → byte[n-1] (NACK) → STOP
 *
 * Special case: single-byte read requires NACK+STOP to be set *before*
 * clearing the ADDR flag — handled by reading byte with last=1 immediately.
 * ------------------------------------------------------------------------- */
I2C_Status_t i2c_read(I2C_Handle_t *handle, uint8_t slave_addr,
                        uint8_t *data, size_t length)
{
    I2C_Status_t status;
    size_t i;

    if ((handle == NULL) || (data == NULL) || (length == 0U)) {
        return I2C_INVALID;
    }
    if (handle->state != I2C_STATE_READY) { return I2C_BUSY; }

    handle->state = I2C_STATE_RX;

    /* 1. START */
    status = i2c_master_start(handle);
    if (status != I2C_OK) { goto read_exit; }

    /* For a single byte: disable ACK before clearing ADDR flag */
    if (length == 1U) {
        handle->reg->CR1 &= ~I2C_CR1_ACK;
    }

    /* 2. Address phase (read direction) */
    status = prv_send_addr(handle, slave_addr, 1U);
    if (status != I2C_OK) { goto read_exit; }

    /* 3. Data phase */
    for (i = 0U; i < length; i++) {
        uint8_t is_last = (i == (length - 1U)) ? 1U : 0U;
        status = i2c_master_read_byte(handle, &data[i], is_last);
        if (status != I2C_OK) { goto read_exit; }
    }

    /* STOP was already queued by i2c_master_read_byte on the last byte;
     * wait for BUSY to clear before returning. */
    status = prv_wait_flag(handle, &handle->reg->SR2, I2C_SR2_BUSY, 0U);

read_exit:
    handle->state = I2C_STATE_READY;
    return status;
}

/* -------------------------------------------------------------------------
 * i2c_write_register
 *
 * Sends the register address as the first data byte, then the payload.
 * This is a single uninterrupted I2C write frame.
 * ------------------------------------------------------------------------- */
I2C_Status_t i2c_write_register(I2C_Handle_t *handle, uint8_t slave_addr,
                                  uint8_t reg_addr, const uint8_t *data,
                                  size_t length)
{
    I2C_Status_t status;
    size_t i;

    if ((handle == NULL) || (data == NULL)) { return I2C_INVALID; }
    if (handle->state != I2C_STATE_READY)   { return I2C_BUSY;    }

    handle->state = I2C_STATE_TX;

    status = i2c_master_start(handle);
    if (status != I2C_OK) { goto wreg_exit; }

    status = prv_send_addr(handle, slave_addr, 0U);
    if (status != I2C_OK) { goto wreg_exit; }

    /* Send register address first */
    status = i2c_master_write_byte(handle, reg_addr);
    if (status != I2C_OK) { goto wreg_exit; }

    /* Then the payload */
    for (i = 0U; i < length; i++) {
        status = i2c_master_write_byte(handle, data[i]);
        if (status != I2C_OK) { goto wreg_exit; }
    }

    status = i2c_master_stop(handle);

wreg_exit:
    handle->state = I2C_STATE_READY;
    return status;
}

/* -------------------------------------------------------------------------
 * i2c_read_register
 *
 * Combined write-then-read with repeated START:
 *   START → [addr+W] → reg_addr → RESTART → [addr+R] → data… → STOP
 *
 * The repeated START avoids releasing the bus between the pointer-write and
 * the read, preventing another master from interleaving.
 * ------------------------------------------------------------------------- */
I2C_Status_t i2c_read_register(I2C_Handle_t *handle, uint8_t slave_addr,
                                 uint8_t reg_addr, uint8_t *data,
                                 size_t length)
{
    I2C_Status_t status;
    size_t i;

    if ((handle == NULL) || (data == NULL) || (length == 0U)) {
        return I2C_INVALID;
    }
    if (handle->state != I2C_STATE_READY) { return I2C_BUSY; }

    handle->state = I2C_STATE_TX;

    /* Phase 1: write register address */
    status = i2c_master_start(handle);
    if (status != I2C_OK) { goto rreg_exit; }

    status = prv_send_addr(handle, slave_addr, 0U);
    if (status != I2C_OK) { goto rreg_exit; }

    status = i2c_master_write_byte(handle, reg_addr);
    if (status != I2C_OK) { goto rreg_exit; }

    /* Phase 2: repeated START → switch to read direction */
    handle->state = I2C_STATE_RX;
    status = i2c_master_start(handle);   /* repeated START */
    if (status != I2C_OK) { goto rreg_exit; }

    if (length == 1U) {
        handle->reg->CR1 &= ~I2C_CR1_ACK;
    }

    status = prv_send_addr(handle, slave_addr, 1U);
    if (status != I2C_OK) { goto rreg_exit; }

    /* Phase 3: read bytes */
    for (i = 0U; i < length; i++) {
        uint8_t is_last = (i == (length - 1U)) ? 1U : 0U;
        status = i2c_master_read_byte(handle, &data[i], is_last);
        if (status != I2C_OK) { goto rreg_exit; }
    }

    status = prv_wait_flag(handle, &handle->reg->SR2, I2C_SR2_BUSY, 0U);

rreg_exit:
    handle->state = I2C_STATE_READY;
    return status;
}

/* -------------------------------------------------------------------------
 * i2c_irq_handler
 *
 * Handles both event (EVT) and error (ERR) interrupt sources in one
 * function. The application's weak IRQ stubs should call this.
 *
 * Event flags handled:
 *   SB   — Start Bit: load slave address into DR.
 *   ADDR — Address match: clear by reading SR1+SR2.
 *   BTF  — Byte Transfer Finished (Tx): advance buffer or generate STOP.
 *   TXE  — Tx Empty: load next byte.
 *   RXNE — Rx Not Empty: store received byte, manage ACK.
 *
 * Error flags handled:
 *   BERR, ARLO, AF, OVR, TIMEOUT → mark error, stop transfer.
 * ------------------------------------------------------------------------- */
void i2c_irq_handler(I2C_Handle_t *handle)
{
    uint32_t sr1, cr2;

    if (handle == NULL) { return; }

    sr1 = handle->reg->SR1;
    cr2 = handle->reg->CR2;

    /* ---- Error handling (highest priority) ---- */
    if ((sr1 & I2C_SR1_ERR_MASK) && (cr2 & I2C_CR2_ITERREN)) {
        prv_check_errors(handle);
        /* Abort any ongoing transfer */
        i2c_irq_control(handle,
                         (I2C_IrqMode_t)(I2C_IRQ_EVENT | I2C_IRQ_BUFFER),
                         0U);
        handle->state = I2C_STATE_ERROR;
        return;
    }

    /* ---- Event handling ---- */
    if (!(cr2 & I2C_CR2_ITEVTEN)) { return; }   /* events not enabled */

    /* SB: Start Bit generated — send address */
    if (sr1 & I2C_SR1_SB) {
        if (handle->state == I2C_STATE_TX) {
            handle->reg->DR = I2C_WRITE_ADDR(handle->slave_addr);
        } else if (handle->state == I2C_STATE_RX) {
            handle->reg->DR = I2C_READ_ADDR(handle->slave_addr);
        }
        return;
    }

    /* ADDR: Address phase complete — clear flag */
    if (sr1 & I2C_SR1_ADDR) {
        if ((handle->state == I2C_STATE_RX) && (handle->rx_len == 1U)) {
            /* Single-byte read: disable ACK before clearing ADDR */
            handle->reg->CR1 &= ~I2C_CR1_ACK;
        }
        prv_clear_addr_flag(handle);
        return;
    }

    /* TXE: Transmit Data Register Empty */
    if ((sr1 & I2C_SR1_TXE) && (cr2 & I2C_CR2_ITBUFEN)) {
        if (handle->state == I2C_STATE_TX && handle->tx_len > 0U) {
            handle->reg->DR = *(handle->tx_buf);
            handle->tx_buf++;
            handle->tx_len--;
        }
        return;
    }

    /* BTF: Byte Transfer Finished */
    if (sr1 & I2C_SR1_BTF) {
        if (handle->state == I2C_STATE_TX) {
            if (handle->tx_len == 0U) {
                /* All bytes sent — generate STOP and mark ready */
                handle->reg->CR1 |= I2C_CR1_STOP;
                i2c_irq_control(handle,
                                 (I2C_IrqMode_t)(I2C_IRQ_EVENT | I2C_IRQ_BUFFER),
                                 0U);
                handle->state = I2C_STATE_READY;
            }
        }
        return;
    }

    /* RXNE: Receive Data Register Not Empty */
    if ((sr1 & I2C_SR1_RXNE) && (cr2 & I2C_CR2_ITBUFEN)) {
        if (handle->state == I2C_STATE_RX && handle->rx_len > 0U) {
            *(handle->rx_buf) = (uint8_t)(handle->reg->DR & 0xFFU);
            handle->rx_buf++;
            handle->rx_len--;

            if (handle->rx_len == 1U) {
                /* Prepare to NACK the last byte */
                handle->reg->CR1 &= ~I2C_CR1_ACK;
            }

            if (handle->rx_len == 0U) {
                /* All bytes received — generate STOP */
                handle->reg->CR1 |= I2C_CR1_STOP;
                i2c_irq_control(handle,
                                 (I2C_IrqMode_t)(I2C_IRQ_EVENT | I2C_IRQ_BUFFER),
                                 0U);
                handle->state = I2C_STATE_READY;
                /* Re-enable ACK for future use */
                if (handle->config.ack_enable) {
                    handle->reg->CR1 |= I2C_CR1_ACK;
                }
            }
        }
        return;
    }
}

/* -------------------------------------------------------------------------
 * i2c_is_busy
 * Reads the BUSY flag from SR2 directly from hardware (not cached state).
 * ------------------------------------------------------------------------- */
uint8_t i2c_is_busy(const I2C_Handle_t *handle)
{
    if (handle == NULL) { return 1U; }
    return (handle->reg->SR2 & I2C_SR2_BUSY) ? 1U : 0U;
}

/* -------------------------------------------------------------------------
 * i2c_get_last_error
 * Returns the most recent error code (set by polling functions or the ISR).
 * ------------------------------------------------------------------------- */
I2C_Status_t i2c_get_last_error(const I2C_Handle_t *handle)
{
    if (handle == NULL) { return I2C_INVALID; }
    return handle->last_error;
}

/* -------------------------------------------------------------------------
 * i2c_scan_bus
 *
 * Probes every address in the valid 7-bit range.  For each address a
 * zero-length write is attempted.  A device is present if it ACKs the
 * address phase (prv_send_addr returns I2C_OK).  A NACK or timeout means
 * no device at that address.
 * ------------------------------------------------------------------------- */
I2C_Status_t i2c_scan_bus(I2C_Handle_t *handle, I2C_ScanResult_t *result)
{
    uint8_t addr;
    I2C_Status_t status;

    if ((handle == NULL) || (result == NULL)) { return I2C_INVALID; }

    memset(result, 0, sizeof(I2C_ScanResult_t));

    for (addr = I2C_SCAN_FIRST_ADDR; addr <= I2C_SCAN_LAST_ADDR; addr++) {
        /* Generate START */
        status = i2c_master_start(handle);
        if (status != I2C_OK) {
            i2c_master_stop(handle);
            continue;
        }

        /* Send address — ACK means device present */
        status = prv_send_addr(handle, addr, 0U);
        if (status == I2C_OK) {
            result->found[addr] = 1U;
            result->count++;
        }

        /* Always generate STOP to release the bus for the next probe */
        i2c_master_stop(handle);
    }

    return I2C_OK;
}

/* -------------------------------------------------------------------------
 * i2c_reset_bus
 *
 * Recovery sequence for a stuck bus (e.g. slave holding SDA low):
 *  1. Assert SWRST to force-reset the peripheral's state machine.
 *  2. Re-enable the peripheral.
 *  3. The application layer should also toggle SCL 9 times via GPIO in a
 *     real board-support package to free a stuck slave.  That GPIO step is
 *     left as a platform-specific hook here (simulated by a NOP loop).
 * ------------------------------------------------------------------------- */
I2C_Status_t i2c_reset_bus(I2C_Handle_t *handle)
{
    uint32_t i;

    if (handle == NULL) { return I2C_INVALID; }

    /* Assert and release software reset */
    prv_software_reset(handle);

    /* Re-enable peripheral */
    handle->reg->CR1 |= I2C_CR1_PE;

    /* Simulate 9 SCL pulses — on real hardware, control the SCL GPIO pin */
    for (i = 0U; i < 9U; i++) {
        /* BSP_I2C_SCL_High(); delay_us(5); BSP_I2C_SCL_Low(); delay_us(5); */
        __asm volatile ("nop");
    }

    /* Issue STOP to free SDA */
    handle->reg->CR1 |= I2C_CR1_STOP;

    /* Re-apply ACK setting */
    if (handle->config.ack_enable) {
        handle->reg->CR1 |= I2C_CR1_ACK;
    }

    handle->state      = I2C_STATE_READY;
    handle->last_error = I2C_OK;

    return I2C_OK;
}
