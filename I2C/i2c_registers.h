/**
 * @file    i2c_registers.h
 * @brief   I2C Peripheral Register Map and Bit Definitions
 *
 * This file defines the memory-mapped register layout for a generic I2C
 * peripheral (modelled after STM32/NXP-style I2C blocks). All registers
 * are 32-bit wide. Adapt BASE_ADDRESS and field widths for your SoC.
 *
 * Layer : Hardware Abstraction Layer (HAL) — register-level definitions
 */

#ifndef I2C_REGISTERS_H
#define I2C_REGISTERS_H

#include <stdint.h>

/* =========================================================================
 * Base Addresses — one entry per physical I2C peripheral on the SoC.
 * Replace with your platform's memory map values.
 * ========================================================================= */
#define I2C0_BASE_ADDR   (0x40005400UL)
#define I2C1_BASE_ADDR   (0x40005800UL)
#define I2C2_BASE_ADDR   (0x40005C00UL)

/* =========================================================================
 * Register Structure
 * Maps directly onto the peripheral's register block in memory.
 * The 'volatile' qualifier prevents the compiler from caching register reads.
 * ========================================================================= */
typedef struct {
    volatile uint32_t CR1;      /*!< 0x00  Control Register 1          */
    volatile uint32_t CR2;      /*!< 0x04  Control Register 2          */
    volatile uint32_t OAR1;     /*!< 0x08  Own Address Register 1      */
    volatile uint32_t OAR2;     /*!< 0x0C  Own Address Register 2      */
    volatile uint32_t DR;       /*!< 0x10  Data Register               */
    volatile uint32_t SR1;      /*!< 0x14  Status Register 1           */
    volatile uint32_t SR2;      /*!< 0x18  Status Register 2           */
    volatile uint32_t CCR;      /*!< 0x1C  Clock Control Register      */
    volatile uint32_t TRISE;    /*!< 0x20  Maximum Rise Time Register  */
    volatile uint32_t FLTR;     /*!< 0x24  Filter / Noise Register     */
} I2C_RegDef_t;

/* =========================================================================
 * Peripheral Instance Accessors
 * Cast the base address to a pointer to the register structure.
 * ========================================================================= */
#define I2C0   ((I2C_RegDef_t *)(I2C0_BASE_ADDR))
#define I2C1   ((I2C_RegDef_t *)(I2C1_BASE_ADDR))
#define I2C2   ((I2C_RegDef_t *)(I2C2_BASE_ADDR))

/* =========================================================================
 * CR1 — Control Register 1 Bit Masks
 * ========================================================================= */
#define I2C_CR1_PE          (1U << 0)   /*!< Peripheral Enable                */
#define I2C_CR1_SMBUS       (1U << 1)   /*!< SMBus Mode                       */
#define I2C_CR1_SMBTYPE     (1U << 3)   /*!< SMBus Type (0=device, 1=host)    */
#define I2C_CR1_ENARP       (1U << 4)   /*!< ARP Enable                       */
#define I2C_CR1_ENPEC       (1U << 5)   /*!< PEC Enable                       */
#define I2C_CR1_ENGC        (1U << 6)   /*!< General Call Enable              */
#define I2C_CR1_NOSTRETCH   (1U << 7)   /*!< Clock Stretching Disable         */
#define I2C_CR1_START       (1U << 8)   /*!< Start Generation                 */
#define I2C_CR1_STOP        (1U << 9)   /*!< Stop Generation                  */
#define I2C_CR1_ACK         (1U << 10)  /*!< Acknowledge Enable               */
#define I2C_CR1_POS         (1U << 11)  /*!< Acknowledge / PEC Position       */
#define I2C_CR1_PEC         (1U << 12)  /*!< Packet Error Checking            */
#define I2C_CR1_ALERT       (1U << 13)  /*!< SMBus Alert                      */
#define I2C_CR1_SWRST       (1U << 15)  /*!< Software Reset                   */

/* =========================================================================
 * CR2 — Control Register 2 Bit Masks
 * ========================================================================= */
#define I2C_CR2_FREQ_MASK   (0x3FU << 0)  /*!< Peripheral Clock Frequency [5:0] */
#define I2C_CR2_ITERREN     (1U << 8)     /*!< Error Interrupt Enable           */
#define I2C_CR2_ITEVTEN     (1U << 9)     /*!< Event Interrupt Enable           */
#define I2C_CR2_ITBUFEN     (1U << 10)    /*!< Buffer Interrupt Enable          */
#define I2C_CR2_DMAEN       (1U << 11)    /*!< DMA Requests Enable              */
#define I2C_CR2_LAST        (1U << 12)    /*!< DMA Last Transfer                */

/* =========================================================================
 * SR1 — Status Register 1 Bit Masks (event / error flags)
 * ========================================================================= */
#define I2C_SR1_SB          (1U << 0)   /*!< Start Bit (master mode)           */
#define I2C_SR1_ADDR        (1U << 1)   /*!< Address Sent / Matched            */
#define I2C_SR1_BTF         (1U << 2)   /*!< Byte Transfer Finished            */
#define I2C_SR1_ADD10       (1U << 3)   /*!< 10-bit Header Sent                */
#define I2C_SR1_STOPF       (1U << 4)   /*!< Stop Detection (slave mode)       */
#define I2C_SR1_RXNE        (1U << 6)   /*!< Data Register Not Empty (Rx)      */
#define I2C_SR1_TXE         (1U << 7)   /*!< Data Register Empty (Tx)          */
#define I2C_SR1_BERR        (1U << 8)   /*!< Bus Error                         */
#define I2C_SR1_ARLO        (1U << 9)   /*!< Arbitration Lost                  */
#define I2C_SR1_AF          (1U << 10)  /*!< Acknowledge Failure               */
#define I2C_SR1_OVR         (1U << 11)  /*!< Overrun / Underrun                */
#define I2C_SR1_PECERR      (1U << 12)  /*!< PEC Error in Reception            */
#define I2C_SR1_TIMEOUT     (1U << 14)  /*!< Timeout / Tlow Error              */
#define I2C_SR1_SMBALERT    (1U << 15)  /*!< SMBus Alert                       */

/* Mask of all clearable error flags in SR1 */
#define I2C_SR1_ERR_MASK    (I2C_SR1_BERR  | I2C_SR1_ARLO | I2C_SR1_AF  | \
                             I2C_SR1_OVR   | I2C_SR1_PECERR | I2C_SR1_TIMEOUT)

/* =========================================================================
 * SR2 — Status Register 2 Bit Masks (state flags, cleared by SR1+SR2 read)
 * ========================================================================= */
#define I2C_SR2_MSL         (1U << 0)   /*!< Master / Slave mode               */
#define I2C_SR2_BUSY        (1U << 1)   /*!< Bus Busy                          */
#define I2C_SR2_TRA         (1U << 2)   /*!< Transmitter / Receiver            */
#define I2C_SR2_GENCALL     (1U << 4)   /*!< General Call Address              */
#define I2C_SR2_SMBDEFAULT  (1U << 5)   /*!< SMBus Device Default Address      */
#define I2C_SR2_SMBHOST     (1U << 6)   /*!< SMBus Host Header                 */
#define I2C_SR2_DUALF       (1U << 7)   /*!< Dual Flag (OAR2 matched)          */

/* =========================================================================
 * CCR — Clock Control Register Bit Masks
 * ========================================================================= */
#define I2C_CCR_CCR_MASK    (0xFFFU << 0)  /*!< Clock Control Value [11:0]     */
#define I2C_CCR_DUTY        (1U << 14)     /*!< Fast Mode Duty Cycle (0=2:1)   */
#define I2C_CCR_FS          (1U << 15)     /*!< I2C Master Mode: 0=Std, 1=Fast */

/* =========================================================================
 * Clock & Timing Constants
 * Assumes APB1 peripheral clock = 36 MHz (common for STM32F4-class parts).
 * Adjust PCLK1_FREQ_MHZ for your hardware.
 * ========================================================================= */
#define PCLK1_FREQ_MHZ      (36U)           /*!< APB1 clock in MHz             */
#define PCLK1_FREQ_HZ       (36000000UL)    /*!< APB1 clock in Hz              */

/* CCR value for Standard Mode 100 kHz: CCR = PCLK1 / (2 * 100000) */
#define I2C_CCR_SM_100K     (PCLK1_FREQ_HZ / (2UL * 100000UL))

/* CCR value for Fast Mode 400 kHz with DUTY=0 (2:1): CCR = PCLK1 / (3 * 400000) */
#define I2C_CCR_FM_400K     (PCLK1_FREQ_HZ / (3UL * 400000UL))

/* TRISE for Standard Mode: (PCLK1_MHz + 1) */
#define I2C_TRISE_SM        (PCLK1_FREQ_MHZ + 1U)

/* TRISE for Fast Mode: (PCLK1_MHz * 300 / 1000) + 1  [300ns max rise time] */
#define I2C_TRISE_FM        ((PCLK1_FREQ_MHZ * 300U / 1000U) + 1U)

/* =========================================================================
 * Timeout
 * Software loop iteration count. Calibrate against your MCU cycle rate.
 * At 36 MHz, ~36000 iterations ≈ 1 ms (very conservative).
 * ========================================================================= */
#define I2C_TIMEOUT_LOOPS   (100000UL)

/* =========================================================================
 * 7-bit address helpers
 * The I2C protocol uses the 7-bit address shifted left by 1; the LSB
 * selects read (1) or write (0) direction.
 * ========================================================================= */
#define I2C_WRITE_ADDR(addr)   (((addr) & 0x7FU) << 1U)        /*!< Write frame */
#define I2C_READ_ADDR(addr)    ((((addr) & 0x7FU) << 1U) | 1U) /*!< Read  frame */

#endif /* I2C_REGISTERS_H */
