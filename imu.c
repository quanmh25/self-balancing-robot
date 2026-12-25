#include "stm32f103xb.h"
#include <stdint.h>
#include <math.h>

#define RAD_TO_DEG 57.2957795f
#define ALPHA 0.98f
#define CAL_SAMPLES 200U

#define SYSCLK_HZ 8000000U
#define I2C_TIMEOUT_MS 20U
#define MPU_ADDR 0x68U

#define SMPLRT_DIV 0x19U
#define CONFIG_REG 0x1AU
#define GYRO_CONFIG 0x1BU
#define ACCEL_CONFIG 0x1CU
#define ACCEL_XOUT_H 0x3BU
#define PWR_MGMT_1 0x6BU
#define PWR_MGMT_2 0x6CU
#define WHO_AM_I 0x75U

#define I2C_ERRORS (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | \
                    I2C_SR1_OVR | I2C_SR1_TIMEOUT)

static volatile uint32_t ms_ticks = 0;

// Variables for VS Code Watch
volatile uint8_t who_am_i = 0;
volatile uint8_t imu_ready = 0;
volatile uint32_t sample_count = 0;
volatile uint32_t imu_error = 0;
volatile uint32_t i2c_sr1_error = 0;
volatile uint32_t i2c_wait_flag = 0;

volatile int16_t ax, ay, az;
volatile int16_t gx, gy, gz;
volatile int16_t temp_raw;

volatile float ax_g, ay_g, az_g;
volatile float gx_dps, gy_dps, gz_dps;

// Gyroscope offsets
static float gx_bias = 0;
static float gy_bias = 0;
static float gz_bias = 0;

// Angles from accelerometer (degrees)
volatile float roll_acc = 0;
volatile float pitch_acc = 0;

// Filtered angles (degrees)
volatile float roll = 0;
volatile float pitch = 0;

// Calibrated angular velocities (degrees/s)
volatile float omega_x = 0;
volatile float omega_y = 0;
volatile float omega_z = 0;

/* Configure SysTick to generate an interrupt every 1 ms */
static void SysTick_Init(void)
{
    SysTick->LOAD = SYSCLK_HZ / 1000U - 1U;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;
}

void SysTick_Handler(void)
{
    ms_ticks++;
}

static void Delay_ms(uint32_t ms)
{
    uint32_t start = ms_ticks;

    while ((uint32_t)(ms_ticks - start) < ms)
    {
    }
}

/* Configure I2C1: PB6 = SCL, PB7 = SDA, no remapping */
static void I2C_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;

    (void)RCC->APB2ENR;
    (void)RCC->APB1ENR;

    // PB6 and PB7: alternate function open-drain, 50 MHz
    GPIOB->CRL = (GPIOB->CRL & ~(0xFFU << 24)) | (0xFFU << 24);

    // Reset I2C peripheral before configuring timing
    I2C1->CR1 = I2C_CR1_SWRST;
    I2C1->CR1 = 0;

    // PCLK1 = 8 MHz, standard-mode SCL = 80 kHz
    I2C1->CR2 = 8U;
    I2C1->CCR = 50U;
    I2C1->TRISE = 9U;

    // OAR1 bit 14 must be kept at 1
    I2C1->OAR1 = (1U << 14);

    I2C1->CR1 = I2C_CR1_PE | I2C_CR1_ACK;
}

/* Wait for an SR1 event; return 0 on timeout or I2C error */
static uint8_t I2C_WaitFlag(uint32_t flag)
{
    uint32_t start = ms_ticks;

    while (1)
    {
        uint32_t sr1 = I2C1->SR1;

        if (sr1 & I2C_ERRORS)
        {
            imu_error = 3;
            i2c_sr1_error = sr1;
            i2c_wait_flag = flag;
            return 0;
        }

        if ((sr1 & flag) == flag)
            return 1;

        if ((uint32_t)(ms_ticks - start) >= I2C_TIMEOUT_MS)
        {
            imu_error = 2;
            i2c_sr1_error = sr1;
            i2c_wait_flag = flag;
            return 0;
        }
    }
}

/* Wait for STOP to finish and for the bus to become idle */
static uint8_t I2C_WaitIdle(void)
{
    uint32_t start = ms_ticks;

    while ((I2C1->CR1 & I2C_CR1_STOP) ||
           (I2C1->SR2 & I2C_SR2_BUSY))
    {
        if ((uint32_t)(ms_ticks - start) >= I2C_TIMEOUT_MS)
        {
            imu_error = 1;
            i2c_sr1_error = I2C1->SR1;
            i2c_wait_flag = 0;
            return 0;
        }
    }

    return 1;
}

/* START or repeated START, then send the slave address.
   Leave ADDR set so the caller can configure ACK first. */
static uint8_t I2C_Start(uint8_t read)
{
    I2C1->CR1 |= I2C_CR1_START;

    if (!I2C_WaitFlag(I2C_SR1_SB))
        return 0;

    I2C1->DR = (MPU_ADDR << 1) | read;

    return I2C_WaitFlag(I2C_SR1_ADDR);
}

static void I2C_ClearADDR(void)
{
    (void)I2C1->SR1;
    (void)I2C1->SR2;
}

/* Write one byte to an MPU6050 register */
static uint8_t MPU_WriteReg(uint8_t reg, uint8_t value)
{
    if (!I2C_WaitIdle() || !I2C_Start(0))
        return 0;

    I2C_ClearADDR();

    if (!I2C_WaitFlag(I2C_SR1_TXE))
        return 0;

    I2C1->DR = reg;

    if (!I2C_WaitFlag(I2C_SR1_BTF))
        return 0;

    I2C1->DR = value;

    if (!I2C_WaitFlag(I2C_SR1_BTF))
        return 0;

    I2C1->CR1 |= I2C_CR1_STOP;

    return I2C_WaitIdle();
}

/* Read 1 byte or at least 3 consecutive bytes using repeated START.
   STM32F1 requires a different ACK/POS sequence for exactly 2 bytes. */
static uint8_t MPU_ReadRegs(uint8_t reg, uint8_t *data, uint32_t len)
{
    if (len == 0U || len == 2U)
    {
        imu_error = 5;
        return 0;
    }

    if (!I2C_WaitIdle())
        return 0;

    I2C1->CR1 &= ~I2C_CR1_POS;
    I2C1->CR1 |= I2C_CR1_ACK;

    // Write the register address
    if (!I2C_Start(0))
        return 0;

    I2C_ClearADDR();

    if (!I2C_WaitFlag(I2C_SR1_TXE))
        return 0;

    I2C1->DR = reg;

    if (!I2C_WaitFlag(I2C_SR1_BTF) || !I2C_Start(1))
        return 0;

    if (len == 1U)
    {
        // Single-byte reception: NACK, clear ADDR, then STOP
        uint32_t primask = __get_PRIMASK();
        __disable_irq();

        I2C1->CR1 &= ~I2C_CR1_ACK;
        I2C_ClearADDR();
        I2C1->CR1 |= I2C_CR1_STOP;

        __set_PRIMASK(primask);

        if (!I2C_WaitFlag(I2C_SR1_RXNE))
            return 0;

        *data = (uint8_t)I2C1->DR;
    }
    else
    {
        I2C_ClearADDR();

        // Wait for BTF so clock stretching protects the read sequence
        while (len > 3U)
        {
            if (!I2C_WaitFlag(I2C_SR1_BTF))
                return 0;

            *data++ = (uint8_t)I2C1->DR;
            len--;
        }

        // RM0008 method 2: receive the last three bytes
        if (!I2C_WaitFlag(I2C_SR1_BTF))
            return 0;

        uint32_t primask = __get_PRIMASK();
        __disable_irq();

        I2C1->CR1 &= ~I2C_CR1_ACK;
        *data++ = (uint8_t)I2C1->DR; // N-2
        I2C1->CR1 |= I2C_CR1_STOP;
        *data++ = (uint8_t)I2C1->DR; // N-1

        __set_PRIMASK(primask);

        if (!I2C_WaitFlag(I2C_SR1_RXNE))
            return 0;

        *data = (uint8_t)I2C1->DR; // N
    }

    if (!I2C_WaitIdle())
        return 0;

    // Prepare ACK for the next transfer
    I2C1->CR1 |= I2C_CR1_ACK;

    return 1;
}

/* Wake up the sensor and configure 100 Hz output data rate */
static uint8_t MPU_Init(void)
{
    uint8_t id;

    if (!MPU_ReadRegs(WHO_AM_I, &id, 1U))
        return 0;

    who_am_i = id;

    if (id != 0x68U)
    {
        imu_error = 4;
        return 0;
    }

    // Reset the sensor to restore default settings
    if (!MPU_WriteReg(PWR_MGMT_1, 0x80))
        return 0;

    Delay_ms(100);

    // Wake up, use the X-axis gyroscope PLL
    if (!MPU_WriteReg(PWR_MGMT_1, 0x01))
        return 0;

    Delay_ms(100);

    // Enable all axes, DLPF setting 3, ODR 100 Hz
    return MPU_WriteReg(PWR_MGMT_2, 0x00) &&
           MPU_WriteReg(CONFIG_REG, 0x03) &&
           MPU_WriteReg(SMPLRT_DIV, 9U) &&
           MPU_WriteReg(GYRO_CONFIG, 0x00) && // +/- 250 deg/s
           MPU_WriteReg(ACCEL_CONFIG, 0x00);  // +/- 2 g
}

/* Combine high and low bytes into a signed 16-bit value */
static int16_t Read_Int16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

/* Read accelerometer, temperature and gyroscope in one burst */
static uint8_t MPU_ReadData(void)
{
    uint8_t data[14];

    if (!MPU_ReadRegs(ACCEL_XOUT_H, data, sizeof(data)))
        return 0;

    ax = Read_Int16(&data[0]);
    ay = Read_Int16(&data[2]);
    az = Read_Int16(&data[4]);

    temp_raw = Read_Int16(&data[6]);

    gx = Read_Int16(&data[8]);
    gy = Read_Int16(&data[10]);
    gz = Read_Int16(&data[12]);

    ax_g = ax / 16384.0f;
    ay_g = ay / 16384.0f;
    az_g = az / 16384.0f;

    gx_dps = gx / 131.0f;
    gy_dps = gy / 131.0f;
    gz_dps = gz / 131.0f;

    sample_count++;

    return 1;
}

/* Calculate roll and pitch from accelerometer */
static void Accel_Angle(void)
{
    roll_acc = atan2f(ay_g, az_g) * RAD_TO_DEG;

    pitch_acc = atan2f(-ax_g,
                       sqrtf(ay_g * ay_g + az_g * az_g)) *
                RAD_TO_DEG;
}

/* Calibrate gyroscope while the sensor is stationary */
static uint8_t MPU_Calibrate(void)
{
    gx_bias = 0;
    gy_bias = 0;
    gz_bias = 0;

    for (uint32_t i = 0; i < CAL_SAMPLES; i++)
    {
        if (!MPU_ReadData())
            return 0;

        gx_bias += gx_dps;
        gy_bias += gy_dps;
        gz_bias += gz_dps;

        Delay_ms(10);
    }

    gx_bias /= CAL_SAMPLES;
    gy_bias /= CAL_SAMPLES;
    gz_bias /= CAL_SAMPLES;

    // Initialize angles from accelerometer
    Accel_Angle();

    roll = roll_acc;
    pitch = pitch_acc;

    return 1;
}

/* Estimate angles using a complementary filter */
static void Angle_Update(float dt)
{
    // Calculate angles from accelerometer
    Accel_Angle();

    // Remove gyroscope offsets
    omega_x = gx_dps - gx_bias;
    omega_y = gy_dps - gy_bias;
    omega_z = gz_dps - gz_bias;

    // Complementary filter
    roll = ALPHA * (roll + omega_x * dt) + (1.0f - ALPHA) * roll_acc;

    pitch = ALPHA * (pitch + omega_y * dt) + (1.0f - ALPHA) * pitch_acc;
}
int main(void)
{
    SysTick_Init();
    I2C_Init();

    Delay_ms(100);

    if (MPU_Init() && MPU_Calibrate())
    {
        imu_ready = 1;

        uint32_t last = ms_ticks;

        while (1)
        {
            uint32_t now = ms_ticks;

            if ((uint32_t)(now - last) >= 10U)
            {
                float dt = (now - last) * 0.001f;

                last = now;

                if (!MPU_ReadData())
                    break;

                Angle_Update(dt);
            }
        }
    }

    // Stop on I2C error
    imu_ready = 0;

    I2C1->CR1 = I2C_CR1_SWRST;
    I2C1->CR1 = 0;

    while (1)
    {
    }
}