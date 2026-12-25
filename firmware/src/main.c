#include "stm32f103xb.h"
#include <stdint.h>
#include <math.h>

#define SYSCLK_HZ 8000000U
#define PWM_FREQ 10000U
#define PWM_PERIOD (SYSCLK_HZ / PWM_FREQ)
#define RUN_MOTORS 1U // 0: observe only, 1: enable tilt/speed test
#define SAMPLE_MS 20U // Encoder and speed PI (50 Hz)

// Tilt test: forward above +0.05 rad, reverse below +0.05 rad.
// Change REVERSE_THRESHOLD to -0.05f for a neutral stop zone.
#define PITCH_OFFSET 0.00330962f

#define TARGET_OMEGA 5.0f // rad/s at each wheel
#define DUTY_MAX 60.0f    // percent; first-test limit, not a current limit
#define DUTY_FF 25.0f     // approximate feedforward duty
#define SPEED_KP 4.0f
#define SPEED_KI 10.0f
#define REVERSE_WAIT_MS 100U // minimum coast interval
#define STOP_OMEGA 0.5f      // both wheels must slow below this value

#define IMU_SAMPLE_MS 10U // IMU sampling period

#define PI 3.14159265f
#define DEG_TO_RAD (PI / 180.0f)
#define ENC_CPR_LEFT 1000.0f  // Replace with measured wheel counts/rev (x4)
#define ENC_CPR_RIGHT 1000.0f // Replace with measured wheel counts/rev (x4)
#define CAL_SAMPLES 200U
#define FILTER_TAU 0.49f     // alpha = 0.98 at dt = 0.01 s
#define PITCH_DEADBAND 0.05f // rad (~2.86 degrees)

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

// Encoder Watch variables
volatile uint16_t cnt_left, cnt_right;
volatile int16_t delta_left, delta_right;
volatile int32_t position_left, position_right;
volatile float cnt_left_dec, cnt_right_dec;
volatile float speed_left, speed_right; // counts/s
volatile float omega_left, omega_right; // rad/s at the wheel

// Tilt and speed control Watch variables
volatile float pitch_offset = PITCH_OFFSET;
volatile float angle_error = 0.0f;
volatile float omega_ref = 0.0f;
volatile int8_t desired_dir = 0; // +1 forward, -1 reverse, 0 stop
volatile int8_t motor_dir = 0;   // direction currently enabled
volatile float duty_left, duty_right;
volatile uint8_t motor_state = 0;
static float integral_left, integral_right;
static uint32_t coast_start;

// IMU Watch variables
volatile uint8_t who_am_i, imu_ready;
volatile uint32_t sample_count, imu_error, i2c_sr1_error, i2c_wait_flag;
volatile int16_t ax, ay, az, gx, gy, gz, temp_raw;
volatile float ax_g, ay_g, az_g;
volatile float gx_dps, gy_dps, gz_dps;
volatile float roll_acc, pitch_acc;       // Accelerometer angles, rad
volatile float roll, pitch;               // Filtered angles, rad
volatile float omega_x, omega_y, omega_z; // Calibrated body angular rates, rad/s
static float gx_bias, gy_bias, gz_bias;

/* Configure SysTick for 1 ms (reset HSI clock = 8 MHz). */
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

/* Configure PWM, direction and encoder pins. */
static void GPIO_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN;
    (void)RCC->APB2ENR;

    // PB10=BIN1, PB11=BIN2, PB12=AIN1, PB13=AIN2, PB14=STBY
    GPIOB->BRR = (1U << 10) | (1U << 11) | (1U << 12) |
                 (1U << 13) | (1U << 14);
    GPIOB->CRH &= ~(0xFFFFFU << 8);
    GPIOB->CRH |= (0x22222U << 8);

    // PA8=TIM1_CH1, PA11=TIM1_CH4 (AF push-pull)
    GPIOA->CRH &= ~((0xFU << 0) | (0xFU << 12));
    GPIOA->CRH |= ((0xBU << 0) | (0xBU << 12));

    // PA0/PA1 = TIM2 encoder, PA6/PA7 = TIM3 encoder
    GPIOA->BSRR = (1U << 0) | (1U << 1) | (1U << 6) | (1U << 7);
    GPIOA->CRL &= ~((0xFU << 0) | (0xFU << 4) |
                    (0xFU << 24) | (0xFU << 28));
    GPIOA->CRL |= ((0x8U << 0) | (0x8U << 4) |
                   (0x8U << 24) | (0x8U << 28));
}

/* Configure TIM1_CH1 and TIM1_CH4 for 10 kHz PWM. */
static void PWM_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;
    TIM1->CR1 = TIM_CR1_ARPE;
    TIM1->PSC = 0;
    TIM1->ARR = PWM_PERIOD - 1U;
    TIM1->CCR1 = 0;
    TIM1->CCR4 = 0;
    TIM1->CCMR1 = (6U << 4) | TIM_CCMR1_OC1PE;
    TIM1->CCMR2 = (6U << 12) | TIM_CCMR2_OC4PE;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC4E;
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0;
    TIM1->CR1 |= TIM_CR1_CEN;
}

static float Clamp(float x, float lo, float hi)
{
    if (x < lo)
        return lo;
    if (x > hi)
        return hi;
    return x;
}

static void PWM_SetDuty(float left, float right)
{
    duty_left = Clamp(left, 0.0f, DUTY_MAX);
    duty_right = Clamp(right, 0.0f, DUTY_MAX);
    TIM1->CCR1 = (uint32_t)(PWM_PERIOD * duty_left / 100.0f);
    TIM1->CCR4 = (uint32_t)(PWM_PERIOD * duty_right / 100.0f);
}

/* Set direction only with STBY disabled and after the coast interlock. */
static void Motor_Start(int8_t dir)
{
    GPIOB->BRR = (1U << 14);

    if (dir > 0)
    {
        // Motor 1: AIN1 = 1, AIN2 = 0
        // Motor 2: BIN1 = 0, BIN2 = 1
        GPIOB->BSRR = (1U << 12) |
                      (1U << 11) |
                      (1U << 29) |
                      (1U << 26);
    }
    else
    {
        // Motor 1: AIN1 = 0, AIN2 = 1
        // Motor 2: BIN1 = 1, BIN2 = 0
        GPIOB->BSRR = (1U << 13) |
                      (1U << 10) |
                      (1U << 28) |
                      (1U << 27);
    }

    PWM_SetDuty(0.0f, 0.0f);
    TIM1->EGR = TIM_EGR_UG;
    integral_left = integral_right = 0.0f;
    GPIOB->BSRR = (1U << 14);
    motor_state = 1;
    motor_dir = dir;
}

static void Motor_Stop(void)
{
    GPIOB->BRR = (1U << 14); // STBY = 0, outputs high impedance
    PWM_SetDuty(0.0f, 0.0f);
    motor_state = 0;
    motor_dir = 0;
    integral_left = integral_right = 0.0f;
}

/* PI speed control. Use encoder magnitude because encoder signs depend
   on wiring and physical mounting. Motor direction is commanded separately. */
static float Speed_PI(float measured, float *integral, float dt)
{
    float error = TARGET_OMEGA - fabsf(measured);
    float next_i = Clamp(*integral + SPEED_KI * error * dt,
                         -DUTY_MAX, DUTY_MAX);
    float u = DUTY_FF + SPEED_KP * error + next_i;

    // Conditional integration prevents windup when duty saturates
    if (!((u > DUTY_MAX && error > 0.0f) ||
          (u < 0.0f && error < 0.0f)))
    {
        *integral = next_i;
    }

    return Clamp(DUTY_FF + SPEED_KP * error + *integral,
                 0.0f, DUTY_MAX);
}

static void Tilt_Update(uint32_t now)
{
    angle_error = pitch - pitch_offset;

    if (angle_error > PITCH_DEADBAND)
        desired_dir = 1;
    else if (angle_error < -PITCH_DEADBAND)
        desired_dir = -1;
    else
        desired_dir = 0;

    omega_ref = desired_dir * TARGET_OMEGA;

    if ((!RUN_MOTORS || desired_dir != motor_dir) && motor_dir != 0)
    {
        Motor_Stop();
        coast_start = now;
    }
}

static void Speed_Control(uint32_t now, float dt)
{
    if (!RUN_MOTORS || desired_dir == 0)
        return;

    if (motor_dir == 0)
    {
        // Wait before reversing direction
        if ((uint32_t)(now - coast_start) < REVERSE_WAIT_MS ||
            fabsf(omega_left) > STOP_OMEGA ||
            fabsf(omega_right) > STOP_OMEGA)
            return;

        Motor_Start(desired_dir);
    }

    if (motor_dir != desired_dir)
        return;

    float left = Speed_PI(omega_left, &integral_left, dt);
    float right = Speed_PI(omega_right, &integral_right, dt);

    PWM_SetDuty(left, right);
}

/* Configure Encoder Mode 3 (x4). */
static void Encoder_Timer_Init(TIM_TypeDef *TIMx)
{
    TIMx->CR1 = 0;
    TIMx->PSC = 0;
    TIMx->ARR = 0xFFFFU;
    TIMx->CCMR1 = (1U << 0) | (3U << 4) |
                  (1U << 8) | (3U << 12);
    TIMx->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIMx->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;
    TIMx->EGR = TIM_EGR_UG;
    TIMx->SR = 0;
    TIMx->CNT = 0;
    TIMx->CR1 |= TIM_CR1_CEN;
}

static void Encoder_Init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN;
    (void)RCC->APB1ENR;
    Encoder_Timer_Init(TIM2);
    Encoder_Timer_Init(TIM3);
}

/* Configure I2C1: PB6 SCL, PB7 SDA, 80 kHz at PCLK1 = 8 MHz. */
static void I2C_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    (void)RCC->APB2ENR;
    (void)RCC->APB1ENR;

    GPIOB->CRL = (GPIOB->CRL & ~(0xFFU << 24)) | (0xFFU << 24);
    I2C1->CR1 = I2C_CR1_SWRST;
    I2C1->CR1 = 0;
    I2C1->CR2 = 8U;
    I2C1->CCR = 50U;
    I2C1->TRISE = 9U;
    I2C1->OAR1 = (1U << 14);
    I2C1->CR1 = I2C_CR1_PE | I2C_CR1_ACK;
}

/* Wait for an SR1 event or timeout. */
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

static uint8_t I2C_WaitIdle(void)
{
    uint32_t start = ms_ticks;
    while ((I2C1->CR1 & I2C_CR1_STOP) || (I2C1->SR2 & I2C_SR2_BUSY))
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

/* STM32F1 repeated-START read: one byte or at least three bytes. */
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
        *data++ = (uint8_t)I2C1->DR;
        I2C1->CR1 |= I2C_CR1_STOP;
        *data++ = (uint8_t)I2C1->DR;
        __set_PRIMASK(primask);
        if (!I2C_WaitFlag(I2C_SR1_RXNE))
            return 0;
        *data = (uint8_t)I2C1->DR;
    }

    if (!I2C_WaitIdle())
        return 0;
    I2C1->CR1 |= I2C_CR1_ACK;
    return 1;
}

/* Configure MPU6050 for 100 Hz, +/-2g and +/-250 deg/s. */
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
    if (!MPU_WriteReg(PWR_MGMT_1, 0x80))
        return 0;
    Delay_ms(100);
    if (!MPU_WriteReg(PWR_MGMT_1, 0x01))
        return 0;
    Delay_ms(100);
    return MPU_WriteReg(PWR_MGMT_2, 0x00) &&
           MPU_WriteReg(CONFIG_REG, 0x03) &&
           MPU_WriteReg(SMPLRT_DIV, 9U) &&
           MPU_WriteReg(GYRO_CONFIG, 0x00) &&
           MPU_WriteReg(ACCEL_CONFIG, 0x00);
}

static int16_t Read_Int16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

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

/* atan2f returns radians directly. Assumes approximately upright mounting. */
static void Accel_Angle(void)
{
    roll_acc = atan2f(ay_g, az_g);
    pitch_acc = atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g));
}

/* Keep robot stationary during gyro calibration; motors remain disabled. */
static uint8_t MPU_Calibrate(void)
{
    gx_bias = gy_bias = gz_bias = 0.0f;
    for (uint32_t i = 0; i < CAL_SAMPLES; i++)
    {
        if (!MPU_ReadData())
            return 0;
        gx_bias += gx_dps;
        gy_bias += gy_dps;
        gz_bias += gz_dps;
        Delay_ms(IMU_SAMPLE_MS);
    }
    gx_bias /= CAL_SAMPLES;
    gy_bias /= CAL_SAMPLES;
    gz_bias /= CAL_SAMPLES;
    Accel_Angle();
    roll = roll_acc;
    pitch = pitch_acc;
    return 1;
}

/* Complementary filter: angle [rad], angular rate [rad/s], dt [s]. */
static void Angle_Update(float dt)
{
    Accel_Angle();
    omega_x = (gx_dps - gx_bias) * DEG_TO_RAD;
    omega_y = (gy_dps - gy_bias) * DEG_TO_RAD;
    omega_z = (gz_dps - gz_bias) * DEG_TO_RAD;

    float alpha = FILTER_TAU / (FILTER_TAU + dt);
    roll = alpha * (roll + omega_x * dt) + (1.0f - alpha) * roll_acc;
    pitch = alpha * (pitch + omega_y * dt) + (1.0f - alpha) * pitch_acc;
}

int main(void)
{
    SysTick_Init();
    GPIO_Init();
    PWM_Init();
    Encoder_Init();
    I2C_Init();

    Motor_Stop();
    Delay_ms(100);

    if (MPU_Init() && MPU_Calibrate())
    {
        imu_ready = 1;
        uint16_t prev_left = (uint16_t)TIM2->CNT;
        uint16_t prev_right = (uint16_t)TIM3->CNT;
        uint32_t last_imu = ms_ticks;
        uint32_t last_encoder = last_imu;

        // Motors start only after calibration and the first tilt/speed checks.
        coast_start = last_imu;

        while (1)
        {
            uint32_t now = ms_ticks;
            uint32_t dt_imu = now - last_imu;

            // Update IMU at approximately 100 Hz
            if (dt_imu >= IMU_SAMPLE_MS)
            {
                last_imu = now;
                if (!MPU_ReadData())
                    break;
                Angle_Update(dt_imu * 0.001f);
                Tilt_Update(ms_ticks);
            }

            // Update wheel encoders and speed PI every 20 ms
            now = ms_ticks;
            uint32_t dt_ms = now - last_encoder;
            if (dt_ms >= SAMPLE_MS)
            {
                last_encoder = now;
                cnt_left = (uint16_t)TIM2->CNT;
                cnt_right = (uint16_t)TIM3->CNT;
                cnt_left_dec = (float)cnt_left;
                cnt_right_dec = (float)cnt_right;

                // Signed 16-bit differences handle counter wraparound
                delta_left = (int16_t)(uint16_t)(cnt_left - prev_left);
                delta_right = (int16_t)(uint16_t)(cnt_right - prev_right);
                prev_left = cnt_left;
                prev_right = cnt_right;

                position_left += delta_left;
                position_right += delta_right;
                speed_left = delta_left * 1000.0f / dt_ms;
                speed_right = delta_right * 1000.0f / dt_ms;
                omega_left = speed_left * 2.0f * PI / ENC_CPR_LEFT;
                omega_right = speed_right * 2.0f * PI / ENC_CPR_RIGHT;

                Speed_Control(now, dt_ms * 0.001f);
            }
        }
    }

    // On IMU initialization or communication error, disable both motors.
    Motor_Stop();
    imu_ready = 0;
    I2C1->CR1 = I2C_CR1_SWRST;
    I2C1->CR1 = 0;
    while (1)
    {
    }
}