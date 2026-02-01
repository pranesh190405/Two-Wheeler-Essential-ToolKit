#include "stm32f4xx.h"
#include <math.h>
#include <stdio.h>

// ===================== MPU6050 =====================
#define MPU6050_ADDR     0x68
#define REG_PWR_MGMT_1   0x6B
#define REG_WHO_AM_I     0x75
#define REG_ACCEL_XOUT_H 0x3B
#define REG_GYRO_XOUT_H  0x43
#define REG_ACCEL_CONFIG 0x1C   // we'll keep ±2g (00)
#define REG_GYRO_CONFIG  0x1B   // we'll keep ±250 dps (00)

#define ACC_SENS  16384.0f      // LSB per g (±2g)
#define GYR_SENS  131.0f        // LSB per dps (±250)

// ============ GPIO (LED/Buzzer/Button) ============
#define LED_PORT   GPIOA
#define LED_PIN    4            // PA4
#define BUZ_PORT   GPIOA
#define BUZ_PIN    9           // PA15
#define BTN_PORT   GPIOA
#define BTN_PIN    1            // PA1 (with pull-up, active low)

// ================= Timing (SysTick) ===============
volatile uint32_t gMillis = 0;
void SysTick_Handler(void){ gMillis++; }
static inline uint32_t millis(void){ return gMillis; }
void delay_ms(uint32_t ms){
    uint32_t s = gMillis; while ((gMillis - s) < ms) { __NOP(); }
}

// ================== Globals for Watch =============
volatile int16_t ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw;
volatile float   A_res_g, G_res_dps, tilt_deg;
volatile uint8_t who_am_i;

// ================== I2C low-level =================
static void I2C1_Init(void){
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;

    // PB8/PB9 = AF4, open-drain, pull-up
    GPIOB->MODER   &= ~((3<<(8*2)) | (3<<(9*2)));
    GPIOB->MODER   |=  (2<<(8*2)) | (2<<(9*2));
    GPIOB->OTYPER  |=  (1<<8) | (1<<9);
    GPIOB->PUPDR   &= ~((3<<(8*2)) | (3<<(9*2)));
    GPIOB->PUPDR   |=  (1<<(8*2)) | (1<<(9*2)); // PU
    GPIOB->AFR[1]  &= ~((0xF<<0) | (0xF<<4));
    GPIOB->AFR[1]  |=  (4<<0) | (4<<4);

    // I2C @100 kHz assuming APB1=16 MHz
    I2C1->CR2   = 16;
    I2C1->CCR   = 80;
    I2C1->TRISE = 17;
    I2C1->CR1  |= I2C_CR1_PE;
}
static void I2C1_Start(void){ I2C1->CR1 |= I2C_CR1_START; while(!(I2C1->SR1 & I2C_SR1_SB)); }
static void I2C1_Stop(void){ I2C1->CR1 |= I2C_CR1_STOP; }
static void I2C1_WriteAddrW(uint8_t addr){
    I2C1->DR = (addr<<1);
    while(!(I2C1->SR1 & I2C_SR1_ADDR)); (void)I2C1->SR2;
}
static void I2C1_Write(uint8_t data){ while(!(I2C1->SR1 & I2C_SR1_TXE)); I2C1->DR = data; }
static uint8_t I2C1_ReadNACK(void){
    I2C1->CR1 &= ~I2C_CR1_ACK;
    while(!(I2C1->SR1 & I2C_SR1_RXNE));
    return I2C1->DR;
}
static uint8_t mpu_read8(uint8_t reg){
    uint8_t v;
    I2C1_Start();  I2C1_WriteAddrW(MPU6050_ADDR); I2C1_Write(reg);
    while(!(I2C1->SR1 & I2C_SR1_TXE));
    I2C1_Start();  I2C1->DR = (MPU6050_ADDR<<1)|1;
    while(!(I2C1->SR1 & I2C_SR1_ADDR)); (void)I2C1->SR2;
    v = I2C1_ReadNACK(); I2C1_Stop();
    return v;
}
static void mpu_write8(uint8_t reg, uint8_t val){
    I2C1_Start(); I2C1_WriteAddrW(MPU6050_ADDR); I2C1_Write(reg); I2C1_Write(val);
    while(!(I2C1->SR1 & I2C_SR1_BTF)); I2C1_Stop();
}
static int16_t mpu_read16(uint8_t reg){
    int16_t v = (int16_t)((mpu_read8(reg)<<8) | mpu_read8(reg+1));
    return v;
}

// ================== Peripherals ====================
static void GPIO_Init_IO(void){
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;

    // LED (PA4) output
    LED_PORT->MODER &= ~(3<<(LED_PIN*2));
    LED_PORT->MODER |=  (1<<(LED_PIN*2));

    // BUZZER (PA15) output
    BUZ_PORT->MODER &= ~(3<<(BUZ_PIN*2));
    BUZ_PORT->MODER |=  (1<<(BUZ_PIN*2));

    // BUTTON (PA1) input with pull-up (active low)
    BTN_PORT->MODER &= ~(3<<(BTN_PIN*2));
    BTN_PORT->PUPDR &= ~(3<<(BTN_PIN*2));
    BTN_PORT->PUPDR |=  (1<<(BTN_PIN*2)); // PU
}
static inline void LED_On(void){  LED_PORT->BSRR = (1<<LED_PIN); }
static inline void LED_Off(void){ LED_PORT->BSRR = (1<<(LED_PIN+16)); }
static inline void LED_Toggle(void){ LED_PORT->ODR ^= (1<<LED_PIN); }
static inline void BUZ_On(void){  BUZ_PORT->BSRR = (1<<BUZ_PIN); }
static inline void BUZ_Off(void){ BUZ_PORT->BSRR = (1<<(BUZ_PIN+16)); }
static inline uint8_t BTN_IsPressed(void){ return (BTN_PORT->IDR & (1<<BTN_PIN)) ? 0 : 1; }

// ================ MPU setup & read =================
static void MPU6050_Init(void){
    mpu_write8(REG_PWR_MGMT_1, 0x00);   // wake
    mpu_write8(REG_ACCEL_CONFIG, 0x00); // ±2g
    mpu_write8(REG_GYRO_CONFIG,  0x00); // ±250 dps
    who_am_i = mpu_read8(REG_WHO_AM_I); // expect 0x68
}
static void MPU6050_ReadRaw(void){
    ax_raw = mpu_read16(REG_ACCEL_XOUT_H);
    ay_raw = mpu_read16(REG_ACCEL_XOUT_H+2);
    az_raw = mpu_read16(REG_ACCEL_XOUT_H+4);
    gx_raw = mpu_read16(REG_GYRO_XOUT_H);
    gy_raw = mpu_read16(REG_GYRO_XOUT_H+2);
    gz_raw = mpu_read16(REG_GYRO_XOUT_H+4);
}
static void ComputeMetrics(void){
    // Convert to g and dps
    float ax = ax_raw / ACC_SENS;
    float ay = ay_raw / ACC_SENS;
    float az = az_raw / ACC_SENS;
    float gx = gx_raw / GYR_SENS;
    float gy = gy_raw / GYR_SENS;
    float gz = gz_raw / GYR_SENS;

    // Resultant magnitudes
    A_res_g     = sqrtf(ax*ax + ay*ay + az*az);
    G_res_dps   = sqrtf(gx*gx + gy*gy + gz*gz);

    // Tilt from vertical (use |Az|/|A|)
    float denom = (A_res_g > 1e-3f) ? A_res_g : 1e-3f;
    float c = fabsf(az)/denom; if (c>1.0f) c = 1.0f;
    tilt_deg = acosf(c) * (180.0f/3.1415926f);
}

// =================== State Machine =================
typedef enum {
    ST_MONITOR = 0,   // Stage 1
    ST_TRIGGERED,     // Stage 2 (instant trigger condition met)
    ST_CONFIRM,       // Stage 3 (10s window; need 5s consecutive tilt>70°)
    ST_GRACE          // Stage 4 (30s cancel window with LED/Buzzer)
} state_t;

static state_t state = ST_MONITOR;
static uint32_t t_trigger = 0;
static uint32_t t_confirm_start = 0;
static uint32_t t_tilt_streak_start = 0;
static uint32_t t_grace_start = 0;
static uint8_t  alert_send_flag = 0; // set to 1 when Stage 4 expires

// Thresholds / Timings (tune on road tests)
#define IMPACT_THRESHOLD_G     1.0f     // A_res
#define FALL_THRESHOLD_DPS     250.0f   // G_res
#define TILT_THRESHOLD_DEG     70.0f
#define CONFIRM_WINDOW_MS      10000u   // 10 s
#define TILT_STREAK_MS         5000u    // 5 s consecutive
#define SAMPLE_PERIOD_MS       10u      // 100 Hz
#define GRACE_WINDOW_MS        30000u   // 30 s
#define LED_BLINK_MS           300u

// Simple button debounce (returns 1 on stable press)
uint8_t ButtonPressedDebounced(void){
    static uint8_t last = 0, stable = 0;
    uint8_t now = BTN_IsPressed();
    if (now == last) stable++;
    else stable = 0;
    last = now;
    if (stable > 5) { // ~50ms at 10ms loop
        return now;
    }
    return 0;
}

// ========================= MAIN ====================
int main(void){
    // SysTick @1ms assuming HCLK=16 MHz (default). If HCLK=84 MHz, set accordingly.
    SystemCoreClockUpdate();
    SysTick_Config(SystemCoreClock/1000);

    GPIO_Init_IO();
    I2C1_Init();
    MPU6050_Init();

    LED_Off(); BUZ_Off();

    uint32_t t_last = millis();
    uint32_t t_last_led = millis();

    while(1){
        // ~100 Hz sampling
        if ((millis() - t_last) < SAMPLE_PERIOD_MS) continue;
        t_last = millis();

        // Stage 1: read & compute always
        MPU6050_ReadRaw();
        ComputeMetrics();

        switch(state){
        case ST_MONITOR: // Stage 1
            // Trigger if BOTH high-impact & high-rotation happen together
            if (A_res_g > IMPACT_THRESHOLD_G && G_res_dps > FALL_THRESHOLD_DPS){
                t_trigger = millis();
                t_confirm_start = millis();
                t_tilt_streak_start = 0;
                state = ST_CONFIRM; // go directly into confirmation window
            }
            break;

        case ST_CONFIRM: // Stage 3
        {
            uint32_t elapsed = millis() - t_confirm_start;

            // Check tilt condition
            if (tilt_deg > TILT_THRESHOLD_DEG){
                if (t_tilt_streak_start == 0) t_tilt_streak_start = millis();
                // if stayed tilted for 5s => crash confirmed
                if ((millis() - t_tilt_streak_start) >= TILT_STREAK_MS){
                    // Confirmed ? Stage 4
                    t_grace_start = millis();
                    LED_Off(); BUZ_Off();
                    state = ST_GRACE;
                }
            } else {
                // Tilt broken ? reset streak
                t_tilt_streak_start = 0;
            }

            // If 10s window ends without confirmation ? back to monitor
            if (elapsed >= CONFIRM_WINDOW_MS){
                state = ST_MONITOR;
            }
        } break;

        case ST_GRACE: // Stage 4
        {
            // Blink LED, keep buzzer ON
            if ((millis() - t_last_led) >= LED_BLINK_MS){
                t_last_led = millis();
                LED_Toggle();
            }
            BUZ_On();

            // User cancellation?
            if (ButtonPressedDebounced()){
                // Rider OK ? cancel
                LED_Off(); BUZ_Off();
                state = ST_MONITOR;
                alert_send_flag = 0;
                break;
            }

            // Grace timeout ? send alert
            if ((millis() - t_grace_start) >= GRACE_WINDOW_MS){
                LED_Off(); BUZ_Off();
                alert_send_flag = 1; // <-- use this later to trigger GPS+BT message
                state = ST_MONITOR;  // auto-reset for now after asserting flag
            }
        } break;

        case ST_TRIGGERED:
        default:
            state = ST_MONITOR;
            break;
        }
    }
}