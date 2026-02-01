#include "stm32f4xx.h"
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>


/* ---------------- User Config ---------------- */
#define PASSWORD_LEN 6
#define PW_CHANGE_TIMEOUT_MS 3000
#define PW_ENTRY_TIMEOUT_MS  20000

char password[PASSWORD_LEN + 1] = "123456";

#define PCF_ADDR_A  (0x4E)
static uint8_t PCF8574_ADDR = PCF_ADDR_A;
#define BL_BIT (1<<3)
#define RS_BIT (1<<0)
#define EN_BIT (1<<2)
static int alarm_silenced = 0;


typedef enum {
    STATE_STARTING,
    STATE_PASSWORD_ENTRY,
    STATE_LOGGED_IN_PROMPT,
    STATE_LOGGED_IN,
    STATE_CHANGE_PASSWORD,
    STATE_ALARM,
    STATE_OFF
} AppState;

void delay_us(uint32_t us) {
    SysTick->LOAD = 16 * us - 1;
    SysTick->VAL = 0;
    SysTick->CTRL = 0x5;
    while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0);
    SysTick->CTRL = 0;
}

void delay_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
        delay_us(1000);
    }
}

void I2C1_Init(void) {

    RCC->AHB1ENR |= (1 << 1);     
    RCC->AHB1ENR |= (1 << 0);      
    RCC->APB1ENR |= (1 << 21);     

    /* Configure PB8/PB9 as AF (AF4), open-drain, pull-up, high speed */
    GPIOB->MODER &= ~(0xF << 16);
    GPIOB->MODER |=  (0xA << 16);

    GPIOB->OTYPER |= (1 << 8) | (1 << 9);
    GPIOB->OSPEEDR |= (0xF << 16);
    GPIOB->PUPDR &= ~(0xF << 16);
    GPIOB->PUPDR |=  (0x5 << 16);          // pull-up

    GPIOB->AFR[1] &= ~0xFF;
    GPIOB->AFR[1] |= (4 << 0) | (4 << 4);  // AF4 for PB8 and PB9

    I2C1->CR1 |= (1 << 15);   // software reset
    I2C1->CR1 &= ~(1 << 15);  // release reset

    I2C1->CR2 = 16;    // APB1 clock in MHz (assumed 16MHz here)
    I2C1->CCR = 80;    // 100 kHz approx (tweak if APB1 different)
    I2C1->TRISE = 17;
    I2C1->CR1 |= 1;    // enable I2C1
}

int I2C1_WriteRaw(uint8_t addr, uint8_t data) {
    uint32_t t = 50000;
    while((I2C1->SR2 & 2) && --t); if (!t) return -1;
    I2C1->CR1 |= 0x100; // START
    t = 50000; while(!(I2C1->SR1 & 1) && --t); if (!t) return -1;
    I2C1->DR = addr;
    t = 50000; while(!(I2C1->SR1 & 2) && --t) { if (!t) { I2C1->CR1 |= 0x200; return -1; }}
    (void)I2C1->SR2;
    t = 50000; while(!(I2C1->SR1 & 0x80) && --t) { if (!t) { I2C1->CR1 |= 0x200; return -1; }}
    I2C1->DR = data;
    t = 50000; while(!(I2C1->SR1 & 4) && --t) { if (!t) { I2C1->CR1 |= 0x200; return -1; }}
    I2C1->CR1 |= 0x200; // STOP
    return 0;
}

void LCD_WriteNibble(uint8_t nibble) {
    I2C1_WriteRaw(PCF8574_ADDR, nibble | EN_BIT);
    delay_us(100);
    I2C1_WriteRaw(PCF8574_ADDR, nibble & ~EN_BIT);
    delay_us(100);
}

void LCD_Send(uint8_t data, uint8_t flags) {
    LCD_WriteNibble(flags | (data & 0xF0));
    LCD_WriteNibble(flags | ((data << 4) & 0xF0));
}

void LCD_Init(void) {
    delay_ms(50);
    /* Avoid forcing backlight on here — caller will explicitly PowerOff_System()
       to ensure the device stays visually OFF until AAA is pressed. */
    I2C1_WriteRaw(PCF8574_ADDR, 0x00);     // ensure PCF outputs are clear on init
    LCD_WriteNibble(0x30); delay_ms(5);
    LCD_WriteNibble(0x30); delay_ms(1);
    LCD_WriteNibble(0x30); delay_ms(1);
    LCD_WriteNibble(0x20); delay_ms(1);
    LCD_Send(0x28, 0x00);
    LCD_Send(0x0C, 0x00);
    LCD_Send(0x06, 0x00);
    LCD_Send(0x01, 0x00);
    delay_ms(2);
}

void LCD_SetCursor(uint8_t r, uint8_t c) { LCD_Send((r == 0 ? 0x80 : 0xC0) + c, BL_BIT); }
void LCD_Print(const char* s) { while(*s) LCD_Send(*s++, RS_BIT | BL_BIT); }
void LCD_Clear(void) { LCD_Send(0x01, BL_BIT); delay_ms(2); }

/* ---------------- Buzzer on PA9 ---------------- */
void Buzzer_Init(void) {
    RCC->AHB1ENR |= (1 << 0);   // GPIOA clock
    GPIOA->MODER &= ~(3 << (9*2));
    GPIOA->MODER |=  (1 << (9*2));
}

void Buzzer_On(void)  { GPIOA->BSRR = (1 << 9); }
void Buzzer_Off(void) { GPIOA->BSRR = (1 << (9 + 16)); }

void Buzzer_Click(void) {
    Buzzer_On();
    delay_ms(100);
    Buzzer_Off();
}

void Buzzer_Beep(void) {
    Buzzer_On();
    delay_ms(100);
    Buzzer_Off();
    delay_ms(100);
}

/* ---------------- LED PC13 ---------------- */
void LED_Init(void) {
    RCC->AHB1ENR |= (1 << 2);   // GPIOC clock
    GPIOC->MODER &= ~(3 << 26);
    GPIOC->MODER |= (1 << 26);
}
void LED_On(void)  { GPIOC->BSRR = (1 << (13 + 16)); } // drive low if LED is active-low
void LED_Off(void) { GPIOC->BSRR = (1 << 13); }

/* ---------------- Keypad on PB0..PB7 ----------------
   Rows: PB0..PB3 (outputs)
   Cols: PB4..PB7 (inputs with pull-ups)
*/
char keymap[4][4] = {
    {'1','2','3','A'},
    {'4','5','6','B'},
    {'7','8','9','C'},
    {'*','0','#','D'}
};

void Keypad_Init(void) {
    RCC->AHB1ENR |= (1 << 1); // GPIOB clock

    /* Configure PB0..PB3 as outputs (rows) */
    for (int pin = 0; pin <= 3; ++pin) {
        GPIOB->MODER &= ~(3 << (pin*2));
        GPIOB->MODER |=  (1 << (pin*2)); /* 01 = General purpose output */
    }

    /* Configure PB4..PB7 as inputs with pull-ups (columns) */
    for (int pin = 4; pin <= 7; ++pin) {
        GPIOB->MODER &= ~(3 << (pin*2));        /* 00 = input */
        GPIOB->PUPDR &= ~(3 << (pin*2));
        GPIOB->PUPDR |=  (1 << (pin*2));        /* 01 = pull-up */
    }

    /* Set rows high by default */
    GPIOB->ODR |= 0x0F; /* PB0..PB3 high */
}

/* Scans keypad; returns 0 if nothing, or key char */
char Keypad_Scan(void) {
    /* Iterate rows: drive one row low at a time (active low), read columns */
    for (int r = 0; r < 4; r++) {
        /* set all rows high, then pull this row low */
        GPIOB->ODR |= 0x0F;            /* PB0..PB3 high */
        GPIOB->ODR &= ~(1 << r);       /* PB r low */
        delay_us(50);

        for (int c = 0; c < 4; c++) {
            if (!(GPIOB->IDR & (1 << (c + 4)))) {
                /* simple debounce */
                delay_ms(10);
                if (!(GPIOB->IDR & (1 << (c + 4)))) {
                    /* wait until released */
                    while (!(GPIOB->IDR & (1 << (c + 4))));
                    return keymap[r][c];
                }
            }
        }
    }
    return 0;
}

/* ---------------- GPS (USART2) code ---------------- */

/* --- Global variables for the Debug Watch Window --- */
volatile float latitude  = 10.902191f; 
volatile float longitude = 76.896347f;
volatile int satellites_in_view = 0;

/* UTC time string */
char utc_time[11] = "00:00:00";  // formatted UTC time

/* NMEA buffer */
#define NMEA_BUFFER_SIZE 128
char nmea_buffer[NMEA_BUFFER_SIZE];
volatile int nmea_index = 0;
volatile int sentence_ready = 0;

/* Prototypes */
void usart2_init(void);
void parse_gga(char *gga_sentence);
float nmea_to_decimal(float nmea_coord, char direction);
void gps_set_update_rate_5Hz(void);
void extract_utc_time(float raw_time);
char* get_utc_time(void);

/* USART2 Initialization
   Assumes GPS TX -> PA3, GPS RX -> PA2 (USART2)
*/
void usart2_init(void) {
    /* enable GPIOA and USART2 clocks */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    /* PA2 = RX, PA3 = TX -> AF7 for USART2 */
    GPIOA->MODER &= ~(GPIO_MODER_MODER2 | GPIO_MODER_MODER3);
    GPIOA->MODER |= (GPIO_MODER_MODER2_1 | GPIO_MODER_MODER3_1);
    GPIOA->AFR[0] &= ~((0xF << (4*2)) | (0xF << (4*3)));
    GPIOA->AFR[0] |= (7 << (4*2)) | (7 << (4*3));

    /* Baud rate 9600 (assuming 16 MHz PCLK) -> BRR = 0x683 (as used previously) */
    USART2->BRR = 0x683;
    USART2->CR1 |= USART_CR1_RE | USART_CR1_TE | USART_CR1_UE | USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART2_IRQn);
}

/* USART2 IRQ handler */
void USART2_IRQHandler(void) {
    if (USART2->SR & USART_SR_RXNE) {
        char received_char = (char)USART2->DR; /* reading DR clears RXNE */

        if (received_char == '$') {
            nmea_index = 0;
        }

        if (nmea_index < (NMEA_BUFFER_SIZE - 1)) {
            nmea_buffer[nmea_index++] = received_char;
        }

        if (received_char == '\n') {
            nmea_buffer[nmea_index] = '\0';
            sentence_ready = 1;
        }
    }
}

/* parse GGA sentence (very small parser) */
void parse_gga(char *gga_sentence) {
    // Example: $GPGGA,123519.00,4807.038,N,01131.000,E,1,08,...
    char ns_indicator = 'N';
    char ew_indicator = 'E';
    float lat_raw = 0.0f, lon_raw = 0.0f;
    float utc_raw = 0.0f;

    int parsed_items = sscanf(gga_sentence, "$GPGGA,%f,%f,%c,%f,%c,%*d,%d",
                              &utc_raw, &lat_raw, &ns_indicator, &lon_raw, &ew_indicator, &satellites_in_view);

    if (parsed_items >= 5) {
        extract_utc_time(utc_raw);
        latitude = nmea_to_decimal(lat_raw, ns_indicator);
        longitude = nmea_to_decimal(lon_raw, ew_indicator);
    }
}

/* Convert NMEA ddmm.mmmm into decimal degrees */
float nmea_to_decimal(float nmea_coord, char direction) {
    int degrees = (int)(nmea_coord / 100);
    float minutes = nmea_coord - (degrees * 100);
    float decimal_degrees = degrees + (minutes / 60.0f);

    if (direction == 'S' || direction == 'W') {
        decimal_degrees *= -1.0f;
    }
    return decimal_degrees;
}

/* Extract UTC hhmmss -> "HH:MM:SS" */
void extract_utc_time(float raw_time) {
    int hh = (int)(raw_time / 10000);
    int mm = ((int)(raw_time / 100)) % 100;
    int ss = ((int)raw_time) % 100;
    snprintf(utc_time, sizeof(utc_time), "%02d:%02d:%02d", hh, mm, ss);
}

char* get_utc_time(void) {
    return utc_time;
}

/* Send UBX (or proprietary) to set update rate to 5Hz - optional */
void gps_set_update_rate_5Hz(void) {
    uint8_t set_rate_5Hz[] = {
        0xB5, 0x62, 0x06, 0x08, 0x06, 0x00,
        0xC8, 0x00, 0x01, 0x00, 0x00, 0x00,
        0xDE, 0x6A
    };

    for (int i = 0; i < (int)sizeof(set_rate_5Hz); i++) {
        while (!(USART2->SR & USART_SR_TXE));
        USART2->DR = set_rate_5Hz[i];
    }
}

/* ---------------- Main Application Logic ---------------- */

/* Start in OFF state so system only turns on with "AAA" */
static AppState state = STATE_OFF;

/* Global small sequence buffer for system-wide sequences (AAA/BBB) */
char sys_seq[4] = {0};
int sys_seq_idx = 0;

void PowerOff_System(void) {
    LED_Off();
    Buzzer_Off();
    LCD_Clear();
    LCD_SetCursor(0, 3); LCD_Print("SYSTEM OFF");
    /* explicitly turn LCD/backlight outputs off on PCF8574 */
    I2C1_WriteRaw(PCF8574_ADDR, 0x00);
    state = STATE_OFF;
}

/* Helper: display latest lat/lon on LCD (formatted) */
void LCD_ShowCoordinates(void) {
    char line[17];

    /* Line 0: Lat  (example: Lat:+12.34567) */
    snprintf(line, sizeof(line), "Lat:%+0.5f", (double)latitude);
    LCD_Clear();
    LCD_SetCursor(0, 0);
    LCD_Print(line);

    /* Line 1: Lon (example: Lon:+98.76543) */
    snprintf(line, sizeof(line), "Lon:%+0.5f", (double)longitude);
    LCD_SetCursor(1, 0);
    LCD_Print(line);
}

/* application main */
  int main(void) {
    /* Initializations */
    I2C1_Init();
    Keypad_Init();
    LED_Init();
    Buzzer_Init();

    /* GPS / USART init */
    usart2_init();


    /* Ensure LCD is initialized but visually off until AAA */
    LCD_Init();

    memset(sys_seq, 0, sizeof(sys_seq));
    sys_seq_idx = 0;
    PowerOff_System();   

    /* Variables */
    char input_buffer[PASSWORD_LEN + 1];
    int input_idx = 0;
    int attempts_left = 2;
    uint32_t timeout_counter = 0;

    char last_key = 0;
    int state_changed = 1;

    while (1) {
        char key = Keypad_Scan();
        char key_pressed = (key && !last_key) ? key : 0;
        last_key = key;

        /* maintain a rolling 3-char system sequence buffer for AAA/BBB */
        if (key_pressed) {
            /* shift left and append */
            if (sys_seq_idx < 3) {                              // building up
                sys_seq[sys_seq_idx++] = key_pressed;
                sys_seq[sys_seq_idx] = 0;
            } else {                                           // full -> slide window
                sys_seq[0] = sys_seq[1];
                sys_seq[1] = sys_seq[2];
                sys_seq[2] = key_pressed;
                sys_seq[3] = 0;
            }

            /* Check for BBB to force power-off from any active state (except already OFF) */
            if (strcmp(sys_seq, "BBB") == 0) {
                PowerOff_System();
                /* clear sys buffer to avoid repeated triggers */
                memset(sys_seq, 0, sizeof(sys_seq));
                sys_seq_idx = 0;
                key_pressed = 0;
            }

            /* If system is OFF, check for AAA to turn it ON */
            if (state == STATE_OFF && strcmp(sys_seq, "AAA") == 0) {
                /* Turn on system -> go to STARTING */
                state = STATE_STARTING;
                state_changed = 1;
                /* clear sys buffer */
                memset(sys_seq, 0, sizeof(sys_seq));
                sys_seq_idx = 0;
                /* allow normal processing to continue for this press */
            }
        }

        if (key_pressed && state != STATE_ALARM) {
            Buzzer_Click();
        }

        /* If a new NMEA sentence arrived, parse it now */
        if (sentence_ready) {
            if (strncmp(nmea_buffer, "$GPGGA", 6) == 0) {
                parse_gga(nmea_buffer);
            }
            sentence_ready = 0;
            nmea_index = 0;
        }

        switch (state) {
            case STATE_STARTING:
                if (state_changed) {
                    LED_Off(); Buzzer_Off();
                    LCD_Clear();
                    /* when turning ON, re-enable backlight and show welcome */
                    I2C1_WriteRaw(PCF8574_ADDR, BL_BIT);
                    LCD_SetCursor(0, 4); LCD_Print("WELCOME");
                    timeout_counter = 3000;
                    state_changed = 0;
                }
                if (timeout_counter == 0) {
                    attempts_left = 2;
                    state = STATE_PASSWORD_ENTRY;
                    state_changed = 1;
                }
                break;

            case STATE_PASSWORD_ENTRY:
                if (state_changed) {
                    LCD_Clear();
                    LCD_SetCursor(0, 0); LCD_Print("Enter Password:");
                    LCD_SetCursor(1, 0);
                    input_idx = 0;
                    memset(input_buffer, 0, sizeof(input_buffer));
                    timeout_counter = PW_ENTRY_TIMEOUT_MS;
                    state_changed = 0;
                }
                if (key_pressed) {
                    timeout_counter = PW_ENTRY_TIMEOUT_MS;
                    if (input_idx < PASSWORD_LEN) {
                        input_buffer[input_idx++] = key_pressed;
                        LCD_Send('*', RS_BIT | BL_BIT);
                    }
                    if (input_idx == PASSWORD_LEN) {
                        if (strcmp(input_buffer, password) == 0) {
                            state = STATE_LOGGED_IN_PROMPT;
                            state_changed = 1;
                        } else {
                            attempts_left--;
                            if (attempts_left > 0) {
                                for (int i = 0; i < 3; i++) { Buzzer_Beep(); }
                                LCD_Clear(); LCD_SetCursor(0, 1); LCD_Print("Wrong Password");
                                delay_ms(1200);
                                state = STATE_PASSWORD_ENTRY;
                                state_changed = 1;
                            } else {
                                state = STATE_ALARM;
                                state_changed = 1;
                            }
                        }
                    }
                }
                if (timeout_counter == 0) {
                    PowerOff_System();
                }
                break;

            case STATE_LOGGED_IN_PROMPT:
                 if (state_changed) {
                    LCD_Clear();
                    LCD_SetCursor(0, 0); LCD_Print("Change PW? (*/B)");
                    LCD_SetCursor(1, 0); LCD_Print("DDD to shutdown");
                    LED_On();
                    input_idx = 0;
                    memset(input_buffer, 0, sizeof(input_buffer));
                    timeout_counter = PW_CHANGE_TIMEOUT_MS;
                    state_changed = 0;
                }
                if (key_pressed == 'B') {
                    state = STATE_LOGGED_IN;
                    state_changed = 1;
                } else if (key_pressed) {
                     if (input_idx < 3) input_buffer[input_idx++] = key_pressed;
                     if (input_idx == 3) {
                         /* detect "***" for change password */
                         if (strcmp(input_buffer, "***") == 0) {
                             state = STATE_CHANGE_PASSWORD;
                             state_changed = 1;
                         } else if (strcmp(input_buffer, "DDD") == 0) {
                             PowerOff_System();
                         }
                         /* Reset for next sequence */
                         input_idx = 0;
                         memset(input_buffer, 0, sizeof(input_buffer));
                     }
                }
                if (timeout_counter == 0) {
                    state = STATE_LOGGED_IN;
                    state_changed = 1;
                }
                break;

            case STATE_LOGGED_IN:
                if (state_changed) {
                    LCD_Clear();
                    LCD_SetCursor(0, 2); LCD_Print("System Ready");
                    LCD_SetCursor(1, 1); LCD_Print("Press DDD to Off");
                    input_idx = 0;
                    memset(input_buffer, 0, sizeof(input_buffer));
                    state_changed = 0;
                }
                if (key_pressed) {
                     if (input_idx < 3) input_buffer[input_idx++] = key_pressed;
                     if (input_idx == 3) {
                         if (strcmp(input_buffer, "DDD") == 0) {
                             PowerOff_System();
                         }
                         input_idx = 0;
                         memset(input_buffer, 0, sizeof(input_buffer));
                     }
                }
                break;

            case STATE_CHANGE_PASSWORD:
                if (state_changed) {
                    LCD_Clear();
                    LCD_SetCursor(0, 0); LCD_Print("Enter New PW:");
                    LCD_SetCursor(1, 0);
                    input_idx = 0;
                    memset(input_buffer, 0, sizeof(input_buffer));
                    state_changed = 0;
                }
                if (key_pressed) {
                    if (input_idx < PASSWORD_LEN) {
                        input_buffer[input_idx++] = key_pressed;
                        LCD_Send('*', RS_BIT | BL_BIT);
                    }
                    if (input_idx == PASSWORD_LEN) {
                        strcpy(password, input_buffer);
                        LCD_Clear(); LCD_SetCursor(0, 0); LCD_Print("Password Changed");
                        delay_ms(2000);
                        state = STATE_LOGGED_IN;
                        state_changed = 1;
                    }
                }
                break;

            case STATE_ALARM:
    if (state_changed) {
        LCD_Clear();
        LCD_SetCursor(0, 3); LCD_Print("Theft Detected");
        input_idx = 0;
        memset(input_buffer, 0, sizeof(input_buffer));
        state_changed = 0;
        alarm_silenced = 0; /* reset silenced flag when alarm starts */
    }

    /* Only sound the buzzer if alarm is not silenced */
    if (!alarm_silenced) {
        Buzzer_On();
    }

    /* Show coordinates whenever new GPS fix available. */
    LCD_ShowCoordinates();

    /* Using local input_buffer for ### detection in alarm mode */
    if (key_pressed) {
        if (input_idx < 3) input_buffer[input_idx++] = key_pressed;
        if (input_idx == 3) {
            if (strcmp(input_buffer, "###") == 0) {
                /* Stop buzzer but keep system in ALARM state (silenced) */
                alarm_silenced = 1;
                Buzzer_Off();
                LCD_Clear();
                LCD_SetCursor(0, 1); LCD_Print("Alarm Silenced");
                LCD_SetCursor(1, 0); LCD_Print("Press DDD to Off");
                delay_ms(1000);
                /* do not PowerOff_System(); — stays in ALARM but silent */
            }
            /* previous "###" behavior that powered down was:
               if (strcmp(input_buffer, "###") == 0) {
                   Buzzer_Off();
                   PowerOff_System();
               }
               now replaced by silencing only
            */
            input_idx = 0;
            memset(input_buffer, 0, sizeof(input_buffer));
        }
    }

    /* small delay so LCD isn't flooded (and to allow GPS parsing) */
    delay_ms(500);
    break;


            case STATE_OFF:
                /* System is OFF: only respond to AAA (handled earlier) or keep sleeping */
                break;
        }

        if (state != STATE_OFF) {
            uint32_t delay_val = (state == STATE_ALARM) ? 0 : 20;
            if (delay_val > 0) delay_ms(delay_val);
            if (timeout_counter > 0) {
                timeout_counter -= (timeout_counter < delay_val) ? timeout_counter : delay_val;
            }
        } else {
            /* when off, reduce CPU churn */
            delay_ms(100);
        }
    }
}
