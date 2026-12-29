/**
 * Asteroid_SmartHome_Final - Ban don gian, san sang bao cao (PCB REV V4, KHONG LCD)
 * - Khong nhan giu 2 giay, khong nhieu trang thai/phuc hoi phuc tap.
 * - Pin map xac minh tu Asteroid_SmartHome_V4.kicad_pcb:
 *   + PA1  (J5.2) : DHT11 DATA (R7=4.7K keo +3V3)
 *   + PA2  (LDR1) : LDR GL5528 (ADC1_IN2, R8=10K keo +3V3, LDR->GND: toi tang / sang giam)
 *   + PA3  (J2.8) : MQ-2 DO (qua Q7 dao muc logic; khong khi sach PA3=LOW, co gas PA3=HIGH)
 *   + PA9  (J8.2) : USART1_TX -> JDY-31 RXD (9600 8N1)
 *   + PA10 (J8.3) : USART1_RX <- JDY-31 TXD (9600 8N1, RXNE IRQ ring buffer)
 *   + PB0  (J2.13): Relay K1 / LED20 (active-HIGH)
 *   + PB1  (J2.14): Quat J11 (active-HIGH)
 *   + PB5  (J3.8) : Coi BZ1 (active-HIGH)
 *   + PB6  (J3.7) : Servo SG90 J9.3 (TIM4_CH1 50.0 Hz: closed = 1450 us, open = 500 us)
 *                   *Luu y: duong PB6/J9.3 tren PCB that chua xac minh phan cung, xem README truoc khi gan servo.*
 *   + PB10/PB11    : Khong dung HC-SR04 trong do an nay
 *   + PB12 (SW1)  : MODE - chu trinh quat AUTO -> ON -> OFF -> AUTO (khi alarm: chi mute coi 10s)
 *   + PB13 (SW2)  : LIGHT - chu trinh den AUTO -> ON -> OFF -> AUTO
 *   + PB14 (SW3)  : DOOR - dao AUTO <-> HOLD OPEN (gas va am cao co uu tien)
 *   + PB15 (LED2) : GAS_LED Do (active-HIGH)
 *   + PC13        : LED onboard (active-LOW, nhay cham binh thuong / nhanh khi alarm)
 *   + Giu nguyen  : SWD (PA13/PA14), PA8, PB8/PB9 (bo LCD).
 * - Clock: HSI 8 MHz; SysTick 1 kHz; TIM2 1 MHz; TIM4 50.0 Hz; ADCCLK 2 MHz; USART1 9600 8N1.
 * - Luu y an toan: MQ-2 chi la mo hinh trinh dien do an, KHONG phai thiet bi an toan nha that.
 */
#include <stdint.h>

/* ====== Thanh ghi STM32F103 ====== */
#define RCC_BASE        0x40021000UL
#define RCC_CR          (*(volatile uint32_t *)(RCC_BASE + 0x00UL))
#define RCC_CFGR        (*(volatile uint32_t *)(RCC_BASE + 0x04UL))
#define RCC_APB2ENR     (*(volatile uint32_t *)(RCC_BASE + 0x18UL))
#define RCC_APB1ENR     (*(volatile uint32_t *)(RCC_BASE + 0x1CUL))

#define GPIOA_BASE      0x40010800UL
#define GPIOA_CRL       (*(volatile uint32_t *)(GPIOA_BASE + 0x00UL))
#define GPIOA_CRH       (*(volatile uint32_t *)(GPIOA_BASE + 0x04UL))
#define GPIOA_IDR       (*(volatile uint32_t *)(GPIOA_BASE + 0x08UL))
#define GPIOA_BSRR      (*(volatile uint32_t *)(GPIOA_BASE + 0x10UL))
#define GPIOA_BRR       (*(volatile uint32_t *)(GPIOA_BASE + 0x14UL))

#define GPIOB_BASE      0x40010C00UL
#define GPIOB_CRL       (*(volatile uint32_t *)(GPIOB_BASE + 0x00UL))
#define GPIOB_CRH       (*(volatile uint32_t *)(GPIOB_BASE + 0x04UL))
#define GPIOB_IDR       (*(volatile uint32_t *)(GPIOB_BASE + 0x08UL))
#define GPIOB_BSRR      (*(volatile uint32_t *)(GPIOB_BASE + 0x10UL))
#define GPIOB_BRR       (*(volatile uint32_t *)(GPIOB_BASE + 0x14UL))

#define GPIOC_BASE      0x40011000UL
#define GPIOC_CRH       (*(volatile uint32_t *)(GPIOC_BASE + 0x04UL))
#define GPIOC_BSRR      (*(volatile uint32_t *)(GPIOC_BASE + 0x10UL))
#define GPIOC_BRR       (*(volatile uint32_t *)(GPIOC_BASE + 0x14UL))

#define ADC1_BASE       0x40012400UL
#define ADC1_SR         (*(volatile uint32_t *)(ADC1_BASE + 0x00UL))
#define ADC1_CR1        (*(volatile uint32_t *)(ADC1_BASE + 0x04UL))
#define ADC1_CR2        (*(volatile uint32_t *)(ADC1_BASE + 0x08UL))
#define ADC1_SMPR2      (*(volatile uint32_t *)(ADC1_BASE + 0x10UL))
#define ADC1_SQR1       (*(volatile uint32_t *)(ADC1_BASE + 0x2CUL))
#define ADC1_SQR3       (*(volatile uint32_t *)(ADC1_BASE + 0x34UL))
#define ADC1_DR         (*(volatile uint32_t *)(ADC1_BASE + 0x4CUL))

#define TIM2_BASE       0x40000000UL
#define TIM2_CR1        (*(volatile uint32_t *)(TIM2_BASE + 0x00UL))
#define TIM2_EGR        (*(volatile uint32_t *)(TIM2_BASE + 0x14UL))
#define TIM2_CNT        (*(volatile uint32_t *)(TIM2_BASE + 0x24UL))
#define TIM2_PSC        (*(volatile uint32_t *)(TIM2_BASE + 0x28UL))
#define TIM2_ARR        (*(volatile uint32_t *)(TIM2_BASE + 0x2CUL))

#define TIM4_BASE       0x40000800UL
#define TIM4_CR1        (*(volatile uint32_t *)(TIM4_BASE + 0x00UL))
#define TIM4_EGR        (*(volatile uint32_t *)(TIM4_BASE + 0x14UL))
#define TIM4_CCMR1      (*(volatile uint32_t *)(TIM4_BASE + 0x18UL))
#define TIM4_CCER       (*(volatile uint32_t *)(TIM4_BASE + 0x20UL))
#define TIM4_PSC        (*(volatile uint32_t *)(TIM4_BASE + 0x28UL))
#define TIM4_ARR        (*(volatile uint32_t *)(TIM4_BASE + 0x2CUL))
#define TIM4_CCR1       (*(volatile uint32_t *)(TIM4_BASE + 0x34UL))

#define USART1_BASE     0x40013800UL
#define USART1_SR       (*(volatile uint32_t *)(USART1_BASE + 0x00UL))
#define USART1_DR       (*(volatile uint32_t *)(USART1_BASE + 0x04UL))
#define USART1_BRR      (*(volatile uint32_t *)(USART1_BASE + 0x08UL))
#define USART1_CR1      (*(volatile uint32_t *)(USART1_BASE + 0x0CUL))

#define NVIC_ISER1      (*(volatile uint32_t *)0xE000E104UL)

#define STK_CTRL        (*(volatile uint32_t *)0xE000E010UL)
#define STK_LOAD        (*(volatile uint32_t *)0xE000E014UL)
#define STK_VAL         (*(volatile uint32_t *)0xE000E018UL)

#define RCC_CR_HSIRDY        (1UL << 1)
#define RCC_APB2ENR_IOPAEN   (1UL << 2)
#define RCC_APB2ENR_IOPBEN   (1UL << 3)
#define RCC_APB2ENR_IOPCEN   (1UL << 4)
#define RCC_APB2ENR_ADC1EN   (1UL << 9)
#define RCC_APB2ENR_USART1EN (1UL << 14)
#define RCC_APB1ENR_TIM2EN   (1UL << 0)
#define RCC_APB1ENR_TIM4EN   (1UL << 2)

#define ADC_SR_EOC           (1UL << 1)
#define ADC_CR2_ADON         (1UL << 0)
#define ADC_CR2_CAL          (1UL << 2)
#define ADC_CR2_RSTCAL       (1UL << 3)
#define ADC_CR2_EXTTRIG      (1UL << 20)
#define ADC_CR2_SWSTART      (1UL << 22)

#define USART_SR_ORE         (1UL << 3)
#define USART_SR_RXNE        (1UL << 5)
#define USART_SR_TXE         (1UL << 7)
#define USART_CR1_RE         (1UL << 2)
#define USART_CR1_TE         (1UL << 3)
#define USART_CR1_RXNEIE     (1UL << 5)
#define USART_CR1_UE         (1UL << 13)

#define STK_CTRL_ENABLE      (1UL << 0)
#define STK_CTRL_TICKINT     (1UL << 1)
#define STK_CTRL_CLKSOURCE   (1UL << 2)

/* ====== Chan PCB REV V4 ====== */
#define PIN_DHT11            (1UL << 1)  /* PA1 */
#define PIN_MQ2_DO           (1UL << 3)  /* PA3 */
#define PIN_RELAY            (1UL << 0)  /* PB0 */
#define PIN_FAN              (1UL << 1)  /* PB1 */
#define PIN_BUZZER           (1UL << 5)  /* PB5 */
#define PIN_SW1_MODE         (1UL << 12) /* PB12 */
#define PIN_SW2_LIGHT        (1UL << 13) /* PB13 */
#define PIN_SW3_DOOR         (1UL << 14) /* PB14 */
#define PIN_GAS_LED          (1UL << 15) /* PB15 */
#define PIN_PC13             (1UL << 13) /* PC13 */

/* ====== Tham so & nguong ====== */
#define MQ2_DO_ACTIVE_LOW    0U      /* Q7 dao muc: clean PA3=0, gas/DO hở PA3=1 */
#define DEBOUNCE_MS          30U

#define SERVO_CLOSE_US       1450U   /* 90 deg at servo; physical door closed */
#define SERVO_OPEN_US        500U    /* 0 deg at servo; physical door open */
#define SERVO_STEP_US        20U
#define SERVO_STEP_MS        25UL

#define LDR_PERIOD_MS        200UL
#define LDR_DARK_TH          2400U   /* toi tang => cua dong sau 2 s */
#define LDR_BRIGHT_TH        1800U   /* sang giam => cua mo sau 2 s */
#define LDR_HOLD_MS          2000UL
#define ADC_TIMEOUT_MS       20UL

#define DHT_PERIOD_MS        2500UL
#define DHT_ERR_LIMIT        3U
#define FAN_ON_TEMP_C        30U
#define FAN_ON_HUMI_PCT      72U

#define MQ2_TRIG_MS          1000UL  /* AO above threshold 1 s => alarm */
#define MQ2_CLEAR_MS         3000UL  /* AO below reset threshold 3 s => clear */
#define MQ2_AO_ALARM_ON      3000U
#define MQ2_AO_ALARM_OFF     2800U   /* hysteresis */
#define MQ2_MUTE_MS          10000UL /* Im coi 10 s */
#define GAS_LED_BLINK_MS     250UL
#define BUZZER_ON_MS         200UL
#define BUZZER_OFF_MS        300UL

#define RX_BUF_SIZE          128U
#define RX_BUF_MASK          (RX_BUF_SIZE - 1U)
#define CMD_MAX_LEN          32U

/* ====== Kieu du lieu don gian ====== */
typedef enum { MODE_AUTO = 0, MODE_ON = 1, MODE_OFF = 2 } tri_mode_t;
typedef enum { DOOR_AUTO = 0, DOOR_HOLD_OPEN = 1, DOOR_HOLD_CLOSED = 2 } door_mode_t;
typedef enum { DOOR_CLOSED = 0, DOOR_OPENING = 1, DOOR_OPEN = 2, DOOR_CLOSING = 3 } door_state_t;

typedef struct {
    uint8_t stable_low;
    uint8_t last_raw_low;
    uint8_t cnt_ms;
    uint8_t pressed;
} btn_t;

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;

static volatile uint32_t g_ms = 0UL;
static volatile uint8_t  g_btn_en = 0U;
static volatile btn_t    g_btn[3]; /* 0: SW1 MODE, 1: SW2 LIGHT, 2: SW3 DOOR */

static volatile uint8_t  g_rx_buf[RX_BUF_SIZE];
static volatile uint8_t  g_rx_head = 0U, g_rx_tail = 0U;

/* Cam bien */
static uint8_t  g_dht_t = 0U, g_dht_h = 0U, g_dht_ok = 0U, g_dht_err_cnt = 0U, g_dht_err = 0U;
static uint8_t  g_adc_ok = 0U, g_ldr_err = 0U, g_ldr_dark_t = 0U, g_ldr_bright_t = 0U;
static uint8_t  g_ldr_is_dark = 0U;
static uint8_t  g_ldr_valid = 0U;
static uint16_t g_ldr_raw = 0U;
static uint16_t g_mq2_ao_raw = 0U;
static uint32_t g_ldr_t0 = 0UL;

static uint8_t  g_mq2_pa3 = 0U, g_mq2_act = 0U;
static uint8_t  g_mq2_trig_t = 0U, g_mq2_clr_t = 0U;
static uint32_t g_mq2_t0 = 0UL;
static uint8_t  g_alarm = 0U, g_muted = 0U;
static uint32_t g_mute_t0 = 0UL;

/* Che do & ngo ra: chi 1 nguon su that, khong can luu/phuc hoi phuc tap */
static tri_mode_t   g_light_mode = MODE_AUTO;
static uint8_t      g_light_auto_on = 0U;

static tri_mode_t   g_fan_mode = MODE_AUTO;

static door_mode_t  g_door_mode = DOOR_AUTO;
static door_state_t g_door_state = DOOR_CLOSED;
static uint16_t     g_servo_us = SERVO_CLOSE_US;
static uint32_t     g_servo_t0 = 0UL;

static void poll_buttons_1ms(void);

void Reset_Handler(void);
void Default_Handler(void);
void SysTick_Handler(void);
void USART1_IRQHandler(void);
int main(void);

__attribute__((weak, alias("Default_Handler"))) void NMI_Handler(void);
__attribute__((weak, alias("Default_Handler"))) void HardFault_Handler(void);
__attribute__((weak, alias("Default_Handler"))) void MemManage_Handler(void);
__attribute__((weak, alias("Default_Handler"))) void BusFault_Handler(void);
__attribute__((weak, alias("Default_Handler"))) void UsageFault_Handler(void);
__attribute__((weak, alias("Default_Handler"))) void SVC_Handler(void);
__attribute__((weak, alias("Default_Handler"))) void DebugMon_Handler(void);
__attribute__((weak, alias("Default_Handler"))) void PendSV_Handler(void);

/* 54 vector -> USART1_IRQHandler o slot 53 (offset 0xD4) */
__attribute__((section(".isr_vector"), used))
void (* const g_vector_table[54])(void) = {
    (void (*)(void))(&_estack),
    Reset_Handler, NMI_Handler, HardFault_Handler, MemManage_Handler,
    BusFault_Handler, UsageFault_Handler, 0, 0, 0, 0,
    SVC_Handler, DebugMon_Handler, 0, PendSV_Handler, SysTick_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler,
    USART1_IRQHandler
};

void Default_Handler(void) { while (1) { __asm volatile ("nop"); } }

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; ) *dst++ = 0UL;
    (void)main();
    while (1) { __asm volatile ("wfi"); }
}

void SysTick_Handler(void) {
    g_ms++;
    if (g_btn_en) poll_buttons_1ms();
}

void USART1_IRQHandler(void) {
    uint32_t sr = USART1_SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        uint8_t ch = (uint8_t)(USART1_DR & 0xFFUL);
        if (sr & USART_SR_RXNE) {
            uint8_t next = (uint8_t)((g_rx_head + 1U) & RX_BUF_MASK);
            if (next != g_rx_tail) {
                g_rx_buf[g_rx_head] = ch;
                g_rx_head = next;
            }
        }
    }
}

/* ====== Helper thoi gian & UART ====== */
static void delay_us(uint16_t us) {
    uint16_t s = (uint16_t)TIM2_CNT;
    while ((uint16_t)((uint16_t)TIM2_CNT - s) < us) {}
}

static void delay_ms(uint32_t ms) {
    uint32_t s = g_ms;
    while ((uint32_t)(g_ms - s) < ms) { __asm volatile ("wfi"); }
}

static void uart_putc(char c) {
    uint32_t t0 = g_ms;
    while ((USART1_SR & USART_SR_TXE) == 0UL) {
        if ((uint32_t)(g_ms - t0) >= 5UL) return;
    }
    USART1_DR = (uint8_t)c;
}

static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }

static void uart_put_u32(uint32_t v) {
    char tmp[11];
    uint8_t n = 0U;
    if (v == 0UL) { uart_putc('0'); return; }
    while (v && n < 10U) { tmp[n++] = (char)('0' + (v % 10UL)); v /= 10UL; }
    while (n) uart_putc(tmp[--n]);
}

static uint8_t uart_getc(uint8_t *out) {
    if (g_rx_head == g_rx_tail) return 0U;
    *out = g_rx_buf[g_rx_tail];
    g_rx_tail = (uint8_t)((g_rx_tail + 1U) & RX_BUF_MASK);
    return 1U;
}

/* ====== Tinh ngo ra truc tiep tu mode ====== */
static uint8_t light_out(void) {
    if (g_light_mode == MODE_ON)  return 1U;
    if (g_light_mode == MODE_OFF) return 0U;
    return g_light_auto_on;
}

static uint8_t fan_out(void) {
    if (g_alarm) return 1U;
    if (g_fan_mode == MODE_ON)  return 1U;
    if (g_fan_mode == MODE_OFF) return 0U;
    /* Retain the last valid DHT decision across read errors, never the alarm override. */
    return g_dht_ok && (g_dht_t >= FAN_ON_TEMP_C || g_dht_h >= FAN_ON_HUMI_PCT);
}

static const char *fan_reason(void) {
    if (g_alarm) return "MQ2";
    if (g_fan_mode != MODE_AUTO) return "MANUAL";
    if (g_dht_err) return "DHT_ERROR";
    if (!g_dht_ok) return "WAIT";
    if (g_dht_t >= FAN_ON_TEMP_C) return g_dht_h >= FAN_ON_HUMI_PCT ? "BOTH" : "TEMP";
    return g_dht_h >= FAN_ON_HUMI_PCT ? "HUM" : "NORMAL";
}

static void apply_outputs(void) {
    if (light_out()) GPIOB_BSRR = PIN_RELAY; else GPIOB_BRR = PIN_RELAY;
    if (fan_out())   GPIOB_BSRR = PIN_FAN;   else GPIOB_BRR = PIN_FAN;
}

static const char *tri_str(tri_mode_t m) {
    return (m == MODE_ON) ? "ON" : ((m == MODE_OFF) ? "OFF" : "AUTO");
}

static tri_mode_t tri_next(tri_mode_t m) {
    return (m == MODE_AUTO) ? MODE_ON : ((m == MODE_ON) ? MODE_OFF : MODE_AUTO);
}

static uint16_t servo_deg(void) {
    if (g_servo_us == SERVO_CLOSE_US) return 0U;
    if (g_servo_us == SERVO_OPEN_US)  return 90U;
    return (uint16_t)(((uint32_t)(SERVO_CLOSE_US - g_servo_us) * 90UL) /
                      (SERVO_CLOSE_US - SERVO_OPEN_US));
}

static const char *door_str(void) {
    switch (g_door_state) {
        case DOOR_OPENING: return "OPENING";
        case DOOR_OPEN:    return "OPEN";
        case DOOR_CLOSING: return "CLOSING";
        default:           return "CLOSED";
    }
}

static void send_status(void) {
    uart_puts("{\"t\":");       if (g_dht_ok) uart_put_u32(g_dht_t); else uart_puts("null");
    uart_puts(",\"h\":");       if (g_dht_ok) uart_put_u32(g_dht_h); else uart_puts("null");
    uart_puts(",\"dht_err\":"); uart_put_u32(g_dht_err);
    uart_puts(",\"ldr\":");     uart_put_u32(g_ldr_raw);
    uart_puts(",\"ldr_err\":"); uart_put_u32(g_ldr_err);
    uart_puts(",\"mq2\":");     uart_put_u32(g_mq2_act);
    uart_puts(",\"mq2_pa3\":"); uart_put_u32(g_mq2_pa3);
    uart_puts(",\"mq2_ao\":"); uart_put_u32(g_mq2_ao_raw);
    uart_puts(",\"alarm\":");   uart_put_u32(g_alarm);
    uart_puts(",\"mute\":");    uart_put_u32(g_muted);
    uart_puts(",\"light\":");   uart_put_u32(light_out());
    uart_puts(",\"light_m\":\""); uart_puts(tri_str(g_light_mode));
    uart_puts("\",\"fan\":");   uart_put_u32(fan_out());
    uart_puts(",\"fan_m\":\""); uart_puts(tri_str(g_fan_mode));
    uart_puts("\",\"fan_reason\":\""); uart_puts(fan_reason());
    uart_puts("\",\"door\":\""); uart_puts(door_str());
    uart_puts("\",\"door_m\":\"");
    uart_puts((g_door_mode == DOOR_HOLD_OPEN) ? "HOLD OPEN" :
              ((g_door_mode == DOOR_HOLD_CLOSED) ? "HOLD CLOSED" : "AUTO"));
    uart_puts("\",\"deg\":");   uart_put_u32(servo_deg());
    uart_puts(",\"msg\":\"");
    uart_puts(g_alarm ? "MQ-2 ph\xC3\xA1t hi\xE1\xBB\x87n kh\xC3\xAD/kh\xC3\xB3i" : "OK");
    uart_puts("\"}\n");
}

/* ====== Debounce don gian 30 ms (khong long press) ====== */
static void poll_buttons_1ms(void) {
    uint32_t idr = GPIOB_IDR;
    for (uint8_t i = 0; i < 3U; i++) {
        uint8_t raw = ((idr & (1UL << (12U + i))) == 0UL) ? 1U : 0U;
        volatile btn_t *b = &g_btn[i];
        if (raw != b->last_raw_low) {
            b->last_raw_low = raw;
            b->cnt_ms = 0U;
        } else if (raw != b->stable_low) {
            if (++b->cnt_ms >= DEBOUNCE_MS) {
                b->cnt_ms = 0U;
                b->stable_low = raw;
                if (raw == 1U) b->pressed = 1U;
            }
        } else {
            b->cnt_ms = 0U;
        }
    }
}

/* ====== PA1 DHT11 ====== */
static void pa1_pullup(void) {
    GPIOA_BSRR = PIN_DHT11;
    GPIOA_CRL = (GPIOA_CRL & ~(0xFUL << 4)) | (0x8UL << 4);
}
static void pa1_od_low(void) {
    GPIOA_BRR = PIN_DHT11;
    GPIOA_CRL = (GPIOA_CRL & ~(0xFUL << 4)) | (0x6UL << 4);
}

/* ====== Khoi tao phan cung ====== */
static void hw_init(void) {
    while ((RCC_CR & RCC_CR_HSIRDY) == 0UL) {}
    RCC_CFGR = (RCC_CFGR & ~(3UL << 14)) | (1UL << 14); /* ADCCLK = 2 MHz */

    RCC_APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN |
                   RCC_APB2ENR_ADC1EN | RCC_APB2ENR_USART1EN;
    RCC_APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM4EN;
    (void)RCC_APB2ENR;

    GPIOB_BRR  = PIN_RELAY | PIN_FAN | PIN_BUZZER | PIN_GAS_LED;
    GPIOB_BSRR = PIN_SW1_MODE | PIN_SW2_LIGHT | PIN_SW3_DOOR;
    GPIOC_BSRR = PIN_PC13;

    pa1_pullup();
    GPIOA_CRL = (GPIOA_CRL & ~(0xFUL | (0xFUL << 8) | (0xFUL << 12))) | (0x4UL << 12); /* PA0/PA2 analog, PA3 float */
    GPIOA_CRH = (GPIOA_CRH & ~((0xFUL << 4) | (0xFUL << 8))) | (0xAUL << 4) | (0x4UL << 8); /* PA9 TX, PA10 RX; giu SWD & PA8 */

    GPIOB_CRL = (GPIOB_CRL & ~((0xFUL << 0) | (0xFUL << 4) | (0xFUL << 20) | (0xFUL << 24))) |
                (0x2UL << 0) | (0x2UL << 4) | (0x2UL << 20) | (0xAUL << 24); /* PB0/1/5 PP, PB6 AF */
    GPIOB_CRH = (GPIOB_CRH & 0x000000FFUL) | 0x28884400UL; /* PB10/PB11 input; PB12..14 PU; PB15 PP */
    GPIOC_CRH = (GPIOC_CRH & ~(0xFUL << 20)) | (0x2UL << 20); /* PC13 PP */

    TIM2_CR1 = 0UL; TIM2_PSC = 7UL; TIM2_ARR = 0xFFFFUL; TIM2_EGR = 1UL; TIM2_CR1 = 1UL;

    TIM4_CR1 = 0x0080UL; TIM4_PSC = 7UL; TIM4_ARR = 19999UL; TIM4_CCR1 = SERVO_CLOSE_US;
    TIM4_CCMR1 = 0x0068UL; TIM4_CCER = 1UL; TIM4_EGR = 1UL; TIM4_CR1 |= 1UL;

    USART1_BRR = 833UL; /* 9600 bps @ 8 MHz HSI */
    USART1_CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_ISER1 = (1UL << 5); /* IRQ #37 */

    STK_CTRL = 0UL; STK_LOAD = 8000UL - 1UL; STK_VAL = 0UL;
    STK_CTRL = STK_CTRL_CLKSOURCE | STK_CTRL_TICKINT | STK_CTRL_ENABLE;
}

/* ====== Cam bien ====== */
static uint8_t adc_init_pa2(void) {
    ADC1_CR1 = 0UL;
    ADC1_CR2 = ADC_CR2_EXTTRIG | (7UL << 17) | ADC_CR2_ADON;
    delay_ms(2UL);
    ADC1_CR2 |= ADC_CR2_RSTCAL;
    uint32_t t0 = g_ms;
    while (ADC1_CR2 & ADC_CR2_RSTCAL) if ((uint32_t)(g_ms - t0) >= ADC_TIMEOUT_MS) return 0U;
    ADC1_CR2 |= ADC_CR2_CAL;
    t0 = g_ms;
    while (ADC1_CR2 & ADC_CR2_CAL) if ((uint32_t)(g_ms - t0) >= ADC_TIMEOUT_MS) return 0U;
    ADC1_SMPR2 = (ADC1_SMPR2 & ~((7UL << 0) | (7UL << 6))) | (7UL << 0) | (7UL << 6);
    ADC1_SQR1 &= ~(0xFUL << 20);
    ADC1_SQR3  = (ADC1_SQR3 & ~0x1FUL) | 2UL;
    return 1U;
}

static uint8_t adc_read_channel(uint8_t channel, uint16_t *out) {
    ADC1_SQR3 = (ADC1_SQR3 & ~0x1FUL) | (channel & 0x1FU);
    uint32_t sum = 0UL;
    for (uint8_t i = 0; i < 8U; i++) {
        ADC1_SR = 0UL;
        ADC1_CR2 |= ADC_CR2_SWSTART | ADC_CR2_ADON;
        uint32_t t0 = g_ms;
        while ((ADC1_SR & ADC_SR_EOC) == 0UL) if ((uint32_t)(g_ms - t0) >= ADC_TIMEOUT_MS) return 0U;
        sum += (ADC1_DR & 0x0FFFUL);
    }
    *out = (uint16_t)(sum >> 3);
    return 1U;
}

static uint8_t dht_wait(uint8_t lvl, uint16_t to) {
    uint16_t t0 = (uint16_t)TIM2_CNT;
    while ((((GPIOA_IDR & PIN_DHT11) != 0UL) ? 1U : 0U) != lvl) {
        if ((uint16_t)((uint16_t)TIM2_CNT - t0) >= to) return 0U;
    }
    return 1U;
}

static uint8_t dht_read(uint8_t *t, uint8_t *h) {
    uint8_t d[5] = {0};
    pa1_pullup();
    delay_us(200U);
    if ((GPIOA_IDR & PIN_DHT11) == 0UL) return 0U;
    pa1_od_low();
    delay_ms(20UL);

    uint8_t ok = 1U;
    STK_CTRL &= ~STK_CTRL_TICKINT; /* van giu USART1 RX ISR */
    pa1_pullup();
    delay_us(30U);
    if (!dht_wait(0U, 160U) || !dht_wait(1U, 140U) || !dht_wait(0U, 140U)) {
        ok = 0U;
    } else {
        for (uint8_t i = 0; i < 40U; i++) {
            if (!dht_wait(1U, 120U)) { ok = 0U; break; }
            uint16_t t_hi = (uint16_t)TIM2_CNT;
            if (!dht_wait(0U, 130U)) { ok = 0U; break; }
            d[i >> 3] <<= 1;
            if ((uint16_t)((uint16_t)TIM2_CNT - t_hi) > 42U) d[i >> 3] |= 1U;
        }
    }
    STK_CTRL |= STK_CTRL_TICKINT;
    if (!ok || (uint8_t)(d[0] + d[1] + d[2] + d[3]) != d[4]) return 0U;
    *h = d[0]; *t = d[2];
    return 1U;
}

/* ====== Cua / Servo ====== */
static void door_open(void) {
    if (g_door_state != DOOR_OPEN && g_door_state != DOOR_OPENING) {
        g_door_state = DOOR_OPENING;
        g_servo_t0 = g_ms;
    }
}

static void door_close(void) {
    if (g_door_state != DOOR_CLOSED && g_door_state != DOOR_CLOSING) {
        g_door_state = DOOR_CLOSING;
        g_servo_t0 = g_ms;
    }
}

static void door_auto_update(void) {
    /* Environmental close conditions override both manual door modes. */
    if (!g_ldr_valid || g_ldr_err || g_alarm) {
        door_close();
    } else if (g_dht_ok && g_dht_h >= FAN_ON_HUMI_PCT) {
        door_close();
    } else if (g_ldr_is_dark) {
        door_close();
    } else if (g_door_mode == DOOR_HOLD_CLOSED) {
        door_close();
    } else {
        /* AUTO is bright-open; HOLD OPEN is permitted while no close condition exists. */
        door_open();
    }
}

static void servo_update(void) {
    if ((uint32_t)(g_ms - g_servo_t0) < SERVO_STEP_MS) return;
    g_servo_t0 = g_ms;
    uint16_t target;
    if (g_door_state == DOOR_OPENING) target = SERVO_OPEN_US;
    else if (g_door_state == DOOR_CLOSING) target = SERVO_CLOSE_US;
    else return;

    if (g_servo_us > target) {
        if ((uint16_t)(g_servo_us - target) <= SERVO_STEP_US) g_servo_us = target;
        else g_servo_us -= SERVO_STEP_US;
    } else if (g_servo_us < target) {
        if ((uint16_t)(target - g_servo_us) <= SERVO_STEP_US) g_servo_us = target;
        else g_servo_us += SERVO_STEP_US;
    }
    if (g_servo_us == target) {
        g_door_state = (target == SERVO_OPEN_US) ? DOOR_OPEN : DOOR_CLOSED;
    }
    TIM4_CCR1 = g_servo_us;
}

/* ====== Hanh dong chung (nut nhan + web Bluetooth) ====== */
static void act_light_cycle(void) {
    g_light_mode = tri_next(g_light_mode);
    g_ldr_dark_t = 0U; g_ldr_bright_t = 0U;
    if (g_light_mode == MODE_AUTO) g_light_auto_on = g_ldr_is_dark;
    apply_outputs();
}

static void act_mode_or_mute(uint32_t now) {
    if (g_alarm) {
        g_muted = 1U;
        g_mute_t0 = now;
        GPIOB_BRR = PIN_BUZZER;
    } else {
        g_fan_mode = tri_next(g_fan_mode);
        apply_outputs();
    }
}

static uint8_t act_door_toggle(void) {
    if (g_door_mode == DOOR_AUTO) {
        g_door_mode = DOOR_HOLD_OPEN;
        door_open();
    } else {
        g_door_mode = DOOR_AUTO;
    }
    return 1U;
}

/* ====== Giao thuc ASCII ngan (9600 8N1) ====== */
static char up(char c) { return (c >= 'a' && c <= 'z') ? (char)(c - 32) : c; }
static uint8_t eq(const char *a, const char *b) {
    while (*a && *b) { if (up(*a++) != up(*b++)) return 0U; }
    return (*a == '\0' && *b == '\0') ? 1U : 0U;
}

static void handle_cmd(const char *cmd) {
    uint32_t now = g_ms;
    if (eq(cmd, "STATUS")) { send_status(); return; }

    if (eq(cmd, "LIGHT"))           { act_light_cycle(); uart_puts("ACK:LIGHT\n"); }
    else if (eq(cmd, "LIGHT AUTO")) { g_light_mode = MODE_AUTO; g_ldr_dark_t = 0U; g_ldr_bright_t = 0U; apply_outputs(); uart_puts("ACK:LIGHT AUTO\n"); }
    else if (eq(cmd, "LIGHT ON"))   { g_light_mode = MODE_ON; apply_outputs(); uart_puts("ACK:LIGHT ON\n"); }
    else if (eq(cmd, "LIGHT OFF"))  { g_light_mode = MODE_OFF; apply_outputs(); uart_puts("ACK:LIGHT OFF\n"); }
    else if (eq(cmd, "FAN") || eq(cmd, "MODE")) {
        act_mode_or_mute(now);
        uart_puts(g_alarm ? "ACK:MUTE 10S\n" : "ACK:FAN\n");
    }
    else if (eq(cmd, "FAN AUTO"))   { g_fan_mode = MODE_AUTO; apply_outputs(); uart_puts("ACK:FAN AUTO\n"); }
    else if (eq(cmd, "FAN ON"))     { g_fan_mode = MODE_ON; apply_outputs(); uart_puts("ACK:FAN ON\n"); }
    else if (eq(cmd, "FAN OFF"))    {
        g_fan_mode = MODE_OFF; apply_outputs(); uart_puts("ACK:FAN OFF\n");
    }
    else if (eq(cmd, "DOOR"))       { (void)act_door_toggle(); uart_puts("ACK:DOOR\n"); }
    else if (eq(cmd, "DOOR OPEN"))  { g_door_mode = DOOR_HOLD_OPEN; door_open(); uart_puts("ACK:DOOR OPEN\n"); }
    else if (eq(cmd, "DOOR CLOSE")) { g_door_mode = DOOR_HOLD_CLOSED; door_close(); uart_puts("ACK:DOOR CLOSE\n"); }
    else if (eq(cmd, "DOOR AUTO"))  { g_door_mode = DOOR_AUTO; uart_puts("ACK:DOOR AUTO\n"); }
    else if (eq(cmd, "MUTE")) {
        if (g_alarm) { g_muted = 1U; g_mute_t0 = now; GPIOB_BRR = PIN_BUZZER; uart_puts("ACK:MUTE 10S\n"); }
        else uart_puts("ACK:NO_ALARM\n");
    } else {
        uart_puts("ERR:UNKNOWN\n");
    }
    send_status();
}

static void poll_uart(void) {
    static char buf[CMD_MAX_LEN];
    static uint8_t len = 0U;
    uint8_t ch;
    while (uart_getc(&ch)) {
        if (ch == '\r' || ch == '\n') {
            if (len) { buf[len] = '\0'; handle_cmd(buf); len = 0U; }
        } else if (ch >= 0x20U && ch <= 0x7EU && len < (CMD_MAX_LEN - 1U)) {
            buf[len++] = (char)ch;
        }
    }
}

/* ====== Vong lap chinh ====== */
int main(void) {
    hw_init();
    apply_outputs();
    GPIOB_BRR = PIN_BUZZER | PIN_GAS_LED;

    delay_ms(300UL);
    uint32_t idr0 = GPIOB_IDR;
    for (uint8_t i = 0; i < 3U; i++) {
        uint8_t l0 = ((idr0 & (1UL << (12U + i))) == 0UL) ? 1U : 0U;
        g_btn[i].stable_low = l0; g_btn[i].last_raw_low = l0; g_btn[i].cnt_ms = 0U; g_btn[i].pressed = 0U;
    }
    __asm volatile ("" ::: "memory");
    g_btn_en = 1U;

    g_adc_ok = adc_init_pa2();
    g_ldr_err = g_adc_ok ? 0U : 1U;

    uint32_t t_ldr = g_ms, t_dht = g_ms, t_led = g_ms, t_bz = g_ms, t_hb = g_ms;
    uint8_t led_p = 0U, bz_p = 0U, hb_p = 0U;

    uart_puts("BOOT:ASTEROID_SMARTHOME_FINAL\n");
    send_status();

    while (1) {
        poll_uart();
        uint32_t now = g_ms;

        /* 1) Nut nhan (don gian: nhan la tac dong ngay) */
        if (g_btn[0].pressed) { g_btn[0].pressed = 0U; act_mode_or_mute(now); send_status(); }
        if (g_btn[1].pressed) { g_btn[1].pressed = 0U; act_light_cycle(); send_status(); }
        if (g_btn[2].pressed) { g_btn[2].pressed = 0U; if (act_door_toggle()) send_status(); }

        /* 2) MQ-2 AO on PA0 (1 s over threshold -> alarm, 3 s under reset threshold -> clear) */
        g_mq2_pa3 = ((GPIOA_IDR & PIN_MQ2_DO) != 0UL) ? 1U : 0U;
        g_mq2_act = g_alarm ? (uint8_t)(g_mq2_ao_raw > MQ2_AO_ALARM_OFF) :
                              (uint8_t)(g_mq2_ao_raw >= MQ2_AO_ALARM_ON);

        if (!g_alarm) {
            g_mq2_clr_t = 0U;
            if (g_mq2_act) {
                if (!g_mq2_trig_t) { g_mq2_trig_t = 1U; g_mq2_t0 = now; }
                else if ((uint32_t)(now - g_mq2_t0) >= MQ2_TRIG_MS) {
                    g_alarm = 1U; g_muted = 0U; g_mq2_trig_t = 0U;
                    apply_outputs();
                    led_p = 1U; t_led = now; GPIOB_BSRR = PIN_GAS_LED;
                    bz_p = 1U;  t_bz = now;  GPIOB_BSRR = PIN_BUZZER;
                    uart_puts("ALERT:MQ-2 ph\xC3\xA1t hi\xE1\xBB\x87n kh\xC3\xAD/kh\xC3\xB3i\n");
                    send_status();
                }
            } else g_mq2_trig_t = 0U;
        } else {
            g_mq2_trig_t = 0U;
            if ((uint32_t)(now - t_led) >= GAS_LED_BLINK_MS) {
                t_led = now; led_p ^= 1U;
                if (led_p) GPIOB_BSRR = PIN_GAS_LED; else GPIOB_BRR = PIN_GAS_LED;
            }
            if (g_muted) {
                GPIOB_BRR = PIN_BUZZER;
                if ((uint32_t)(now - g_mute_t0) >= MQ2_MUTE_MS) {
                    g_muted = 0U; bz_p = 1U; t_bz = now; GPIOB_BSRR = PIN_BUZZER;
                }
            } else if ((uint32_t)(now - t_bz) >= (bz_p ? BUZZER_ON_MS : BUZZER_OFF_MS)) {
                t_bz = now; bz_p ^= 1U;
                if (bz_p) GPIOB_BSRR = PIN_BUZZER; else GPIOB_BRR = PIN_BUZZER;
            }

            if (!g_mq2_act) {
                if (!g_mq2_clr_t) { g_mq2_clr_t = 1U; g_mq2_t0 = now; }
                else if ((uint32_t)(now - g_mq2_t0) >= MQ2_CLEAR_MS) {
                    g_alarm = 0U; g_muted = 0U; g_mq2_clr_t = 0U;
                    GPIOB_BRR = PIN_GAS_LED | PIN_BUZZER;
                    apply_outputs(); /* tu dong theo mode da chon */
                    uart_puts("ALERT:CLEAR\n");
                    send_status();
                }
            } else g_mq2_clr_t = 0U;
        }

        /* 3) LDR (PA2): darkness raises ADC; brightness lowers it. */
        if ((uint32_t)(now - t_ldr) >= LDR_PERIOD_MS) {
            t_ldr = now;
            if (!g_adc_ok) g_adc_ok = adc_init_pa2();
            if (g_adc_ok && adc_read_channel(2U, &g_ldr_raw)) {
                g_ldr_err = 0U;
                (void)adc_read_channel(0U, &g_mq2_ao_raw);
                if (!g_ldr_valid) {
                    /* At boot, classify immediately; unknown/mid-band defaults closed. */
                    g_ldr_is_dark = (g_ldr_raw > LDR_BRIGHT_TH) ? 1U : 0U;
                    g_light_auto_on = g_ldr_is_dark;
                    g_ldr_valid = 1U;
                    g_ldr_dark_t = 0U; g_ldr_bright_t = 0U;
                    if (g_light_mode == MODE_AUTO) apply_outputs();
                } else if (g_ldr_raw >= LDR_DARK_TH) {
                    g_ldr_bright_t = 0U;
                    if (!g_ldr_is_dark) {
                        if (!g_ldr_dark_t) { g_ldr_dark_t = 1U; g_ldr_t0 = now; }
                        else if ((uint32_t)(now - g_ldr_t0) >= LDR_HOLD_MS) {
                            g_ldr_is_dark = 1U; g_ldr_dark_t = 0U;
                            if (g_light_mode == MODE_AUTO) { g_light_auto_on = 1U; apply_outputs(); }
                        }
                    } else g_ldr_dark_t = 0U;
                } else if (g_ldr_raw <= LDR_BRIGHT_TH) {
                    g_ldr_dark_t = 0U;
                    if (g_ldr_is_dark) {
                        if (!g_ldr_bright_t) { g_ldr_bright_t = 1U; g_ldr_t0 = now; }
                        else if ((uint32_t)(now - g_ldr_t0) >= LDR_HOLD_MS) {
                            g_ldr_is_dark = 0U; g_ldr_bright_t = 0U;
                            if (g_light_mode == MODE_AUTO) { g_light_auto_on = 0U; apply_outputs(); }
                        }
                    } else g_ldr_bright_t = 0U;
                } else { g_ldr_dark_t = 0U; g_ldr_bright_t = 0U; }
            } else {
                g_adc_ok = 0U; g_ldr_err = 1U; g_ldr_valid = 0U;
                g_ldr_dark_t = 0U; g_ldr_bright_t = 0U;
            }
        }

        /* 4) Update fan demand only on a valid DHT11 sample. */
        if ((uint32_t)(now - t_dht) >= DHT_PERIOD_MS) {
            t_dht = now;
            uint8_t t = 0U, h = 0U;
            if (dht_read(&t, &h)) {
                g_dht_t = t; g_dht_h = h; g_dht_ok = 1U; g_dht_err_cnt = 0U; g_dht_err = 0U;
                apply_outputs();
            } else if (g_dht_err_cnt < DHT_ERR_LIMIT) {
                if (++g_dht_err_cnt >= DHT_ERR_LIMIT) g_dht_err = 1U;
            }
        }

        /* Door AUTO: opens only when bright; gas, humidity >=72%, or darkness closes. */
        door_auto_update();
        servo_update();

        /* 6) PC13 heartbeat cham, khong doi theo canh bao gas */
        uint32_t hb_dur = hb_p ? 100UL : 900UL;
        if ((uint32_t)(now - t_hb) >= hb_dur) {
            t_hb = now; hb_p ^= 1U;
            if (hb_p) GPIOC_BRR = PIN_PC13; else GPIOC_BSRR = PIN_PC13;
        }

        __asm volatile ("wfi");
    }
}
