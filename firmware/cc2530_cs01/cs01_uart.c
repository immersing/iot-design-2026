/*
 * cs01_uart.c —— DeskGuard 第2组 · CC2530F256 + CS01(HC-SR04) 独立超声波节点
 * 功能：
 *   - 32MHz 外部晶振 + UART0 (P0_2/P0_3, 115200 bps)
 *   - 使用 Timer1 硬件自由计数（1 tick = 1 us），精确测量 ECHO 脉宽，绝不死循环
 *   - 每 ~300ms 输出一行：US:34.2cm(1994us)  或超时：US:-1.0cm(0us)
 *   - 板载 LED1 (P1_0，低电平点亮)：测到有效距离时闪烁一次，便于直观排错
 * 引脚定义（默认对齐 hardware/README.md，如底板丝印不同仅需改下方宏）：
 *   - TRIG -> P1_2
 *   - ECHO -> P1_3
 * 兼容：SDCC 4.x（命令行编译出 .hex 并用 SmartRFProgConsole 烧录）与 IAR 8.10
 */

#include <stdint.h>

#ifdef __SDCC
  #define SBIT_REG(addr)  __sfr __at(addr)
  #define SBIT_BIT(addr)  __sbit __at(addr)
#else
  #include <ioCC2530.h>
#endif

#ifdef __SDCC
SBIT_REG(0x80) P0;
SBIT_REG(0x90) P1;
SBIT_REG(0xA0) P2;
SBIT_REG(0x86) U0CSR;
SBIT_REG(0x8F) P0INP;
SBIT_REG(0x9E) CLKCONSTA;
SBIT_REG(0xC1) U0DBUF;
SBIT_REG(0xC2) U0BAUD;
SBIT_REG(0xC4) U0UCR;
SBIT_REG(0xC5) U0GCR;
SBIT_REG(0xC6) CLKCONCMD;
SBIT_REG(0xE2) T1CNTL;
SBIT_REG(0xE3) T1CNTH;
SBIT_REG(0xE4) T1CTL;
SBIT_REG(0xE8) IRCON2;
SBIT_REG(0xF1) PERCFG;
SBIT_REG(0xF3) P0SEL;
SBIT_REG(0xF4) P1SEL;
SBIT_REG(0xF6) P1INP;
SBIT_REG(0xF7) P2INP;
SBIT_REG(0xFD) P0DIR;
SBIT_REG(0xFE) P1DIR;

SBIT_BIT(0x90) P1_0;
SBIT_BIT(0x92) P1_2;
SBIT_BIT(0x93) P1_3;
#endif

#define PIN_LED1   P1_0   /* 板载 LED1，低电平亮 */
#define PIN_TRIG   P1_2   /* CS01 TRIG */
#define PIN_ECHO   P1_3   /* CS01 ECHO */

#define US_TIMEOUT_TICKS   25000U  /* 25ms ≈ 4.2m */

static void init_clock_32m(void) {
    /* 切换到 32MHz 外部晶振，TICKSPD=32MHz，CLKSPD=32MHz */
    CLKCONCMD &= ~0x7FU;
    while (CLKCONSTA & 0x40U) {
        /* 等待 32MHz 晶振稳定 */
    }
}

static void init_timer1_1us(void) {
    /* DIV=10 (/32 -> 1MHz = 1us/tick), MODE=01 (free-running 0..65535) */
    T1CTL = 0x09U;
}

static uint16_t read_t1_us(void) {
    /* CC2530 必须先读 T1CNTL 锁存 T1CNTH */
    uint8_t lo = T1CNTL;
    uint8_t hi = T1CNTH;
    return (uint16_t)((((uint16_t)hi) << 8) | lo);
}

static void delay_us(uint16_t us) {
    uint16_t start = read_t1_us();
    while ((uint16_t)(read_t1_us() - start) < us) {
    }
}

static void delay_ms(uint16_t ms) {
    while (ms--) {
        delay_us(1000U);
    }
}

static void init_uart0_115200(void) {
    PERCFG &= ~0x01U;  /* UART0 Alt1: P0_2=RX, P0_3=TX */
    P0SEL  |= 0x0CU;   /* P0_2, P0_3 设为外设功能 */
    U0CSR  |= 0x80U;   /* UART 模式 */
    U0GCR   = 11U;     /* 32MHz 下 115200 bps */
    U0BAUD  = 216U;
    U0UCR   = 0x02U;   /* 8N1，无流控，清除缓存 */
    IRCON2 &= ~0x02U;  /* 清除 UTX0IF */
    U0CSR  |= 0x40U;   /* 允许接收 */
}

static void uart0_putc(char c) {
    IRCON2 &= ~0x02U;  /* 清 UTX0IF */
    U0DBUF = (uint8_t)c;
    while ((IRCON2 & 0x02U) == 0U) {
    }
    IRCON2 &= ~0x02U;
}

static void uart0_puts(const char *s) {
    while (*s) {
        uart0_putc(*s++);
    }
}

static void uart0_put_u32(uint32_t v) {
    char buf[11];
    uint8_t i = 0;
    if (v == 0U) {
        uart0_putc('0');
        return;
    }
    while (v > 0U && i < 10U) {
        buf[i++] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    while (i > 0U) {
        uart0_putc(buf[--i]);
    }
}

static uint16_t measure_echo_us(void) {
    uint16_t t0;
    uint16_t t_rise;

    /* 发送 12us TRIG 高电平脉冲 */
    PIN_TRIG = 0;
    delay_us(4U);
    PIN_TRIG = 1;
    delay_us(12U);
    PIN_TRIG = 0;

    /* 等待 ECHO 上升沿（带超时） */
    t0 = read_t1_us();
    while (!PIN_ECHO) {
        if ((uint16_t)(read_t1_us() - t0) > US_TIMEOUT_TICKS) {
            return 0U;
        }
    }

    /* 计时高电平持续时间（带超时） */
    t_rise = read_t1_us();
    while (PIN_ECHO) {
        uint16_t pw = (uint16_t)(read_t1_us() - t_rise);
        if (pw > US_TIMEOUT_TICKS) {
            return 0U;
        }
    }
    return (uint16_t)(read_t1_us() - t_rise);
}

static void init_gpio(void) {
    /* P1_0(LED1), P1_2(TRIG) 输出；P1_3(ECHO) 上拉/下拉输入 */
    P1SEL &= ~0x0DU;   /* P1_0, P1_2, P1_3 均作为普通 GPIO */
    P1DIR |=  0x05U;   /* P1_0, P1_2 输出 */
    P1DIR &= ~0x08U;   /* P1_3 输入 */
    P1INP &= ~0x08U;   /* P1_3 使用上下拉模式 */
    P2INP |=  0x40U;   /* Port 1 选择下拉，防止 ECHO 浮空毛刺 */
    PIN_TRIG = 0;
    PIN_LED1 = 1;      /* 默认熄灭 */
}

void main(void) {
    init_clock_32m();
    init_timer1_1us();
    init_gpio();
    init_uart0_115200();

    uart0_puts("\r\n[CC2530] DeskGuard CS01 Ultrasonic Node Ready (P1_2=TRIG, P1_3=ECHO)\r\n");

    /* 上电闪两次 LED1 指示启动成功 */
    for (uint8_t k = 0; k < 2; k++) {
        PIN_LED1 = 0;
        delay_ms(80U);
        PIN_LED1 = 1;
        delay_ms(80U);
    }

    while (1) {
        uint16_t pw = measure_echo_us();
        if (pw == 0U) {
            uart0_puts("US:-1.0cm(0us)\r\n");
            PIN_LED1 = 1;
        } else {
            /* dist_cm * 10 = pw * 10 / 58 (纯整数运算，无浮点开销) */
            uint32_t d10 = ((uint32_t)pw * 10U) / 58U;
            uint32_t whole = d10 / 10U;
            uint32_t frac  = d10 % 10U;
            uart0_puts("US:");
            uart0_put_u32(whole);
            uart0_putc('.');
            uart0_put_u32(frac);
            uart0_puts("cm(");
            uart0_put_u32(pw);
            uart0_puts("us)\r\n");
            /* 有效距离(>2cm)短亮 LED1 */
            PIN_LED1 = (pw >= 116U) ? 0 : 1;
        }
        delay_ms(300U);
    }
}
