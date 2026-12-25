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
SBIT_REG(0xFF) P2DIR;

SBIT_BIT(0x90) P1_0;
SBIT_BIT(0x91) P1_1;
SBIT_BIT(0x92) P1_2;
SBIT_BIT(0x93) P1_3;
#endif

#define PIN_LED1   P1_0   /* 板载 LED1，低电平亮：有效距离(>2cm)指示 */
#define PIN_LED2   P1_1   /* 板载 LED2，低电平亮：每发一帧串口翻转一次 */
#define PIN_TRIG   P1_2   /* CS01 TRIG */
#define PIN_ECHO   P1_3   /* CS01 ECHO */

#define US_TIMEOUT_TICKS   25000U  /* 25ms ≈ 4.2m */
#define US_MIN_VALID_US      116U  /* 2.0cm：过滤盲区/余振假脉冲 */
#define US_MAX_VALID_US    23200U  /* 400cm：物理量程上限 */
#define US_BURST_SAMPLES       5U  /* 每轮 5 次采样取中值（彻底滤除单帧跳变与漏波） */
#define US_MIN_ACCEPT_CNT      2U  /* 至少 2 次有效回波才更新，过滤孤立 n=1 假脉冲 */
#define US_INTER_PING_MS      45U  /* 两次发波间隔 45ms，兼顾消振与响应速度 */
#define US_HOLD_MISSES         3U  /* 连续 <=3 轮弱回波保持上次有效值，避免闪烁 */

static void init_clock_32m(void) {
    /* 对齐 WeBee 官方例程 experiment3.c 的时钟切换顺序 */
    CLKCONCMD &= ~0x40U;
    while (CLKCONSTA & 0x40U) {
        /* 等待 32MHz 外部晶振稳定 */
    }
    CLKCONCMD &= ~0x7FU;  /* 32MHz 主时钟 + TICKSPD=000 (32MHz)，确保 Timer1 精确 1us/tick */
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
    /* 对齐 WeBee 官方例程 experiment3.c：确保 UART0 占用 P0_2/P0_3 最高优先级 */
    PERCFG &= ~0x01U;  /* UART0 Alt1: P0_2=RX, P0_3=TX */
    P0SEL  |=  0x0CU;  /* P0_2, P0_3 设为外设功能 */
    P2DIR  &= ~0xC0U;  /* Port 0 外设优先级：UART0 优先 */
    U0CSR  |=  0x80U;  /* UART 模式 */
    U0GCR   =  11U;    /* 32MHz 下 115200 bps */
    U0BAUD  =  216U;
    U0UCR  |=  0x80U;  /* 清除缓存并复位 UART 控制 */
    U0CSR  |=  0x40U;  /* 允许接收 */
    IRCON2 &= ~0x02U;  /* 清除 UTX0IF */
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

static uint16_t g_last_rise_us = 0U;
static uint8_t  g_last_idle_echo = 0U;
static uint8_t  g_last_edges = 0U;

static uint16_t measure_echo_us(void) {
    uint16_t t0;
    uint16_t t_rise;
    uint16_t best_pw = 0U;
    uint16_t first_rise = 0U;
    uint8_t  edges = 0U;

    /* 记录触发前 ECHO 静态电平（正常应为 0） */
    g_last_idle_echo = PIN_ECHO ? 1U : 0U;

    /* 发送 20us TRIG 高电平脉冲（兼容慢响应 HC-SR04 克隆） */
    PIN_TRIG = 0;
    delay_us(4U);
    PIN_TRIG = 1;
    delay_us(20U);
    PIN_TRIG = 0;

    /* 连续监听 25ms 内的所有高电平脉冲，记录最早上升沿、边沿数与最长脉宽 */
    t0 = read_t1_us();
    while ((uint16_t)(read_t1_us() - t0) < US_TIMEOUT_TICKS) {
        if (PIN_ECHO) {
            uint16_t r_dt;
            uint16_t pw;
            t_rise = read_t1_us();
            r_dt = (uint16_t)(t_rise - t0);
            if (edges == 0U) {
                first_rise = r_dt;
            }
            edges++;
            while (PIN_ECHO) {
                if ((uint16_t)(read_t1_us() - t0) >= US_TIMEOUT_TICKS) {
                    break;
                }
            }
            pw = (uint16_t)(read_t1_us() - t_rise);
            if (pw > best_pw) {
                best_pw = pw;
            }
            if (pw >= 50U) {
                break;
            }
        }
    }
    g_last_rise_us = first_rise;
    g_last_edges   = edges;
    return best_pw;
}

static void init_gpio(void) {
    /* P1_0(LED1), P1_1(LED2), P1_2(TRIG) 输出；P1_3(ECHO) 高阻输入（对齐网蜂常规例程，无内部下拉） */
    P1SEL &= ~0x0FU;   /* P1_0..P1_3 均作为普通 GPIO */
    P1DIR |=  0x07U;   /* P1_0, P1_1, P1_2 输出 */
    P1DIR &= ~0x08U;   /* P1_3 输入 */
    P1INP |=  0x08U;   /* P1_3 三态高阻输入 */
    PIN_TRIG = 0;
    PIN_LED1 = 1;      /* 默认熄灭 */
    PIN_LED2 = 1;
}

static uint16_t measure_filtered_echo_us(uint8_t *out_valid_cnt) {
    uint16_t vals[US_BURST_SAMPLES];
    uint8_t  n = 0U;
    uint8_t  i, j;

    for (i = 0U; i < US_BURST_SAMPLES; i++) {
        uint16_t pw = measure_echo_us();
        if (pw >= US_MIN_VALID_US && pw <= US_MAX_VALID_US) {
            vals[n++] = pw;
        }
        if (i + 1U < US_BURST_SAMPLES) {
            delay_ms(US_INTER_PING_MS);
        }
    }

    *out_valid_cnt = n;
    if (n < US_MIN_ACCEPT_CNT) {
        return 0U;
    }

    /* 简单插入排序取中值（抗偶发远壁跳变和近距毛刺） */
    for (i = 1U; i < n; i++) {
        uint16_t key = vals[i];
        j = i;
        while (j > 0U && vals[j - 1U] > key) {
            vals[j] = vals[j - 1U];
            j--;
        }
        vals[j] = key;
    }
    return vals[n / 2U];
}

void main(void) {
    uint16_t last_good_pw = 0U;
    uint8_t  miss_cnt = 0U;

    init_clock_32m();
    init_timer1_1us();
    init_gpio();
    init_uart0_115200();

    uart0_puts("\r\n[CC2530] DeskGuard CS01 Ultrasonic Node Ready (P1_2=TRIG, P1_3=ECHO, 5-ping median)\r\n");

    /* 上电闪两次 LED1 指示启动成功 */
    for (uint8_t k = 0; k < 2; k++) {
        PIN_LED1 = 1;
        delay_ms(80U);
        PIN_LED1 = 0;
        delay_ms(80U);
    }

    while (1) {
        uint8_t  valid_cnt = 0U;
        uint16_t pw = measure_filtered_echo_us(&valid_cnt);

        if (pw == 0U) {
            if (last_good_pw > 0U && miss_cnt < US_HOLD_MISSES) {
                miss_cnt++;
                pw = last_good_pw;
            } else {
                last_good_pw = 0U;
                uart0_puts("US:-1.0cm(0us) n=0 i=");
                uart0_put_u32(g_last_idle_echo);
                uart0_puts("\r\n");
                PIN_LED1 = 0;  /* WeBee 核心板 LED1 高电平点亮：超时灭 */
                PIN_LED2 = !PIN_LED2;
                delay_ms(US_INTER_PING_MS);
                continue;
            }
        } else {
            last_good_pw = pw;
            miss_cnt = 0U;
        }

        /* 输出本轮 5 次采样中值滤波结果（pw*10/58，纯整数运算） */
        {
            uint32_t d10 = ((uint32_t)pw * 10U) / 58U;
            uint32_t whole = d10 / 10U;
            uint32_t frac  = d10 % 10U;
            uart0_puts("US:");
            uart0_put_u32(whole);
            uart0_putc('.');
            uart0_put_u32(frac);
            uart0_puts("cm(");
            uart0_put_u32(pw);
            uart0_puts("us) n=");
            uart0_put_u32(valid_cnt);
            uart0_puts(" r=");
            uart0_put_u32(g_last_rise_us);
            uart0_puts("\r\n");
            /* 有效距离(>2cm)点亮 LED1 */
            PIN_LED1 = 1;
        }
        PIN_LED2 = !PIN_LED2;  /* 心跳翻转：证明主循环与串口持续运行 */
        delay_ms(US_INTER_PING_MS);
    }
}
