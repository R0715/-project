#include "debug_uart.h"
#include "line_follow.h"
#include "motor_stm32.h"
#include "pa6_sonar.h"
#include "stm32f1xx.h"
#include "sys_tick.h"

#if MOTOR_PINOUT != MOTOR_PINOUT_R08_FT
#error "pin_check.c requires MOTOR_PINOUT_R08_FT (MOTOR_PINOUT=3)"
#endif
#if !defined(PA6_AVOIDANCE) || !PA6_AVOIDANCE
#error "pin_check.c requires PA6_AVOIDANCE=1"
#endif

enum {
    UART_BAUD = 115200u,
    JOG_PWM = 250,
    JOG_DURATION_MS = 800u,
    TELEMETRY_MS = 500u,
    J8_LOOPBACK_TIMEOUT_MS = 50u
};

static const char *const gray_pin_names[8] = {
    "CH1(PB10)", "CH2(PB11)", "CH3(PB8)", "CH4(PB1)",
    "CH5(PA4)",  "CH6(PA5)",  "CH7(PA12)", "CH8(PA15)"
};
static const char j8_probe_payload[] = "R08-FT-J8-OK\r\n";

/* Keep all mutable globals zero-initialized (.bss) so Mac clang+macho_to_hex stays data-free. */
static volatile bool jog_active;
static volatile bool jog_done_pending;
static volatile uint8_t jog_cmd;
static volatile uint32_t jog_start_ms;
static int32_t jog_start_e1, jog_start_e2;

static uint8_t gray_last_black;
static uint8_t gray_seen_black;
static uint8_t gray_seen_white;

static Pa6SonarReading sonar_last[3];
static uint8_t sonar_seen_any;
static uint8_t sonar_seen_echo;
static uint8_t sonar_seen_clear;
static uint8_t sonar_seen_fault;

static int32_t enc_zero_l, enc_zero_r;
static uint8_t enc_seen_states[2];
static uint8_t pa6_prev, pa7_prev;
static uint32_t pa6_edges, pa7_edges;
static bool pa67_prev_init;
static uint8_t motor_tested_mask;

static uint32_t j8_rx_count;
static uint8_t j8_last_rx;
static bool j8_loopback_tested;
static bool j8_loopback_ok;
static bool telemetry_paused;

static uint8_t popcount4(uint8_t mask)
{
    uint8_t count = 0u;
    for (unsigned i = 0u; i < 4u; ++i) {
        if ((mask & (1u << i)) != 0u) {
            ++count;
        }
    }
    return count;
}

static uint8_t popcount8(uint8_t mask)
{
    uint8_t count = 0u;
    for (unsigned i = 0u; i < 8u; ++i) {
        if ((mask & (1u << i)) != 0u) {
            ++count;
        }
    }
    return count;
}

static void gray_inputs_init(void)
{
    /* Motor_Init already enabled IOPA/IOPB/AFIO and freed PA15/PB3/PB4 from JTAG. */
    volatile uint32_t *const registers[] = {
        &GPIOB->CRH, &GPIOB->CRH, &GPIOB->CRH, &GPIOB->CRL,
        &GPIOA->CRL, &GPIOA->CRL, &GPIOA->CRH, &GPIOA->CRH
    };
    const unsigned pins[] = {10, 11, 8, 1, 4, 5, 12, 15};
    for (unsigned i = 0u; i < sizeof pins / sizeof pins[0]; ++i) {
        const unsigned shift = 4u * (pins[i] % 8u);
        *registers[i] = (*registers[i] & ~(0xFu << shift)) | (0x4u << shift);
    }
}

static void j8_uart2_init(uint32_t baud_rate)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;
    /* PA2: AF push-pull TX (0xA); PA3: floating input RX (0x4). */
    GPIOA->CRL = (GPIOA->CRL & ~(0xFFu << 8)) | (0x4Au << 8);
    const unsigned ppre1 = (RCC->CFGR >> 8) & 7u;
    const uint32_t pclk1 = ppre1 < 4u ? SystemCoreClock : SystemCoreClock >> (ppre1 - 3u);
    USART2->BRR = (pclk1 + baud_rate / 2u) / baud_rate;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

static bool j8_uart2_read_byte(uint8_t *out_byte)
{
    const uint32_t status = USART2->SR;
    const uint32_t errors = USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE;
    if ((status & (USART_SR_RXNE | errors)) == 0u) {
        return false;
    }
    const uint8_t byte = (uint8_t)USART2->DR;
    if ((status & errors) != 0u) {
        return false;
    }
    *out_byte = byte;
    return true;
}

static void j8_poll_rx(void)
{
    uint8_t byte = 0u;
    while (j8_uart2_read_byte(&byte)) {
        ++j8_rx_count;
        j8_last_rx = byte;
    }
}

static void emergency_stop(void)
{
    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    Motor_SetPWM(0, 0);
    Motor_Disarm();
    jog_active = false;
    jog_done_pending = false;
    __set_PRIMASK(irq_mask);
}

void SysTick_Handler(void)
{
    SysTick_Increment();
    if (jog_active && SysTick_Millis() - jog_start_ms >= JOG_DURATION_MS) {
        Motor_SetPWM(0, 0);
        Motor_Disarm();
        jog_active = false;
        jog_done_pending = true;
    }
}

static void print_menu(void)
{
    DebugUart_Write("\r\n=== R08-FT FULL PIN CHECK ===\r\n");
    DebugUart_Write("SONAR(5V FT): L=PB12/PB9(H6-17) F=PB14/PB15(H6-4) R=PB0/PB13(H6-2)\r\n");
    DebugUart_Write("ENC  (3.3V) : E1=PA6/PA7(H7-10/9) E2=PB6/PB7(H6-14/15)\r\n");
    DebugUart_Write("MOTOR(J5-B) : J5-1=PA8(BIN2) J5-2=PA0(BIN1) J5-3=PA1(AIN2) J5-4=PA11(AIN1)\r\n");
    DebugUart_Write("GRAY (3.3V) : PB10 PB11 PB8 PB1(H7-7) PA4(H7-12) PA5 PA12 PA15\r\n");
    DebugUart_Write("RDK  (J8)   : PA2(TX) PA3(RX) 115200\r\n");
    DebugUart_Write("CMD: 1=L_FWD 2=L_REV 3=R_FWD 4=R_REV 5=BOTH_FWD (800ms 25%)\r\n");
    DebugUart_Write("     0/SPACE=STOP  g=GRAY  e=ENC_DIAG  z=ZERO_ENC  u=J8_UART2  c=CHECKLIST  p=PAUSE  ?=HELP\r\n");
    DebugUart_Flush();
}

static void print_gray_detail(void)
{
    DebugUart_Write("GRAY DETAIL: ");
    for (unsigned ch = 0u; ch < 8u; ++ch) {
        const uint8_t bit = (uint8_t)(1u << ch);
        const bool is_black = (gray_last_black & bit) != 0u;
        const bool ok = (gray_seen_black & gray_seen_white & bit) != 0u;
        DebugUart_Write(gray_pin_names[ch]);
        DebugUart_PutChar('=');
        DebugUart_PutChar(is_black ? 'B' : 'W');
        DebugUart_Write(ok ? "[OK] " : "[..] ");
        DebugUart_Flush();
    }
    DebugUart_Write("\r\n");
    DebugUart_Flush();
}

static void print_sonar_value(Pa6SonarSensor sensor)
{
    if ((sonar_seen_any & (1u << sensor)) == 0u) {
        DebugUart_Write("---");
        return;
    }
    const Pa6SonarReading *const r = &sonar_last[sensor];
    if (r->status == PA6_SONAR_ECHO) {
        DebugUart_Number((int32_t)r->mm);
    } else if (r->status == PA6_SONAR_CLEAR) {
        DebugUart_Write("CLR");
    } else {
        DebugUart_Write("NO");
    }
}

static void print_checklist(void)
{
    const uint8_t gray_ok = (uint8_t)(gray_seen_black & gray_seen_white);
    const uint8_t sonar_ok = (uint8_t)(sonar_seen_echo | sonar_seen_clear);
    const uint8_t e1_states = popcount4(enc_seen_states[0]);
    const uint8_t e2_states = popcount4(enc_seen_states[1]);
    int32_t e1 = 0, e2 = 0;
    Encoder_GetCounts(&e1, &e2);

    DebugUart_Write("\r\n--- R08-FT PIN CHECKLIST ---\r\n");
    DebugUart_Write("[GRAY 8CH ] ");
    DebugUart_Number((int32_t)popcount8(gray_ok));
    DebugUart_Write("/8 toggled (mask=0x");
    {
        const char hex[] = "0123456789ABCDEF";
        DebugUart_PutChar(hex[(gray_ok >> 4) & 0xFu]);
        DebugUart_PutChar(hex[gray_ok & 0xFu]);
    }
    DebugUart_Write(")\r\n");
    DebugUart_Flush();

    DebugUart_Write("[SONAR LFR] L=");
    DebugUart_Write((sonar_ok & (1u << PA6_SONAR_LEFT)) != 0u ? "OK" : "WAIT");
    DebugUart_Write(" F=");
    DebugUart_Write((sonar_ok & (1u << PA6_SONAR_FRONT)) != 0u ? "OK" : "WAIT");
    DebugUart_Write(" R=");
    DebugUart_Write((sonar_ok & (1u << PA6_SONAR_RIGHT)) != 0u ? "OK" : "WAIT");
    DebugUart_Write(" (last=");
    print_sonar_value(PA6_SONAR_LEFT);
    DebugUart_PutChar('/');
    print_sonar_value(PA6_SONAR_FRONT);
    DebugUart_PutChar('/');
    print_sonar_value(PA6_SONAR_RIGHT);
    DebugUart_Write(")\r\n");
    DebugUart_Flush();

    DebugUart_Write("[ENC E1/E2] E1=");
    DebugUart_Number(e1 - enc_zero_l);
    DebugUart_PutChar('(');
    DebugUart_Number((int32_t)e1_states);
    DebugUart_Write("/4) E2=");
    DebugUart_Number(e2 - enc_zero_r);
    DebugUart_PutChar('(');
    DebugUart_Number((int32_t)e2_states);
    DebugUart_Write("/4)\r\n");
    DebugUart_Flush();

    DebugUart_Write("[MOTOR J5 ] tested=0b");
    for (int bit = 4; bit >= 0; --bit) {
        DebugUart_PutChar((motor_tested_mask & (1u << bit)) != 0u ? '1' : '0');
    }
    DebugUart_Write(" (bits 4..0 = BOTH,R_REV,R_FWD,L_REV,L_FWD)\r\n");
    DebugUart_Flush();

    DebugUart_Write("[J8 UART2 ] ");
    if (!j8_loopback_tested) {
        DebugUart_Write("NOT_RUN (press 'u' with J8-2/3 shorted to test)\r\n");
    } else if (j8_loopback_ok) {
        DebugUart_Write("PASS\r\n");
    } else {
        DebugUart_Write("TX_SENT rx=");
        DebugUart_Number((int32_t)j8_rx_count);
        DebugUart_Write("\r\n");
    }
    DebugUart_Flush();
}

static void run_j8_uart2_test(void)
{
    char rx_buf[32];
    unsigned rx_len = 0u;
    j8_poll_rx(); /* Flush stale bytes before loopback probe. */

    const unsigned tx_len = (unsigned)(sizeof j8_probe_payload - 1u);
    for (unsigned i = 0u; i < tx_len; ++i) {
        for (uint32_t wait = 0u; wait < 200000u && (USART2->SR & USART_SR_TXE) == 0u; ++wait) {
        }
        USART2->DR = (uint8_t)j8_probe_payload[i];
        uint8_t byte = 0u;
        while (j8_uart2_read_byte(&byte)) {
            ++j8_rx_count;
            j8_last_rx = byte;
            if (rx_len + 1u < sizeof rx_buf) {
                rx_buf[rx_len++] = (char)byte;
            }
        }
    }

    const uint32_t start_ms = SysTick_Millis();
    while (SysTick_Millis() - start_ms < J8_LOOPBACK_TIMEOUT_MS) {
        uint8_t byte = 0u;
        if (j8_uart2_read_byte(&byte)) {
            ++j8_rx_count;
            j8_last_rx = byte;
            if (rx_len + 1u < sizeof rx_buf) {
                rx_buf[rx_len++] = (char)byte;
            }
            if (rx_len >= tx_len) {
                break;
            }
        }
    }
    rx_buf[rx_len] = '\0';

    bool matched = rx_len >= 12u;
    if (matched) {
        matched = false;
        for (unsigned start = 0u; start + 12u <= rx_len; ++start) {
            bool eq = true;
            for (unsigned k = 0u; k < 12u; ++k) {
                if (rx_buf[start + k] != j8_probe_payload[k]) {
                    eq = false;
                    break;
                }
            }
            if (eq) {
                matched = true;
                break;
            }
        }
    }

    j8_loopback_tested = true;
    j8_loopback_ok = matched;
    DebugUart_Write("J8 UART2 (PA2/PA3): ");
    if (matched) {
        DebugUart_Write("PASS loopback matched\r\n");
    } else {
        DebugUart_Write("TX_SENT (no loopback match, rx_bytes=");
        DebugUart_Number((int32_t)rx_len);
        DebugUart_Write(")\r\n");
    }
    DebugUart_Flush();
}

static void start_motor_jog(uint8_t cmd)
{
    int16_t left = 0, right = 0;
    const char *label = "";
    switch (cmd) {
    case '1': left = JOG_PWM;  right = 0;        label = "L_FWD"; break;
    case '2': left = -JOG_PWM; right = 0;        label = "L_REV"; break;
    case '3': left = 0;        right = JOG_PWM;  label = "R_FWD"; break;
    case '4': left = 0;        right = -JOG_PWM; label = "R_REV"; break;
    case '5': left = JOG_PWM;  right = JOG_PWM;  label = "BOTH_FWD"; break;
    default: return;
    }

    emergency_stop();
    Encoder_GetCounts(&jog_start_e1, &jog_start_e2);

    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    jog_cmd = cmd;
    jog_start_ms = SysTick_Millis();
    jog_done_pending = false;
    jog_active = true;
    if (Motor_Arm()) {
        Motor_SetPWM(left, right);
    } else {
        jog_active = false;
    }
    __set_PRIMASK(irq_mask);

    DebugUart_Write("JOG START ");
    DebugUart_Write(label);
    DebugUart_Write(" (800ms @ 25%, press 0/SPACE to stop)\r\n");
}

static void report_jog_done(void)
{
    int32_t e1 = 0, e2 = 0;
    Encoder_GetCounts(&e1, &e2);
    const uint8_t cmd = jog_cmd;
    if (cmd >= '1' && cmd <= '5') {
        motor_tested_mask |= (uint8_t)(1u << (cmd - '1'));
    }
    DebugUart_Write("JOG DONE cmd=");
    DebugUart_PutChar((char)cmd);
    DebugUart_Write(" dE1=");
    DebugUart_Number(e1 - jog_start_e1);
    DebugUart_Write(" dE2=");
    DebugUart_Number(e2 - jog_start_e2);
    DebugUart_Write("\r\n");
}

static void print_enc_diag(void)
{
    const uint32_t idr_a = GPIOA->IDR;
    const uint32_t idr_b = GPIOB->IDR;
    const uint32_t crl_a67 = (GPIOA->CRL >> 24) & 0xFFu;
    const uint32_t t3_remap = (AFIO->MAPR >> 10) & 3u;
    DebugUart_Write("ENC_DIAG PA6=");
    DebugUart_Number((int32_t)((idr_a >> 6) & 1u));
    DebugUart_Write("(edg=");
    DebugUart_Number((int32_t)pa6_edges);
    DebugUart_Write(") PA7=");
    DebugUart_Number((int32_t)((idr_a >> 7) & 1u));
    DebugUart_Write("(edg=");
    DebugUart_Number((int32_t)pa7_edges);
    DebugUart_Write(") TIM3=");
    DebugUart_Number((int32_t)(uint16_t)TIM3->CNT);
    DebugUart_Write(" PB6=");
    DebugUart_Number((int32_t)((idr_b >> 6) & 1u));
    DebugUart_Write(" PB7=");
    DebugUart_Number((int32_t)((idr_b >> 7) & 1u));
    DebugUart_Write(" TIM4=");
    DebugUart_Number((int32_t)(uint16_t)TIM4->CNT);
    DebugUart_Write(" CRL67=");
    DebugUart_Number((int32_t)crl_a67);
    DebugUart_Write(" REMAP=");
    DebugUart_Number((int32_t)t3_remap);
    DebugUart_Write("\r\n");
    DebugUart_Flush();
}

static void handle_command(uint8_t cmd)
{
    if (cmd == '0' || cmd == ' ') {
        emergency_stop();
        DebugUart_Write("STOP DISARMED\r\n");
        return;
    }
    if (cmd >= '1' && cmd <= '5') {
        start_motor_jog(cmd);
        return;
    }
    switch (cmd) {
    case 'g':
    case 'G':
        print_gray_detail();
        break;
    case 'e':
    case 'E':
        print_enc_diag();
        break;
    case 'z':
    case 'Z': {
        int32_t e1 = 0, e2 = 0;
        Encoder_GetCounts(&e1, &e2);
        enc_zero_l = e1;
        enc_zero_r = e2;
        pa6_edges = 0u;
        pa7_edges = 0u;
        DebugUart_Write("ENC ZEROED\r\n");
        break;
    }
    case 'u':
    case 'U':
        run_j8_uart2_test();
        break;
    case 'c':
    case 'C':
        print_checklist();
        break;
    case 'p':
    case 'P':
        telemetry_paused = !telemetry_paused;
        DebugUart_Write(telemetry_paused ? "TELEMETRY PAUSED\r\n" : "TELEMETRY RESUMED\r\n");
        break;
    case '?':
    case 'h':
    case 'H':
        print_menu();
        break;
    default:
        break;
    }
}

static void sample_sensors(uint32_t now)
{
    const uint8_t raw = line_follow_pack_r08_ft((uint16_t)GPIOA->IDR, (uint16_t)GPIOB->IDR);
    const uint8_t black = (uint8_t)~raw;
    gray_last_black = black;
    gray_seen_black |= black;
    gray_seen_white |= (uint8_t)~black;

    Pa6SonarReading reading;
    if (pa6_sonar_poll(now, &reading)) {
        sonar_last[reading.sensor] = reading;
        sonar_seen_any |= (uint8_t)(1u << reading.sensor);
        if (reading.status == PA6_SONAR_ECHO) {
            sonar_seen_echo |= (uint8_t)(1u << reading.sensor);
        } else if (reading.status == PA6_SONAR_CLEAR) {
            sonar_seen_clear |= (uint8_t)(1u << reading.sensor);
        } else {
            sonar_seen_fault |= (uint8_t)(1u << reading.sensor);
        }
    }

    const MotorFeedback fb = Motor_ReadFeedback();
    enc_seen_states[0] |= (uint8_t)(1u << (fb.level_a & 3u));
    enc_seen_states[1] |= (uint8_t)(1u << (fb.level_b & 3u));
    {
        const uint32_t idr_a = GPIOA->IDR;
        const uint8_t a6 = (uint8_t)((idr_a >> 6) & 1u);
        const uint8_t a7 = (uint8_t)((idr_a >> 7) & 1u);
        if (!pa67_prev_init) {
            pa6_prev = a6;
            pa7_prev = a7;
            pa67_prev_init = true;
        } else {
            if (a6 != pa6_prev) {
                ++pa6_edges;
                pa6_prev = a6;
            }
            if (a7 != pa7_prev) {
                ++pa7_edges;
                pa7_prev = a7;
            }
        }
    }
    j8_poll_rx();
}

static void print_telemetry(void)
{
    int32_t e1 = 0, e2 = 0;
    Encoder_GetCounts(&e1, &e2);
    DebugUart_Write("PIN G=");
    for (unsigned ch = 0u; ch < 8u; ++ch) {
        DebugUart_PutChar((gray_last_black & (1u << ch)) != 0u ? '1' : '0');
    }
    DebugUart_Write(" S=");
    print_sonar_value(PA6_SONAR_LEFT);
    DebugUart_PutChar('/');
    print_sonar_value(PA6_SONAR_FRONT);
    DebugUart_PutChar('/');
    print_sonar_value(PA6_SONAR_RIGHT);
    DebugUart_Write(" E1=");
    DebugUart_Number(e1 - enc_zero_l);
    DebugUart_PutChar('(');
    DebugUart_Number((int32_t)popcount4(enc_seen_states[0]));
    DebugUart_Write("/4) E2=");
    DebugUart_Number(e2 - enc_zero_r);
    DebugUart_PutChar('(');
    DebugUart_Number((int32_t)popcount4(enc_seen_states[1]));
    DebugUart_Write("/4) J8rx=");
    DebugUart_Number((int32_t)j8_rx_count);
    DebugUart_Write(jog_active ? " [JOG]\r\n" : " [SAFE]\r\n");
}

static void pin_check_step(uint32_t now)
{
    if (jog_active && now - jog_start_ms >= JOG_DURATION_MS) {
        emergency_stop();
        jog_done_pending = true;
    }
    if (jog_done_pending) {
        jog_done_pending = false;
        report_jog_done();
    }
    sample_sensors(now);

    uint8_t cmd = 0u;
    if (DebugUart_ReadByte(&cmd)) {
        handle_command(cmd);
    }
}

int main(void)
{
    const MotorWiring wiring = {
        .swap_ab = false,
        .swap_encoder_ab = true,
        .left_drive_sign = -1,
        .right_drive_sign = 1,
        .left_encoder_sign = 1,
        .right_encoder_sign = 1,
    };
    DebugUart_Init(UART_BAUD);
    if (!Motor_Configure(&wiring)) {
        DebugUart_Write("STOP MOTOR_CONFIG\r\n");
        for (;;) {
            DebugUart_Poll();
        }
    }
    Motor_Init();
    Motor_Disarm();
    gray_inputs_init();
    j8_uart2_init(UART_BAUD);
    if (!SysTick_Init()) {
        DebugUart_Write("STOP SYSTICK\r\n");
        for (;;) {
            DebugUart_Poll();
        }
    }
    if (!pa6_sonar_init()) {
        DebugUart_Write("STOP SONAR_INIT\r\n");
        for (;;) {
            DebugUart_Poll();
        }
    }

    print_menu();
    uint32_t last_report_ms = 0u;
    for (;;) {
        const uint32_t now = SysTick_Millis();
        pin_check_step(now);
        if (!telemetry_paused && now - last_report_ms >= TELEMETRY_MS) {
            last_report_ms = now;
            print_telemetry();
        }
        DebugUart_Poll();
    }
}
