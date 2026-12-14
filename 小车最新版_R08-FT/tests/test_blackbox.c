#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define PA6_AVOIDANCE 1
#define CAR_STM32F1XX_H
/* Back both the registers and the final flash page with host RAM. */
static struct { uintptr_t CR, SR, AR, KEYR; } fake_flash;
static _Alignas(4) uint16_t page[512];
#define FLASH (&fake_flash)
#define BLACKBOX_FLASH_ADDR ((uintptr_t)page)
enum {
    FLASH_CR_LOCK = 128, FLASH_CR_STRT = 64, FLASH_CR_PER = 2, FLASH_CR_PG = 1,
    FLASH_SR_EOP = 32, FLASH_SR_PGERR = 4, FLASH_SR_WRPRTERR = 16, FLASH_SR_BSY = 1,
    FLASH_KEY1 = 1, FLASH_KEY2 = 2
};
#include "../src/blackbox.c"

static char log_text[10240];
void DebugUart_Write(const char *s)
{
    assert(strlen(log_text) + strlen(s) < sizeof log_text);
    strcat(log_text, s);
}
void DebugUart_Number(int32_t n)
{
    char digits[16];
    snprintf(digits, sizeof digits, "%ld", (long)n);
    DebugUart_Write(digits);
}
void DebugUart_PutChar(char c) { DebugUart_Write((char[]){c, 0}); }
void DebugUart_Flush(void) {}
bool DebugUart_ReadByte(uint8_t *b) { (void)b; return false; }
void Encoder_GetCounts(int32_t *l, int32_t *r) { *l = -15; *r = 19; }

int main(void)
{
    const BlackboxRecord old = {
        .magic = 0xa5u, .detail = 205, .avoid_phase = AVOID_STOPPED,
        .avoid_fault = AVOID_LINE_TIMEOUT, .run_state = AVOIDANCE_ERROR
    };
    memset(page, 0xff, sizeof page);
    memcpy(page, &old, sizeof old);
    Blackbox_Dump();
    assert(strstr(log_text, "S=AV_ERR P=STOP F=LINETO SD=0 R=205 L/F/R="));
    assert(!strstr(log_text, "GUIDE_SRC="));

    for (unsigned i = 1; i < EXIT_COUNT; ++i) assert(exit_code(exit_names[i]) == i);
    assert(exit_code("LIMIT2") == EXIT_MASK);
    assert(exit_code(NULL) == exit_code("RESET"));
    log_text[0] = 0;
    memset(page, 0xff, sizeof page);
    Blackbox_Reset();
    ObstacleAvoidance a = { .phase = AVOID_VERIFY };
    ControlStatus s = { .state = DRIVING, .avoid = &a, .black_mask = 0x0c };
    Blackbox_Update(16630, &s);
    a.check.verify_exit = "LIMIT";
    a.check.correcting = true;
    a.phase = AVOID_REJOIN;
    s.black_mask = 0x60;
    Blackbox_Update(16920, &s);
    a.phase = AVOID_RESCUE;
    Blackbox_Update(17560, &s);
    s.guide_reason = GUIDE_DRIVING;
    s.guide_active = s.guide_sources = GUIDE_CAMERA;
    Blackbox_Update(17660, &s);
    assert(blackbox_count == 3); /* No additional flash write for a guide. */
    s.guide_reason = GUIDE_IDLE;
    s.guide_active = 0;
    a.phase = AVOID_VERIFY;
    Blackbox_Update(17730, &s);
    a.check.verify_exit = "OK";
    a.check.correcting = false;
    a.phase = AVOID_FOLLOW;
    s.guide_handoffs = 1;
    Blackbox_Update(17990, &s);
    Blackbox_Dump();
    assert(strstr(log_text, "G=00000110 GUIDE_SRC=0 HANDOFF=0 LAST_GUIDE=- VERIFY_EXIT=LIMIT EXT=1"));
    assert(strstr(log_text, "GUIDE_SRC=1 HANDOFF=0 LAST_GUIDE=DRIVING WINDOW_PWM=1\r\n"));
    assert(strstr(log_text, "GUIDE_SRC=1 HANDOFF=1 LAST_GUIDE=DRIVING WINDOW_PWM=1 VERIFY_EXIT=OK EXT=0"));

    /* Exhaust the driving slots. The last verification and the failure to
     * receive guidance on a subsequent rescue must survive in the stop slot. */
    for (unsigned i = 0; i < 36; ++i) {
        a.phase = i % 2 ? AVOID_VERIFY : AVOID_REJOIN;
        Blackbox_Update(18000 + 10 * i, &s);
    }
    assert(blackbox_count == 41);
    a.phase = AVOID_RESCUE;
    a.check.verify_exit = "EDGE";
    Blackbox_Update(19000, &s);
    s.guide_reason = GUIDE_STALE;
    Blackbox_Update(19050, &s);
    assert(blackbox_count == 41);
    s.guide_reason = GUIDE_IDLE;
    s.state = AVOIDANCE_ERROR;
    a.fault = AVOID_LINE_TIMEOUT;
    a.phase = AVOID_STOPPED;
    Blackbox_Update(21000, &s);
    assert(blackbox_count == 42);
    log_text[0] = 0;
    Blackbox_Dump();
    assert(strstr(log_text, "BB t=21000 S=AV_ERR P=STOP F=LINETO"));
    assert(strstr(log_text, "GUIDE_SRC=1 HANDOFF=1 LAST_GUIDE=STALE VERIFY_EXIT=EDGE EXT=0"));
    log_text[0] = 0;
    memset(page, 0xff, sizeof page);
    Blackbox_Reset();
    a = (ObstacleAvoidance){ .phase = AVOID_CHECK, .check_trigger = "APPROACH" };
    s = (ControlStatus){ .state = DRIVING, .avoid = &a };
    Blackbox_Update(13220, &s);
    a.phase = AVOID_RESCUE;
    Blackbox_Update(17560, &s);
    s.guide_reason = GUIDE_INVALID;
    Blackbox_Update(17820, &s);
    s.state = AVOIDANCE_ERROR;
    a.phase = AVOID_STOPPED;
    a.rescue_exit = "TIME";
    a.rescue_start = 17560;
    a.rescue_twice = 420;
    a.rescue_turn = 160;
    a.attempts = 3;
    a.retries = 2;
    a.fault = AVOID_LINE_TIMEOUT;
    Blackbox_Update(19560, &s);
    Blackbox_Dump();
    assert(strstr(log_text, " CHECK_WHY=APPROACH"));
    assert(strstr(log_text, " LAST_GUIDE=INVALID RESCUE_EXIT=TIME"));
    assert(strstr(log_text,"BB MAP_START=17560 MM=210 TURN_MM=160 ATTEMPTS=3 RETRIES=2 EXIT=TIME"));
    return 0;
}
