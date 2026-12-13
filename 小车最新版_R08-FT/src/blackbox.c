#include "blackbox.h"
#include "motor_stm32.h"
#include "debug_uart.h"

#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE && defined(FLASH)
enum {
    BLACKBOX_FLASH_ADDR = 0x0800FC00u,
    BLACKBOX_LEGACY_MAGIC = 0xA5u,
    BLACKBOX_MAGIC = 0xA6u,
    BLACKBOX_CAPACITY = 42u
};

typedef struct {
    uint8_t magic;
    uint8_t run_state;
    uint8_t avoid_phase;
    uint8_t avoid_fault;
    int8_t side;
    uint8_t black_mask;
    uint16_t t_10ms;
    uint16_t left_mm;
    uint16_t front_mm;
    uint16_t right_mm;
    uint16_t obstacle_count;
    int32_t enc_left;
    int32_t enc_right;
} BlackboxRecord;

_Static_assert(sizeof(BlackboxRecord) == 24u, "BlackboxRecord must be 24 bytes");

static unsigned blackbox_count;
static bool blackbox_ready;

static void flash_unlock(void)
{
    if ((FLASH->CR & FLASH_CR_LOCK) != 0u) {
        FLASH->KEYR = FLASH_KEY1;
        FLASH->KEYR = FLASH_KEY2;
    }
    while ((FLASH->SR & FLASH_SR_BSY) != 0u) {
    }
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;
}

void Blackbox_Reset(void)
{
    flash_unlock();
    FLASH->CR |= FLASH_CR_PER;
    FLASH->AR = BLACKBOX_FLASH_ADDR;
    FLASH->CR |= FLASH_CR_STRT;
    while ((FLASH->SR & FLASH_SR_BSY) != 0u) {
    }
    FLASH->CR &= ~FLASH_CR_PER;
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;
    FLASH->CR |= FLASH_CR_LOCK;
    blackbox_count = 0u;
    blackbox_ready = true;
}

static uint16_t blackbox_range_mm(const AvoidanceRange *range, uint32_t now)
{
    if (!range->seen || !range->valid || now - range->sample_ms > AVOIDANCE_RANGE_MAX_AGE_MS) {
        return 0u;
    }
    return range->raw_mm < range->mm ? range->raw_mm : range->mm;
}

static void blackbox_log(uint32_t now, RunState state, const ObstacleAvoidance *avoid, uint8_t last_black_mask)
{
    if (!blackbox_ready || blackbox_count >= BLACKBOX_CAPACITY ||
        (blackbox_count == BLACKBOX_CAPACITY - 1u && state == DRIVING)) {
        return;
    }
    int32_t left = 0, right = 0;
    Encoder_GetCounts(&left, &right);
    const uint32_t t10 = now / 10u;
    union {
        BlackboxRecord rec;
        uint16_t words[sizeof(BlackboxRecord) / 2u];
    } payload;
    payload.rec = (BlackboxRecord){
        .magic = BLACKBOX_MAGIC,
        .run_state = (uint8_t)state,
        .avoid_phase = (uint8_t)avoid->phase,
        .avoid_fault = (uint8_t)avoid->fault,
        .side = avoid->side,
        .black_mask = last_black_mask,
        .t_10ms = t10 > UINT16_MAX ? UINT16_MAX : (uint16_t)t10,
        .left_mm = blackbox_range_mm(&avoid->ranges[PA6_SONAR_LEFT], now),
        .front_mm = blackbox_range_mm(&avoid->ranges[PA6_SONAR_FRONT], now),
        .right_mm = blackbox_range_mm(&avoid->ranges[PA6_SONAR_RIGHT], now),
        .obstacle_count = avoid->obstacle_count,
        .enc_left = left,
        .enc_right = right,
    };
    const uintptr_t addr = BLACKBOX_FLASH_ADDR + blackbox_count * sizeof(BlackboxRecord);
    flash_unlock();
    FLASH->CR |= FLASH_CR_PG;
    for (unsigned i = 0u; i < sizeof(BlackboxRecord) / 2u; ++i) {
        *(volatile uint16_t *)(addr + i * 2u) = payload.words[i];
        while ((FLASH->SR & FLASH_SR_BSY) != 0u) {
        }
    }
    FLASH->CR &= ~FLASH_CR_PG;
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;
    FLASH->CR |= FLASH_CR_LOCK;
    ++blackbox_count;
}

static void blackbox_print_range(uint16_t mm)
{
    if (mm == 0u) {
        DebugUart_Write("NO");
    } else if (mm == UINT16_MAX) {
        DebugUart_Write("CLR");
    } else {
        DebugUart_Number((int32_t)mm);
    }
}

void Blackbox_Dump(void)
{
    static const char *const state_names[] = {
        "WAIT", "DRV", "FIN", "LOST", "AMBIG", "MOT", "ERATE", "CTRL_TO", "CRN_TO", "AV_ERR", "AV_STL"
    };
    _Static_assert(sizeof state_names / sizeof state_names[0] == AVOIDANCE_STALL + 1, "bb state_names mismatch");
    static const char *const phase_names[] = {
        "FLW", "CHK", "SCN", "T_OUT", "SHFT", "ALGN", "PASS", "T_IN", "REJN", "STOP", "VRFY", "PERP", "CRP", "BEND"
    };
    _Static_assert(sizeof phase_names / sizeof phase_names[0] == AVOID_BEND + 1, "bb phase_names mismatch");
    static const char *const fault_names[] = { "-", "SONAR", "NOSP", "TO", "LINETO" };

    const BlackboxRecord *recs = (const BlackboxRecord *)BLACKBOX_FLASH_ADDR;
    if (recs[0].magic != BLACKBOX_MAGIC && recs[0].magic != BLACKBOX_LEGACY_MAGIC) {
        DebugUart_Write("BB: EMPTY\r\n");
        DebugUart_Flush();
        return;
    }
    DebugUart_Write("=== LAST RUN BLACKBOX ===\r\n");
    DebugUart_Flush();
    for (unsigned i = 0u; i < BLACKBOX_CAPACITY; ++i) {
        const BlackboxRecord r = recs[i];
        if (r.magic != recs[0].magic) {
            break;
        }
        DebugUart_Write("BB t=");
        DebugUart_Number((int32_t)r.t_10ms * 10);
        DebugUart_Write(" S=");
        DebugUart_Write(r.run_state < sizeof state_names / sizeof state_names[0]
                        ? state_names[r.run_state] : "?");
        DebugUart_Write(" P=");
        DebugUart_Write(r.avoid_phase < sizeof phase_names / sizeof phase_names[0]
                        ? phase_names[r.avoid_phase] : "?");
        DebugUart_Write(" F=");
        DebugUart_Write(r.avoid_fault < sizeof fault_names / sizeof fault_names[0]
                        ? fault_names[r.avoid_fault] : "?");
        DebugUart_Write(" SD=");
        DebugUart_Number((int32_t)r.side);
        DebugUart_Write(r.magic == BLACKBOX_MAGIC ? " OBS=" : " R=");
        DebugUart_Number((int32_t)r.obstacle_count);
        DebugUart_Write(" L/F/R=");
        blackbox_print_range(r.left_mm);
        DebugUart_PutChar('/');
        blackbox_print_range(r.front_mm);
        DebugUart_PutChar('/');
        blackbox_print_range(r.right_mm);
        DebugUart_Write(" E=");
        DebugUart_Number(r.enc_left);
        DebugUart_PutChar(',');
        DebugUart_Number(r.enc_right);
        DebugUart_Write(" G=");
        for (unsigned ch = 0u; ch < 8u; ++ch) {
            DebugUart_PutChar((r.black_mask & (1u << ch)) != 0u ? '1' : '0');
        }
        DebugUart_Write("\r\n");
        DebugUart_Flush();
    }
    DebugUart_Write("=== END BLACKBOX ===\r\n");
    DebugUart_Flush();
}

void Blackbox_PollCommand(RunState state)
{
    uint8_t cmd;
    if (state == WAITING && DebugUart_ReadByte(&cmd) && (cmd == 'd' || cmd == 'D')) {
        Blackbox_Dump();
    }
}

void Blackbox_Update(uint32_t now, const ControlStatus *status)
{
    static RunState previous = WAITING;
    static AvoidancePhase phase = AVOID_FOLLOW;
    static AvoidanceFault fault = AVOID_NO_FAULT;
    const ObstacleAvoidance *avoid = status->avoid;
    if (status->state != previous || avoid->phase != phase || avoid->fault != fault) {
        previous = status->state;
        phase = avoid->phase;
        fault = avoid->fault;
        if (previous != WAITING) {
            blackbox_log(now, previous, avoid, status->black_mask);
        }
    }
}
#endif
