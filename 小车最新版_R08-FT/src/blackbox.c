#include "blackbox.h"
#include "motor_stm32.h"
#include "debug_uart.h"

#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE && defined(FLASH)
#ifndef BLACKBOX_FLASH_ADDR
#define BLACKBOX_FLASH_ADDR 0x0800FC00u
#endif

enum {
    BLACKBOX_LEGACY_MAGIC = 0xA5u,
    BLACKBOX_MAGIC = 0xA6u,
    BLACKBOX_CAPACITY = 42u,
    GUIDE_SHIFT = 4u, FAULT_MASK = 15u,
    SOURCE_SHIFT = 8u, SOURCE_MASK = 1u, WINDOW_USED = 0x200u,
    EXIT_SHIFT = 10u, EXIT_MASK = 31u, CORRECTING_BIT = 0x8000u
};

typedef struct {
    uint8_t magic;
    uint8_t run_state;
    uint8_t avoid_phase;
    uint8_t avoid_fault; /* V2: high nibble is last guide reason. */
    int8_t side;
    uint8_t black_mask;
    uint16_t t_10ms;
    uint16_t left_mm;
    uint16_t front_mm;
    uint16_t right_mm;
    uint16_t detail; /* V1: radius_mm. V2: correcting:1, exit:5, window:1, source:1, handoffs:8. */
    int32_t enc_left;
    int32_t enc_right;
} BlackboxRecord;

_Static_assert(sizeof(BlackboxRecord) == 24u, "BlackboxRecord must be 24 bytes");
_Static_assert(BLACKBOX_CAPACITY * sizeof(BlackboxRecord) + 16u == 1024u, "Blackbox page overflow");
_Static_assert((unsigned)AVOID_LINE_TIMEOUT <= FAULT_MASK && (unsigned)GUIDE_SETTLE <= FAULT_MASK,
               "Blackbox fault overflow");

static unsigned blackbox_count;
static bool blackbox_ready;
static uint16_t pending_exit;
static GuideReason last_guide;
static bool in_rescue, driven_this_window;

/* Flash codes 1–17: VERIFY, 18–27: CHECK, 28–30: rescue stop.
 * Keep codes stable for boot-time decoding. */
enum { FIRST_TRIGGER = 18u, FIRST_RESCUE_EXIT = 28u };
static const char *const exit_names[] = {
    "-", "OK", "STOP", "RANGE", "SPLIT", "STEP", "LOST", "GAP", "MASK",
    "JUMP", "EDGE", "OFFSET", "LIMIT", "COVER", "WHEEL", "INTERRUPT", "RESET", "TIMEOUT",
    [FIRST_TRIGGER] = "BLOCK_F", "BLOCK_L", "BLOCK_R", "NEAR_F", "NEAR_L", "NEAR_R", "APPROACH",
    "POST_F", "POST_NEW", "POST_OLD", [FIRST_RESCUE_EXIT] = "TIME", "DISTANCE", "CLEARANCE"
};
enum { EXIT_COUNT = sizeof exit_names / sizeof exit_names[0] };
_Static_assert((unsigned)EXIT_COUNT <= EXIT_MASK, "Reserve exit 31 for unknown reasons");

static unsigned exit_code(const char *reason)
{
    if (!reason) reason = "RESET";
    for (unsigned i = 1; i < EXIT_COUNT; ++i) {
        const char *a = reason;
        const char *b = exit_names[i];
        while (*a && *a == *b) {
            ++a;
            ++b;
        }
        if (*a == *b) return i;
    }
    return EXIT_MASK;
}

static unsigned summary_exit(const char *reason)
{
    if (!reason) return 0;
    const unsigned code = exit_code(reason);
    if (code != EXIT_MASK) return code;
    if (*reason == 'E') return 33; /* ENCODER */
    if (*reason == 'S') return 32; /* SCAN_LIMIT */
    if (*reason == 'V') return 34; /* VERIFY */
    return EXIT_MASK;
}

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
    pending_exit = 0u;
    last_guide = GUIDE_IDLE;
    in_rescue = driven_this_window = false;
    blackbox_ready = true;
}

static uint16_t blackbox_range_mm(const AvoidanceRange *range, uint32_t now)
{
    if (!range->seen || !range->valid || now - range->sample_ms > AVOIDANCE_RANGE_MAX_AGE_MS) {
        return 0u;
    }
    return range->raw_mm < range->mm ? range->raw_mm : range->mm;
}

static void blackbox_log(uint32_t now, const ControlStatus *status, bool leaving_verify)
{
    if (!blackbox_ready || blackbox_count >= BLACKBOX_CAPACITY) return;
    const ObstacleAvoidance *avoid = status->avoid;
    if (leaving_verify) {
        const RejoinCheck *check = &avoid->check;
        pending_exit = (uint16_t)((exit_code(check->verify_exit) << EXIT_SHIFT) |
                                  (check->correcting ? CORRECTING_BIT : 0u));
    }
    /* At capacity only the last exit and cumulative drive evidence survive,
     * in the reserved stop slot. Never write flash for a steering update. */
    if (blackbox_count == BLACKBOX_CAPACITY - 1u && status->state == DRIVING) return;
    if (avoid->phase == AVOID_STOPPED && avoid->rescue_exit && !pending_exit)
        pending_exit = (uint16_t)(exit_code(avoid->rescue_exit) << EXIT_SHIFT);
    if (avoid->phase == AVOID_CHECK && avoid->check_trigger && !pending_exit)
        pending_exit = (uint16_t)(exit_code(avoid->check_trigger) << EXIT_SHIFT);
    int32_t left = 0, right = 0;
    Encoder_GetCounts(&left, &right);
    const uint32_t t10 = now / 10u;
    union {
        BlackboxRecord rec;
        uint16_t words[sizeof(BlackboxRecord) / 2u];
    } payload;
    payload.rec = (BlackboxRecord){
        .magic = BLACKBOX_MAGIC,
        .run_state = (uint8_t)status->state,
        .avoid_phase = (uint8_t)avoid->phase,
        .avoid_fault = (uint8_t)(avoid->fault | ((unsigned)last_guide << GUIDE_SHIFT)),
        .side = avoid->side,
        .black_mask = status->black_mask,
        .t_10ms = t10 > UINT16_MAX ? UINT16_MAX : (uint16_t)t10,
        .left_mm = blackbox_range_mm(&avoid->ranges[PA6_SONAR_LEFT], now),
        .front_mm = blackbox_range_mm(&avoid->ranges[PA6_SONAR_FRONT], now),
        .right_mm = blackbox_range_mm(&avoid->ranges[PA6_SONAR_RIGHT], now),
        .detail = (uint16_t)(pending_exit | (driven_this_window ? WINDOW_USED : 0u) |
                             ((unsigned)(status->guide_sources != 0) << SOURCE_SHIFT) |
                             status->guide_handoffs),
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
    /* Only write the last 16 bytes at stop, never during live control.
     * Write signature last. Legacy pages leave the tail erased. */
    if (status->state != DRIVING && avoid->rescue_start) {
        volatile uint16_t *tail = (volatile uint16_t *)(BLACKBOX_FLASH_ADDR + 1008u);
        const uint16_t fields[] = {
            (uint16_t)avoid->rescue_start, (uint16_t)(avoid->rescue_start >> 16),
            avoid->rescue_twice, avoid->rescue_turn, avoid->attempts, avoid->retries,
            (uint16_t)summary_exit(avoid->rescue_exit), 0x31bbu
        };
        if (tail[7] == UINT16_MAX) {
            for (unsigned i = 0; i < 8; ++i) {
                tail[i] = fields[i];
                while ((FLASH->SR & FLASH_SR_BSY) != 0u) {}
            }
        }
    }
    FLASH->CR &= ~FLASH_CR_PG;
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;
    FLASH->CR |= FLASH_CR_LOCK;
    ++blackbox_count;
    pending_exit = 0u;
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
        "WAIT", "DRV", "FIN", "LOST", "AMBIG", "MOT", "ERATE", "CTRL_TO", "CRN_TO", "AV_ERR", "AV_STL", "ESTOP", "LIFT"
    };
    _Static_assert(sizeof state_names / sizeof state_names[0] == LIFTED + 1, "bb state_names mismatch");
    static const char *const phase_names[] = {
        "FLW", "CHK", "SCN", "T_OUT", "SHFT", "ALGN", "PASS", "T_IN", "REJN", "STOP", "VRFY", "RSCU"
    };
    _Static_assert(sizeof phase_names / sizeof phase_names[0] == AVOID_RESCUE + 1, "bb phase_names mismatch");
    static const char *const fault_names[] = { "-", "SONAR", "NOSP", "TO", "LINETO" };
    static const char *const guide_names[] = {
        "-", "STALE", "INVALID", "CONFIRM", "DRIVING", "GRAY", "BLOCKED", "WAIT", "FRONT", "LEFT", "RIGHT", "SETTLE"
    };
    _Static_assert(sizeof guide_names / sizeof guide_names[0] == GUIDE_SETTLE + 1, "bb guide_names mismatch");

    const BlackboxRecord *recs = (const BlackboxRecord *)BLACKBOX_FLASH_ADDR;
    const uint8_t magic = recs[0].magic;
    if (magic != BLACKBOX_MAGIC && magic != BLACKBOX_LEGACY_MAGIC) {
        DebugUart_Write("BB: EMPTY\r\n");
        DebugUart_Flush();
        return;
    }
    DebugUart_Write("=== LAST RUN BLACKBOX ===\r\n");
    DebugUart_Flush();
    for (unsigned i = 0u; i < BLACKBOX_CAPACITY; ++i) {
        const BlackboxRecord r = recs[i];
        if (r.magic != magic) {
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
        const unsigned fault = magic == BLACKBOX_LEGACY_MAGIC ? r.avoid_fault : r.avoid_fault & FAULT_MASK;
        DebugUart_Write(fault < sizeof fault_names / sizeof fault_names[0] ? fault_names[fault] : "?");
        DebugUart_Write(" SD=");
        DebugUart_Number((int32_t)r.side);
        if (magic == BLACKBOX_LEGACY_MAGIC) {
            DebugUart_Write(" R=");
            DebugUart_Number((int32_t)r.detail);
        }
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
        if (magic == BLACKBOX_MAGIC) {
            DebugUart_Write(" GUIDE_SRC=");
            DebugUart_Number((r.detail >> SOURCE_SHIFT) & SOURCE_MASK);
            DebugUart_Write(" HANDOFF=");
            DebugUart_Number(r.detail & 0xffu);
            const unsigned guide = r.avoid_fault >> GUIDE_SHIFT;
            DebugUart_Write(" LAST_GUIDE=");
            DebugUart_Write(guide < sizeof guide_names / sizeof guide_names[0] ? guide_names[guide] : "?");
            if (r.detail & WINDOW_USED) DebugUart_Write(" WINDOW_PWM=1");
            const unsigned code = (r.detail >> EXIT_SHIFT) & EXIT_MASK;
            if (code) {
                const bool limit = code < EXIT_COUNT && code >= FIRST_RESCUE_EXIT;
                DebugUart_Write(r.avoid_phase == AVOID_CHECK ? " CHECK_WHY=" :
                                limit ? " RESCUE_EXIT=" : " VERIFY_EXIT=");
                DebugUart_Write(code < EXIT_COUNT ? exit_names[code] : "OTHER");
                if (r.avoid_phase != AVOID_CHECK && !limit)
                    DebugUart_Write((r.detail & CORRECTING_BIT) ? " EXT=1" : " EXT=0");
            }
        }
        DebugUart_Write("\r\n");
        DebugUart_Flush();
    }
    const uint16_t *tail = (const uint16_t *)(BLACKBOX_FLASH_ADDR + 1008u);
    if (tail[7] == 0x31bbu) {
        DebugUart_Write("BB MAP_START=");
        DebugUart_Number((int32_t)(tail[0] | (uint32_t)tail[1] << 16));
        DebugUart_Write(" MM=");
        DebugUart_Number(tail[2]/2);
        DebugUart_Write(" TURN_MM=");
        DebugUart_Number(tail[3]);
        DebugUart_Write(" ATTEMPTS=");
        DebugUart_Number(tail[4]);
        DebugUart_Write(" RETRIES=");
        DebugUart_Number(tail[5]);
        DebugUart_Write(" EXIT=");
        DebugUart_Write(tail[6]<EXIT_COUNT ? exit_names[tail[6]] :
                        tail[6]==32 ? "SCAN_LIMIT" : tail[6]==33 ? "ENCODER" : tail[6]==34 ? "VERIFY" : "OTHER");
        DebugUart_Write("\r\n");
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
    /* Preserve the last decision through braking and the transition out of
     * rescue, even if control has already reset the live vision state. */
    const bool rescue = avoid->phase == AVOID_RESCUE ||
        (avoid->phase == AVOID_VERIFY && avoid->check.search == AVOID_RESCUE) ||
        (avoid->phase == AVOID_FOLLOW && status->recovery == RECOVERY_WAIT);
    if (rescue && !in_rescue) {
        last_guide = GUIDE_IDLE;
        driven_this_window = false;
    }
    if (rescue && status->guide_active) driven_this_window = true;
    if (rescue && status->guide_reason != GUIDE_IDLE) last_guide = status->guide_reason;
    in_rescue = rescue;
    if (status->state != previous || avoid->phase != phase || avoid->fault != fault) {
        const bool leaving_verify = phase == AVOID_VERIFY &&
                                    (avoid->phase != AVOID_VERIFY || status->state != DRIVING);
        previous = status->state;
        phase = avoid->phase;
        fault = avoid->fault;
        if (previous != WAITING) {
            blackbox_log(now, status, leaving_verify);
        }
    }
}
#endif
