#include "telemetry.h"
#include "car_config.h"
#include "debug_uart.h"
#include "vision_uart.h"

enum { REPORT_MS = 500 };
static bool fault_reported;

void Telemetry_Init(void)
{
    fault_reported = false;
#if PA6_AVOIDANCE
    if (PA6_ENCODER_LEFT_COUNTS == 0u || PA6_ENCODER_RIGHT_COUNTS == 0u) {
        DebugUart_Write("SONAR CHECK | MOTOR DISARMED\r\n");
    } else {
        DebugUart_Write("SONAR AVOIDANCE | " PINOUT_TAG " | NAV2 | MAP4\r\n");
    }
#endif
    DebugUart_Write(PINOUT_TAG " CORNER LINE | CH1 LEFT" SAMPLE_BANNER LOSS_BANNER PROBE_BANNER WAIT_BANNER "\r\n");
}

#if PA6_AVOIDANCE
static const char *const phase_names[] = {
    "FOLLOW", "CHECK", "SCAN", "TURN_OUT", "SHIFT_OUT", "ALIGN",
    "PASS", "TURN_IN", "REJOIN", "STOPPED", "VERIFY", "RESCUE"
};
_Static_assert(sizeof phase_names / sizeof phase_names[0] == AVOID_RESCUE + 1, "phase_names mismatch");

static const char *guide_name(unsigned source)
{
    (void)source;
    return "MAP";
}

/* 25 Hz, checksummed, raw encoder counts, L/F/R in mm (0 unknown, 65535 clear). */
static void report_nav(uint32_t now, const ControlStatus *s)
{
    int32_t l, r;
    Encoder_GetCounts(&l, &r);
    int32_t v[] = { (int32_t)now, l, r, s->black_mask, (int32_t)s->avoid->phase,
        s->avoid->phase == AVOID_RESCUE && s->avoid->cross.active ? 4 :
        s->avoid->realigning && s->avoid->phase == AVOID_RESCUE ? 3 : (int32_t)s->recovery,
        s->guide_allowed, s->guide_active, s->pwm_left,
        s->pwm_right, s->guide_sources, s->guide_handoffs, s->scan_mm, 0, 0, 0 };
    for (unsigned i = 0; i < 3; i++) {
        const AvoidanceRange *range = &s->avoid->ranges[i];
        if (range->valid && now - range->sample_ms <= AVOIDANCE_RANGE_MAX_AGE_MS)
            v[13+i] = range->mm < range->raw_mm ? range->mm : range->raw_mm;
    }
    unsigned check = 2;
    DebugUart_Write("NAV2");
    for (unsigned i = 0; i < sizeof v / sizeof v[0]; i++) {
        uint32_t u = (uint32_t)v[i];
        check = (check * 31u + (u ^ (u >> 16))) & 65535u;
        DebugUart_PutChar(' ');
        DebugUart_Number(v[i]);
    }
    DebugUart_PutChar(' ');
    DebugUart_Number((int32_t)check);
    DebugUart_Write("\r\n");
}

/* Signed physical wheel requests, per mille. Only the controller reports
 * authority; the RDK must never infer it from a camera frame. */
static void report_drive(uint32_t now, const ControlStatus *s)
{
    DebugUart_Write("DRIVE T=");
    DebugUart_Number((int32_t)now);
    DebugUart_Write(" PH=");
    DebugUart_Write(phase_names[s->avoid->phase]);
    DebugUart_Write(" G=");
    for (unsigned ch = 0; ch < 8u; ++ch)
        DebugUart_PutChar((s->black_mask & (1u << ch)) ? '1' : '0');
    DebugUart_Write(" CTRL=");
    DebugUart_Write(s->guide_active ? guide_name(s->guide_active) : s->guide_allowed ? "HOLD" : "LOCAL");
    DebugUart_Write(" PWM10=");
    DebugUart_Number(s->pwm_left);
    DebugUart_PutChar(',');
    DebugUart_Number(s->pwm_right);
    DebugUart_Write(" USED=");
    DebugUart_Number(s->guide_sources);
    DebugUart_Write(" HANDOFF=");
    DebugUart_Number(s->guide_handoffs);
    DebugUart_Write("\r\n");
}

static void report_guide(const ControlStatus *s, bool handoff)
{
    static const char *const reasons[] = {
        "IDLE", "STALE", "INVALID", "CONFIRM", "DRIVING", "GRAY", "BLOCKED", "WAIT", "FRONT", "LEFT", "RIGHT", "SETTLE"
    };
    _Static_assert(sizeof reasons / sizeof reasons[0] == GUIDE_SETTLE + 1, "guide reasons");
    DebugUart_Write("GUIDE=");
    DebugUart_Write(handoff ? "HANDOFF" : s->state != DRIVING ? "STOP" :
                    s->guide_active ? guide_name(s->guide_active) :
                    s->guide_allowed ? "HOLD" : "LOCAL");
    DebugUart_Write(" WHY=");
    DebugUart_Write(s->state == DRIVING ? reasons[s->guide_reason] : "LOCKED");
    DebugUart_Write(" SEQ=");
    DebugUart_Number(s->guide_seq);
    DebugUart_Write(" PWM=");
    DebugUart_Number(s->guide_left);
    DebugUart_PutChar(',');
    DebugUart_Number(s->guide_right);
    DebugUart_Write(" USED=");
    DebugUart_Number(s->guide_sources);
    DebugUart_Write(" HANDOFF=");
    DebugUart_Number(s->guide_handoffs);
    DebugUart_Write("\r\n");
}

static void report_avoidance(uint32_t now, const ObstacleAvoidance *avoid)
{
    static const char *const fault_names[] = {
        "-", "SONAR", "NO_SPACE", "MANEUVER_TIMEOUT", "LINE_TIMEOUT"
    };
    static const char *const sensor_labels[] = {" L=", " F=", " R="};
    DebugUart_Write("AVOID=");
    DebugUart_Write(phase_names[avoid->phase]);
    if (avoid->phase == AVOID_VERIFY) {
        DebugUart_Write(" MM=");
        DebugUart_Number(avoid->check.travel_twice / 2);
        DebugUart_Write(" GAP=");
        DebugUart_Number(avoid->check.missed_twice / 2);
    }
    DebugUart_Write(" FAULT=");
    DebugUart_Write(fault_names[avoid->fault]);
    if (avoid->phase == AVOID_TURN_OUT || avoid->phase == AVOID_TURN_IN) {
        DebugUart_Write(" RADIUS=");
        DebugUart_Number((int32_t)avoid->radius_mm);
    }
    for (unsigned i = 0; i < sizeof sensor_labels / sizeof sensor_labels[0]; ++i) {
        const AvoidanceRange *range = &avoid->ranges[i];
        DebugUart_Write(sensor_labels[i]);
        if (!range->seen) {
            DebugUart_Write("WAIT");
        } else if (now - range->sample_ms > AVOIDANCE_RANGE_MAX_AGE_MS) {
            DebugUart_Write("STALE");
        } else if (!range->valid) {
            DebugUart_Write("NO_ECHO");
        } else if (range->mm == UINT16_MAX) {
            DebugUart_Write("CLEAR");
        } else {
            DebugUart_Number((int32_t)range->mm);
        }
    }
    int32_t left, right;
    Encoder_GetCounts(&left, &right);
    DebugUart_Write(" ENC=");
    DebugUart_Number(left);
    DebugUart_PutChar(',');
    DebugUart_Number(right);
    DebugUart_Write("\r\n");
}
#endif

void Telemetry_ReportStatus(ControlStatus status)
{
    const RunState state = status.state;
    switch (state) {
    case WAITING: {
        static const char *const lf_names[] = { "TRK", "SRCH", "LOST", "AMBIG" };
        char channels[] = "00000000";
        for (unsigned ch = 0; ch < 8u; ++ch) {
            if ((status.black_mask & (1u << ch)) != 0u) {
                channels[ch] = '1';
            }
        }
        DebugUart_Write("WAIT ALL_BLACK G=");
        DebugUart_Write(channels);
        DebugUart_Write(" ST=");
        DebugUart_Write(lf_names[status.line_status]);
        DebugUart_Write("\r\nSPEED1 ");
        DebugUart_Number((int32_t)status.speed_word);
        DebugUart_Write("\r\n");
        break;
    }
    case DRIVING:
        if (status.vision == VIS_STEER) {
            DebugUart_Write("VISION_GUIDE\r\n");
#if PA6_AVOIDANCE
        } else if (status.avoid->phase == AVOID_RESCUE) {
            DebugUart_Write("WAIT_LINE\r\n");
#endif
        } else if (status.recovery == RECOVERY_PROBE) {
            DebugUart_Write("PROBE\r\n");
        } else if (status.recovery == RECOVERY_WAIT) {
            DebugUart_Write("WAIT_LINE\r\n");
        } else if (status.direction == CORNER_LEFT) {
            DebugUart_Write("TURN_LEFT\r\n");
        } else if (status.direction == CORNER_RIGHT) {
            DebugUart_Write("TURN_RIGHT\r\n");
        } else {
            DebugUart_Write("TRACK\r\n");
        }
        break;
    case FINISHED: DebugUart_Write("STOP FINISH\r\n"); break;
    case LINE_LOST: DebugUart_Write("STOP LINE_LOST\r\n"); break;
    case LINE_AMBIGUOUS: DebugUart_Write("STOP LINE_AMBIGUOUS\r\n"); break;
    case MOTOR_ERROR: DebugUart_Write("STOP MOTOR_INIT\r\n"); break;
    case ENCODER_RATE: DebugUart_Write("STOP ENCODER_RATE\r\n"); break;
    case CONTROL_TIMEOUT: DebugUart_Write("STOP CONTROL_TIMEOUT\r\n"); break;
    case CORNER_TIMEOUT: DebugUart_Write("STOP CORNER_TIMEOUT\r\n"); break;
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
    case AVOIDANCE_ERROR: DebugUart_Write("STOP AVOIDANCE\r\n"); break;
    case AVOIDANCE_STALL: DebugUart_Write("STOP AVOIDANCE_STALL\r\n"); break;
#endif
    case ESTOP: DebugUart_Write("STOP ESTOP\r\n"); break;
    case LIFTED: DebugUart_Write("STOP LIFTED\r\n"); break;
    }
    if (LINE_LOSS_PROBE_MS != 0 && state != WAITING && state != DRIVING && state != MOTOR_ERROR) {
        const uint8_t mask = status.stopped_mask;
        char channels[] = "00000000";
        for (unsigned ch = 0; ch < 8u; ++ch) {
            if ((mask & (1u << ch)) != 0u) {
                channels[ch] = '1';
            }
        }
        DebugUart_Write("STOP GRAY CH1-8=");
        DebugUart_Write(channels);
        DebugUart_Write("\r\n");
    }
}

static void report_vision(uint32_t now)
{
    VisionSnapshot vis;
    VisionUart_GetSnapshot(&vis);
    if (VisionUart_IsFresh(&vis, now, VISION_UART_DEFAULT_TIMEOUT_MS)) {
        DebugUart_Write("VIS=OK(spd=");
        DebugUart_Number((int32_t)vis.latest.speed_hint);
        DebugUart_Write(",obs=");
        DebugUart_Number((int32_t)vis.latest.obs_side);
        DebugUart_Write(",off=");
        DebugUart_Number((int32_t)vis.latest.line_offset);
        DebugUart_Write(",fin=");
        DebugUart_Number((vis.latest.flags & VISION_FLAG_FINISH_LINE) != 0u ? 1 : 0);
        DebugUart_Write(",rx=");
        DebugUart_Number((int32_t)vis.rx_frames);
        DebugUart_Write(")\r\n");
    } else {
        DebugUart_Write("VIS=TIMEOUT(rx=");
        DebugUart_Number((int32_t)vis.rx_frames);
        DebugUart_Write(",bad=");
        DebugUart_Number((int32_t)vis.bad_checksums);
        DebugUart_Write(")\r\n");
    }
}


void Telemetry_Update(uint32_t now, const ControlStatus *status)
{
    /* Leave queued bytes to DebugUart_Poll. Only a reboot reopens telemetry. */
    if (fault_reported) return;
    const bool fault = status->state != WAITING && status->state != DRIVING &&
                       status->state != FINISHED;
    static uint32_t last_report_ms;
    static RunState state = WAITING;
    static CornerDirection direction = CORNER_NONE;
    static RecoveryPhase recovery = RECOVERY_IDLE;
    static VisionMode vision = VIS_PASSIVE;
    bool verify_changed = false;
#if PA6_AVOIDANCE
    static AvoidancePhase previous_phase;
    static uint8_t previous_align_stage;
    static bool previous_grace;
    const AvoidancePhase phase = status->avoid->phase;
    static uint32_t last_drive_ms, last_guide_ms, last_nav_ms;
    if (status->state == DRIVING && (state != DRIVING || now - last_nav_ms >= 40u)) {
        report_nav(now, status);
        last_nav_ms = now;
    }
    static uint32_t last_budget_ms;
    const ObstacleAvoidance *budget = status->avoid;
    static bool measuring, extended;
    const bool metered = status->state == DRIVING && (phase == AVOID_RESCUE ||
        (phase == AVOID_VERIFY && budget->check.search == AVOID_RESCUE));
    if ((measuring && !metered) || (metered && (previous_phase != phase ||
        now-last_budget_ms >= 100u || extended != budget->extended_search))) {
        if (metered) extended = budget->extended_search;
        last_budget_ms = now;
        DebugUart_Write("BUDGET ");
        DebugUart_Number((int32_t)(now-budget->rescue_start));
        DebugUart_PutChar(' ');
        DebugUart_Number(budget->rescue_twice/2);
        DebugUart_PutChar(' ');
        DebugUart_Number(budget->rescue_turn);
        DebugUart_PutChar(' ');
        DebugUart_Number(budget->attempts);
        DebugUart_PutChar(' ');
        DebugUart_Number(extended);
        DebugUart_Write("\r\n");
    }
    measuring = metered;
    static uint8_t last_source, last_handoffs;
    static bool last_allowed;
    static GuideReason last_reason;
    const bool handoff = status->state == DRIVING && status->guide_handoffs > last_handoffs;
    /* Coalesce gray/white chatter while retaining every entry into a
     * nonzero guide and the one-shot handoff/stop records. */
    const bool change = last_source != status->guide_active ||
        (last_allowed != status->guide_allowed && now - last_guide_ms >= 50u);
    const bool guiding = status->state == DRIVING && (status->guide_allowed ||
                         (phase == AVOID_FOLLOW && status->recovery == RECOVERY_WAIT) ||
                         phase == AVOID_RESCUE);
    if (status->state == DRIVING && (now - last_drive_ms >= 100u ||
        handoff || state != DRIVING || (change && now - last_drive_ms >= 50u))) {
        report_drive(now, status);
        last_drive_ms = now;
    }
    if (phase == AVOID_STOPPED && previous_phase != phase && status->avoid->rescue_exit) {
        DebugUart_Write("RESCUE_EXIT=");
        DebugUart_Write(status->avoid->rescue_exit);
        DebugUart_Write("\r\n");
    }
    if (handoff || change || (status->state != DRIVING && state == DRIVING) ||
        (guiding && (now - last_guide_ms >= 250u ||
                     (status->guide_reason != last_reason && now - last_guide_ms >= 50u)))) {
        report_guide(status, handoff);
        last_guide_ms = now;
        last_reason = status->guide_reason;
        last_source = status->guide_active;
        last_allowed = status->guide_allowed;
    }
    last_handoffs = status->guide_handoffs;
    if (status->avoid->check.grace && !previous_grace)
        DebugUart_Write("REJOIN_GRACE\r\n");
    previous_grace = status->avoid->check.grace;
    const bool rescue_changed = (phase == AVOID_RESCUE) != (previous_phase == AVOID_RESCUE);
    if (phase == AVOID_ALIGN &&
        (phase != previous_phase || status->avoid->align_stage != previous_align_stage)) {
        previous_align_stage = status->avoid->align_stage;
        DebugUart_Write("ALIGN_STAGE=");
        DebugUart_Number(previous_align_stage);
        DebugUart_Write(" SD=");
        DebugUart_Number(status->avoid->side);
        DebugUart_Write(" G=");
        for (unsigned ch = 0; ch < 8u; ++ch)
            DebugUart_PutChar((status->black_mask & (1u << ch)) ? '1' : '0');
        DebugUart_Write("\r\n");
    }
    static int8_t last_edge;
    if (phase == AVOID_VERIFY && status->avoid->edge_dir && !last_edge) {
        DebugUart_Write("EDGE_RETRY=");
        DebugUart_Number(status->avoid->edge_dir);
        DebugUart_Write("\r\n");
    }
    last_edge = phase == AVOID_VERIFY ? status->avoid->edge_dir : 0;
    if (phase != previous_phase && (phase == AVOID_CHECK || phase == AVOID_TURN_OUT)) {
        const ObstacleAvoidance *a = status->avoid;
        DebugUart_Write(phase == AVOID_CHECK ? "CHECK_RAW=" : "TURN_RAW=");
        for (unsigned i = 0; i < 3; ++i) {
            if (i) DebugUart_PutChar('/');
            if (a->ranges[i].raw_mm == UINT16_MAX) DebugUart_Write("CLR");
            else DebugUart_Number(a->ranges[i].raw_mm);
        }
        if (phase == AVOID_CHECK && a->check_trigger) {
            DebugUart_Write(" WHY=");
            DebugUart_Write(a->check_trigger);
        }
        if (phase == AVOID_TURN_OUT) {
            DebugUart_Write(" SD=");
            DebugUart_Number(a->side);
            DebugUart_Write(a->preset_used ? " BY=PRESET" : a->visual_used ? (previous_phase == AVOID_SCAN ? " BY=RECHECK" : " BY=VISION") : previous_phase == AVOID_SCAN ? " BY=SCAN" : " BY=SONAR");
            if (a->route_pin) {
                DebugUart_Write(" PIN=");
                DebugUart_Number(a->route_pin);
            }
            if (previous_phase == AVOID_SCAN) {
                DebugUart_Write(" LF/RF=");
                DebugUart_Number(a->scan_left_front_mm);
                DebugUart_PutChar('/');
                DebugUart_Number(a->scan_right_front_mm);
                DebugUart_Write(" TRIMS=");
                DebugUart_Number(a->scan_trims);
            }
        }
        DebugUart_Write("\r\n");
    }
    previous_phase = phase;
    static bool verifying;
    verify_changed = verifying != (status->avoid->phase == AVOID_VERIFY);
    verifying = status->avoid->phase == AVOID_VERIFY;
#endif
    if (fault || verify_changed ||
#if PA6_AVOIDANCE
        rescue_changed ||
#endif
        status->state != state || status->direction != direction ||
        status->recovery != recovery ||
        (status->vision != vision && now - last_report_ms >= 50u) || now - last_report_ms >= REPORT_MS) {
        last_report_ms = now;
        state = status->state;
        direction = status->direction;
        recovery = status->recovery;
        vision = status->vision;
        Telemetry_ReportStatus(*status);
#if PA6_AVOIDANCE
        if (verify_changed && !verifying) {
            const ObstacleAvoidance *a = status->avoid;
            const RejoinCheck *c = &a->check;
            DebugUart_Write("VERIFY_EXIT=");
            DebugUart_Write(c->verify_exit ? c->verify_exit : "RESET");
            if (phase == AVOID_RESCUE && a->retries) {
                DebugUart_Write(" RETRY=");
                DebugUart_Number(a->retries);
            }
            DebugUart_Write(c->correcting ? " EXT=1" : " EXT=0");
            DebugUart_Write(c->turned ? " BEND=1" : " BEND=0");
            DebugUart_Write(" LR_MM=");
            DebugUart_Number(a->pose_left_mm - c->start_left);
            DebugUart_PutChar(',');
            DebugUart_Number(a->pose_right_mm - c->start_right);
            DebugUart_Write(" G=");
            for (unsigned ch = 0; ch < 8u; ++ch) {
                DebugUart_PutChar((status->black_mask & (1u << ch)) ? '1' : '0');
            }
            DebugUart_Write("\r\n");
        }
        report_avoidance(now, status->avoid);
#endif
        report_vision(now);
        fault_reported = fault;
    }
}
