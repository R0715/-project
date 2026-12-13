#include "telemetry.h"
#include "car_config.h"
#include "debug_uart.h"
#include "vision_uart.h"

enum { REPORT_MS = 500 };

void Telemetry_Init(void)
{
#if PA6_AVOIDANCE
    if (PA6_ENCODER_LEFT_COUNTS == 0u || PA6_ENCODER_RIGHT_COUNTS == 0u) {
        DebugUart_Write("SONAR CHECK | MOTOR DISARMED\r\n");
    } else {
        DebugUart_Write("SONAR AVOIDANCE | " PINOUT_TAG " | FINISH V3\r\n");
    }
#endif
    DebugUart_Write(PINOUT_TAG " CORNER LINE | CH1 LEFT" SAMPLE_BANNER LOSS_BANNER PROBE_BANNER WAIT_BANNER "\r\n");
}

#if PA6_AVOIDANCE
static void report_avoidance(uint32_t now, const ObstacleAvoidance *avoid)
{
    static const char *const phase_names[] = {
        "FOLLOW", "-", "-", "TURN_OUT", "-", "ALIGN", "PASS",
        "TURN_IN", "REJOIN", "STOPPED", "VERIFY", "PERP", "CREEP", "BEND"
    };
    _Static_assert(sizeof phase_names / sizeof phase_names[0] == AVOID_BEND + 1, "phase_names mismatch");
    static const char *const fault_names[] = {
        "-", "SONAR", "NO_SPACE", "MANEUVER_TIMEOUT", "LINE_TIMEOUT"
    };
    static const char *const sensor_labels[] = {" L=", " F=", " R="};
    DebugUart_Write("AVOID=");
    DebugUart_Write(phase_names[avoid->phase]);
    if (avoid->phase == AVOID_BEND)
        DebugUart_Write(avoid->bend_dir < 0 ? " TURN=L" : " TURN=R");
    if (avoid->phase == AVOID_VERIFY) {
        DebugUart_Write(" MM=");
        DebugUart_Number(avoid->check.travel_twice / 2);
        DebugUart_Write(" GAP=");
        DebugUart_Number(avoid->check.missed_twice / 2);
    }
    DebugUart_Write(" FAULT=");
    DebugUart_Write(fault_names[avoid->fault]);
    DebugUart_Write(" OBS=");
    DebugUart_Number(avoid->obstacle_count);
    DebugUart_Write(" SIDE=");
    DebugUart_Write(avoid->side < 0 ? "L" : avoid->side > 0 ? "R" : "-");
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
        DebugUart_Write("\r\n");
        break;
    }
    case DRIVING:
        if (status.vision == VIS_STEER) {
            DebugUart_Write("VISION_GUIDE\r\n");
        } else if (status.vision == VIS_HOLD) {
            DebugUart_Write("VISION_HOLD\r\n");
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
    case FINISHED:
        DebugUart_Write("STOP FINISH\r\n");
#if PA6_AVOIDANCE
        switch (status.finish_mark) {
        case FINISH_FULL: DebugUart_Write("BAR=FULL\r\n"); break;
        case FINISH_WIDE: DebugUart_Write("BAR=WIDE\r\n"); break;
        case FINISH_LEFT_FIRST: DebugUart_Write("BAR=L_TO_R\r\n"); break;
        case FINISH_RIGHT_FIRST: DebugUart_Write("BAR=R_TO_L\r\n"); break;
        default: break;
        }
#endif
        break;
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
    static uint32_t last_report_ms;
    static RunState state = WAITING;
    static CornerDirection direction = CORNER_NONE;
    static RecoveryPhase recovery = RECOVERY_IDLE;
    static VisionMode vision = VIS_PASSIVE;
    bool avoidance_changed = false;
#if PA6_AVOIDANCE
    static AvoidancePhase last_phase;
    avoidance_changed = last_phase != status->avoid->phase;
    last_phase = status->avoid->phase;
#endif
    if (avoidance_changed || status->state != state || status->direction != direction ||
        status->recovery != recovery || status->vision != vision || now - last_report_ms >= REPORT_MS) {
        last_report_ms = now;
        state = status->state;
        direction = status->direction;
        recovery = status->recovery;
        vision = status->vision;
        Telemetry_ReportStatus(*status);
#if PA6_AVOIDANCE
        report_avoidance(now, status->avoid);
#endif
        report_vision(now);
    }
}
