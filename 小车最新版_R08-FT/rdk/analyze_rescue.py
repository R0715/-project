#!/usr/bin/env python3
"""Group live STM32 rescue episodes. BB dumps and RDK camera output are not live control."""
import argparse
from dataclasses import dataclass, field
import re
import sys


@dataclass
class Episode:
    start: int
    end: int
    guided_at: int = 0
    pwm_sources: set = field(default_factory=set)
    reason: str = ""
    result: str = ""
    returned: bool = False


def analyze(lines, since=1):
    """Stream numbered windows. A matching TRACK and FOLLOW must be in one report."""
    event = None
    tracked = False
    for n, raw in enumerate(lines, 1):
        if n < since:
            continue
        line = raw.rsplit("[STM32]", 1)[-1].strip()
        if line.startswith(("BB ", "BB:", "DRIVE ", "NAV2 ", "[")) or not line:
            continue
        head = line.split(maxsplit=1)[0]
        if line.startswith(("SONAR AVOIDANCE", "R08-FT CORNER LINE", "WAIT ALL_BLACK",
                            "=== LAST RUN BLACKBOX")):
            if event:
                yield event
            event, tracked = None, False
            continue

        if line in ("WAIT_LINE", "VISION_GUIDE") or head in (
                "AVOID=RESCUE", "GUIDE=HOLD", "GUIDE=LIVE", "GUIDE=MEM", "GUIDE=MAP", "GUIDE=SWEEP", "GUIDE=SPIN"):
            if not event:
                event = Episode(n, n)
            tracked = False
        if not event:
            continue
        event.end = n
        if line == "VISION_GUIDE":
            event.guided_at = event.guided_at or n
        elif head.startswith("GUIDE="):
            fields = dict(re.findall(r"(\w+)=([\w,-]+)", line))
            reason = fields.get("WHY")
            if reason and reason not in ("IDLE", "LOCKED"):
                event.reason = reason
            pwm = re.fullmatch(r"(-?\d{1,3}),(-?\d{1,3})", fields.get("PWM", ""))
            if head in ("GUIDE=LIVE","GUIDE=MAP","GUIDE=MEM","GUIDE=SWEEP","GUIDE=SPIN") and pwm and any(map(int, pwm.groups())):
                event.pwm_sources.add(fields["GUIDE"])
                event.guided_at = event.guided_at or n
            if head in ("GUIDE=HANDOFF", "GUIDE=STOP"):
                event.result = head
                event.returned = head == "GUIDE=HANDOFF"
        elif line in ("TRACK", "TURN_LEFT", "TURN_RIGHT"):
            tracked = True
        elif head == "VERIFY_EXIT=OK" or (head == "AVOID=FOLLOW" and tracked):
            event.result = head
            event.returned = True
        elif head.startswith("RESCUE_EXIT="):
            event.result = head
        elif line.startswith("STOP "):
            event.result = line
        elif head in ("AVOID=CHECK", "AVOID=SCAN", "AVOID=TURN_OUT", "AVOID=SHIFT_OUT",
                      "AVOID=TURN_IN", "AVOID=REJOIN", "AVOID=PASS", "AVOID=STOPPED"):
            event.result = head
        elif head.startswith("VIS="):
            if not event.reason or event.reason.startswith("VIS="):
                event.reason = "VIS=OK(off=127)" if ",off=127," in line else head.split("(")[0]
            tracked = False
        else:
            tracked = False
        if event.result:
            yield event
            event, tracked = None, False
    if event:
        yield event


def main():
    parser = argparse.ArgumentParser(description="按救援过程统计 STM32 实时日志，忽略黑匣子回放")
    parser.add_argument("log", nargs="?", default="live.log", help="live.log 路径或 - 读取标准输入")
    parser.add_argument("--since", type=int, default=1, help="从第几行起分析，包含该行")
    args = parser.parse_args()
    if args.log == "-":
        episodes = list(analyze(sys.stdin, args.since))
    else:
        with open(args.log, encoding="utf-8", errors="replace") as stream:
            episodes = list(analyze(stream, args.since))
    for e in episodes:
        source = "+".join(sorted(e.pwm_sources)) or ("VISION_GUIDE" if e.guided_at else "未见引导")
        print(f"{e.start}–{e.end}  {source}  首次引导行 {e.guided_at or '-'}  "
              f"状态 {e.reason or '-'}  结果 {e.result or '记录中断'}")
    guided = [e for e in episodes if e.guided_at]
    print(f"救援窗口 {len(episodes)}，有引导 {len(guided)}，其中明确非零 PWM "
          f"{sum(bool(e.pwm_sources) for e in guided)}，引导后恢复循迹 "
          f"{sum(e.returned for e in guided)}，其中明确 HANDOFF "
          f"{sum(e.result == 'GUIDE=HANDOFF' for e in guided)}。")
    print("同一窗口仅计一次。旧版 VISION_GUIDE 只证明进入引导模式。日志可见控制交接，"
          "无法证明电机实际转动、回到主线或单靠视觉救回。截断或丢行会影响统计。")


if __name__ == "__main__":
    main()
