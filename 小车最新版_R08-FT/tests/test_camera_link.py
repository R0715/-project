"""Synthetic camera -> real Python transmitter -> C UART IRQ mock -> wheel requests."""
import sys
import subprocess
import tempfile
from pathlib import Path
import cv2
import numpy as np

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "rdk"))
from vision_pipeline import VisionTracker
from uart_proto import VisionUartSender, VisionDecision, MAP_DRIVE, MAP_TURN, SIDE

tracker = VisionTracker(black_thresh=80, curve_delta_px=55)
tx = VisionUartSender("none", 115200)
raw = bytearray()
for x in (150, 150, 320, 490, None):
    image = np.full((480, 640, 3), 240, np.uint8)
    if x is not None:
        cv2.line(image, (x, 479), (x, 20), (10, 10, 10), 24)
    decision, _ = tracker.process(image)
    assert decision.line_valid == (x is not None)
    raw.extend(tx.send(decision))
    print("camera x", x, "offset", decision.line_offset, flush=True)
for source,offset in [(MAP_DRIVE,-50),(MAP_DRIVE,-50),(MAP_DRIVE,0),(MAP_DRIVE,50),
                      (MAP_TURN,-40),(MAP_TURN,-40),(SIDE,127)]:
    raw.extend(tx.send(VisionDecision(speed_hint=0 if source==SIDE else 19,
        obs_side=int(source==SIDE),line_offset=offset,source=source)))
with tempfile.TemporaryDirectory() as td:
    app = Path(td) / "link"
    subprocess.run(["cc", "-std=c11", "-Itests", "-Isrc", "-x", "c", "-",
                    "src/vision_recovery.c", "-o", str(app)], cwd=root, check=True, text=True,
                   input=r'''
#define main uart_unit_test
#include "test_vision_uart.c"
#undef main
#include "vision_recovery.h"
#include <stdio.h>
int main(void) {
    VisionUart_Init(115200);
    VisionRecovery state = {0};
    for (int i = 0; i < 12; ++i) {
        uint8_t bytes[8];
        assert(fread(bytes, 1, sizeof bytes, stdin) == 8);
        uint32_t now = 50 + i * 20;
        for (int j = 0; j < 8; ++j) push_byte(bytes[j], now);
        VisionSnapshot frame;
        VisionUart_GetSnapshot(&frame);
        assert(frame.rx_frames == (uint32_t)(i+1));
        VisionRecovery_Step(&state, &frame, now, 0, 18);
        if (i <= 5 || i==9 || i==11) assert(state.mode == VIS_PASSIVE);
        if (i == 6) assert(state.mode == VIS_STEER && state.left < state.right);
        if (i == 7) assert(state.mode == VIS_STEER && state.left == state.right);
        if (i == 8) assert(state.mode == VIS_STEER && state.left > state.right);
        if (i == 10) assert(state.mode == VIS_STEER && state.left < 0 && state.right > 0);
        if (i == 11) assert(frame.latest.flags == VISION_SIDE && frame.latest.obs_side == 1);
        printf("mode=%d PWM request L=%d R=%d\n", state.mode, state.left, state.right);
    }
}
''')
    subprocess.run([str(app)], input=bytes(raw), check=True)
