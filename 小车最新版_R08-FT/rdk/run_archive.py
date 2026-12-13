"""Bounded JPEG + timestamped telemetry archive. No storage I/O on the
serial or vision threads. Readers skip an incomplete final index line.
"""
from collections import deque
import json
import cv2
from pathlib import Path
from queue import Queue, Full
import re
import shutil
import threading
import time
import uuid

RUN = r'run-[0-9]{8}-[0-9]{6}-[a-f0-9]{8}'


class RunArchive:
    def __init__(self, root, limit_mb=512, fps=10):
        self.root = Path(root)
        self.limit = max(8,limit_mb)*1024**2
        self.interval = 1/fps
        self.last = -1.
        self.queue = Queue(36)
        self.drops = 0
        self.error = ''
        self.active = ''
        self.buffer = deque(maxlen=5*fps)
        self.cache = {}
        self.worker = threading.Thread(target=self._loop,daemon=True)
        self.worker.start()

    def push(self, stamp, jpeg, state):
        if stamp-self.last<self.interval:
            return
        self.last = stamp
        try:
            self.queue.put_nowait((stamp,jpeg,state))
        except Full:
            self.drops += 1

    def _paths(self,key):
        if not re.fullmatch(RUN,key):
            raise ValueError('unknown run')
        paths = [self.root/(key+ext) for ext in ('.jsonl','.mjpg')]
        if any(p.is_symlink() for p in paths):
            raise ValueError('unexpected link')
        return paths

    def keys(self):
        return sorted((p.stem for p in self.root.glob('run-*.jsonl')
                       if re.fullmatch(RUN,p.stem) and not p.is_symlink()),reverse=True)

    def _space(self,extra):
        files = [(k,self._paths(k)) for k in self.keys()]
        total = sum(p.stat().st_size for _,paths in files for p in paths if p.exists())
        for key,paths in reversed(files):
            if total+extra<=self.limit:
                break
            if key==self.active:
                continue
            for p in paths:
                if p.exists():
                    total -= p.stat().st_size
                    p.unlink()
        if total+extra>self.limit or shutil.disk_usage(self.root).free<64*1024**2+extra:
            raise OSError('recording storage limit')
        self.remaining = self.limit-total

    def _close(self):
        if self.active:
            self.index.close()
            self.video.close()
            self.active = ''
        self.last_end = None
        self.buffer.clear()

    def _write(self,stamp,jpeg,state):
        row = dict(state,t=round((stamp-self.origin)*1000),pos=self.video.tell(),size=len(jpeg))
        packet = (json.dumps(row,separators=(',',':'),allow_nan=False)+'\n').encode()
        size = len(jpeg)+len(packet)
        if self.count%60==0 or self.remaining<size:
            self._space(size)
        self.video.write(jpeg)
        self.index.write(packet)
        self.remaining -= size
        self.count += 1

    def _consume(self,stamp,jpeg,state):
        if not isinstance(jpeg,bytes):
            # The image belongs to this capture only, never draw into it.
            ok, data = cv2.imencode('.jpg',jpeg,[cv2.IMWRITE_JPEG_QUALITY,85])
            if not ok:
                self.drops += 1
                return
            jpeg = data.tobytes()
        if self.active and (not state['ms'] or state['ms']<self.previous or
                            self.last_end is not None and stamp-self.last_end>=3):
            self._close()
        self.previous = state['ms']
        if not self.active:
            if not state['online']:
                if not state['ended']:
                    self.buffer.append((stamp,jpeg,state))
                return
            self.root.mkdir(parents=True,exist_ok=True)
            self.origin = stamp
            key = time.strftime('run-%Y%m%d-%H%M%S-')+uuid.uuid4().hex[:8]
            i,v = self._paths(key)
            self.index = i.open('xb',buffering=0)
            self.video = v.open('xb',buffering=0)
            self.active = key
            self.count = 0
            for packet in self.buffer:
                if stamp-packet[0]<=5:
                    self._write(*packet)
            self.buffer.clear()
        if (state['ended'] or not state['online']) and self.last_end is None:
            self.last_end = stamp
        if state['online']:
            self.last_end = None
        if stamp-self.origin>310:
            raise OSError('run duration limit')
        self._write(stamp,jpeg,state)

    def _loop(self):
        self.last_end = None
        try:
            while True:
                packet = self.queue.get()
                if packet is None:
                    break
                try:
                    if not self.error:
                        self._consume(*packet)
                except Exception as exc:
                    self.error = str(exc)
                    print('[REC]', self.error,flush=True)
                    self._close()
        finally:
            self._close()

    def close(self):
        try:
            self.queue.put(None,timeout=1.)
        except Full:
            return
        self.worker.join(timeout=3.)

    def read(self,key,frame=None):
        i,v = self._paths(key)
        if self.active==key:
            raise ValueError('run in progress')
        if frame is None:
            rows = []
            with i.open('rb') as f:
                for line in f:
                    if line.endswith(b'\n'):
                        rows.append(json.loads(line))
            self.cache = {key:rows}
            return rows
        rows = self.cache.get(key) or self.read(key)
        row = rows[frame]
        if not 0<row['size']<=2**21:
            raise ValueError('no frame')
        with v.open('rb') as f:
            f.seek(row['pos'])
            return f.read(row['size'])

