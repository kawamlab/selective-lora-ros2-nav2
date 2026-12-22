"""Local append-only JSON Lines logs; clocks are never differenced across hosts."""
import json
import platform
import socket
import time
from pathlib import Path

VERSION = '0.2.2'


class Logger:
    def __init__(self, path, role, cfg, port):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.f = self.path.open('x', encoding='utf-8', newline='\n')
        self.role = role
        self.last_flush = time.perf_counter()
        self.event('session', config=cfg, port=port, version=VERSION,
                   host=socket.gethostname(), platform=platform.platform(),
                   python=platform.python_version(), clock="perf_counter_ns",
                   clock_info=vars(time.get_clock_info("perf_counter")))
        self.f.flush()

    def event(self, event, **kw):
        obj = dict(event=event, role=self.role, mono_ns=time.perf_counter_ns(),
                   wall_ns=time.time_ns(), **kw)
        self.f.write(json.dumps(obj, ensure_ascii=False, separators=(',', ':')) + '\n')
        if time.perf_counter() - self.last_flush >= 1:
            self.f.flush()
            self.last_flush = time.perf_counter()

    def close(self):
        self.f.close()
