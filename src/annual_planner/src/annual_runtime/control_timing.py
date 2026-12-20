"""Opt-in, local buffered timing trace. It never changes control decisions."""
from contextlib import suppress
from pathlib import Path
import json
import logging
import time
import threading
from queue import SimpleQueue
import os
from .control_observation import ObservationLog

logger = logging.getLogger(__name__)


class ControlTiming:
    def __init__(self, directory, drone, role):
        self.file = None
        self.writer = None
        self.observation = (ObservationLog(directory, drone, role, compress=os.environ.get("RACER_CONTROL_OBSERVATION_GZIP")=="1") if directory and os.environ.get("RACER_CONTROL_OBSERVATION")=="1" else None)
        if directory:
            path = Path(directory) / f'drone-{drone}-{role}.jsonl'
            try:
                path.parent.mkdir(parents=True, exist_ok=True)
                self.file = path.open('x', buffering=65536)
            except OSError as error:
                logger.warning('Unable to open timing trace: %s', error)
            if role in ('bridge', 'executor') and self.file is not None:
                self.lines = SimpleQueue()
                self.writer = threading.Thread(target=self._drain, daemon=True)
                self.writer.start()
            self.event('trace_start', clock='host_monotonic_ns', role=role, drone=drone)

    def event(self, kind, **fields):
        if self.file is not None:
            # Timestamp and detach the row here. A 64 KiB buffer flush
            # must not delay a trajectory reference or an Offboard heartbeat.
            line = json.dumps(dict(event=kind, wall_ns=time.monotonic_ns(), **fields), separators=(',', ':'))+'\n'
            if self.writer is None:
                self._write(line)
            else:
                self.lines.put(line)

    def _drain(self):
        for line in iter(self.lines.get, None):
            if self.file is not None:
                self._write(line)

    def _write(self, line):
        try:
            self.file.write(line)
        except OSError as error:
            logger.warning('Disabling timing trace after a write failure: %s', error)
            with suppress(OSError):
                self._close_file()

    def publish(self, publisher, message, kind, stamp_ns):
        if self.file is None:
            publisher.publish(message)
            return
        start = time.monotonic_ns()
        publisher.publish(message)
        self.event(kind, start_wall_ns=start, duration_ns=time.monotonic_ns()-start, stamp_ns=int(stamp_ns))

    def close(self):
        if self.observation is not None: self.observation.close()
        self.event('trace_end')
        if self.writer is not None:
            self.lines.put(None)
            self.writer.join()
            self.writer = None
        try:
            self._close_file()
        except OSError as error:
            logger.warning('Unable to close timing trace: %s', error)

    def _close_file(self):
        file = self.file
        self.file = None
        if file is not None:
            file.close()
