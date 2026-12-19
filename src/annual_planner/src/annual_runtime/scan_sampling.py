"""Choose depth capture times during the executor's initial yaw scans."""
import math
from collections import deque


class ScanSampling:
    STEP = math.tau / 64

    def __init__(self, drone, session):
        self.drone, self.session = drone, session
        self.reports = deque(maxlen=32)
        self.ready = False
        self.height = None
        self.ascending = False
        self.turn = 0
        self.integrated_turn = None
        self.angle = 0.
        self.used = set()

    def report(self, packet):
        if (self.ready or not self.session or not isinstance(packet, dict)
                or packet.get('drone') != self.drone or packet.get('scan_session') != self.session):
            return
        t = packet.get('time')
        if type(t) not in (int, float) or not math.isfinite(t):
            return
        previous = self.reports[-1][0] if self.reports else -math.inf
        if t < previous or (t == previous and packet.get('ready') is not True):
            return
        self.ready = packet.get('ready') is True
        reason = packet.get('reason')
        ref = packet.get('reference')
        height = ref[2] if isinstance(ref, list) and len(ref) >= 3 else None
        scan = None
        if (packet.get('ready') is False and not packet.get('safety_fault')
                and not packet.get('flight_session_fault')
                and type(height) in (int, float) and math.isfinite(height)
                and reason in ('initial_yaw_scan', 'initial_scan_ascent')):
            ascent = reason == 'initial_scan_ascent'
            # The ascent edge can be missed between 5 Hz reports. The *reference*
            # changes at that same edge and is constant while changing altitude.
            if height != self.height or (ascent and not self.ascending):
                self.turn += 1
            self.height, self.ascending = height, ascent
            if not ascent:
                scan = self.turn
        self.reports.append((t, scan))

    def at(self, stamp):
        for t, scan in reversed(self.reports):
            if t <= stamp:
                # Allow one missing 0.2 s report plus one executor tick.
                return scan if stamp-t <= .42 else None
        return None

    def candidate(self, turn, yaw):
        """Unwrap from the last successful integration. Never consume on a failed ray."""
        if turn != self.integrated_turn:
            return yaw, ()
        angle = self.angle + math.remainder(yaw-self.angle, math.tau)
        a, b = self.angle/self.STEP, angle/self.STEP
        lines = (range(math.floor(a)+1, math.floor(b)+1) if b >= a else
                 range(math.ceil(a)-1, math.ceil(b)-1, -1))
        return angle, tuple(i for i in lines if i not in self.used)

    def commit(self, turn, angle, lines):
        if turn != self.integrated_turn:
            self.used.clear()
        self.integrated_turn, self.angle = turn, angle
        # Only the last crossed line gets a measurement. Earlier misses cannot
        # be backfilled by jitter on the return path.
        self.used.update(lines)
