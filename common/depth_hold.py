"""depth_hold.py - keeps the ROV at the depth where the operator stopped diving.

Input: depth in metres (positive down) from the pressure sensor.
Output: extra percent for each VERTICAL thruster (t5..t8), positive = push up.
THE GAINS ARE STARTING VALUES, NOT TUNED ON THE REAL VEHICLE.
"""
KP = 120.0          # percent per metre of error
KI = 15.0           # percent per metre-second
KD = 80.0           # percent per metre/second
I_LIMIT = 30.0
OUT_LIMIT = 60.0
DEADBAND = 3.0      # the firmware treats smaller demands as zero anyway
MIN_DEPTH = 0.2     # never try to hold right at the surface
FILTER = 0.3        # low-pass on the noisy pressure reading (0..1, smaller = smoother)
STALE_S = 0.5       # no new reading for this long -> stop holding


class DepthHold:
    def __init__(self):
        self.reset()

    def reset(self):
        self.target = None
        self.depth = None
        self.speed = 0.0
        self.integral = 0.0
        self.t = None
        self.out = 0.0

    def update(self, depth, now):
        """Call at the control rate with the newest reading. Returns percent (up positive)."""
        if self.t is not None and now - self.t > STALE_S:
            self.reset()
        if self.depth is None:
            self.depth, self.t = depth, now
            self.target = max(MIN_DEPTH, depth)
            return 0.0
        dt = now - self.t
        if dt <= 0:
            return self.out
        new = self.depth + FILTER * (depth - self.depth)
        self.speed += FILTER * ((new - self.depth) / dt - self.speed)
        self.depth, self.t = new, now
        error = new - self.target                          # positive = too deep
        self.integral = max(-I_LIMIT, min(I_LIMIT, self.integral + KI * error * dt))
        u = KP * error + self.integral + KD * self.speed
        u = max(-OUT_LIMIT, min(OUT_LIMIT, u))
        self.out = 0.0 if abs(u) < DEADBAND else u
        return self.out
