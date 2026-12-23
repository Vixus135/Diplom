"""Run an actual local physics batch, sampling one frame per physics substep."""
import math


def run_pdl_batch(substeps, step_dt, advance, step, record):
    """Call advance(dt, first_in_batch) before each step, then record feedback.

    Callbacks returning False terminate immediately; no fabricated samples
    and no extra step after STOP, HOLD, failure or completed program.
    The trajectory callback updates on each physical step; PDL has its own clock.
    """
    if not isinstance(substeps, int) or not 1 <= substeps <= 1000:
        raise ValueError("invalid physics batch size")
    if not math.isfinite(step_dt) or step_dt <= 0:
        raise ValueError("invalid physics timestep")
    completed = 0
    for i in range(substeps):
        if not advance(step_dt, i == 0):
            break
        frame = step()
        completed += 1
        if not record(frame):
            break
    return completed


PDL_SCAN_PERIOD_S = .002


class PdlScanClock:
    """Schedule VM reads using completed model time, independent of GUI batches.

    Only actual feedback frames are eligible; never interpolate or fabricate a
    WRITE. If steps are slower than the nominal scan period, execute at most
    one scan per completed step and pass its actual elapsed time.
    """
    def __init__(self, period_s=PDL_SCAN_PERIOD_S):
        if not math.isfinite(period_s) or period_s <= 0:
            raise ValueError("invalid PDL scan period")
        self.period_s = period_s
        self.last_scan_s = self.last_frame_s = 0.

    def consume(self, time_s):
        if not math.isfinite(time_s) or time_s < self.last_frame_s-1e-9:
            raise ValueError("PDL feedback clock reversed")
        self.last_frame_s = time_s
        elapsed = time_s-self.last_scan_s
        if elapsed+1e-9 < self.period_s:
            return None
        self.last_scan_s = time_s
        return elapsed
