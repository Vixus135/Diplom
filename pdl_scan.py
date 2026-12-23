"""Run an actual local physics batch, sampling one frame per physics substep."""
import math


def run_pdl_batch(substeps, step_dt, advance, step, record):
    """Call advance(dt, first_in_batch) before each step, then record feedback.

    Callbacks returning False terminate immediately; no fabricated samples
    and no extra step after STOP, HOLD, failure or completed program.
    The trajectory command cadence can remain at the outer GUI batch rate.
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
