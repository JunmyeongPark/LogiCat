"""learning/approach_stop.py: converge-then-close rule with a minimum travel from the start pose."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "learning"))
from approach_stop import ApproachStop  # noqa: E402

START = np.array([0.0, -0.52, 0.46, 0.78])


def run(stop, poses):
    for k, q in enumerate(poses):
        r = stop.update(q)
        if r:
            return k, r
    return None, None


def test_still_at_start_is_not_converged():
    # policy hesitates at the start pose: perfectly still, but has not travelled
    k, r = run(ApproachStop(START, max_steps=1000), [START] * 50)
    assert r is None


def test_small_wobble_near_start_is_not_converged():
    poses = [START + 0.05 * np.sin(k / 3) * np.array([1, 0, 0, 0]) for k in range(60)]
    assert run(ApproachStop(START, max_steps=1000), poses)[1] is None


def test_converges_after_reaching_the_object():
    goal = START + np.array([0.3, 0.25, -0.2, 0.1])
    approach = [START + (goal - START) * k / 20 for k in range(21)]
    k, r = run(ApproachStop(START), approach + [goal] * 10)
    assert r == "converged"
    assert 20 <= k <= 24  # once the last approach steps (0.015 rad each) and the goal fit inside settle


def test_slow_but_moving_is_not_converged():
    # still creeping 0.03 rad per step: spread over the window exceeds settle
    poses = [START + np.array([0.03 * k, 0, 0, 0]) for k in range(40)]
    assert run(ApproachStop(START, max_steps=1000), poses)[1] is None


def test_timeout():
    k, r = run(ApproachStop(START, max_steps=30), [START] * 100)
    assert (k, r) == (29, "timeout")
