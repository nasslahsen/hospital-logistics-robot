"""The person guard's decisions, without ROS: a robot on a straight corridor at 0.4 m/s, scans at 10 Hz."""
import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "09_simulation-ros2/robot_logistique_sim/scripts/garde_personne.py"
spec = importlib.util.spec_from_file_location("garde_personne", SCRIPT)
g = importlib.util.module_from_spec(spec)
spec.loader.exec_module(g)

ROUTE = np.column_stack([np.arange(0, 12, 0.1), np.zeros(120)])


def person(x, y):
    a = np.linspace(math.pi / 2, 3 * math.pi / 2, 15)
    return np.column_stack([x + 0.2 * np.cos(a), y + 0.2 * np.sin(a)])


def drive(where, seconds, speed=0.4, turn=0.0):
    """`where(t)` gives the points seen. Returns the guard and t, x, v, w at each 20 ms."""
    guard, x, v, log = g.Garde(), 0.0, speed, []
    guard.vitesse_max = speed
    for k in range(int(seconds / 0.02)):
        t = k * 0.02
        if k % 5 == 0:
            forget = guard.voir(t, where(t), ROUTE, (x, 0.0, 0.0), v)
            if forget is not None:
                log.append("forgot")
        v, w = guard.filtrer(0.02, speed, turn)
        x += v * 0.02
        log.append((t, x, v, w))
    return guard, log


@pytest.mark.parametrize("gap", [1.5, 1.0, 0.6])
def test_stops_short_waits_and_leaves(gap):
    x = 0.35 + gap + 0.2
    inside = lambda t: person(x, max(0.0, 0.67 - 0.4 * t) if t < 7 else 0.4 * (t - 7))
    _, log = drive(inside, 16, turn=0.2)
    stopped = [r for r in log if 4 < r[0] < 7]
    assert all(r[2] == 0 and r[3] == 0 for r in stopped)  # no creeping, no turning
    assert x - 0.2 - 0.35 - stopped[0][1] > 0.2            # distance left to the person
    speeds = np.array([r[2] for r in log])
    assert np.abs(np.diff(speeds)).max() / 0.02 < 0.6      # no emergency braking
    assert log[-1][2] > 0.3                                # it has left again


def test_ignores_someone_outside_its_path():
    _, log = drive(lambda t: person(2.0, 1.2), 3)
    assert all(r[2] == pytest.approx(0.4) for r in log)


def test_an_object_that_stays_is_handed_to_the_planner():
    _, log = drive(lambda t: person(1.6, 0.0), 17)
    assert "forgot" in log


def test_watched_length_grows_with_speed():
    lengths = [g.longueur_bande(v) for v in (0.3, 0.8, 1.0)]
    assert lengths == sorted(lengths) and lengths[-1] > 2.8
