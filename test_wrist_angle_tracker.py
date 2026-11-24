import numpy as np
import pytest

from wrist_angle_tracker import WristAngleTracker

LOWER = np.deg2rad(-65.0)
UPPER = np.deg2rad(245.0)
DT = 1.0 / 13.0


def make_tracker():
    return WristAngleTracker(LOWER, UPPER,
                             max_step=np.deg2rad(45.0),
                             max_overshoot=np.deg2rad(180.0),
                             max_gap_s=0.5,
                             max_rejections=3)


def run(tracker, angles_deg, t0=0.0):
    """Feed operator angles (unwrapped, degrees) one frame apart and return
    the commands in degrees."""
    commands = []
    for i, angle in enumerate(angles_deg):
        commands.append(np.rad2deg(tracker.update(np.deg2rad(angle), t0 + i * DT)))
    return np.array(commands)


def sweep(start, stop, step=5.0):
    return list(np.arange(start, stop + np.sign(stop - start) * 1e-9, np.sign(stop - start) * step))


def test_tracks_within_range():
    tracker = make_tracker()
    angles = sweep(0.0, 200.0)
    assert run(tracker, angles) == pytest.approx(angles)


@pytest.mark.parametrize('limit, beyond', [(245.0, 400.0), (-65.0, -220.0)])
def test_holds_at_limit_until_turned_back(limit, beyond):
    tracker = make_tracker()
    start = 100.0
    out = run(tracker, sweep(start, beyond))
    # Never wraps to the far limit; holds once the limit is reached.
    assert out.min() >= -65.0 - 1e-6 and out.max() <= 245.0 + 1e-6
    assert out[-1] == pytest.approx(limit)

    back = sweep(beyond, start)
    out = run(tracker, back, t0=1000.0 * DT)
    for angle, command in zip(back, out):
        expected = min(245.0, max(-65.0, angle))
        assert command == pytest.approx(expected)


def test_single_glitch_frame_is_ignored():
    tracker = make_tracker()
    out = run(tracker, [200.0, 205.0, 205.0 + 300.0, 210.0, 212.0])
    assert out == pytest.approx([200.0, 205.0, 205.0, 210.0, 212.0])


def test_persistent_jump_is_accepted():
    tracker = make_tracker()
    out = run(tracker, [0.0, 90.0, 90.0, 90.0, 92.0])
    assert out[1] == pytest.approx(0.0)
    assert out[-1] == pytest.approx(92.0)


def test_gap_accepts_large_jump_on_nearest_branch():
    tracker = make_tracker()
    run(tracker, [200.0, 240.0])
    # Marker hidden for a second while the tongs turn to 300 (in the
    # unreachable band): the joint holds at the upper limit, not -65.
    command = np.rad2deg(tracker.update(np.deg2rad(300.0), 1.0 + DT))
    assert command == pytest.approx(245.0)


@pytest.mark.parametrize('raw, expected', [(100.0, 100.0), (-100.0, 245.0),
                                           (-80.0, -65.0), (200.0, 200.0),
                                           (-60.0, -60.0)])
def test_first_reading(raw, expected):
    tracker = make_tracker()
    assert np.rad2deg(tracker.update(np.deg2rad(raw), 0.0)) == pytest.approx(expected)


def test_overshoot_is_bounded():
    tracker = make_tracker()
    run(tracker, sweep(200.0, 245.0 + 500.0))
    assert np.rad2deg(tracker.overshoot()) == pytest.approx(180.0)
