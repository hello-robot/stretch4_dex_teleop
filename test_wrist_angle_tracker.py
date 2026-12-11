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


def hide_and_return(tracker, angle_deg):
    """Marker out of view for a second, back at angle_deg (any wrapping)."""
    return np.rad2deg(tracker.update(np.deg2rad(angle_deg), tracker.last_time + 1.0))


@pytest.mark.parametrize('back_at', [60.0, 120.0, 180.0, 190.0, 200.0,
                                     230.0, 245.0, -30.0, -65.0])
def test_gap_starts_again_from_absolute_angle(back_at):
    tracker = make_tracker()
    run(tracker, [10.0, 10.0])
    assert hide_and_return(tracker, back_at) == pytest.approx(back_at)
    assert tracker.overshoot() == pytest.approx(0.0)


def test_gap_in_unreachable_band_goes_to_nearest_limit():
    tracker = make_tracker()
    run(tracker, [10.0, 10.0])
    assert hide_and_return(tracker, 255.0) == pytest.approx(245.0)
    assert hide_and_return(tracker, 10.0) == pytest.approx(10.0)
    assert hide_and_return(tracker, -75.0) == pytest.approx(-65.0)
    assert hide_and_return(tracker, 0.0) == pytest.approx(0.0)


@pytest.mark.parametrize('back_at', [0.0, 30.0, 60.0, 100.0])
def test_gap_just_past_upper_limit_resumes_at_everyday_angles(back_at):
    tracker = make_tracker()
    run(tracker, sweep(200.0, 255.0))           # 10 deg past 245
    assert hide_and_return(tracker, back_at) == pytest.approx(back_at)


def test_gap_while_past_limit_keeps_holding_if_still_past():
    tracker = make_tracker()
    run(tracker, sweep(0.0, -215.0))            # 150 deg past -65
    # Tongs back at the same angle: -215 reads as 145, which is in range,
    # but the joint keeps holding at -65.
    assert hide_and_return(tracker, -215.0) == pytest.approx(-65.0)
    assert np.rad2deg(tracker.overshoot()) == pytest.approx(150.0)


def test_gap_while_past_limit_resumes_if_back_in_range():
    tracker = make_tracker()
    run(tracker, sweep(0.0, -215.0))            # 150 deg past -65
    assert hide_and_return(tracker, 0.0) == pytest.approx(0.0)
    assert tracker.overshoot() == pytest.approx(0.0)


def test_gap_past_upper_limit_does_not_swing_to_lower():
    tracker = make_tracker()
    run(tracker, sweep(200.0, 285.0))           # 40 deg past 245
    # 285 reads as -75, nearer -65 than 245, but the joint keeps holding.
    assert hide_and_return(tracker, 285.0) == pytest.approx(245.0)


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
