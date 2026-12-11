# Wrist yaw and roll limits: design, limitations and options

Wrist yaw and roll each cover 310°, from −65° to +245°. The other 50° cannot be reached.
`wrist_angle_tracker.py` decides what the wrist does when the tongs are turned past a limit,
or leave the camera view and come back.

## Current behaviour

**Tongs in view.** The tongs' angle is tracked continuously and clipped to the joint range.
Past a limit the wrist holds. It moves again once the tongs are turned back the same amount.

**Tongs out of view for more than 0.5 s, then back.** The robot cannot see how the tongs
turned while hidden, so it guesses:

- The wrist moves to match the tongs, as at startup.
- Exception: if the wrist was held past a limit and the tongs come back still past it, by at
  most 50° more than before, the wrist keeps holding. Matching the tongs there would swing the
  wrist across its range.

Each guess risks one of two failures:

- **Stuck:** the wrist stays at a limit while the tongs point somewhere reachable. Safe, but
  confusing.
- **Swing:** the wrist moves across its whole range to match the tongs.

## Current limitations

| Limitation | When it happens | Effect | Way out |
| --- | --- | --- | --- |
| Stuck on the + side | Tongs leave view 65° or more past +245°, return pointing straight out | Wrist stays at +245° | Turn the tongs back toward the − side; or hide them and return them turned 50° or more toward the + side; or restart teleop |
| Swing after a gap, past a limit | Wrist held past a limit, tongs return more than 50° further past and point at a reachable angle | Wrist swings to the far end of its range | None needed, but the motion is large |
| Swing after a gap, near a limit | Tongs leave just short of a limit, return just past it | Wrist swings to the far end of its range | None needed, but the motion is large |
| Overshoot memory is capped | Tongs turned more than 180° past a limit | Extra turning is not remembered; on the way back the wrist moves before the tongs reach the limit angle | None |
| Short dropouts are not gaps | Marker lost for less than 0.5 s while the tongs turn more than 45° | Wrist pauses for 3 frames, then assumes the shortest way round | None |
| Fast turns read as glitches | Tongs turn more than 45° in one frame (about 585°/s at 13 Hz) | Wrist pauses for up to 3 frames | None |
| Pitch unchanged | Gripper pointing straight down | Yaw and roll can flip 180° (gimbal lock) | Move slowly near straight down |

## Options to test in the future

| Option | Idea | Fixes | Cost | How to test |
| --- | --- | --- | --- | --- |
| A. Smaller margin | Shrink the 50° margin to 20°, and always hold while the tongs are in the 50° the wrist cannot reach | + side stuck case moves from 65° to 95° past | Swings if the tongs move more than 20° further past while hidden | Turn 90° past each limit, hide the tongs, return them at the same angle (should hold) and pointing straight out (should follow) |
| B. Catch-up after a gap | After a gap, the wrist does not move until the tongs point within about 10° of where the gripper points, then follows | Both stuck and swing after a gap, including the near-limit case | Operator must line the tongs up with the gripper before it moves | Hide and return the tongs at several angles, near and past each limit |
| C. Slow large moves after a gap | Limit wrist speed for the first move after a gap when it is larger than about 90° | Makes any swing slow and visible | Swings still happen; matching takes longer | Trigger the near-limit swing case and time the move |
| D. Limit indicator in the GUI | Show "held at limit, X° past" in the camera window | Operator knows why the wrist is not moving and how far to turn back | Display only, no behaviour change | Drive past each limit and check that the readout matches |
| E. Shorter overshoot memory | Lower `max_wrist_overshoot` from 180° to about 90° | + side stuck case cannot be reached | Turning more than 90° past a limit is not remembered | Turn 120° past a limit and back; note where the wrist resumes |
| F. Tune thresholds | Adjust `max_wrist_step` (45°), `max_wrist_rejections` (3) and `max_wrist_tracking_gap_s` (0.5 s) | Fewer pauses on fast turns or brief dropouts | Looser values let more marker glitches through | Run with `DEX_TELEOP_DEBUG_WRIST=1` and count `glitch rejected` lines during normal use |
| G. Pitch near straight down | Handle the yaw and roll flip near straight down separately | Gimbal-lock flips | Separate piece of work | Point the gripper down and rotate slowly |

B removes the guess entirely, so it looks like the most complete fix, but it changes how
teleop feels after every gap. A is the smallest step. D helps with every option.
