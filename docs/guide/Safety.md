# Safety

> Dharma's safety functions are a **software channel**. They are not certified and must never be
> the only protection of a robot that drives among people.

## Two channels

| Channel      | What                                                                                                      | Stops the robot by                               |
| ------------ | --------------------------------------------------------------------------------------------------------- | ------------------------------------------------ |
| 1 (hardware) | e-stop buttons and, where required, a safety-rated scanner or bumper wired to the drive's safe torque off | cutting the drive, independently of any software |
| 2 (Dharma)   | speed envelope, protective field, watchdogs, latched software e-stop in `control_mux_node`                | publishing zero on `cmd_vel`                     |

Wire channel 1's state to `control/hw_estop` (Bool, true = pressed): while it is pressed the
software e-stop cannot be released, and after the button comes back out an operator still has to
release the software e-stop explicitly. The robot driver must stop on its own command timeout
(the mux respawns if it dies).

`control/hw_estop` is a periodic signal, not an event. Publish it at a fixed rate, not only on
change, at least 4 times per `hw_estop_timeout_sec` (10 Hz for the default 0.5 s; the timeout is
always above 0). Once the first message arrived, silence for `hw_estop_timeout_sec` engages the
e-stop with the reason `hardware e-stop signal lost`, so a dead bridge or a cut cable is noticed.
A bridge that publishes only when the button changes therefore latches the e-stop 0.5 s after any
press or release.

`use_hw_estop` (a `control_mux_node` parameter, false by default) says whether the robot has this
signal. With `use_hw_estop: true` the signal is required from start: no message within one
timeout engages the e-stop too. Set it on every robot with a hardware e-stop wired to the stack.
With `false`, a robot without the signal drives normally, and the timeout applies only once a
first message arrived.

## The pipeline

![Safety pipeline](../diagrams/svg/safety_pipeline.svg)

`control_mux_node` is the **only** publisher of the robot's `cmd_vel`:

1. **Arbitration.** AUTO forwards navigation (`control/nav_cmd_vel`), REMOTE the selected
   operator source (`control/remote/<source>/cmd_vel`, sources `handheld`, `dashboard` by
   default). A silent source gets one zero after its timeout. All timers run on the steady
   clock, so clock jumps and simulated time never disable them.
2. **E-stop latch.** Engaged by `control/estop/engage`, a reason on `control/estop_request`,
   `control/hw_estop` (pressed or silent) or an internal error; reasons accumulate. Zero is published at once and
   streamed while engaged.
3. **Re-arm.** After a release, at start and after switching to a remote source, the source must
   send a few consecutive neutral commands before anything it sends is forwarded: a stick held
   during the release never moves the robot. The follower pauses itself while the e-stop is
   engaged (a sticky pause: `navigation/resume` after the release).
4. **Envelope.** `robot.limits` speeds, `vy = 0` for diff robots, any non-finite axis makes the
   command zero; optionally the [health](Health.md) speed scale.
5. **Protective field** on the 360° `perception/safety_scan`, with one braking model
   `D(v) = v t_r + v² / 2a`:

   - **translation:** the free distance of the footprint along the motion, minus a margin,
     bounds the speed;
   - **rotation:** the free turning angle of the footprint bounds the yaw rate (a long body
     turning next to a wall);
   - **combined motion:** the footprint is checked along the commanded arc until standstill.

   The field is on in AUTO and, by default, in REMOTE (with its own margin). Three options for
   narrow aisles, all off by default
   ([dharma_control](../../src/dharma/navigation/dharma_control/README.md)):
   `field.arc_extension: straight` checks the gap beyond a curved command's stop straight on
   instead of along its arc, `field.remote_creep_speed` lets a REMOTE operator creep closer to an
   obstacle (the person allowance shrinks below that speed), and `field.release_ramp` lets the
   output grow back from the robot's estimated speed at its acceleration after a cut instead of
   at once.

   The operator sees the field in the app: the mux publishes `control/field_view` (2 Hz, only
   while someone listens) with the stop and limited zones of the current command and the safety
   scan's points marked by the zone they are in, and dharma_bridge sends it as the app's field
   layer ([brief](../briefs/lidar-map-field.md)). It is a view for people: the mux decides on
   the scan itself, and a failure of the view never stops or moves the robot.

## The handheld's STOP

The DharmaController app's STOP button reaches the robot through
[dharma_bridge](../../src/dharma/system/dharma_bridge/README.md#e-stop) as the session command
`estop`, sent several times under one id (at 0, 5 and 10 ms, then again until answered). It is a
request to channel 2, not a replacement for channel 1: a handheld without a session (told
`busy`, out of range, the bridge down) cannot stop the robot.

- **Handled first.** The bridge's ingress thread takes the STOP as soon as the datagram arrives,
  before any stick that came with it. It publishes one zero on
  `control/remote/handheld/cmd_vel` and the reason `handheld` on `control/estop_request`, and
  answers "running" at once. The copies of its id are answered, never run again. A STOP that
  calls a driver service waits for the bridge's executor instead (the thread calls no service):
  the driver's `emergency_stop` sent as a robot command, and the STOP itself while the robot's
  own charge task runs. The sticks that come after it wait too, so none goes out before its
  hold.
- **Confirmed by the mux only.** The answer turns positive when `control/status` reports the
  e-stop: the mux's latch now holds the robot. Without that report within 0.2 s the bridge also
  calls `control/estop/engage`; after 1 s it answers negative
  (`e-stop not confirmed by control/status`), and the app shows that the STOP is not confirmed.
  While the robot's own charge task runs, the STOP also calls the driver's `emergency_stop`,
  whose answer is the STOP's ([Known gaps](#known-gaps)).
- **The hold.** From the STOP until `control/status` shows the e-stop, every stick the bridge
  would forward is published as zero (never dropped, so the mux sees a source that is live and
  still). The hold has no timeout; a negative answer does not end it. It ends when the e-stop is
  shown (the latch takes over), when the session ends (the bridge publishes one zero), or when
  `estop_release` answers `e-stop was not engaged`: the STOP never latched and the operator
  released it on purpose.
- **Release.** `estop_release` releases only the e-stop the handheld engaged, through
  `control/estop/release`; every source must re-arm afterwards.

If the bridge's ingress thread fails, the bridge logs it and reads the socket on its 10 ms timer
as before; the single zero 0.3 s after the last stick never depended on the thread. If the
bridge stops altogether, the mux zeroes the handheld's source 0.3 s after its last command.

## Fail-safe sensing

A scan that says nothing is never read as free:

- perception publishes every sector **BLOCKED** when the LiDAR is blind (too few points, an
  empty quarter), its TF is missing, processing failed or no cloud arrived;
- the mux accepts a safety scan only in the base frame with full coverage and a fresh stamp;
  otherwise the field is **STALE**; any blocked or NaN sector makes it **BLIND**;
- AUTO: STALE or a fully BLIND scan gives zero; with some sectors without data, the sectors it
  sees limit AUTO as usual and a command whose braking arc would take the body into a sector
  without data gives zero
  ([dharma_control](../../src/dharma/navigation/dharma_control/README.md#pipeline)).
  REMOTE: the fastest point of the body is capped at a creep
  speed (`field.remote_degraded_speed`, 0.15 m/s); obstacles in the sectors it sees still limit
  it (with `field.in_remote`), sectors without data do not: a blind or stale scan slows REMOTE
  and never freezes it, because the operator watches the robot (owner, 2026-12-09). With
  `field.remote_unseen_hold: true` a sector without fresh data counts as blocked instead: the
  robot translates only toward the sectors it sees, turns in place only while no corner of the
  body swings into such a sector, and does not move at all on a stale or fully blind scan;
- REMOTE obstacle avoidance is a per-robot switch: `field.in_remote` of `control_mux_node`
  (default true, set in the robot's `stack.yaml`, changeable while the mux runs). Set
  it to false only on robots without rear coverage, which could otherwise not back up or turn in
  REMOTE. Off, REMOTE ignores the safety scan (obstacles and sectors without data); the e-stop
  and the speed limits stay, a stale or blind scan still caps the creep speed, and AUTO is
  unchanged. Every change is logged as a warning, and while it is off `diagnostics` carries
  `control_mux: remote obstacle avoidance` at WARN once a second. The handheld can switch it for
  its session with the bridge command `remote_avoidance`, and the bridge sets the value from
  before back when the session ends
  ([dharma_bridge](../../src/dharma/system/dharma_bridge/README.md#remote-obstacle-avoidance));
- an exception in any mux callback engages the e-stop; on shutdown it publishes zero;
- [health](Health.md) reports a `STALE` field as an error on `state:control` but does not lower
  its speed scale for it: the mux has already acted on the stale scan (AUTO and REMOTE with
  `field.in_remote` stop, REMOTE without it creeps), and a health scale of 0 would hold the robot
  up to a second after the scans are good again. A `BLIND` field still asks health for 0.

## Navigation's own guards

Before the mux, the follower already stops for stale TF (`TF_STARTING`, `TF_STALE`,
`TF_CLOCK`), stale or blind scans, stale avoidance and emergencies, with a zero command every
tick; its motion guard limits every command along its direction with the 360° scan and the same
braking model. See [Navigation](Navigation.md).

## Known gaps

- **Near-field blind zone:** a Mid-360 sees down to −7°; mounted 0.53 m high it sees a 10 cm
  object only beyond about 3.5 m. Perception remembers objects it saw, but one that appears
  inside the zone is not seen. Use a pitched mount or a near-field sensor where this matters.
- **Negative obstacles** (stairs down, platform edges) are not detected.
- The scan is not deskewed (up to `v · 0.1 s` of distortion): the field margins must cover it.
- The limits are only as good as the measured `max_decel` and `reaction_time`
  ([Robot Profile](Robot-Profile.md#measure-the-braking-limits)).
- **The robot's own auto-charge** (the S10's docking, charging and exit) runs outside this
  pipeline: while `charge_state` is not `idle` the driver forwards no command and dharma_bridge
  stands down ([Driver Contract](Driver-Contract.md#services)), so Dharma's e-stop does not stop
  the robot then. The driver's `emergency_stop` and the hardware e-stop do, and the handheld's
  e-stop calls `emergency_stop` too then (it ends the task); the vendor's task stops for the
  obstacles it sees by itself. Keep people out of the dock's room.

The manual's safety case lists every hazard, its mitigation and the test that verifies it.
