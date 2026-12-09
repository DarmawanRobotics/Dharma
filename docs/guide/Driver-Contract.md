# Driver Contract

Version 1 (2026-12-08). The one interface every robot driver (`<robot>_ros2`) gives Dharma.
Dharma, [dharma_bridge](../../src/dharma/system/dharma_bridge) and the DharmaController app know
only this interface; the vendor's SDK, protocol and quirks stay inside the driver. A new robot
needs a driver that meets it, nothing else in the stack changes
([New Robot](New-Robot.md#4-the-vendor-workspace)).

## Who runs what

- The robot's **motion computer** runs the vendor's locomotion (and the vendor's auto-charge,
  where the robot has one).
- The robot's **user computer** runs the driver, the sensor drivers and Dharma.
- The vendor's own navigation, remote and app bridge are **disabled**. DharmaController talks to
  dharma_bridge only, never to the vendor; the driver is the only SDK client that commands the
  robot.
- Every robot keeps its **hardware e-stop**, independent of any software: wire its state to
  `control/hw_estop` ([Safety](Safety.md)).

## Known drivers

| Robot           | Driver                                                     | ROS 2  |
| --------------- | ---------------------------------------------------------- | ------ |
| Genisom L1W     | [l1w_ros2](https://github.com/DarmawanRobotics/l1w_ros2)   | Humble |
| DEEP Lynx S10   | [s10_ros2](https://github.com/DarmawanRobotics/s10_ros2)   | Jazzy  |
| DEEP Lynx M20 S | [m20s_ros2](https://github.com/DarmawanRobotics/m20s_ros2) | Jazzy  |

## Topics

All names are relative to the driver namespace `<ns>` (`robot.driver.namespace` of the
[robot profile](Robot-Profile.md)).

| Name           | Type                              | Dir | Required                     | Rules                                                                                                                                                                                                                                                                                                                    |
| -------------- | --------------------------------- | --- | ---------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `cmd_vel`      | `geometry_msgs/Twist`             | sub | yes                          | body frame (+x forward, +y left, +z yaw CCW), m/s and rad/s; clamped to the driver's limits; no new message for `cmd_timeout` (default 0.5 s): the robot is commanded to zero; ignored while the driver does not hold control                                                                                            |
| `odom`         | `nav_msgs/Odometry`               | pub | yes                          | `header.frame_id` = `odom_frame` (default `odom`), `child_frame_id` = `base_frame` (default `base_link`); twist in the body frame; pose from the SDK or integrated from its velocities; covariances set (not all zero); at least 20 Hz; no TF unless `publish_tf: true` (default false: the estimator owns odom -> base) |
| `imu`          | `sensor_msgs/Imu`                 | pub | yes, if the robot has one    | frame `imu_link` (or the vendor's, in the URDF); at least 50 Hz                                                                                                                                                                                                                                                          |
| `battery`      | `sensor_msgs/BatteryState`        | pub | yes                          | 1 Hz; `percentage` 0..1 (NaN unknown), `voltage`, `current`, `power_supply_status` (CHARGING while on the dock), `present`                                                                                                                                                                                               |
| `joint_states` | `sensor_msgs/JointState`          | pub | if the robot has joints      | names match the URDF                                                                                                                                                                                                                                                                                                     |
| `diagnostics`  | `diagnostic_msgs/DiagnosticArray` | pub | yes                          | 1 Hz; one status named `<ns>/driver`; level ERROR when the link to the robot is lost or a fault is active, WARN when control is not held; keys: `connected` (true/false), `control` (held/not held), `mode` (vendor mode text), `faults` (text, empty when none), `model`, `firmware`                                    |
| `charge_state` | `std_msgs/String`                 | pub | if the robot has auto-charge | latched (transient local); one of `idle`, `docking`, `charging`, `line_charging`, `undocking`, `error`; `charging` means on the dock (dock localization takes it for the robot on its pile), `line_charging` charging by cable                                                                                           |

## Services

Every service is a `std_srvs/Trigger`. A refused call answers `success: false` with a `message`
that says why (no link, no control, wrong state).

| Name             | Required       | Meaning                                                                                                                                                       |
| ---------------- | -------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `stand_up`       | yes (legged)   | stand, ready for `cmd_vel` (the driver does every vendor step: mode, stand, gait)                                                                             |
| `sit_down`       | yes (legged)   | lie down or sit, motors safe                                                                                                                                  |
| `emergency_stop` | yes            | soft stop now; always accepted, even without control                                                                                                          |
| `control_right`  | yes            | take motion control from the vendor remote (where the vendor has one)                                                                                         |
| `dock`, `undock` | if auto-charge | start the vendor's auto-charge, leave the dock                                                                                                                |
| others           | optional       | robot-specific (gaits, speed gears, ...); listed in the robot folder's `stack.yaml` as `bridge_node` `commands.robot_commands` so DharmaController shows them |

`emergency_stop` is a soft stop through the vendor SDK. It does not replace the hardware e-stop.

`dock` hands the robot to the vendor's auto-charge until `charge_state` is `idle` again. The
vendor's task drives then, and anything else that moves the robot breaks it: the driver forwards
no `cmd_vel` (zeros neither), takes no control and refuses the other motion services, while
`emergency_stop` and `undock` always pass (s10_ros2 also waits a few seconds after `idle`).
dharma_bridge stands down for that time when its `drive.charge_state_topic` names the topic, and
the handheld's `estop` then calls `emergency_stop` too
([dharma_bridge, Charging](../../src/dharma/system/dharma_bridge/README.md#charging)).

With auto-charge, `docking_node` docks at the site's charging point through `dock` and `undock`
(its `hooks.start_charge` and `hooks.stop_charge` in the robot folder's `stack.yaml`) and follows
`charge_state`: after `dock` it sends no command until the robot reports `charging`, and after
`undock` until it reports `idle` again ([Navigation](Navigation.md#docking-at-a-charging-point)).
`dock` must answer within `hooks.timeout_sec` (accepted or refused, with the reason) and leave
the motion to the vendor's program; `charge_state` must leave `idle` within
`charging_point.program_start_sec` (20 s) of an accepted `dock`.

dharma_localization follows `charge_state` too when its `dock.enabled` is set: `charging` for
`dock.settle_sec` with the odometry still is the robot resting on its charging pile, the site's
docked pose ([Localization](Localization.md#on-the-dock)). So `charging` must mean the pile, and
charging by cable is `line_charging`: the bridge and docking_node take it for a charge task
(sticks dropped, docking refused until it is unplugged), localization for a robot away from the
pile. s10_ros2 reports the S10's `Charge` 6 (cable) as `line_charging`; a version from before
reported it as `charging`, and with that driver a robot on a cable looks docked to localization:
it is put on the docked pose, at a site without one the map starts at the cable and the cable
spot is recorded as the docked pose, and a localized robot within 3 m of the docked pose is
pulled onto it. Update the driver before `dock.enabled`, or charge by cable only while Dharma
is stopped. The odometry must keep flowing while the robot lies on the pile.

DharmaController calls a driver service through dharma_bridge only, as the command
`robot_command {name}`, and only for a name in `commands.robot_commands` of `bridge_node`
(the robot folder's `stack.yaml`, the bridge's `params_file`):

```yaml
/**/bridge_node:
  ros__parameters:
    commands.robot_commands: [stand_up, sit_down, emergency_stop, control_right]
```

The bridge calls `<ns>/<name>` and answers with the service's `success` and `message`
([dharma_bridge, Robot commands](../../src/dharma/system/dharma_bridge/README.md#robot-commands)).
A listed `emergency_stop` also requests Dharma's own e-stop (`control/estop_request`) first: the
driver's soft stop is added to Dharma's e-stop, never used in its place.

## Behaviour

- **Start without the robot**: wait, log once, publish `diagnostics` (`connected` false); no crash.
- **Link lost** (no state for 1 s): command zero, diagnostics ERROR, reconnect by itself.
- **No motion of its own**: only `cmd_vel` and the services move the robot.
- **Shutdown** (SIGINT or SIGTERM): send zero (none while the vendor's auto-charge runs, see
  `dock` above), release control, exit within 2 s.
- **One control connection**: the driver is the only SDK client that commands.

## Parameters

Common names, so every driver is configured the same way: `robot_ip`, `cmd_timeout`,
`control_frequency`, `odom_frame`, `base_frame`, `publish_tf`, `max_vx`, `max_vy`, `max_wz`
(the driver's clamp).

## Checking a driver

On the running robot, with ROS and the driver up:

```bash
python3 scripts/check_driver.py --namespace <ns>                     # exit 0: the driver meets the contract
python3 scripts/check_driver.py --namespace <ns> --no-motion-check   # publish nothing on cmd_vel
```

[`scripts/check_driver.py`](../../scripts/check_driver.py) prints one row per check and exits 1
when any fails:

- every required topic present with its type, `odom` at 20 Hz or more, `imu` (when present) at
  50 Hz or more, `battery` and `diagnostics` at about 1 Hz (`--timeout`, default 5 s, is the
  sampling time);
- the diagnostics status `<ns>/driver` with the keys `connected`, `control`, `mode` and `faults`
  (a missing `model` or `firmware` is a warning);
- `stand_up`, `sit_down`, `emergency_stop` and `control_right` present as `std_srvs/srv/Trigger`,
  and `dock` and `undock` too when the driver publishes `charge_state`;
- `cmd_timeout` honoured: the script publishes exactly **one zero** Twist on `cmd_vel`, waits past
  `cmd_timeout` and checks on `odom` that the robot is at rest. It never sends a non-zero command,
  so the check does not move the robot. Stop the Dharma stack first: while anything else
  publishes on `cmd_vel` (`control_mux_node`, a teleop) the check is skipped.
