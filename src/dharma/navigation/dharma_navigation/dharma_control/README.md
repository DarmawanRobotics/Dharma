# dharma_control

Control mux: the one node allowed to publish the robot's `cmd_vel`. It arbitrates navigation
(`auto`) and the operator (`remote`: handheld or dashboard), applies the speed envelope and the
protective field (speed and separation monitoring on `perception/safety_scan`) and holds a
latched software e-stop.

## Nodes

| Node | Purpose |
|---|---|
| `control_mux_node` | auto/remote arbitration, timeouts, speed envelope, protective field, e-stop |

- **Arbitration.** AUTO passes `bridge/nav_cmd_vel`, REMOTE passes `bridge/remote_cmd_vel` and
  pauses navigation. The robot gets zero as soon as the active source goes silent
  (`nav_timeout_sec`, `remote_timeout_sec`).
- **Speed envelope.** Nothing may command more than `max_vx`, `max_vy`, `max_wz`; non-finite
  commands are dropped as zero.
- **Protective field.** In AUTO (and in REMOTE with `field_in_remote`), every command is limited
  to a speed that still stops `field.margin` before the nearest obstacle in the swept path, in any
  direction: v·t + v²/2a ≤ clearance − margin. No fresh 360° scan, no autonomous motion.
- **E-stop.** Once engaged, only zero reaches the robot until it is released explicitly.

## Topics and services

| Interface | Type | |
|---|---|---|
| `cmd_vel` | `geometry_msgs/Twist` | out: the robot's command, remapped to its driver |
| `bridge/nav_cmd_vel`, `bridge/remote_cmd_vel` | `geometry_msgs/Twist` | in: navigation, operator |
| `perception/safety_scan` | `dharma_interfaces/SectorScan` | in: the protective field |
| `bridge/estop_request` | `std_msgs/String` | in: any node engages the e-stop, with a reason |
| `bridge/mode` | `std_msgs/String`, latched | `auto` or `remote` |
| `bridge/estop_engaged`, `bridge/estop_reason` | `std_msgs/Bool`, `std_msgs/String`, latched | |
| `bridge/protective_field` | `std_msgs/String`, latched | `clear`, `limited`, `stop`, `stale`, `off` |
| `bridge/set_mode` | `dharma_interfaces/SetMode` | switch between AUTO and REMOTE |
| `bridge/estop` | `std_srvs/SetBool` | `true` engages, `false` releases |

## Launch

```bash
ros2 launch dharma_control control.launch.py params_file:=<yaml>
```

Parameters and their defaults: [config/control_params.yaml](config/control_params.yaml). Measure
`field.max_decel` and `field.reaction_time` on the robot before it drives on its own.
