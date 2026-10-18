# dharma_control

Control mux: the one node allowed to publish the robot's `cmd_vel`. It arbitrates navigation
(`auto`) and the handheld (`remote`), applies the speed envelope and the protective field (speed
and separation monitoring on `perception/safety_scan`) and holds a latched software e-stop.

## Nodes

| Node | Purpose |
|---|---|
| `control_mux_node` | auto/remote arbitration, timeouts, speed envelope, protective field, e-stop |

## Launch

```bash
ros2 launch dharma_control control.launch.py params_file:=<yaml>
```

Parameters and their defaults: `config/control_params.yaml`.
