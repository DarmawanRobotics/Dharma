"""The same stack on the simulated robot of dharma_sim (odometry external), no hardware."""

# ros2 launch robot_bringup sim.launch.py rviz:=true
# ros2 launch robot_bringup sim.launch.py scenario:=person_crossing
# ros2 topic pub --once /sim/obstacles geometry_msgs/msg/PoseArray \
#     "{poses: [{position: {x: 2.0, y: -3.0}}]}"
# dharma_sim's config/stack.yaml adapts the stack to the simulator; config/sim.yaml overrides it.

from __future__ import annotations

from dharma_bringup.launch import sim


def generate_launch_description():
    """Return dharma_sim and the stack against it."""
    return sim('robot_bringup')
