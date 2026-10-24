"""obstacle_avoidance_node: a reactive avoidance policy on perception/sector_scan."""

from visualization_msgs.msg import MarkerArray

from dharma_interfaces.msg import AvoidanceCommand, SectorScan
from dharma_navigation.core.avoidance import POLICIES
from dharma_navigation.core.config.avoidance import AvoidanceConfig
from dharma_navigation.utils.conversions import avoidance_msg, scan_data
from dharma_navigation.utils.markers import avoidance_markers
from dharma_utils.ros import COMMAND, SENSOR, DharmaNode, run
from dharma_utils.ros.time import monotonic


class ObstacleAvoidanceNode(DharmaNode):
    """Turn every sector scan into an AvoidanceCommand (navigation/avoidance)."""

    def __init__(self, **kwargs):
        super().__init__('obstacle_avoidance_node', **kwargs)
        self.config = self.declare_config(AvoidanceConfig)
        self.robot = self.declare_robot()  # declares the shared robot.* parameters
        self.policy = self.build()
        self.config.on_change(lambda old, new: self.rebuild())
        self.avoidance_pub = self.create_publisher(
            AvoidanceCommand, 'navigation/avoidance', COMMAND
        )
        self.markers_pub = self.create_publisher(MarkerArray, 'navigation/avoidance_markers', 1)
        self.create_subscription(SectorScan, 'perception/sector_scan', self.on_scan, SENSOR)
        self.last_scan = monotonic()
        self.every(1.0, self.watchdog, steady=True)

    def watchdog(self):
        """Warn while no sector scan arrives (the follower stops on stale avoidance)."""
        silent = monotonic() - self.last_scan
        if silent > 1.0:
            self.log.warning('no perception/sector_scan', silent_sec=silent, throttle=10.0)

    def build(self):
        """Return the configured policy."""
        cfg = self.config.value
        return POLICIES.create(cfg.policy, cfg.shared, cfg.policy_config())

    def rebuild(self):
        """Apply new parameters."""
        self.policy = self.build()
        self.log.info('avoidance configured', policy=self.config.policy)

    def on_scan(self, msg: SectorScan):
        """Run one avoidance update and publish it."""
        self.last_scan = monotonic()
        out = self.policy.update(scan_data(msg))
        self.avoidance_pub.publish(avoidance_msg(out, msg.header))
        if self.config.markers:
            shared = self.config.shared
            markers = avoidance_markers(
                msg.header, out, shared.emergency_distance, shared.emergency_cone_deg
            )
            self.markers_pub.publish(markers)


def main(args=None):
    """Run the node."""
    run(ObstacleAvoidanceNode, args=args)


if __name__ == '__main__':
    main()
