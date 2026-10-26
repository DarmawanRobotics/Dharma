"""
sim_robot_node: a software-in-the-loop robot for the Dharma stack (no Gazebo, no GPU).

It stands in for the robot driver, the Livox Mid-360 and FAST-LIO: it consumes /<ns>/cmd_vel
and publishes /<ns>/odom, /<ns>/battery, /Odometry with TF camera_init -> body,
/cloud_registered_body, the IMU and the URDF transforms base_link -> livox_frame ->
livox_imu_frame. Odometry drifts, sensors are late (stamp = t - latency) and may drop out, as
a scenario says. While localization/status is NONE it sends /initialpose at the true pose,
as a tag in view would. sim/obstacles drops people or boxes into the world, sim/collision
latches true on contact (the body stops) and sim/inspect answers the stop-point hook. A tag
camera publishes the dock tag it sees as TF base_link -> tag (camera.*), and sim/sit,
sim/stand, sim/charge/start and sim/charge/stop are the dock services of a robot driver.
"""

from __future__ import annotations

from geometry_msgs.msg import PoseArray, PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, Imu, PointCloud2
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from dharma_interfaces.msg import LocalizationStatus
from dharma_sim.core.config import SimConfig
from dharma_sim.core.odometry import lio_transform, point_velocity
from dharma_sim.core.scenario import Scenario, load_scenario
from dharma_sim.core.simulation import Simulation
from dharma_sim.core.world import World
from dharma_sim.utils import conversions as conv
from dharma_sim.utils.files import scenario_file, world_file
from dharma_utils.math import make_transform
from dharma_utils.ros import LATCHED, DharmaNode, run
from dharma_utils.ros.pointcloud import xyz_cloud
from dharma_utils.ros.time import to_stamp

LIO_ODOMETRY_TOPIC = '/Odometry'  # FAST-LIO's outputs
LIO_CLOUD_TOPIC = '/cloud_registered_body'


class SimRobotNode(DharmaNode):
    """Kinematic robot with a ray-cast Mid-360 and drifting LiDAR-inertial odometry."""

    def __init__(self, **kwargs):
        super().__init__('sim_robot_node', **kwargs)
        self.live = self.declare_config(SimConfig)
        self.robot = self.declare_robot().value
        world_path = world_file(self.live.world_file)
        world = World.from_yaml(world_path)
        path = scenario_file(self.live.scenario_file)
        scenario = load_scenario(path) if path else Scenario()
        self.sim = Simulation(self.live.value, self.robot, world, scenario)
        self.cfg = cfg = self.sim.config
        self.frames = self.robot.frames
        self.base_imu = make_transform(cfg.lidar.imu_in_base)
        self.localization: int | None = None  # LocalizationStatus.state, None: never heard
        self._collision_sent: bool | None = None
        self._create_interfaces(cfg)
        self._publish_static()
        self._create_timers(cfg)
        self.log.info(
            'sim ready', world=world_path, scenario=path or 'none', seed=cfg.seed,
            walls=len(world.segments), pillars=len(world.circles), start=str(world.start),
        )  # fmt: skip

    def _create_interfaces(self, cfg: SimConfig):
        ns = cfg.robot_ns.strip('/')
        driver = (lambda name: f'/{ns}/{name}') if ns else (lambda name: name)
        self._lio_pub = self.create_publisher(Odometry, LIO_ODOMETRY_TOPIC, 20)
        self._cloud_pub = self.create_publisher(PointCloud2, LIO_CLOUD_TOPIC, 5)
        self._imu_pub = self.create_publisher(Imu, cfg.imu_topic, 50)
        self._odom_pub = self.create_publisher(Odometry, driver('odom'), 20)
        self._battery_pub = self.create_publisher(BatteryState, driver('battery'), 5)
        self._truth_pub = self.create_publisher(PoseStamped, 'sim/ground_truth', 10)
        self._collision_pub = self.latched(Bool, 'sim/collision')
        self._initial_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.create_subscription(Twist, driver('cmd_vel'), self.on_cmd, 10)
        self.create_subscription(PoseArray, 'sim/obstacles', self.on_obstacles, 10)
        self.create_subscription(
            LocalizationStatus, 'localization/status', self.on_localization, LATCHED
        )
        self.create_service(Trigger, 'sim/inspect', self.on_inspect)
        station = self.sim.station
        for name, action in (('sit', station.sit), ('stand', station.stand),
                             ('charge/start', lambda: station.start_charge(self.sim.body.pose)),
                             ('charge/stop', station.stop_charge)):  # fmt: skip
            self.create_service(Trigger, f'sim/{name}', self.dock_service(name, action))

    def _create_timers(self, cfg: SimConfig):
        self.every(1.0 / cfg.rate_hz, self.step)
        self.every(1.0 / cfg.odom_rate_hz, self.publish_odometry)
        self.every(1.0 / cfg.lidar.rate_hz, self.publish_cloud)
        if cfg.imu_rate_hz > 0.0:
            self.every(1.0 / cfg.imu_rate_hz, self.publish_imu)
        if cfg.initial_pose_hz > 0.0:
            self.every(1.0 / cfg.initial_pose_hz, self.publish_initial_pose)
        self.every(1.0, self.publish_battery)
        if cfg.camera.rate_hz > 0.0 and self.sim.camera.tags:
            self.every(1.0 / cfg.camera.rate_hz, self.publish_tags)

    def now(self) -> float:
        """Return the node clock in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ inputs

    def on_cmd(self, msg: Twist):
        """Take a velocity command like the robot driver does."""
        self.sim.command(self.now(), conv.twist_from_msg(msg))

    def on_obstacles(self, msg: PoseArray):
        """Replace the dynamic obstacles (people, boxes) with circles at these map positions."""
        xy = conv.obstacle_positions(msg)
        self.sim.set_obstacles(xy, self.live.obstacle_radius, self.live.obstacle_height)
        self.log.info('dynamic obstacles set', count=len(xy))

    def on_localization(self, msg: LocalizationStatus):
        """Send /initialpose only while the stack is not localized (again after a reset)."""
        self.localization = int(msg.state)

    def on_inspect(self, _request, response):
        """Answer a stop-point inspection: always clear in the simulator."""
        pose = self.sim.body.pose
        response.success = True
        response.message = f'clear (sim at {pose.x:.2f} {pose.y:.2f})'
        return response

    def dock_service(self, name: str, action):
        """Return a Trigger callback running a dock station action (sit, charge, ...)."""

        def serve(_request, response):
            response.success, response.message = action()
            self.log.info('dock station', service=name, ok=response.success,
                          detail=response.message)  # fmt: skip
            return response

        return serve

    # ------------------------------------------------------------------ simulation

    def step(self):
        """Advance the simulation by the time that really passed."""
        now = self.now()
        self.sim.step(now)
        self._truth_pub.publish(conv.pose_stamped(now, self.frames.map, self.sim.body.pose))
        collided = self.sim.body.collided
        if collided != self._collision_sent:
            self._collision_pub.publish(Bool(data=collided))
            self._collision_sent = collided
            if collided:
                self.log.error('collision: the body stopped', pose=str(self.sim.body.pose))

    def publish_odometry(self):
        """Publish FAST-LIO's odometry and TF, and the driver's odometry (twist)."""
        sample = self.sim.odometry_sample(self.now())
        if sample is None:
            return
        lio = lio_transform(sample.odom_base.to_matrix(), self.base_imu)
        imu_xy = (float(self.base_imu[0, 3]), float(self.base_imu[1, 3]))
        velocity = (*point_velocity(sample.twist, imu_xy), sample.twist.wz)
        parent, body = self.cfg.lio_odom_frame, self.cfg.lio_body_frame
        self._lio_pub.publish(conv.odometry_msg(sample.stamp, parent, body, lio, velocity))
        self.tf_out.send(lio, parent, body, to_stamp(sample.stamp))
        twist = (sample.twist.vx, sample.twist.vy, sample.twist.wz)
        self._odom_pub.publish(
            conv.odometry_msg(sample.stamp, self.frames.odom, self.frames.base, None, twist)
        )

    def publish_cloud(self):
        """Ray-cast the LiDAR and publish the scan in the FAST-LIO body (IMU) frame."""
        scan = self.sim.scan(self.now())
        if scan is None:
            return
        points = scan.points - self.cfg.lidar.imu_xyz  # livox_frame -> IMU: a pure offset
        header = conv.header(scan.stamp, self.cfg.lio_body_frame)
        self._cloud_pub.publish(xyz_cloud(header, points))

    def publish_imu(self):
        """Publish the IMU (in g, like the Livox driver)."""
        now = self.now()
        sample = self.sim.imu(now)
        if sample is not None:
            self._imu_pub.publish(conv.imu_msg(now, self.cfg.lidar.imu_frame, *sample))

    def publish_battery(self):
        """Publish the battery once a second."""
        charging = self.sim.station.charging
        self._battery_pub.publish(conv.battery_msg(self.now(), self.sim.battery, charging))

    def publish_tags(self):
        """Publish the dock tags in view as TF base_link -> tag (a camera with a detector)."""
        stamp = to_stamp(self.now())
        for frame, matrix in self.sim.tag_detections(self.now()).items():
            self.tf_out.send(matrix, self.frames.base, frame, stamp)

    def publish_initial_pose(self):
        """Send the true pose as /initialpose while localization is NONE (or silent)."""
        if self.localization not in (None, LocalizationStatus.NONE):
            return
        pose = self.sim.body.pose
        self._initial_pub.publish(conv.initial_pose(self.now(), self.frames.map, pose))

    def _publish_static(self):
        """Publish the URDF transforms base_link -> livox_frame -> livox_imu_frame."""
        lidar = self.cfg.lidar
        self.tf_out.send_static(
            [
                (make_transform(lidar.mount_xyz), self.frames.base, lidar.frame),
                (make_transform(lidar.imu_xyz), lidar.frame, lidar.imu_frame),
            ]
        )


def main(args=None):
    """Run sim_robot_node."""
    run(SimRobotNode, args=args)


if __name__ == '__main__':
    main()
