"""sim_robot_node: a software-in-the-loop robot for the Dharma stack (no Gazebo, no GPU)."""

from __future__ import annotations

from geometry_msgs.msg import (
    PoseArray,
    PoseStamped,
    PoseWithCovarianceStamped,
    Twist,
    TwistStamped,
)
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, Imu, PointCloud2
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from dharma_interfaces.msg import LocalizationStatus
from dharma_sim.core.config import SimConfig
from dharma_sim.core.dock import DOCK_SERVICES
from dharma_sim.core.interfaces import interfaces
from dharma_sim.core.odometry import lio_transform, point_velocity
from dharma_sim.core.scenario import Scenario, load_scenario
from dharma_sim.core.simulation import Simulation
from dharma_sim.core.world import World
from dharma_sim.utils import conversions as conv
from dharma_sim.utils.files import scenario_file, world_file
from dharma_utils.math import make_transform
from dharma_utils.ros import LATCHED, DharmaNode, compat, run
from dharma_utils.ros.pointcloud import xyz_cloud
from dharma_utils.ros.time import to_stamp


class SimRobotNode(DharmaNode):
    """Kinematic robot with a ray-cast Mid-360 and drifting LiDAR-inertial odometry."""

    def __init__(self, **kwargs):
        super().__init__('sim_robot_node', **kwargs)
        self.live = self.declare_config(SimConfig)
        self.robot = self.declare_robot().value
        given = compat.parameter_overrides(self)
        driver_given = any(name.startswith('robot.driver.') for name in given)
        world_path = world_file(self.live.world_file)
        world = World.from_yaml(world_path)
        path = scenario_file(self.live.scenario_file)
        scenario = load_scenario(path) if path else Scenario()
        self.sim = Simulation(self.live.value, self.robot, world, scenario)
        self.cfg = cfg = self.sim.config
        self.frames = self.robot.frames
        self.io = interfaces(cfg, self.robot, self.declare_sensors(), driver_given)
        for note in self.io.notes:
            self.log.warning('robot description not followed', reason=note)
        self.base_imu = make_transform(cfg.lidar.imu_in_base)
        self.localization: int | None = None  # LocalizationStatus.state, None: never heard
        self._collision_sent: bool | None = None
        self._create_interfaces(cfg)
        self._publish_static()
        self._create_timers(cfg)
        self.log.info(
            'sim ready', world=world_path, scenario=path or 'none', seed=cfg.seed,
            walls=len(world.segments), pillars=len(world.circles), start=str(world.start),
            cmd_vel=self.io.cmd_vel or 'none', odometry=self.io.lio_topic, imu=self.io.imu_topic,
        )  # fmt: skip

    def _create_interfaces(self, cfg: SimConfig):
        io = self.io
        self._lio_pub = self.create_publisher(Odometry, io.lio_topic, 20)
        self._cloud_pub = self.create_publisher(PointCloud2, io.cloud_topic, 5)
        self._imu_pub = self.create_publisher(Imu, io.imu_topic, 50)
        self._odom_pub = self.create_publisher(Odometry, io.odom, 20) if io.odom else None
        self._battery_pub = (
            self.create_publisher(BatteryState, io.battery, 5) if io.battery else None
        )
        self._truth_pub = self.create_publisher(PoseStamped, 'sim/ground_truth', 10)
        self._collision_pub = self.latched(Bool, 'sim/collision')
        if cfg.initial_pose_hz > 0.0:  # off by default: the true pose hides localization faults
            self._initial_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 1)
        if io.cmd_vel:
            stamped = io.cmd_vel_type == 'twist_stamped'
            command = (TwistStamped, self.on_cmd_stamped) if stamped else (Twist, self.on_cmd)
            self.create_subscription(command[0], io.cmd_vel, command[1], 10)
        self.create_subscription(PoseArray, 'sim/obstacles', self.on_obstacles, 10)
        self.create_subscription(
            LocalizationStatus, 'localization/status', self.on_localization, LATCHED
        )
        self.create_service(Trigger, 'sim/inspect', self.on_inspect)
        station = self.sim.station
        actions = {'engage': station.sit, 'release': station.stand,
                   'start_charge': lambda: station.start_charge(self.sim.body.pose),
                   'stop_charge': station.stop_charge}  # fmt: skip
        for hook, service in DOCK_SERVICES.items():  # the docking hooks of config/stack.yaml
            self.create_service(Trigger, service, self.dock_service(service, actions[hook]))

    def _create_timers(self, cfg: SimConfig):
        self.every(1.0 / cfg.rate_hz, self.step)
        self.every(1.0 / cfg.odom_rate_hz, self.publish_odometry)
        self.every(1.0 / cfg.lidar.rate_hz, self.publish_cloud)
        if cfg.imu_rate_hz > 0.0:
            self.every(1.0 / cfg.imu_rate_hz, self.publish_imu)
        if cfg.initial_pose_hz > 0.0:
            self.every(1.0 / cfg.initial_pose_hz, self.publish_initial_pose)
        self.every(1.0, self.publish_battery)
        if self.camera_on:
            self.every(1.0 / cfg.camera.rate_hz, self.publish_tags)

    def now(self) -> float:
        """Return the node clock in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    @property
    def camera_on(self) -> bool:
        """Return True when the tag camera runs and the world has tags for it."""
        return self.cfg.camera.rate_hz > 0.0 and bool(self.sim.camera.tags)

    # ------------------------------------------------------------------ inputs

    def on_cmd(self, msg: Twist):
        """Take a velocity command like the robot driver does."""
        self.sim.command(self.now(), conv.twist_from_msg(msg))

    def on_cmd_stamped(self, msg: TwistStamped):
        """Take a stamped velocity command (robot.driver.cmd_vel_type twist_stamped)."""
        self.on_cmd(msg.twist)

    def on_obstacles(self, msg: PoseArray):
        """Replace the dynamic obstacles (people, boxes) with circles at these map positions."""
        xy = conv.obstacle_positions(msg)
        self.sim.set_obstacles(xy, self.live.obstacle_radius, self.live.obstacle_height)
        self.log.info('dynamic obstacles set', count=len(xy))

    def on_localization(self, msg: LocalizationStatus):
        """Send initialpose only while the stack is not localized (again after a reset)."""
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
        parent, body = self.io.world_frame, self.io.body_frame
        self._lio_pub.publish(conv.odometry_msg(sample.stamp, parent, body, lio, velocity))
        self.tf_out.send(lio, parent, body, to_stamp(sample.stamp))
        if self._odom_pub is None:
            return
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
        header = conv.header(scan.stamp, self.io.body_frame)
        self._cloud_pub.publish(xyz_cloud(header, points))

    def publish_imu(self):
        """Publish the IMU (in g, like the Livox driver)."""
        now = self.now()
        sample = self.sim.imu(now)
        if sample is not None:
            self._imu_pub.publish(conv.imu_msg(now, self.io.imu_frame, *sample))

    def publish_battery(self):
        """Publish the battery once a second."""
        if self._battery_pub is None:
            return
        charging = self.sim.station.charging
        self._battery_pub.publish(conv.battery_msg(self.now(), self.sim.battery, charging))

    def publish_tags(self):
        """Publish the dock tags in view as TF camera -> tag, stamped like their image."""
        sample = self.sim.tag_detections(self.now())
        if sample is None:
            return
        stamp = to_stamp(sample.stamp)
        for frame, matrix in sample.tags.items():
            self.tf_out.send(matrix, self.cfg.camera.frame, frame, stamp)

    def publish_initial_pose(self):
        """Send the true pose on initialpose while localization is NONE (or silent)."""
        if self.localization not in (None, LocalizationStatus.NONE):
            return
        pose = self.sim.body.pose
        self._initial_pub.publish(conv.initial_pose(self.now(), self.frames.map, pose))

    def _publish_static(self):
        """Publish the URDF transforms: base_link -> livox_frame -> IMU, base_link -> camera."""
        lidar, base = self.cfg.lidar, self.frames.base
        transforms = [
            (make_transform(lidar.mount_xyz), base, lidar.frame),
            (make_transform(lidar.imu_xyz), lidar.frame, self.io.imu_frame),
        ]
        if self.camera_on:
            transforms.append((self.sim.camera.base_camera, base, self.cfg.camera.frame))
        self.tf_out.send_static(transforms)


def main(args=None):
    """Run sim_robot_node."""
    run(SimRobotNode, args=args)


if __name__ == '__main__':
    main()
