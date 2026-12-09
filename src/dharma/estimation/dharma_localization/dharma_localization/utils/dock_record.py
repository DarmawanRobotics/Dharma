"""Recording the docked pose through site/set_dock_pose: automatically, or by the service."""

from __future__ import annotations

from dataclasses import dataclass, field
from functools import partial
import math
import threading

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from std_srvs.srv import Trigger

from dharma_interfaces.srv import SetDockPose
from dharma_utils.math import Pose2D

RECORD_TIMEOUT_SEC = 5.0  # site/set_dock_pose answers within this, or the record failed


@dataclass
class Flight:
    """A site/set_dock_pose request on its way."""

    site: str
    pose: Pose2D
    how: str  # auto, origin, service
    deadline: float  # node clock
    done: threading.Event = field(default_factory=threading.Event)
    reply: tuple | None = None  # (success, message) once answered


class DockRecorder:
    """The site/set_dock_pose client and localization/record_dock_pose."""

    def __init__(self, node, dock):
        self.node, self.dock = node, dock
        self.flight: Flight | None = None
        self.client = node.create_client(SetDockPose, 'site/set_dock_pose',
                                         callback_group=ReentrantCallbackGroup())  # fmt: skip
        node.create_service(Trigger, 'localization/record_dock_pose', self.srv_record,
                            callback_group=MutuallyExclusiveCallbackGroup())  # fmt: skip

    @property
    def busy(self) -> bool:
        """Return True while a record waits for site/set_dock_pose."""
        return self.flight is not None

    def send(self, site: str, pose: Pose2D, how: str, now: float) -> Flight | None:
        """Ask site_manager_node to store pose as the docked pose of site (call with the lock)."""
        if self.flight is not None:
            return None
        if not self.client.service_is_ready():  # auto_record tries again at the next tick
            self.node.log.warning('docked pose not recorded yet', site=site, throttle=5.0,
                                  reason='site/set_dock_pose is not available')  # fmt: skip
            return None
        request = SetDockPose.Request(site=site, x=pose.x, y=pose.y, yaw=pose.yaw)
        flight = self.flight = Flight(site, pose, how, now + RECORD_TIMEOUT_SEC)
        self.client.call_async(request).add_done_callback(partial(self.on_done, flight))
        return flight

    def on_done(self, flight: Flight, future):
        """Log the answer of site/set_dock_pose and wake a waiting service."""
        try:
            reply = future.result()
        except Exception as error:  # a failed call is a failed record
            reply = SetDockPose.Response(success=False, message=str(error))
        with self.node.lock:
            if self.flight is flight:
                self.flight = None
        pose = flight.pose
        if reply.success:
            self.node.log.event('dock_pose_recorded', site=flight.site, x=round(pose.x, 3),
                                y=round(pose.y, 3), yaw_deg=round(math.degrees(pose.yaw), 1),
                                how=flight.how)  # fmt: skip
        else:
            self.node.log.warning('docked pose not recorded', site=flight.site,
                                  reason=reply.message)  # fmt: skip
        flight.reply = (bool(reply.success), reply.message)
        flight.done.set()

    def tick(self, now: float):
        """Give up on a request site_manager_node did not answer in time."""
        flight = self.flight
        if flight is not None and now > flight.deadline:
            self.flight = None
            self.node.log.warning('docked pose not recorded', site=flight.site,
                                  reason='site/set_dock_pose did not answer')  # fmt: skip
            flight.done.set()

    def srv_record(self, _request, response):
        """Service: record the current pose as the docked pose (on the pile, localized)."""
        node = self.node
        with node.lock:
            now = node.now_sec()
            refusal = self.dock.refusal(now)
            if not refusal and not self.client.service_is_ready():
                refusal = 'site/set_dock_pose is not available'
            flight = None
            if not refusal:
                site, pose = self.dock.view.site, node.localizer.estimator.base_pose()
                flight = self.send(site, pose, 'service', now)
                if self.dock.pile.episode is not None:
                    self.dock.pile.episode.recorded = True
        if flight is None:
            response.success, response.message = False, refusal or 'not sent'
            node.log.warning('record_dock_pose refused', reason=response.message)
            return response
        flight.done.wait(RECORD_TIMEOUT_SEC)
        with node.lock:
            if self.flight is flight:
                self.flight = None
        reply = flight.reply or (False, 'site/set_dock_pose did not answer')
        response.success, response.message = reply
        return response
