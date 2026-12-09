"""Localization on the charging pile (dock.enabled): the pile, the start, fixes, carry-over."""

from __future__ import annotations

import math

from std_msgs.msg import String

from dharma_interfaces.msg import SiteStatus
from dharma_localization.core.carry import RESTART_ERROR, Carry, CarryOver
from dharma_localization.core.dock import CHARGING, Facts, Pile, charge_word, site_of, view_of
from dharma_localization.core.dock_plan import (
    RESTARTED_START,
    Start,
    origin_message,
    plan_fix,
    plan_start,
    record_refusal,
    should_record,
    unrecordable,
)
from dharma_localization.core.sources import DockSource
from dharma_localization.utils.dock_record import DockRecorder
from dharma_utils.math import Pose2D
from dharma_utils.robot import Driver
from dharma_utils.ros import LATCHED

ALIVE_PERIOD_SEC = 1.0  # the charge_state publisher is counted at most this often


def dock_input(node, group) -> DockInput | None:
    """Return the dock input of the node when dock.enabled (None: off, or no topic)."""
    cfg = node.config.value.dock
    if not cfg.enabled:
        return None
    topic = Driver.resolve(node.robot.driver.namespace, cfg.charge_state_topic.strip())
    if not topic:
        node.log.error('dock localization off: dock.charge_state_topic is empty')
        return None
    return DockInput(node, group, topic)


class DockInput:
    """Rests the robot on its pile at the site's docked pose; records it the first time."""

    def __init__(self, node, group, topic: str):
        self.node, self.topic = node, topic
        self.word: str | None = None
        self.heard = False
        self.alive, self.alive_at = False, -math.inf
        self.view = None  # the DockView of site/status (None: none yet)
        self.tags = ('', '')  # (tags file, its site)
        self.pile = Pile()
        self.pending: float | None = None  # first odometry of a start that waits for the pile
        self.restarted = False  # the odometry restarted while the start waited: no map = odom
        self.refused: tuple | None = None  # (the status before a refused fix, the refusal)
        self.unanchored = ''  # why map = odom of a start on the pile may not be recorded
        self.carry = CarryOver() if node.robot.odometry.mode == 'topic' else None
        node.create_subscription(String, topic, self.on_word, LATCHED, callback_group=group)
        node.create_subscription(SiteStatus, 'site/status', self.on_site, LATCHED,
                                 callback_group=group)  # fmt: skip
        self.recorder = DockRecorder(node, self)

    # ---------------------------------------------------------------- inputs

    def on_word(self, msg: String):
        """Keep the driver's charge_state (a word outside the Driver Contract is unknown)."""
        word = charge_word(msg.data)
        if word is None:
            self.node.log.warning('charge_state not in the Driver Contract', word=msg.data,
                                  once=True, key=f'charge_state:{msg.data}')  # fmt: skip
        if word != self.word:
            self.alive_at = -math.inf  # count the publisher again at the next look
        self.word, self.heard = word, True

    def on_site(self, msg: SiteStatus):
        """Keep the active site, its docked pose and what holds its frame."""
        self.view = view_of(msg)

    def facts(self, now: float, odom_base: Pose2D | None) -> Facts:
        """Return what the inputs say now (the publisher counted at most once a second)."""
        node = self.node
        if self.word == CHARGING and now - self.alive_at >= ALIVE_PERIOD_SEC:
            self.alive, self.alive_at = node.count_publishers(self.topic) > 0, now
        path = node.tag_files.path
        if path != self.tags[0]:
            self.tags = (path, site_of(path, node.config.value.sites_dir))
        odometry = node.odometry.problem()
        if not odometry and odom_base is None:
            odometry = 'odometry not ready'
        return Facts(self.view, self.tags[1], self.word, self.heard, self.alive, odometry)

    # ---------------------------------------------------------------- each tick

    def tick(self, odom_base: Pose2D | None, now: float):
        """Follow the pile; decide a waiting start, fix on a settled window, record, expire."""
        node, cfg = self.node, self.node.config.value.dock
        with node.lock:
            facts = self.facts(now, odom_base)
            step = self.pile.step(now, facts, odom_base, cfg)
            if step.ended:
                node.log.info('dock: left the pile', reason=step.ended)
                self.unrefuse()
            if step.first:
                node.log.info('dock: resting on the pile', site=facts.site)
            if self.pending is not None:
                self.start(facts, odom_base, now)
            elif step.settled:
                self.fix(facts, odom_base, now, step.first)
            est = node.localizer.estimator
            if self.carry is not None:  # mode topic: the last odometry message, as it came
                odometry = node.odometry  # not TF: a lagging buffer may still hold the old frame
                matrix = None if facts.odometry else odometry.pose
                fresh = None if matrix is None else Pose2D.from_matrix(matrix)
                cov = est.base_covariance()
                waited = self.carry.feed(now, fresh, est.base_pose(), cov, cfg, odometry.last,
                                         self.word)  # fmt: skip
                if waited is not None:
                    self.carried(waited, now, True)
            if should_record(facts, self.pile.episode, est.state, cfg) and not self.recorder.busy:
                self.record(facts.site, now)
            self.recorder.tick(now)

    def record(self, site: str, now: float):
        """Record the pose as the docked pose (auto_record), unless its source or sigma forbid."""
        node, ep, est = self.node, self.pile.episode, self.node.localizer.estimator
        why = self.made_up() or unrecordable(est.source, (est.sigma_xy, est.sigma_yaw),
                                             node.config.value.dock)  # fmt: skip
        if not why:
            ep.recorded = True  # one try per stay
            self.recorder.send(site, est.base_pose(), 'auto', now)
        elif not ep.skipped:  # a pose estimate on the pile records it in this stay still
            ep.skipped = True
            node.log.warning('dock: the docked pose is not recorded: set a pose estimate on the '
                             'pile', reason=why, site=site)  # fmt: skip

    def begin(self, now: float):
        """At the first odometry (assume_start_origin): the start waits for the pile."""
        with self.node.lock:
            self.pending = now

    def start(self, facts: Facts, odom_base: Pose2D | None, now: float):
        """Decide the start once: the docked pose, the map at the pile or at odom, or none."""
        node, loc, cfg = self.node, self.node.localizer, self.node.config.value.dock
        if loc.estimator.localized:
            self.pending = None  # a tag localized meanwhile: nothing left to decide
            return
        left = self.pile.left(now, cfg)
        plan = plan_start(now - self.pending, cfg.start_wait_sec, facts, self.pile.settled, left,
                          self.topic)  # fmt: skip
        if plan.action is Start.WAIT:
            if self.pile.moved:  # why the settle on the pile started over: the start waits on
                node.log.info('dock: the start waits for a still rest on the pile',
                              reason=self.pile.moved, throttle=5.0)  # fmt: skip
                self.pile.moved = ''
            if loc.message != plan.message:
                loc.message = plan.message
                node.publish_status()
            return
        self.pending = None
        site = facts.site
        if plan.action is Start.DOCK:
            self.fix(facts, odom_base, now, True)
        elif plan.action is Start.PILE_ORIGIN:
            record = bool(site) and cfg.auto_record
            node.send(loc.origin_at_robot(odom_base, now, origin_message(site, record)))
            node.log.event('dock_origin', site=site, record=record)
            if record:
                self.pile.episode.recorded = True
                self.recorder.send(site, Pose2D(), 'origin', now)
        elif plan.action in (Start.ODOM_ORIGIN, Start.FRAMED) and self.restarted:  # not new odom
            loc.message = RESTARTED_START
            node.log.warning(RESTARTED_START, site=site)
        elif plan.action is Start.ODOM_ORIGIN:
            node.send(loc.assume_origin(now))
            node.log.info('dock: started away from the pile: map = odom', site=site)
        elif plan.action is Start.FRAMED:  # the site's frame came from elsewhere: no record
            node.send(loc.assume_origin(now))
            loc.message = self.unanchored = plan.message
            self.pile.episode.skipped = True  # said once: not again as a skipped record
            node.log.warning(f'dock: {plan.message}', site=site)
        else:
            loc.message = plan.message
            node.log.warning(plan.message, once=True)
        node.publish_status()

    def fix(self, facts: Facts, odom_base: Pose2D | None, now: float, first: bool):
        """At a settled window: apply the docked pose unless overridden or refused."""
        node, cfg, ep = self.node, self.node.config.value.dock, self.pile.episode
        pose = facts.pose
        if pose is None or odom_base is None or ep is None or self.pile.overridden or ep.refused:
            return
        est = node.localizer.estimator
        plan = plan_fix(pose, est.base_pose(), est.sigma_xy, est.sigma_yaw, cfg, est.source)
        fields = {'correction_m': round(plan.correction_m, 3),
                  'correction_deg': round(plan.correction_deg, 1)}  # fmt: skip
        if not plan.apply:
            ep.refused = True
            self.refused = (node.localizer.message, plan.refusal(facts.site))
            node.localizer.message = self.refused[1]
            node.log.error('dock: correction refused', **fields, limit_m=round(plan.limit_m, 3),
                           limit_deg=round(plan.limit_deg, 1), site=facts.site)  # fmt: skip
            node.publish_status()
            return
        source = DockSource(cfg.sigma_xy, math.radians(cfg.sigma_yaw_deg))
        measurement = source.measure(pose, now)
        if isinstance(measurement, str):
            node.log.error('dock: no fix', reason=measurement)
            return
        was = est.source or 'none'
        node.send(node.localizer.localize(measurement, odom_base, now))
        if plan.large:
            node.log.warning('dock: large correction', **fields, was=was,
                             sigma_xy=round(est.sigma_xy, 3))  # fmt: skip
        else:
            node.log.info('dock: localized on the pile', **fields, was=was,
                          throttle=None if first else 60.0)  # fmt: skip
        if first:
            node.log.event('dock_localized', site=facts.site, x=round(pose.x, 3),
                           y=round(pose.y, 3), yaw_deg=round(math.degrees(pose.yaw), 1),
                           **fields, was=was)  # fmt: skip
        node.publish_status()

    def unrefuse(self):
        """Drop the status of a refused fix once its stay ended: the message before it is back."""
        refused, self.refused = self.refused, None
        loc = self.node.localizer
        if refused is not None and loc.message == refused[1]:
            loc.message = refused[0]
            self.node.publish_status()

    # ---------------------------------------------------------------- explicit

    def override(self):
        """Take an explicit localization: no start decision, no fix until the robot leaves."""
        with self.node.lock:
            self.pending, self.unanchored = None, ''
            if self.word == CHARGING:  # on the pile: it holds until charge_state leaves charging
                self.pile.overridden = True

    def end(self, reason: str):
        """End the stay (reset, odometry restart): the next settled window fixes again."""
        with self.node.lock:
            if self.pile.end(reason):
                self.node.log.info('dock: left the pile', reason=reason)

    def on_restart(self, now: float) -> bool:
        """End the stay; carry the pose over a short gap (mode topic); False: reset as before."""
        self.end('odometry restarted')
        with self.node.lock:
            self.restarted = self.restarted or self.pending is not None
            if self.carry is None or self.node.config.value.dock.carry_max_gap_sec <= 0.0:
                return False
            cfg = self.node.config.value.dock
            self.carried(self.carry.on_restart(now, cfg, self.word), now)
        return True

    def carried(self, carry: Carry, now: float, waited: bool = False):
        """Carry the pose over the restart, wait for the odometry, or reset with the reason."""
        node, loc = self.node, self.node.localizer
        if waited and loc.estimator.localized:
            node.log.info('odometry restart: localized meanwhile, nothing carried over')
            return
        if carry.carried:
            before = carry.gap.before
            measurement = carry.measurement(now, node.config.value.dock)
            node.send(loc.carry_over(measurement, carry.gap.after, now, carry.message()))
            fields = {'gap_sec': round(carry.gap.sec, 2), 'speed': round(before.speed, 2),
                      'turn_deg_s': round(before.turn, 1),
                      'sigma_xy': round(loc.estimator.sigma_xy, 3)}  # fmt: skip
            node.log.warning('pose carried over an odometry restart', **fields)
            node.log.event('carried_over', **fields)
        else:
            node.send(loc.reset(now, carry.message()))
            if carry.wait:
                node.log.warning(carry.message())
            else:
                node.log.error(RESTART_ERROR, not_carried=carry.refusal)
        node.publish_status()

    def refusal(self, now: float) -> str:
        """Return why localization/record_dock_pose cannot record now ('' : it can)."""
        node, cfg = self.node, self.node.config.value.dock
        est = node.localizer.estimator
        facts = self.facts(now, node.odom_base())
        return record_refusal(facts, self.pile.settled, self.pile.left(now, cfg), est.state,
                              est.source, (est.sigma_xy, est.sigma_yaw),
                              self.recorder.busy) or self.made_up()  # fmt: skip

    def made_up(self) -> str:
        """Return why map = odom of a start on the pile may not be recorded ('' : it may)."""
        if self.unanchored and self.node.localizer.estimator.source != 'origin':
            self.unanchored = ''  # localized otherwise since: a pose estimate, a tag, a reset
        return self.unanchored
