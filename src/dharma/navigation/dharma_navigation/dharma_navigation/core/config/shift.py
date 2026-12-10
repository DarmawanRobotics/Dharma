"""Configuration of getting past obstacles: path shift, detours, backing up, room, retreat."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.config import param


@dataclass(frozen=True)
class PathShiftConfig:
    """Sliding sideways around obstacles (holonomic robots)."""

    max_offset: float = param(0.8, min=0.0, max=5.0, unit='m', doc='furthest from the route')
    step: float = param(0.1, min=0.02, max=1.0, unit='m', doc='candidate offset spacing')
    look_ahead: float = param(
        2.0, min=0.1, max=20.0, unit='m', doc='route ahead of the front edge that must be free'
    )
    clearance: float = param(0.1, min=0.0, max=2.0, unit='m', doc='gap kept beside the body')
    offset_rate: float = param(
        0.3, min=0.01, max=5.0, unit='m/s', doc='how fast it slides onto a new offset'
    )
    max_lead: float = param(
        0.25, min=0.02, max=2.0, unit='m', doc='the offset leads the robot by at most this'
    )
    switch_cost: float = param(0.5, min=0.0, max=10.0, doc='keeps its side (hysteresis)')
    switch_margin: float = param(
        0.05, min=0.0, max=1.0, unit='m', doc='extra clearance a new offset needs'
    )
    return_delay_sec: float = param(
        0.5, min=0.0, max=30.0, unit='s', doc='a way back must stay proposed this long'
    )
    stop_margin: float = param(
        0.4, min=0.0, max=5.0, unit='m', doc='stop this far before an obstacle (front edge)'
    )
    patience_sec: float = param(
        3.0, min=0.0, max=600.0, unit='s', doc='held this long with no clear offset: search'
    )
    search_offset: float = param(
        1.5, min=0.0, max=5.0, unit='m', doc='furthest while searching (<= max_offset: off)'
    )
    emergency_slide: bool = param(
        True, doc='an emergency holds the forward motion only: the robot still slides out'
    )
    emergency_slide_speed: float = param(
        0.0, min=0.0, max=5.0, unit='m/s', doc='fastest slide while an emergency holds (0: any)'
    )
    centre_room: float = param(
        0.25,
        min=0.0,
        max=2.0,
        unit='m',
        doc='a lane with less room beside the body is driven in its middle (<= clearance: off)',
    )
    slide_gain: float = param(
        1.5, min=0.1, max=10.0, unit='1/s', doc='slide speed per metre from the offset'
    )
    slide_min_speed: float = param(
        0.05, min=0.0, max=1.0, unit='m/s', doc='slowest slide (beats the robot deadband)'
    )
    slide_tolerance: float = param(
        0.02, min=0.0, max=0.5, unit='m', doc='this close to the offset needs no slide'
    )
    static_clearance: float = param(
        0.06,
        min=0.0,
        max=2.0,
        unit='m',
        doc='clearance beside the body to static obstacles (safety.static_enabled;'
        ' >= safety.static_lateral_margin)',
    )
    static_max_offset: float = param(
        0.0,
        min=0.0,
        max=5.0,
        unit='m',
        doc='furthest from the route at once when only static obstacles block the lane'
        ' (safety.static_enabled; <= max_offset: off)',
    )


@dataclass(frozen=True)
class DetourConfig:
    """Turning in place toward a gap and driving through it when sliding does not get on."""

    enabled: bool = param(True, doc='turn toward a gap and drive through it when stuck')
    after_sec: float = param(
        1.5, min=0.5, max=600.0, unit='s', doc='stuck this long while following: detour'
    )
    max_angle_deg: float = param(
        75.0, min=5.0, max=135.0, unit='deg', doc='headings this far off the route direction'
    )
    length: float = param(2.0, min=0.3, max=10.0, unit='m', doc='longest straight run')
    min_progress: float = param(
        0.3, min=0.0, max=5.0, unit='m', doc='a run must take the robot this far along the route'
    )
    speed: float = param(0.25, min=0.05, max=1.0, unit='m/s', doc='speed on the run')
    kp_yaw: float = param(1.5, min=0.1, max=10.0, unit='1/s', doc='turn rate per rad of error')
    max_yaw_rate: float = param(
        0.6, min=0.05, max=5.0, unit='rad/s', doc='fastest turn onto the run heading'
    )
    held_sec: float = param(
        2.0, min=0.1, max=60.0, unit='s', doc='held this long (guard or emergency): run ends'
    )
    stuck_speed: float = param(
        0.1, min=0.0, max=1.0, unit='m/s', doc='slower on average over after_sec: stuck'
    )
    stuck_turn_deg: float = param(
        15.0, min=0.0, max=180.0, unit='deg', doc='turned less than this over after_sec: stuck'
    )
    angle_step_deg: float = param(
        5.0, min=1.0, max=45.0, unit='deg', doc='spacing of the candidate run headings'
    )


@dataclass(frozen=True)
class MakeRoomConfig:
    """Backing up straight first when a needed turn in place has no room, or has things near."""

    enabled: bool = param(False, doc='back up first when a needed turn in place has no room')
    max_distance: float = param(
        0.5, min=0.05, max=2.0, unit='m', doc='longest back-up before one turn'
    )
    speed: float = param(
        0.15,
        min=0.05,
        max=0.3,
        unit='m/s',
        doc='backing-up speed (never above backtrack.speed nor known_free.unseen_speed)',
    )
    margin: float = param(
        0.05,
        min=0.0,
        max=0.5,
        unit='m',
        doc='backed up beyond the shortest the turn model needs (the yaw ramps up from rest)',
    )
    attempts: int = param(
        2, min=1, max=10, doc='back-ups at one place, then it waits (backtrack takes over)'
    )
    timeout_sec: float = param(
        8.0, min=1.0, max=60.0, unit='s', doc='a back-up that takes longer ends (an attempt)'
    )
    on_emergency: bool = param(
        False,
        doc='an EMERGENCY within 0.5 s of a turn in place backs up for it (off: holds all motion)',
    )
    pre_turn_distance: float = param(
        0.0,
        min=0.0,
        max=0.5,
        unit='m',
        doc='back up this far before a turn in place with something within pre_turn_near when'
        ' that gives the turn more room, even if it fits (the legs swing beyond the body; 0: off)',
    )
    pre_turn_near: float = param(
        0.2,
        min=0.0,
        max=1.0,
        unit='m',
        doc='a seen obstacle this close beside or ahead of the body makes the turn back up'
        ' first; the turn model with the body grown by up to this checks that it helps',
    )
    pre_turn_min_deg: float = param(
        30.0, min=5.0, max=180.0, unit='deg', doc='a smaller turn in place never backs up first'
    )


@dataclass(frozen=True)
class RetreatConfig:
    """Backing away from what holds an EMERGENCY: back, else sideways or diagonally forward."""

    enabled: bool = param(
        False,
        doc='an EMERGENCY held after_sec backs away from it, only with known_free (off: it holds)',
    )
    after_sec: float = param(
        1.0, min=0.2, max=30.0, unit='s', doc='seen in the emergency cone this long first'
    )
    speed: float = param(
        0.15,
        min=0.05,
        max=0.3,
        unit='m/s',
        doc='retreat speed (never above backtrack.speed nor known_free.unseen_speed)',
    )
    distance: float = param(0.3, min=0.05, max=1.0, unit='m', doc='how far one retreat goes')
    max_angle_deg: float = param(
        60.0,
        min=0.0,
        max=75.0,
        unit='deg',
        doc='furthest from straight back, away from the obstacle (0: straight back only)',
    )
    escape_max_deg: float = param(
        0.0,
        min=0.0,
        max=150.0,
        unit='deg',
        doc='no way back: sideways (90) or diagonally forward up to this far from straight back,'
        ' never toward the obstacle (0: off, else >= max_angle_deg)',
    )
    attempts: int = param(
        2,
        min=1,
        max=10,
        doc='retreats at one place, then none (0.5 m on along the route: anew)',
    )
    timeout_sec: float = param(
        6.0, min=1.0, max=60.0, unit='s', doc='a retreat that takes longer ends (an attempt)'
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        if 0.0 < self.escape_max_deg < self.max_angle_deg:
            return ['escape_max_deg must be 0 (off) or at least max_angle_deg']
        return []


@dataclass(frozen=True)
class BacktrackConfig:
    """Backing up along the driven path when the robot gets no further along the route."""

    enabled: bool = param(True, doc='back up along the driven path when stuck, then try again')
    after_sec: float = param(
        30.0, min=2.0, max=600.0, unit='s', doc='no progress along the route this long: back up'
    )
    min_progress: float = param(
        0.3, min=0.05, max=5.0, unit='m', doc='less progress than this counts as no progress'
    )
    distance: float = param(
        1.0, min=0.2, max=5.0, unit='m', doc='how far back along the driven path'
    )
    speed: float = param(
        0.15, min=0.05, max=0.5, unit='m/s', doc='backing-up speed (360 deg guard, rear sectors)'
    )
    max_attempts: int = param(
        3, min=1, max=20, doc='attempts at one place, then it stays BLOCKED (waits)'
    )
    kp_yaw: float = param(
        1.5, min=0.1, max=10.0, unit='1/s', doc='turn rate per rad off the driven heading'
    )
    max_yaw_rate: float = param(
        0.5, min=0.05, max=5.0, unit='rad/s', doc='fastest turn while backing up'
    )
    look_ahead: float = param(
        0.3, min=0.05, max=2.0, unit='m', doc='point followed behind the robot on the way back'
    )
    slow_distance: float = param(
        0.3, min=0.0, max=5.0, unit='m', doc='slower over this last part of the way back'
    )
    rear_hold_sec: float = param(
        3.0, min=0.1, max=60.0, unit='s', doc='held this long by the guard (rear): back-up ends'
    )
