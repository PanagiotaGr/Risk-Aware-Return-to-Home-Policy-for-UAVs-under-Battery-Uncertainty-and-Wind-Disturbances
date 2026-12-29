"""ROS-free mission state machine and guidance for the Gazebo quadrotor."""

from __future__ import annotations

from dataclasses import dataclass, field
import math

RECOVERY_PHASES = ('RETURN_HOME', 'DIVERT', 'EMERGENCY_LAND', 'LANDING')


@dataclass(frozen=True)
class GuidanceConfig:
    """Guidance limits. Horizontal axes are north/east, altitude is up."""

    altitude_m: float = 12.0
    cruise_airspeed_mps: float = 8.0
    max_ground_speed_mps: float = 10.0
    min_ground_speed_mps: float = 0.5
    deceleration_mps2: float = 1.5
    max_acceleration_mps2: float = 2.5
    climb_speed_mps: float = 2.0
    descent_speed_mps: float = 1.5
    final_descent_speed_mps: float = 0.5
    final_descent_height_m: float = 3.0
    waypoint_radius_m: float = 3.0
    landing_radius_m: float = 1.0
    integral_gain: float = 0.8
    integral_limit_mps: float = 4.0
    emergency_confirmations: int = 2
    divert_confirmations: int = 2
    reduced_speed_factor: float = 0.6
    decision_timeout_s: float = 5.0
    site_tolerance_m: float = 3.0


@dataclass
class Command:
    """Ground velocity setpoint (north, east, up), motor request and heading target."""

    velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)
    motors: bool = False
    track_xy: tuple[float, float] | None = None


def achievable_ground_speed(direction, wind, airspeed, minimum, maximum):
    """
    Return the ground speed along ``direction`` at a fixed airspeed.

    This is the wind triangle: a crosswind uses part of the airspeed, a headwind
    subtracts from the rest. The result is clamped to ``[minimum, maximum]``.
    """
    along = wind[0] * direction[0] + wind[1] * direction[1]
    cross_squared = max(0.0, wind[0] ** 2 + wind[1] ** 2 - along**2)
    remaining = airspeed**2 - cross_squared
    speed = along + math.sqrt(remaining) if remaining > 0.0 else minimum
    return min(maximum, max(minimum, speed))


@dataclass
class MissionLogic:
    """
    Fly waypoints and execute the supervisor's decisions.

    Recovery is latched: once the vehicle leaves the mission it never resumes
    it. A return may still escalate to a diversion or an emergency landing.
    """

    waypoints: list[tuple[float, float]]
    config: GuidanceConfig = field(default_factory=GuidanceConfig)
    home: tuple[float, float] = (0.0, 0.0)

    phase: str = 'IDLE'
    outcome: str = ''
    recovery_reason: str = ''
    waypoint_index: int = 0
    airspeed_limit_mps: float = math.inf

    def __post_init__(self) -> None:
        """Validate the route and prepare the internal state."""
        if not self.waypoints:
            raise ValueError('at least one mission waypoint is required')
        if any(not math.isfinite(v) for point in self.waypoints for v in point):
            raise ValueError('waypoints must be finite')
        self._route = [self.home, *self.waypoints]
        self._target = self.home
        self._landing_outcome = 'HOME_LANDED'
        self._ground_z = None
        self._setpoint = (0.0, 0.0)
        self._integral = [0.0, 0.0, 0.0]
        self._settled_s = 0.0
        self._speed_factor = 1.0
        self._pending = ('', 0)
        self._still_s = 0.0
        self._decision_age_s = 0.0
        self.progress = 0.0

    # -- external events --------------------------------------------------
    def start(self) -> bool:
        """Begin the mission from the ground."""
        if self.phase != 'IDLE':
            return False
        self.phase = 'TAKEOFF'
        return True

    def power_lost(self) -> None:
        """Record that the motors stopped because the battery is empty."""
        if self.phase not in ('IDLE', 'FINISHED', 'POWER_LOST'):
            self.phase = 'POWER_LOST'
            self._settled_s = 0.0

    def touchdown(self, position) -> None:
        """Finish the flight after an external autopilot has landed and disarmed."""
        if self.phase != 'LANDING':
            return
        on_target = math.dist(self._target, position[:2]) < self.config.site_tolerance_m
        if self._landing_outcome == 'EMERGENCY_LANDED' or on_target:
            self._finish(self._landing_outcome)
        else:
            self._finish('OFF_SITE_LANDED')

    def apply_decision(self, action, destination=None, destination_name='') -> bool:
        """Apply one supervisor decision. Return True if the phase changed."""
        if self.phase not in ('TAKEOFF', 'MISSION', 'HOLD', 'RETURN_HOME', 'DIVERT'):
            return False
        self._decision_age_s = 0.0
        name, count = self._pending
        self._pending = (action, count + 1 if name == action else 1)
        flying_mission = self.phase in ('TAKEOFF', 'MISSION', 'HOLD')

        if action in ('EMERGENCY_LAND', 'ABORT_MISSION'):
            if self._pending[1] < self.config.emergency_confirmations:
                return False
            return self._recover('EMERGENCY_LAND', action, None, 'EMERGENCY_LANDED')
        if action == 'LAND_AT_ALTERNATE_SITE':
            if (
                self.phase == 'DIVERT'
                or destination is None
                or not all(math.isfinite(v) for v in destination)
                or self._pending[1] < self.config.divert_confirmations
            ):
                return False
            reason = f'{action}:{destination_name}' if destination_name else action
            return self._recover('DIVERT', reason, destination, 'ALTERNATE_LANDED')
        if not flying_mission:
            return False
        if action == 'RETURN_HOME_DIRECT':
            return self._recover('RETURN_HOME', action, self.home, 'HOME_LANDED')
        if self.phase == 'TAKEOFF':
            return False

        previous = self.phase
        if action == 'HOLD_POSITION':
            self.phase = 'HOLD'
        elif action in ('CONTINUE_MISSION', 'REDUCE_SPEED'):
            self.phase = 'MISSION'
        self._speed_factor = (
            self.config.reduced_speed_factor if action == 'REDUCE_SPEED' else 1.0
        )
        return self.phase != previous

    def _recover(self, phase, reason, target, outcome) -> bool:
        self.phase = phase
        self.recovery_reason = reason
        self._landing_outcome = outcome
        self._speed_factor = 1.0
        if target is not None:
            self._target = (float(target[0]), float(target[1]))
        return True

    # -- control step -----------------------------------------------------
    def step(self, position, velocity, wind, dt) -> Command:
        """Advance the state machine and return the next velocity command."""
        north, east, up = position
        if self._ground_z is None:
            self._ground_z = up
        height = up - self._ground_z
        cfg = self.config
        dt = max(0.0, min(dt, 0.5))

        if self.phase in ('IDLE', 'FINISHED'):
            return Command()
        if self.phase == 'POWER_LOST':
            # Lying still, on whatever it fell on.
            still = math.dist(velocity, (0, 0, 0)) < 0.3
            self._settled_s = self._settled_s + dt if still else 0.0
            if self._settled_s > 1.0:
                self._finish('BATTERY_DEPLETED')
            return Command()

        if self.phase in ('MISSION', 'HOLD'):
            # Never keep flying outbound without a live decision source.
            self._decision_age_s += dt
            if self._decision_age_s > cfg.decision_timeout_s:
                self._recover('RETURN_HOME', 'decision_timeout', self.home, 'HOME_LANDED')

        if self.phase == 'TAKEOFF':
            if height > cfg.altitude_m - 0.5:
                self.phase = 'MISSION'
                self._decision_age_s = 0.0
            return self._velocity_command(
                self._hold(self.home, position), self._climb(height), velocity, dt, None
            )

        self.progress = max(self.progress, self._route_progress((north, east)))

        if self.phase == 'MISSION':
            target = self.waypoints[self.waypoint_index]
            if math.dist(target, (north, east)) < cfg.waypoint_radius_m:
                self.waypoint_index += 1
                if self.waypoint_index >= len(self.waypoints):
                    self.waypoint_index = len(self.waypoints)
                    self.progress = 1.0
                    self._recover('RETURN_HOME', 'mission_complete', self.home, 'HOME_LANDED')
                    target = self.home
                else:
                    target = self.waypoints[self.waypoint_index]
            horizontal = self._track(target, (north, east), wind)
            return self._velocity_command(
                horizontal, self._climb(height), velocity, dt, target
            )

        if self.phase == 'HOLD':
            return self._velocity_command((0.0, 0.0), self._climb(height), velocity, dt, None)

        if self.phase in ('RETURN_HOME', 'DIVERT'):
            distance = math.dist(self._target, (north, east))
            speed = math.hypot(velocity[0], velocity[1])
            if distance < cfg.landing_radius_m and speed < 1.0:
                self.phase = 'LANDING'
                self._settled_s = self._still_s = 0.0
            else:
                return self._velocity_command(
                    self._track(self._target, (north, east), wind),
                    self._climb(height),
                    velocity,
                    dt,
                    self._target,
                )

        if self.phase == 'EMERGENCY_LAND':
            self._target = (north, east)
            self.phase = 'LANDING'
            self._settled_s = self._still_s = 0.0

        # LANDING: hold the target horizontally and descend.
        descent = (
            cfg.final_descent_speed_mps
            if height < cfg.final_descent_height_m
            else cfg.descent_speed_mps
        )
        if height < 0.15 and abs(velocity[2]) < 0.15:
            self._settled_s += dt
        else:
            self._settled_s = 0.0
        # A long stop while descending is a touchdown on something else, e.g. a roof.
        self._still_s = self._still_s + dt if abs(velocity[2]) < 0.1 else 0.0
        if self._settled_s > 0.8 or self._still_s > 3.0:
            outcome = self._landing_outcome
            on_target = math.dist(self._target, (north, east)) < cfg.site_tolerance_m
            if outcome != 'EMERGENCY_LANDED' and not (on_target and self._settled_s > 0.8):
                outcome = 'OFF_SITE_LANDED'
            self._finish(outcome)
            return Command()
        return self._velocity_command(
            self._hold(self._target, position), -descent, velocity, dt, None
        )

    def _finish(self, outcome) -> None:
        self.phase = 'FINISHED'
        self.outcome = outcome

    def _climb(self, height) -> float:
        cfg = self.config
        error = cfg.altitude_m - height
        return max(-cfg.descent_speed_mps, min(cfg.climb_speed_mps, 0.9 * error))

    @staticmethod
    def _hold(target, position):
        north = 0.6 * (target[0] - position[0])
        east = 0.6 * (target[1] - position[1])
        speed = math.hypot(north, east)
        scale = 2.0 / speed if speed > 2.0 else 1.0
        return north * scale, east * scale

    def _track(self, target, position, wind):
        cfg = self.config
        delta = (target[0] - position[0], target[1] - position[1])
        distance = math.hypot(*delta)
        if distance < 1e-6:
            return 0.0, 0.0
        direction = (delta[0] / distance, delta[1] / distance)
        airspeed = cfg.cruise_airspeed_mps * self._speed_factor
        if self.phase == 'MISSION':
            # A recovery ignores the advisory limit: the planner's energy estimate
            # assumes cruise airspeed, and slowing down into a headwind can use up
            # the battery before the vehicle gets home.
            airspeed = min(airspeed, self.airspeed_limit_mps)
        speed = achievable_ground_speed(
            direction, wind, airspeed, cfg.min_ground_speed_mps, cfg.max_ground_speed_mps
        )
        speed = min(speed, math.sqrt(2.0 * cfg.deceleration_mps2 * distance), 0.8 * distance)
        return direction[0] * speed, direction[1] * speed

    def _velocity_command(self, horizontal, vertical, velocity, dt, track) -> Command:
        """Slew-limit the setpoint and add integral action against steady wind drag."""
        cfg = self.config
        delta = (horizontal[0] - self._setpoint[0], horizontal[1] - self._setpoint[1])
        change = math.hypot(*delta)
        limit = cfg.max_acceleration_mps2 * dt
        scale = limit / change if change > limit else 1.0
        self._setpoint = (
            self._setpoint[0] + delta[0] * scale,
            self._setpoint[1] + delta[1] * scale,
        )
        setpoint = (*self._setpoint, vertical)
        for axis in range(3):
            step = cfg.integral_gain * (setpoint[axis] - velocity[axis]) * dt
            bound = cfg.integral_limit_mps if axis < 2 else 0.5
            self._integral[axis] = max(-bound, min(bound, self._integral[axis] + step))
        commanded = tuple(setpoint[i] + self._integral[i] for i in range(3))
        return Command(velocity=commanded, motors=True, track_xy=track)

    def _route_progress(self, position) -> float:
        lengths = [math.dist(a, b) for a, b in zip(self._route[:-1], self._route[1:])]
        total = sum(lengths)
        if total <= 0.0 or self.waypoint_index >= len(self.waypoints):
            return 1.0
        done = sum(lengths[: self.waypoint_index])
        remaining = math.dist(self._route[self.waypoint_index + 1], position)
        done += max(0.0, lengths[self.waypoint_index] - remaining)
        return min(1.0, done / total)
