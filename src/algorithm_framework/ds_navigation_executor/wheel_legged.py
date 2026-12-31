"""Differential-drive timed path tracker and rate-limited leg height reference."""
import math

import numpy as np

from contracts import angle_error


def intersects(zone, x, y, dx, dy, padding=0.):
    """Clip a finite lookahead segment against a closed map-frame rectangle."""
    first, last = 0., 1.
    for axis, origin, delta in (('x', x, dx), ('y', y, dy)):
        low, high = zone[axis + '_min'] - padding, zone[axis + '_max'] + padding
        if abs(delta) < 1e-12:
            if not low <= origin <= high:
                return False
        else:
            a, b = (low - origin) / delta, (high - origin) / delta
            first, last = max(first, min(a, b)), min(last, max(a, b))
    return first <= last + 1e-12


def segment_clock(duration, start, end, speed, profile, index):
    """Flatten the quintic's speed peak without changing its path or rest knots."""
    distance = math.dist(start[:2], end[:2])
    bearing = math.atan2(end[1] - start[1], end[0] - start[0])
    turn = abs(angle_error(bearing, start[2]))
    turn = min(turn, math.pi - turn)
    align = max(0., turn - .30) / profile.yaw_speed if distance > .005 else 0.
    travel = max(1.60 * distance / speed, math.sqrt(9.5 * distance / profile.acceleration),
                 1.60 * abs(end[2] - start[2]) / profile.yaw_speed)
    if travel >= duration:
        travel, warp = duration, 0.
    else:
        warp = .16
    total = align + travel
    times = np.linspace(0., total, math.ceil(total / .05) + 1)[index > 0:]
    fraction = np.maximum(0., times - align) / travel
    angle = 2. * np.pi * fraction
    phase = duration * (fraction + warp * np.sin(angle) / (2. * np.pi))
    rate = duration / travel * (1. + warp * np.cos(angle))
    ramp = -duration / travel**2 * (2. * np.pi * warp) * np.sin(angle)
    return times, phase, rate[:, None], ramp[:, None]


class WheelLeggedTracker:
    # compute returns body-forward speed, exactly zero lateral speed, and yaw rate.
    nonholonomic = True

    def __init__(self, profile, _library):
        self.profile = profile
        spec = self.spec = profile.robot_spec
        if (not spec or spec['holonomic'] or spec['max_vy'] != 0
                or not all(math.isfinite(spec[k]) and spec[k] > 0 for k in (
                    'height_rate_m_s', 'pre_crouch_distance_m', 'max_jerk_m_s3',
                    'stand_height_m', 'crouch_height_m'))
                or not 0 < spec['crouch_speed_scale'] <= 1
                or spec['crouch_height_m'] >= spec['stand_height_m']):
            raise ValueError('invalid wheel-legged robot specification')
        self.target_height = self.height_goal = spec['stand_height_m']
        self.last_ns = None
        self.reset_motion()

    def reset_motion(self):
        self.speed = self.acceleration = 0.
        self.aligning = False

    def schedule(self, state, direction, now_ns):
        dt = .05 if self.last_ns is None else min(.1, max(0., (now_ns - self.last_ns) * 1e-9))
        self.last_ns = now_ns
        spec = self.spec
        stand = spec['stand_height_m']
        goal = stand
        for zone in self.profile.low_clearance_zones:
            distance = direction * spec['pre_crouch_distance_m']
            # Keep a lowered body down until its trailing edge has cleared the portal.
            margin = spec['envelope']['radius_m'] if self.target_height < stand else 0.
            if (intersects(zone, state.x, state.y, distance * math.cos(state.yaw),
                           distance * math.sin(state.yaw))
                    or (margin and intersects(zone, state.x, state.y, 0., 0., margin))):
                goal = min(goal, zone['target_height_m'])
        self.height_goal = goal
        step = spec['height_rate_m_s'] * dt
        if abs(goal - self.target_height) < .04:
            step *= max(.25, abs(goal - self.target_height) / .04)
        self.target_height += max(-step, min(step, goal - self.target_height))
        return dt

    def slew(self, target, dt):
        # Leave enough velocity error to unwind acceleration at bounded jerk.
        jerk = self.spec['max_jerk_m_s3']
        delta = target - self.speed
        step = jerk * dt
        if dt <= 0.:
            return self.speed
        ticks = max(1, math.ceil(math.sqrt(.25 + 2. * abs(delta) / (step * dt)) - .5))
        magnitude = abs(delta) / (dt * ticks) + .5 * (ticks - 1) * step
        desired = math.copysign(min(self.profile.acceleration, magnitude), delta)
        self.acceleration += max(-step, min(step, desired - self.acceleration))
        self.speed += self.acceleration * dt
        return self.speed

    def compute(self, state, trajectory, now_ns):
        lookahead = .20 if abs(self.speed) < .12 else .14
        x, y, yaw, vx, vy, _ = trajectory.reference(now_ns, np.array([lookahead]))[0]
        dx, dy = x - state.x, y - state.y
        distance = math.hypot(dx, dy)
        # At a rest knot use the tangent when available, then the terminal heading.
        if distance < .005 and math.hypot(vx, vy) > .005:
            dx, dy = vx, vy
        elif distance < .005:
            remaining = trajectory.samples[np.searchsorted(trajectory.times, (now_ns - trajectory.start_ns)*1e-9):, :2]
            upcoming = np.flatnonzero(np.linalg.norm(remaining - state[:2], axis=1) > .005)
            if len(upcoming):
                dx, dy = remaining[upcoming[0]] - state[:2]
                yaw = math.atan2(dy, dx)
                if abs(angle_error(yaw, state.yaw)) > math.pi / 2:
                    yaw += math.pi
        bearing = math.atan2(dy, dx)
        error = angle_error(bearing, state.yaw)
        direction = -1 if abs(error) > math.pi / 2 else 1
        if direction < 0:
            error = angle_error(bearing + math.pi, state.yaw)
        dt = self.schedule(state, direction, now_ns)
        limit = self.profile.speed
        if min(self.target_height, self.height_goal) < self.spec['stand_height_m']:
            limit *= self.spec['crouch_speed_scale']

        end = now_ns >= trajectory.start_ns + round(trajectory.times[-1] * 1e9)
        if (end and distance <= .075) or (distance < .005 and math.hypot(vx, vy) <= .005):
            speed, omega = 0., 3. * angle_error(yaw, state.yaw)
        else:
            # Project map velocity onto the travel tangent. Align before translating.
            feedforward = vx * math.cos(bearing) + vy * math.sin(bearing)
            self.aligning = abs(error) > (.25 if self.aligning else .60)
            align = 0. if self.aligning else max(0., 1. - (error / .65)**2)
            correction = 2.2 * (distance - lookahead * feedforward)
            speed = direction * align * min(limit, max(0., feedforward + correction))
            curvature = 2. * math.sin(error) / max(.15, distance)
            omega = abs(speed) * curvature + 2.5 * error
        omega = max(-self.profile.yaw_speed, min(self.profile.yaw_speed, omega))
        return self.slew(speed, dt), 0.0, omega
