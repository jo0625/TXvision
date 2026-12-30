"""Pure geometry and anti-spin center-lock selector used by the armor aimer."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional

# Preserve the original import path used by callers and existing tests.
from ballistic_solver import solve_ballistic_pitch


@dataclass(frozen=True)
class Point3:
    x: float
    y: float
    z: float


@dataclass
class PlateLockState:
    target_id: str
    frame_id: str
    stamp_s: float
    armor_yaw: float
    anti_spin_active: bool = False


def shortest_angular_distance(from_angle: float, to_angle: float) -> float:
    return math.atan2(math.sin(to_angle - from_angle), math.cos(to_angle - from_angle))


def reconstruct_armor_points(
    center: Point3,
    velocity: Point3,
    yaw: float,
    yaw_velocity: float,
    armor_count: int,
    radius_1: float,
    radius_2: float,
    dz: float,
    prediction_time: float = 0.0,
) -> list[Point3]:
    values = (
        center.x,
        center.y,
        center.z,
        velocity.x,
        velocity.y,
        velocity.z,
        yaw,
        yaw_velocity,
        radius_1,
        radius_2,
        dz,
        prediction_time,
    )
    if not all(math.isfinite(value) for value in values):
        raise ValueError("target state must be finite")
    if armor_count not in (1, 2, 3, 4):
        raise ValueError("armor_count must be 1, 2, 3, or 4")
    if armor_count != 1 and (radius_1 <= 0.0 or (armor_count == 4 and radius_2 <= 0.0)):
        raise ValueError("armor radii must be positive")
    if prediction_time < 0.0:
        raise ValueError("prediction_time must not be negative")

    predicted_center = Point3(
        center.x + velocity.x * prediction_time,
        center.y + velocity.y * prediction_time,
        center.z + velocity.z * prediction_time,
    )
    if armor_count == 1:
        # Target.position/velocity describe the observed plate directly.
        return [predicted_center]
    predicted_yaw = yaw + yaw_velocity * prediction_time
    points = []
    for index in range(armor_count):
        armor_yaw = predicted_yaw + index * 2.0 * math.pi / armor_count
        use_first_pair = armor_count != 4 or index % 2 == 0
        radius = radius_1 if use_first_pair else radius_2
        height_offset = 0.0 if use_first_pair else dz
        points.append(
            Point3(
                predicted_center.x - radius * math.cos(armor_yaw),
                predicted_center.y - radius * math.sin(armor_yaw),
                predicted_center.z + height_offset,
            )
        )
    return points


class RotatingPlateSelector:
    """Center-lock / narrow-window anti-spin selector for spinning multi-plate targets."""

    def __init__(
        self,
        switch_hysteresis_rad: float = math.radians(14.0),
        switch_upstream_bias_rad: float = math.radians(11.5),
        keep_max_phase_rad: float = math.radians(40.0),
        max_track_phase_rad: float = math.radians(32.0),
        spin_activation_rad_s: float = 0.5,
        anti_spin_enabled: bool = True,
        anti_spin_v_yaw_thres: float = 1.2,
        anti_spin_exit_ratio: float = 0.7,
        anti_spin_max_track_angle_rad: float = 0.0,
        stationary_center: bool = False,
        anti_spin_height_mode: str = "all",
    ) -> None:
        self.switch_hysteresis_rad = switch_hysteresis_rad
        self.switch_upstream_bias_rad = switch_upstream_bias_rad
        self.keep_max_phase_rad = keep_max_phase_rad
        self.max_track_phase_rad = max_track_phase_rad
        self.spin_activation_rad_s = spin_activation_rad_s
        self.anti_spin_enabled = anti_spin_enabled
        self.anti_spin_v_yaw_thres = anti_spin_v_yaw_thres
        self.anti_spin_exit_ratio = anti_spin_exit_ratio
        self.anti_spin_max_track_angle_rad = anti_spin_max_track_angle_rad
        self.stationary_center = stationary_center
        self.anti_spin_height_mode = anti_spin_height_mode
        self.last_selected_phase_rad: float = 0.0
        self.state: Optional[PlateLockState] = None

    def reset(self) -> None:
        self.state = None

    def select(
        self,
        center: Point3,
        velocity: Point3,
        yaw: float,
        yaw_velocity: float,
        armor_count: int,
        radius_1: float,
        radius_2: float,
        dz: float,
        prediction_time: float,
        origin: Point3,
        target_id: str,
        frame_id: str,
        stamp_s: float,
    ) -> tuple[list[Point3], Point3, int, float, bool]:
        effective_velocity = (
            Point3(0.0, 0.0, 0.0)
            if (armor_count != 1 and self.stationary_center)
            else velocity
        )
        candidates = reconstruct_armor_points(
            center,
            effective_velocity,
            yaw,
            yaw_velocity,
            armor_count,
            radius_1,
            radius_2,
            dz,
            prediction_time,
        )
        if armor_count == 1:
            self.last_selected_phase_rad = 0.0
            return candidates, candidates[0], 0, 0.0, False

        predicted_center = Point3(
            center.x + effective_velocity.x * prediction_time,
            center.y + effective_velocity.y * prediction_time,
            center.z + effective_velocity.z * prediction_time,
        )
        predicted_yaw = yaw + yaw_velocity * prediction_time
        dx = predicted_center.x - origin.x
        dy = predicted_center.y - origin.y
        dist_center = math.hypot(dx, dy)
        center_yaw = math.atan2(dy, dx) if dist_center > 0.0 else 0.0

        same_track = (
            self.state is not None
            and self.state.target_id == target_id
            and self.state.frame_id == frame_id
        )
        prev_anti_spin = self.state.anti_spin_active if same_track else False
        abs_vyaw = abs(yaw_velocity)
        if not self.anti_spin_enabled:
            anti_spin_active = False
        elif abs_vyaw >= self.anti_spin_v_yaw_thres:
            anti_spin_active = True
        elif abs_vyaw < self.anti_spin_v_yaw_thres * self.anti_spin_exit_ratio:
            anti_spin_active = False
        else:
            anti_spin_active = prev_anti_spin

        spinning = abs_vyaw >= self.spin_activation_rad_s
        spin_sign = 1.0 if yaw_velocity >= 0.0 else -1.0
        bias = self.switch_upstream_bias_rad * spin_sign if spinning else 0.0

        armor_yaws = []
        phases = []
        scores = []
        for index in range(armor_count):
            armor_yaw = predicted_yaw + index * 2.0 * math.pi / armor_count
            phase = shortest_angular_distance(center_yaw, armor_yaw)
            armor_yaws.append(armor_yaw)
            phases.append(phase)
            scores.append(abs(phase + bias))

        eligible_indices = list(range(armor_count))
        if (
            anti_spin_active
            and armor_count == 4
            and self.anti_spin_height_mode in ("low_only", "high_only")
            and abs(dz) > 0.015
        ):
            # Even indices (0, 2) are at z = center.z; odd indices (1, 3) are at z = center.z + dz.
            # This mapping is invariant across Tracker::handleArmorJump swaps where dz flips sign!
            even_is_low = dz >= 0.0
            want_low = self.anti_spin_height_mode == "low_only"
            use_even = even_is_low if want_low else (not even_is_low)
            eligible_indices = [0, 2] if use_even else [1, 3]

        best_index = min(eligible_indices, key=scores.__getitem__)
        if same_track and self.state is not None:
            dt = stamp_s - self.state.stamp_s
            if 0.0 <= dt <= 0.3:
                expected_yaw = self.state.armor_yaw + yaw_velocity * dt
                locked_index = min(
                    eligible_indices,
                    key=lambda idx: abs(shortest_angular_distance(expected_yaw, armor_yaws[idx])),
                )
                if (
                    abs(phases[locked_index]) < self.keep_max_phase_rad
                    and scores[locked_index] <= scores[best_index] + self.switch_hysteresis_rad
                ):
                    best_index = locked_index

        selected_phase = phases[best_index]
        self.last_selected_phase_rad = selected_phase
        selected_armor_yaw = armor_yaws[best_index]
        use_first_pair = armor_count != 4 or best_index % 2 == 0
        radius = radius_1 if use_first_pair else radius_2
        height_offset = 0.0 if use_first_pair else dz

        max_phase: Optional[float] = None
        if anti_spin_active:
            alpha = self.anti_spin_max_track_angle_rad
            if alpha <= 0.0:
                max_phase = 0.0
            else:
                sine_arg = (dist_center / max(radius, 1e-6)) * math.sin(alpha)
                if sine_arg >= 1.0:
                    max_phase = self.max_track_phase_rad
                else:
                    max_phase = min(
                        self.max_track_phase_rad, max(0.0, math.asin(sine_arg) - alpha)
                    )
        elif spinning:
            max_phase = self.max_track_phase_rad

        aim_world = candidates[best_index]
        if max_phase is not None and abs(selected_phase) > max_phase:
            clamped_phase = max(-max_phase, min(max_phase, selected_phase))
            clamped_yaw = center_yaw + clamped_phase
            aim_world = Point3(
                predicted_center.x - radius * math.cos(clamped_yaw),
                predicted_center.y - radius * math.sin(clamped_yaw),
                predicted_center.z + height_offset,
            )

        return candidates, aim_world, best_index, selected_armor_yaw, anti_spin_active

    def commit(
        self,
        target_id: str,
        frame_id: str,
        stamp_s: float,
        selected_armor_yaw: float,
        anti_spin_active: bool = False,
    ) -> None:
        self.state = PlateLockState(
            target_id=target_id,
            frame_id=frame_id,
            stamp_s=stamp_s,
            armor_yaw=selected_armor_yaw,
            anti_spin_active=anti_spin_active,
        )


def select_closest_forward_point(
    points: list[Point3], minimum_forward: float, minimum_distance: float
) -> Point3:
    valid = []
    for point in points:
        distance_squared = point.x * point.x + point.y * point.y + point.z * point.z
        if (
            all(math.isfinite(value) for value in (point.x, point.y, point.z))
            and point.x > minimum_forward
            and distance_squared >= minimum_distance * minimum_distance
        ):
            valid.append((distance_squared, point))
    if not valid:
        raise ValueError("no forward armor point is valid")
    return min(valid, key=lambda item: item[0])[1]


def geometric_angles(point: Point3) -> tuple[float, float]:
    if not all(math.isfinite(value) for value in (point.x, point.y, point.z)):
        raise ValueError("aim point must be finite")
    horizontal = math.hypot(point.x, point.y)
    if horizontal == 0.0:
        raise ValueError("aim point has no horizontal direction")
    return math.atan2(point.y, point.x), math.atan2(point.z, horizontal)
