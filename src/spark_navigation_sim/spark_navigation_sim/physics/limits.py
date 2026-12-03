"""Load Spot speed limits for physics runs."""

from dataclasses import dataclass
from pathlib import Path

from ..io.scenario_schema import InputError, fields, load_yaml, number

DEFAULT_PHYSICS_CONFIG = Path("config/physics/spot.yaml")


@dataclass(frozen=True)
class PhysicsLimits:
    max_linear_speed_mps: float
    max_angular_speed_radps: float

    def capped_by(self, robot):
        return PhysicsLimits(
            min(self.max_linear_speed_mps, robot.linear_speed),
            min(self.max_angular_speed_radps, robot.angular_speed),
        )


def load_physics_limits(path=DEFAULT_PHYSICS_CONFIG):
    data = load_yaml(path)
    try:
        fields(data, "max_linear_speed_mps max_angular_speed_radps")
        return PhysicsLimits(
            number(data["max_linear_speed_mps"], "max_linear_speed_mps", 0),
            number(data["max_angular_speed_radps"], "max_angular_speed_radps", 0),
        )
    except InputError as error:
        raise InputError(f"{path}: {error}") from error
