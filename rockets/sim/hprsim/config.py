"""Load a flight case.

A number in the JSON is exact. An object with `mean`, `std`, and `tolerance`
is a truncated normal: draws come from N(mean, std) and are kept only when
they land inside mean ± tolerance. `tolerance` is a hard half-width in the
same unit as the mean, so a measurement you do not believe can be off by
more than that never enters the run. An object with `values` is discrete.
Each listed value is flown as its own cloud, not sampled inside the cloud.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

from hprsim.units import convert, si_name


@dataclass
class Spread:
    """Continuous input. `std` of 0, or `tolerance` of 0, stays on the mean."""

    name: str
    mean: float
    std: float
    tolerance: float
    unit: str
    si_unit: str

    @property
    def mean_si(self) -> float:
        return convert(self.mean, self.unit)

    @property
    def std_si(self) -> float:
        if self.unit in ("C", "F", "K"):
            # A temperature std is a delta. Fahrenheit and Celsius deltas differ.
            if self.unit == "F":
                return self.std * 5.0 / 9.0
            return self.std
        if self.unit == "deg":
            return self.std
        from hprsim.units import TO_SI
        return self.std * TO_SI[self.unit][1]

    @property
    def tolerance_si(self) -> float:
        if self.unit in ("C", "F", "K"):
            if self.unit == "F":
                return self.tolerance * 5.0 / 9.0
            return self.tolerance
        if self.unit == "deg":
            return self.tolerance
        from hprsim.units import TO_SI
        return self.tolerance * TO_SI[self.unit][1]


@dataclass
class Choices:
    """Discrete input. Every value is crossed with the Monte Carlo cloud."""

    name: str
    values: list[float]
    unit: str
    si_unit: str

    @property
    def values_si(self) -> list[float]:
        return [convert(v, self.unit) for v in self.values]


@dataclass
class Gate:
    name: str
    value: float
    unit: str
    sense: str  # "min" or "max"

    @property
    def value_si(self) -> float:
        if self.unit == "cal":
            return self.value
        return convert(self.value, self.unit)


@dataclass
class Case:
    path: Path
    rocket_file: Path
    openrocket_app: Path | None
    motor_manufacturer: str
    motor_designation: str
    delays_s: list[float]
    primary_delay_s: float
    samples: int
    seed: int
    site_name: str
    latitude_deg: float
    longitude_deg: float
    altitude_m: float
    spreads: dict[str, Spread]
    choices: dict[str, Choices]
    gates: list[Gate]
    raw: dict = field(repr=False)


REQUIRED_SPREADS = (
    "empty_mass",
    "cg_from_nose",
    "rail_angle",
    "wind_speed",
    "wind_direction",
    "temperature",
    "pressure",
)


def _spread(name: str, body: dict) -> Spread:
    for key in ("mean", "std", "tolerance", "unit"):
        if key not in body:
            raise ValueError(f"{name} needs {key}")
    if body["std"] < 0 or body["tolerance"] < 0:
        raise ValueError(f"{name} std and tolerance must be >= 0")
    unit = body["unit"]
    return Spread(name, float(body["mean"]), float(body["std"]), float(body["tolerance"]), unit, si_name(unit))


def _choices(name: str, body: dict) -> Choices:
    if "values" not in body or "unit" not in body:
        raise ValueError(f"{name} needs values and unit")
    values = [float(v) for v in body["values"]]
    if not values:
        raise ValueError(f"{name} values is empty")
    unit = body["unit"]
    return Choices(name, values, unit, si_name(unit))


def _input(name: str, body):
    if isinstance(body, dict) and "values" in body:
        return _choices(name, body)
    if isinstance(body, dict) and "mean" in body:
        return _spread(name, body)
    raise ValueError(f"{name} must be a mean/std/tolerance object or a values list")


def load_case(path: Path) -> Case:
    path = path.resolve()
    try:
        raw = json.loads(path.read_text())
    except json.JSONDecodeError as exc:
        raise ValueError(f"{path} is not valid JSON: {exc.msg} (line {exc.lineno})") from exc
    rocket_file = (path.parent / raw["rocket_file"]).resolve()
    if not rocket_file.is_file():
        raise FileNotFoundError(rocket_file)
    app = raw.get("openrocket_app")
    inputs = raw["inputs"]
    parsed: dict[str, Spread | Choices] = {}
    for name in REQUIRED_SPREADS:
        if name not in inputs:
            raise ValueError(f"inputs.{name} is required")
        item = _input(name, inputs[name])
        if not isinstance(item, Spread):
            raise ValueError(f"inputs.{name} is a continuous factor, so it takes mean, std, and tolerance")
        parsed[name] = item
    if "rail_length" not in inputs:
        raise ValueError("inputs.rail_length is required")
    rail = _input("rail_length", inputs["rail_length"])
    if not isinstance(rail, Choices):
        raise ValueError("inputs.rail_length takes a values list, so each rail is its own cloud")
    parsed["rail_length"] = rail

    chute = inputs.get("chute_diameter")
    if chute is not None:
        item = _input("chute_diameter", chute)
        if not isinstance(item, Spread):
            raise ValueError("chute_diameter is continuous")
        parsed["chute_diameter"] = item

    gates = []
    for name, body in raw.get("gates", {}).items():
        gates.append(Gate(name, float(body["value"]), body["unit"], body["sense"]))

    mc = raw["monte_carlo"]
    site = raw["site"]
    motor = raw["motor"]
    return Case(
        path=path,
        rocket_file=rocket_file,
        openrocket_app=Path(app) if app else None,
        motor_manufacturer=motor["manufacturer"],
        motor_designation=motor["designation"],
        delays_s=[float(v) for v in motor["delays_s"]],
        primary_delay_s=float(mc["primary_delay_s"]),
        samples=int(mc["samples"]),
        seed=int(mc["seed"]),
        site_name=site["name"],
        latitude_deg=float(site["latitude_deg"]),
        longitude_deg=float(site["longitude_deg"]),
        altitude_m=float(site["altitude_m"]),
        spreads={k: v for k, v in parsed.items() if isinstance(v, Spread)},
        choices={k: v for k, v in parsed.items() if isinstance(v, Choices)},
        gates=gates,
        raw=raw,
    )
