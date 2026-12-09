"""Convert the units a case file is allowed to use into SI."""

# Each unit maps to the multiplier that produces the SI unit named in the comment.
TO_SI = {
    "kg": ("kg", 1.0),
    "g": ("kg", 0.001),
    "m": ("m", 1.0),
    "in": ("m", 0.0254),
    "ft": ("m", 0.3048),
    "m/s": ("m/s", 1.0),
    "ft/s": ("m/s", 0.3048),
    "mph": ("m/s", 0.44704),
    "deg": ("rad", 1.0),  # angles stay in degrees until the flight call
    "rad": ("rad", 1.0),
    "K": ("K", 1.0),
    "C": ("K", 1.0),
    "F": ("K", 1.0),
    "Pa": ("Pa", 1.0),
    "hPa": ("Pa", 100.0),
    "cal": ("cal", 1.0),
}


def to_kelvin(value: float, unit: str) -> float:
    if unit == "K":
        return value
    if unit == "C":
        return value + 273.15
    if unit == "F":
        return (value - 32.0) * 5.0 / 9.0 + 273.15
    raise ValueError(f"temperature unit {unit!r} is not K, C, or F")


def convert(value: float, unit: str) -> float:
    """Return `value` in the SI partner of `unit`. Angles stay in degrees."""
    if unit not in TO_SI:
        raise ValueError(f"unknown unit {unit!r}")
    if unit in ("K", "C", "F"):
        return to_kelvin(value, unit)
    if unit == "deg":
        return value
    return value * TO_SI[unit][1]


def si_name(unit: str) -> str:
    if unit not in TO_SI:
        raise ValueError(f"unknown unit {unit!r}")
    if unit in ("K", "C", "F"):
        return "K"
    if unit == "deg":
        return "deg"
    return TO_SI[unit][0]
