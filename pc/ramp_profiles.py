from __future__ import annotations

from enum import IntEnum
import math


class RampProfile(IntEnum):
    LINEAR = 0
    SMOOTHSTEP = 1
    S_CURVE = 2
    EXPONENTIAL = 3


PROFILE_LABELS: tuple[str, ...] = (
    "Linear",
    "Smoothstep",
    "S-curve",
    "Exponential",
)

_LABEL_TO_PROFILE = {
    "linear": RampProfile.LINEAR,
    "smoothstep": RampProfile.SMOOTHSTEP,
    "s-curve": RampProfile.S_CURVE,
    "s_curve": RampProfile.S_CURVE,
    "scurve": RampProfile.S_CURVE,
    "exponential": RampProfile.EXPONENTIAL,
}


def parse_profile(value: str | int | RampProfile) -> RampProfile:
    if isinstance(value, RampProfile):
        return value
    if isinstance(value, int):
        try:
            return RampProfile(value)
        except ValueError as exc:
            raise ValueError(f"Unknown ramp profile id: {value}") from exc
    key = str(value).strip().lower()
    try:
        return _LABEL_TO_PROFILE[key]
    except KeyError as exc:
        raise ValueError(f"Unknown ramp profile: {value}") from exc


def profile_label(value: str | int | RampProfile) -> str:
    return PROFILE_LABELS[int(parse_profile(value))]


def normalized_value(
    profile: str | int | RampProfile,
    progress: float,
    *,
    descending: bool = False,
) -> float:
    """Return normalized progress in [0, 1].

    Exponential is mirrored for descent: rise is slow-to-fast, while descent is
    fast-to-slow. The other profiles are symmetric.
    """
    p = min(1.0, max(0.0, float(progress)))
    selected = parse_profile(profile)
    if selected == RampProfile.LINEAR:
        return p
    if selected == RampProfile.SMOOTHSTEP:
        return p * p * (3.0 - 2.0 * p)
    if selected == RampProfile.S_CURVE:
        return p * p * p * (p * (p * 6.0 - 15.0) + 10.0)

    k = 3.0
    denominator = math.exp(k) - 1.0
    if descending:
        return (1.0 - math.exp(-k * p)) / (1.0 - math.exp(-k))
    return (math.exp(k * p) - 1.0) / denominator


def maximum_normalized_slope(profile: str | int | RampProfile) -> float:
    selected = parse_profile(profile)
    if selected == RampProfile.LINEAR:
        return 1.0
    if selected == RampProfile.SMOOTHSTEP:
        return 1.5
    if selected == RampProfile.S_CURVE:
        return 1.875
    k = 3.0
    return k * math.exp(k) / (math.exp(k) - 1.0)
