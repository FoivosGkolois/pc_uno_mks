from __future__ import annotations

import pytest

from pc.ramp_profiles import (
    RampProfile,
    maximum_normalized_slope,
    normalized_value,
    parse_profile,
    profile_label,
)


@pytest.mark.parametrize("profile", list(RampProfile))
def test_profiles_have_exact_endpoints_and_are_monotonic(profile):
    values = [normalized_value(profile, i / 100.0) for i in range(101)]
    assert values[0] == pytest.approx(0.0)
    assert values[-1] == pytest.approx(1.0)
    assert all(a <= b for a, b in zip(values, values[1:]))


def test_exponential_is_mirrored_for_fall():
    rise_mid = normalized_value(RampProfile.EXPONENTIAL, 0.5)
    fall_mid = normalized_value(RampProfile.EXPONENTIAL, 0.5, descending=True)
    assert rise_mid < 0.5
    assert fall_mid > 0.5


def test_profile_labels_and_parsing_are_stable():
    assert parse_profile("S-curve") == RampProfile.S_CURVE
    assert profile_label(RampProfile.EXPONENTIAL) == "Exponential"
    with pytest.raises(ValueError):
        parse_profile("unknown")


def test_maximum_slopes_are_not_below_linear():
    assert all(maximum_normalized_slope(profile) >= 1.0 for profile in RampProfile)
