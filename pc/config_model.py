from __future__ import annotations

from dataclasses import asdict, dataclass
from pathlib import Path
import json
import math


@dataclass
class ToolConfig:
    voltage_limit_v: float = 22.0

    link_dq: bool = True
    p_q: float = 100.0
    i_q: float = 20.0
    tf_q_s: float = 0.002
    p_d: float = 100.0
    i_d: float = 20.0
    tf_d_s: float = 0.002

    effort: float = 0.0
    test_duration_s: float = 1.5
    iq_limit_a: float = 1.0
    current_slew_a_s: float = 0.3
    rise_profile: str = "Linear"
    fall_profile: str = "Linear"

    def normalized(self) -> "ToolConfig":
        if self.link_dq:
            self.p_d = self.p_q
            self.i_d = self.i_q
            self.tf_d_s = self.tf_q_s
        return self

    def validate(self) -> None:
        self.normalized()
        numeric = asdict(self)
        numeric.pop("link_dq")
        numeric.pop("rise_profile")
        numeric.pop("fall_profile")
        for key, value in numeric.items():
            if not isinstance(value, (int, float)) or not math.isfinite(float(value)):
                raise ValueError(f"{key} must be a finite number")

        if not 1.0 <= self.voltage_limit_v <= 24.0:
            raise ValueError("Voltage limit must be 1–24 V")
        for name, value in (("Pq", self.p_q), ("Pd", self.p_d)):
            if not 0.0 <= value <= 10000.0:
                raise ValueError(f"{name} is outside firmware limits")
        for name, value in (("Iq", self.i_q), ("Id", self.i_d)):
            if not 0.0 <= value <= 1_000_000.0:
                raise ValueError(f"{name} is outside firmware limits")
        for name, value in (("Tf q", self.tf_q_s), ("Tf d", self.tf_d_s)):
            # Zero disables practical smoothing; the upper bound is only the u32 µs wire format.
            if not 0.0 <= value <= 4294.967295:
                raise ValueError(f"{name} must be non-negative and protocol-representable")

        if not -1.0 <= self.effort <= 1.0:
            raise ValueError("Effort must be between -1 and +1")
        if not 0.2 <= self.test_duration_s <= 120.0:
            raise ValueError("Test hold duration must be 0.2–120 s")
        if not 0.05 <= self.iq_limit_a <= 7.0:
            raise ValueError("Iq limit must be 0.05–7.0 A")
        if not 0.01 <= self.current_slew_a_s <= 200.0:
            raise ValueError("Iq slew must be 0.01–200 A/s")

        try:
            if __package__:
                from .ramp_profiles import profile_label
            else:
                from ramp_profiles import profile_label
            self.rise_profile = profile_label(self.rise_profile)
            self.fall_profile = profile_label(self.fall_profile)
        except ValueError as exc:
            raise ValueError(str(exc)) from exc

    def to_dict(self) -> dict[str, object]:
        self.normalized()
        return asdict(self)


def load_config(path: Path) -> ToolConfig:
    if not path.exists():
        return ToolConfig()
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
        allowed = ToolConfig.__dataclass_fields__.keys()
        cfg = ToolConfig(**{key: value for key, value in raw.items() if key in allowed})
        cfg.validate()
        return cfg
    except Exception:
        return ToolConfig()


def save_config(path: Path, cfg: ToolConfig) -> None:
    cfg.validate()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(cfg.to_dict(), indent=2), encoding="utf-8")
