from __future__ import annotations

from dataclasses import asdict, dataclass
from pathlib import Path
import json
import math


@dataclass
class ToolConfig:
    voltage_limit_v: float = 22.0
    alignment_voltage_v: float = 3.0
    foc_period_us: int = 500
    modulation: str = "SinePWM"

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
    command_sign: int = 1
    display_velocity_sign: int = 1
    telemetry_ms: int = 10

    def normalized(self) -> "ToolConfig":
        if self.link_dq:
            self.p_d = self.p_q
            self.i_d = self.i_q
            self.tf_d_s = self.tf_q_s
        return self

    def validate(self) -> None:
        self.normalized()
        numeric = asdict(self)
        numeric.pop("modulation")
        numeric.pop("link_dq")
        for key, value in numeric.items():
            if not isinstance(value, (int, float)) or not math.isfinite(float(value)):
                raise ValueError(f"{key} must be a finite number")

        if not 1.0 <= self.voltage_limit_v <= 24.0:
            raise ValueError("Voltage limit must be 1–24 V")
        if not 0.5 <= self.alignment_voltage_v <= 6.0:
            raise ValueError("Alignment voltage must be 0.5–6 V")
        # No arbitrary tuning range: only values representable by the internal protocol.
        if not 1 <= self.foc_period_us <= 0xFFFFFFFF:
            raise ValueError("FOC period must be a positive integer")
        if self.modulation not in {"SinePWM", "SpaceVectorPWM"}:
            raise ValueError("Unknown PWM modulation")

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
        if self.command_sign not in {-1, 1}:
            raise ValueError("Command sign must be -1 or +1")
        if self.display_velocity_sign not in {-1, 1}:
            raise ValueError("Displayed velocity sign must be -1 or +1")
        if not 10 <= self.telemetry_ms <= 1000:
            raise ValueError("Telemetry period must be 10–1000 ms")

    @property
    def modulation_code(self) -> int:
        return 1 if self.modulation == "SpaceVectorPWM" else 0

    def to_dict(self) -> dict[str, object]:
        self.normalized()
        return asdict(self)


def load_config(path: Path) -> ToolConfig:
    if not path.exists():
        return ToolConfig()
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
        # One-time compatibility migration from the old GUI-only field name.
        if "display_velocity_sign" not in raw and "display_angle_sign" in raw:
            raw["display_velocity_sign"] = raw["display_angle_sign"]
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
