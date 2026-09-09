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

    # Common standalone-test settings. Legacy fields are preserved unchanged.
    test_mode: str = "Legacy"
    effort: float = 0.0
    test_duration_s: float = 1.5
    iq_limit_a: float = 1.0
    current_slew_a_s: float = 0.3
    bypass_slew: bool = False

    # Repeated pulse profile.
    pulse_effort: float = 0.5
    pulse_hold_s: float = 1.0
    pulse_zero_s: float = 1.0
    pulse_count: int = 3

    # Staircase profile.
    staircase_max_effort: float = 1.0
    staircase_effort_step: float = 0.25
    staircase_hold_s: float = 1.0

    # Sine profile. The 2 s offset stabilization is fixed in firmware.
    sine_amplitude: float = 0.5
    sine_frequency_hz: float = 0.5
    sine_duration_s: float = 10.0
    sine_offset: float = 0.0

    def normalized(self) -> "ToolConfig":
        if self.link_dq:
            self.p_d = self.p_q
            self.i_d = self.i_q
            self.tf_d_s = self.tf_q_s
        return self

    def validate(self) -> None:
        self.normalized()
        if self.test_mode not in {"Legacy", "Pulse", "Staircase", "Sine"}:
            raise ValueError("Test mode must be Legacy, Pulse, Staircase, or Sine")

        numeric = asdict(self)
        numeric.pop("link_dq")
        numeric.pop("bypass_slew")
        numeric.pop("test_mode")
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

        if not -1.0 <= self.pulse_effort <= 1.0:
            raise ValueError("Pulse effort must be between -1 and +1")
        if not 0.01 <= self.pulse_hold_s <= 60.0:
            raise ValueError("Pulse hold duration must be 0.01–60 s")
        if not 0.0 <= self.pulse_zero_s <= 60.0:
            raise ValueError("Pulse zero duration must be 0–60 s")
        if int(self.pulse_count) != self.pulse_count or not 1 <= int(self.pulse_count) <= 1000:
            raise ValueError("Pulse count must be an integer between 1 and 1000")

        if not -1.0 <= self.staircase_max_effort <= 1.0:
            raise ValueError("Staircase max effort must be between -1 and +1")
        if not 0.001 <= self.staircase_effort_step <= 1.0:
            raise ValueError("Staircase effort step must be 0.001–1.0")
        if not 0.01 <= self.staircase_hold_s <= 60.0:
            raise ValueError("Staircase hold duration must be 0.01–60 s")

        if not 0.0 <= self.sine_amplitude <= 1.0:
            raise ValueError("Sine amplitude must be 0–1")
        if not -1.0 <= self.sine_offset <= 1.0:
            raise ValueError("Sine offset must be between -1 and +1")
        if abs(self.sine_offset) + self.sine_amplitude > 1.0 + 1e-12:
            raise ValueError("Sine offset + amplitude must keep effort inside [-1, +1]")
        if not 0.01 <= self.sine_frequency_hz <= 20.0:
            raise ValueError("Sine frequency must be 0.01–20 Hz")
        if not 0.2 <= self.sine_duration_s <= 60.0:
            raise ValueError("Sine duration must be 0.2–60 s")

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
