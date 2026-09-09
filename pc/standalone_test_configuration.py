from __future__ import annotations

from dataclasses import dataclass

if __package__:
    from .config_model import ToolConfig
    from .protocol import milli
else:
    from config_model import ToolConfig
    from protocol import milli


MODE_TO_WIRE = {
    "Legacy": 0,
    "Pulse": 1,
    "Staircase": 2,
    "Sine": 3,
}


@dataclass(frozen=True)
class StandaloneTestConfiguration:
    """PC-side configuration for the deterministic standalone test profiles."""

    # Preserve the original first three fields/order for legacy callers.
    effort: float = 0.0
    test_duration_s: float = 1.5
    current_slew_a_s: float = 0.3
    mode: str = "Legacy"
    bypass_slew: bool = False

    pulse_effort: float = 0.5
    pulse_hold_s: float = 1.0
    pulse_zero_s: float = 1.0
    pulse_count: int = 3

    staircase_max_effort: float = 1.0
    staircase_effort_step: float = 0.25
    staircase_hold_s: float = 1.0

    sine_amplitude: float = 0.5
    sine_frequency_hz: float = 0.5
    sine_duration_s: float = 10.0
    sine_offset: float = 0.0

    @classmethod
    def from_tool_config(cls, cfg: ToolConfig) -> "StandaloneTestConfiguration":
        cfg.validate()
        return cls(
            mode=cfg.test_mode,
            current_slew_a_s=cfg.current_slew_a_s,
            bypass_slew=cfg.bypass_slew,
            effort=cfg.effort,
            test_duration_s=cfg.test_duration_s,
            pulse_effort=cfg.pulse_effort,
            pulse_hold_s=cfg.pulse_hold_s,
            pulse_zero_s=cfg.pulse_zero_s,
            pulse_count=cfg.pulse_count,
            staircase_max_effort=cfg.staircase_max_effort,
            staircase_effort_step=cfg.staircase_effort_step,
            staircase_hold_s=cfg.staircase_hold_s,
            sine_amplitude=cfg.sine_amplitude,
            sine_frequency_hz=cfg.sine_frequency_hz,
            sine_duration_s=cfg.sine_duration_s,
            sine_offset=cfg.sine_offset,
        )

    def enable_fields(self) -> dict[str, int]:
        return {"slew_ma_s": milli(self.current_slew_a_s)}

    def start_fields(self) -> dict[str, int]:
        mode = MODE_TO_WIRE[self.mode]
        common = {
            "mode": mode,
            "slew_ma_s": milli(self.current_slew_a_s),
            "bypass_slew": int(self.bypass_slew),
        }

        if self.mode == "Legacy":
            return {
                **common,
                "effort_milli": milli(self.effort),
                "duration_ms": round(self.test_duration_s * 1000.0),
            }

        if self.mode == "Pulse":
            return {
                **common,
                "effort_milli": milli(self.pulse_effort),
                "duration_ms": round(self.pulse_hold_s * 1000.0),
                "zero_ms": round(self.pulse_zero_s * 1000.0),
                "pulse_count": int(self.pulse_count),
            }

        if self.mode == "Staircase":
            return {
                **common,
                "max_effort_milli": milli(self.staircase_max_effort),
                "step_milli": milli(self.staircase_effort_step),
                "duration_ms": round(self.staircase_hold_s * 1000.0),
            }

        if self.mode == "Sine":
            return {
                **common,
                "amplitude_milli": milli(self.sine_amplitude),
                "frequency_millihz": milli(self.sine_frequency_hz),
                "duration_ms": round(self.sine_duration_s * 1000.0),
                "offset_milli": milli(self.sine_offset),
            }

        raise ValueError(f"Unsupported test mode: {self.mode}")
