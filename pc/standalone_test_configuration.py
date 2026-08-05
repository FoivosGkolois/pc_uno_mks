from __future__ import annotations

from dataclasses import dataclass

if __package__:
    from .config_model import ToolConfig
    from .protocol import milli
else:
    from config_model import ToolConfig
    from protocol import milli


@dataclass(frozen=True)
class StandaloneTestConfiguration:
    """Temporary PC-side settings used only by the standalone timed-test tool.

    This block is intentionally separate from MotorConfiguration so it can be
    removed later when the Master Thesis becomes the effort-command source.
    """

    effort: float
    test_duration_s: float
    current_slew_a_s: float

    @classmethod
    def from_tool_config(cls, cfg: ToolConfig) -> "StandaloneTestConfiguration":
        cfg.validate()
        return cls(
            effort=cfg.effort,
            test_duration_s=cfg.test_duration_s,
            current_slew_a_s=cfg.current_slew_a_s,
        )

    def enable_fields(self) -> dict[str, int]:
        return {"slew_ma_s": milli(self.current_slew_a_s)}

    def start_fields(self) -> dict[str, int]:
        return {
            "effort_milli": milli(self.effort),
            "duration_ms": round(self.test_duration_s * 1000.0),
            "slew_ma_s": milli(self.current_slew_a_s),
        }
