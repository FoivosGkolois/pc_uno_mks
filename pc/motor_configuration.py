from __future__ import annotations

from dataclasses import dataclass

if __package__:
    from .config_model import ToolConfig
    from .protocol import microseconds, milli
else:
    from config_model import ToolConfig
    from protocol import microseconds, milli


@dataclass(frozen=True)
class MotorConfiguration:
    """Permanent PC-side representation of settings pushed toward the motor path.

    This block deliberately excludes standalone test settings such as effort,
    duration and slew. ``link_dq`` also remains a GUI convenience only; by the
    time this object is created the copied q/d values are already explicit.
    """

    voltage_limit_v: float
    p_q: float
    i_q: float
    tf_q_s: float
    p_d: float
    i_d: float
    tf_d_s: float
    iq_limit_a: float

    @classmethod
    def from_tool_config(cls, cfg: ToolConfig) -> "MotorConfiguration":
        # ToolConfig.validate() performs the single existing limits check and
        # resolves the optional PC-only q→d mirroring before values are copied.
        cfg.validate()
        return cls(
            voltage_limit_v=cfg.voltage_limit_v,
            p_q=cfg.p_q,
            i_q=cfg.i_q,
            tf_q_s=cfg.tf_q_s,
            p_d=cfg.p_d,
            i_d=cfg.i_d,
            tf_d_s=cfg.tf_d_s,
            iq_limit_a=cfg.iq_limit_a,
        )

    def pi_fields(self) -> dict[str, int]:
        return {
            "p_q_milli": milli(self.p_q),
            "i_q_milli": milli(self.i_q),
            "tf_q_us": microseconds(self.tf_q_s),
            "p_d_milli": milli(self.p_d),
            "i_d_milli": milli(self.i_d),
            "tf_d_us": microseconds(self.tf_d_s),
        }

    def initialization_fields(self) -> dict[str, int]:
        return {
            "voltage_limit_mv": milli(self.voltage_limit_v),
            **self.pi_fields(),
        }

    def enable_fields(self) -> dict[str, int]:
        return {"iq_limit_ma": milli(self.iq_limit_a)}
