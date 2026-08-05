from __future__ import annotations

from collections.abc import Callable
from typing import Any

if __package__:
    from .motor_configuration import MotorConfiguration
    from .standalone_test_configuration import StandaloneTestConfiguration
else:
    from motor_configuration import MotorConfiguration
    from standalone_test_configuration import StandaloneTestConfiguration

SendCommand = Callable[..., int]
MotorConfigProvider = Callable[[], MotorConfiguration]
TestConfigProvider = Callable[[], StandaloneTestConfiguration]


class MotorCommandInterface:
    """Permanent PC-side command boundary for the R4/MKS motor subsystem.

    This block owns command construction only. It does not own GUI state,
    test timing, ramps, telemetry parsing, or safety-state decisions.
    """

    def __init__(
        self,
        *,
        send_command: SendCommand,
        motor_config_provider: MotorConfigProvider,
        test_config_provider: TestConfigProvider,
    ) -> None:
        self._send_command = send_command
        self._motor_config_provider = motor_config_provider
        self._test_config_provider = test_config_provider

    def configure_initialization(self, *, on_ack: Callable[..., Any]) -> int:
        return self._send_command(
            "CONFIG_INIT",
            on_ack=on_ack,
            **self._motor_config_provider().initialization_fields(),
        )

    def initialize_foc(self, *, on_done: Callable[..., Any], timeout_s: float = 60.0) -> int:
        return self._send_command(
            "INIT_FOC",
            on_done=on_done,
            timeout_s=timeout_s,
        )

    def apply_current_pi(self, *, on_done: Callable[..., Any]) -> int:
        return self._send_command(
            "APPLY_PI",
            on_done=on_done,
            **self._motor_config_provider().pi_fields(),
        )

    def enable_at_zero(self, *, on_ack: Callable[..., Any]) -> int:
        return self._send_command(
            "ENABLE",
            on_ack=on_ack,
            **self._motor_config_provider().enable_fields(),
            **self._test_config_provider().enable_fields(),
        )

    def disable(self, *, on_ack: Callable[..., Any]) -> int:
        return self._send_command("DISABLE", on_ack=on_ack)

    def stop(self, *, on_ack: Callable[..., Any]) -> int:
        return self._send_command("STOP", on_ack=on_ack)

    def reset_fault(self, *, on_ack: Callable[..., Any]) -> int:
        return self._send_command("RESET_FAULT", on_ack=on_ack)
