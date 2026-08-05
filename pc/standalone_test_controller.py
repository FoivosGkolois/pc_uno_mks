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
StatusSetter = Callable[[str], None]
TestConfigProvider = Callable[[], StandaloneTestConfiguration]
MotorConfigProvider = Callable[[], MotorConfiguration]


class StandaloneTestController:
    """Temporary PC-side timed-test workflow.

    This controller owns only the standalone START_TEST / ABORT_TEST behavior.
    It is intentionally isolated so the Master Thesis integration can remove
    this whole block without touching the permanent motor configuration or
    R4-MKS communication path.
    """

    def __init__(
        self,
        *,
        send_command: SendCommand,
        test_config_provider: TestConfigProvider,
        motor_config_provider: MotorConfigProvider,
        set_status: StatusSetter,
    ) -> None:
        self._send_command = send_command
        self._test_config_provider = test_config_provider
        self._motor_config_provider = motor_config_provider
        self._set_status = set_status

    def start(self) -> int:
        command_id = self._send_command(
            "START_TEST",
            on_ack=self._after_start_request,
            **self._test_config_provider().start_fields(),
            **self._motor_config_provider().enable_fields(),
        )
        self._set_status("TEST REQUESTED")
        return command_id

    def _after_start_request(self, ok: bool, values: dict[str, Any]) -> None:
        self._set_status(
            "TEST ACCEPTED — WAITING FOR START EVENT"
            if ok
            else f"TEST FAILED: {values.get('reason')}"
        )

    def abort(self) -> int:
        return self._send_command(
            "ABORT_TEST",
            on_ack=self._after_abort_request,
        )

    def _after_abort_request(self, ok: bool, values: dict[str, Any]) -> None:
        self._set_status(
            "TEST ABORT REQUESTED — RAMPING TO ZERO"
            if ok
            else f"ABORT FAILED: {values.get('reason')}"
        )
