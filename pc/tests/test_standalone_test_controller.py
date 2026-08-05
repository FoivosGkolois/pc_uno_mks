from __future__ import annotations

from pc.motor_configuration import MotorConfiguration
from pc.standalone_test_configuration import StandaloneTestConfiguration
from pc.standalone_test_controller import StandaloneTestController


def test_start_builds_existing_complete_payload_and_updates_status():
    sent = []
    statuses = []

    def send(name, **kwargs):
        sent.append((name, kwargs))
        return 17

    controller = StandaloneTestController(
        send_command=send,
        test_config_provider=lambda: StandaloneTestConfiguration(
            effort=0.4,
            test_duration_s=2.5,
            current_slew_a_s=1.2,
        ),
        motor_config_provider=lambda: MotorConfiguration(
            voltage_limit_v=24.0,
            p_q=10.0,
            i_q=2.0,
            tf_q_s=0.002,
            p_d=10.0,
            i_d=2.0,
            tf_d_s=0.002,
            iq_limit_a=3.0,
        ),
        set_status=statuses.append,
    )

    assert controller.start() == 17
    name, kwargs = sent[0]
    assert name == "START_TEST"
    assert kwargs["effort_milli"] == 400
    assert kwargs["duration_ms"] == 2500
    assert kwargs["slew_ma_s"] == 1200
    assert kwargs["iq_limit_ma"] == 3000
    assert kwargs["rise_profile"] == 0
    assert kwargs["fall_profile"] == 0
    assert callable(kwargs["on_ack"])
    assert statuses == ["TEST REQUESTED"]


def test_start_and_abort_ack_statuses_are_preserved():
    callbacks = {}
    statuses = []

    def send(name, **kwargs):
        callbacks[name] = kwargs["on_ack"]
        return 1

    controller = StandaloneTestController(
        send_command=send,
        test_config_provider=lambda: StandaloneTestConfiguration(0.1, 1.0, 0.5),
        motor_config_provider=lambda: MotorConfiguration(24.0, 10.0, 2.0, 0.002, 10.0, 2.0, 0.002, 1.0),
        set_status=statuses.append,
    )

    controller.start()
    callbacks["START_TEST"](True, {})
    controller.abort()
    callbacks["ABORT_TEST"](True, {})

    assert statuses[-2:] == [
        "TEST ACCEPTED — WAITING FOR START EVENT",
        "TEST ABORT REQUESTED — RAMPING TO ZERO",
    ]
