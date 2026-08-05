from pc.motor_command_interface import MotorCommandInterface
from pc.motor_configuration import MotorConfiguration
from pc.standalone_test_configuration import StandaloneTestConfiguration


def _motor_config() -> MotorConfiguration:
    return MotorConfiguration(
        voltage_limit_v=24.0,
        p_q=10.0,
        i_q=2.0,
        tf_q_s=0.002,
        p_d=10.0,
        i_d=2.0,
        tf_d_s=0.002,
        iq_limit_a=4.0,
    )


def _test_config() -> StandaloneTestConfiguration:
    return StandaloneTestConfiguration(effort=0.5, test_duration_s=2.0, current_slew_a_s=1.0)


def test_motor_command_interface_builds_existing_commands_without_new_behavior():
    calls = []

    def send(name, **kwargs):
        calls.append((name, kwargs))
        return len(calls)

    interface = MotorCommandInterface(
        send_command=send,
        motor_config_provider=_motor_config,
        test_config_provider=_test_config,
    )
    callback = lambda *_: None

    interface.configure_initialization(on_ack=callback)
    interface.initialize_foc(on_done=callback)
    interface.apply_current_pi(on_done=callback)
    interface.enable_at_zero(on_ack=callback)
    interface.disable(on_ack=callback)
    interface.reset_fault(on_ack=callback)
    interface.stop(on_ack=callback)

    assert [name for name, _ in calls] == [
        "CONFIG_INIT", "INIT_FOC", "APPLY_PI", "ENABLE", "DISABLE", "RESET_FAULT", "STOP"
    ]
    assert calls[3][1]["iq_limit_ma"] == 4000
    assert calls[3][1]["slew_ma_s"] == 1000
