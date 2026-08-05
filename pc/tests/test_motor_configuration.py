from pc.config_model import ToolConfig
from pc.motor_configuration import MotorConfiguration


def test_motor_configuration_collects_only_permanent_motor_settings():
    cfg = ToolConfig(
        voltage_limit_v=24.0,
        link_dq=False,
        p_q=10.0,
        i_q=2.0,
        tf_q_s=0.002,
        p_d=11.0,
        i_d=3.0,
        tf_d_s=0.003,
        iq_limit_a=4.0,
        effort=0.8,
        test_duration_s=5.0,
        current_slew_a_s=6.0,
    )

    motor = MotorConfiguration.from_tool_config(cfg)

    assert motor.initialization_fields() == {
        "voltage_limit_mv": 24000,
        "p_q_milli": 10000,
        "i_q_milli": 2000,
        "tf_q_us": 2000,
        "p_d_milli": 11000,
        "i_d_milli": 3000,
        "tf_d_us": 3000,
    }
    assert motor.enable_fields() == {"iq_limit_ma": 4000}
    assert not hasattr(motor, "effort")
    assert not hasattr(motor, "test_duration_s")
    assert not hasattr(motor, "current_slew_a_s")
    assert not hasattr(motor, "link_dq")


def test_link_dq_is_resolved_before_motor_configuration_is_created():
    cfg = ToolConfig(
        link_dq=True,
        p_q=12.0,
        i_q=4.0,
        tf_q_s=0.004,
        p_d=99.0,
        i_d=99.0,
        tf_d_s=0.099,
    )

    motor = MotorConfiguration.from_tool_config(cfg)

    assert motor.p_d == 12.0
    assert motor.i_d == 4.0
    assert motor.tf_d_s == 0.004
