from pc.config_model import ToolConfig
from pc.standalone_test_configuration import StandaloneTestConfiguration


def test_legacy_configuration_preserves_existing_payload_with_explicit_mode():
    cfg = ToolConfig(
        effort=-0.75,
        test_duration_s=2.5,
        current_slew_a_s=6.0,
        voltage_limit_v=20.0,
        iq_limit_a=3.0,
    )

    test_cfg = StandaloneTestConfiguration.from_tool_config(cfg)

    assert test_cfg.enable_fields() == {"slew_ma_s": 6000}
    assert test_cfg.start_fields() == {
        "mode": 0,
        "effort_milli": -750,
        "duration_ms": 2500,
        "slew_ma_s": 6000,
        "bypass_slew": 0,
    }
    assert not hasattr(test_cfg, "voltage_limit_v")
    assert not hasattr(test_cfg, "iq_limit_a")
    assert not hasattr(test_cfg, "p_q")
    assert not hasattr(test_cfg, "link_dq")


def test_pulse_payload_contains_only_pulse_parameters_and_common_slew():
    cfg = StandaloneTestConfiguration(
        mode="Pulse", current_slew_a_s=1.2,
        pulse_effort=-0.4, pulse_hold_s=1.5, pulse_zero_s=0.75, pulse_count=4,
    )
    assert cfg.start_fields() == {
        "mode": 1,
        "slew_ma_s": 1200,
        "bypass_slew": 0,
        "effort_milli": -400,
        "duration_ms": 1500,
        "zero_ms": 750,
        "pulse_count": 4,
    }


def test_staircase_payload_contains_max_step_and_hold():
    cfg = StandaloneTestConfiguration(
        mode="Staircase", current_slew_a_s=2.0,
        staircase_max_effort=-0.8, staircase_effort_step=0.25, staircase_hold_s=2.0,
    )
    assert cfg.start_fields() == {
        "mode": 2,
        "slew_ma_s": 2000,
        "bypass_slew": 0,
        "max_effort_milli": -800,
        "step_milli": 250,
        "duration_ms": 2000,
    }


def test_sine_payload_contains_amplitude_frequency_duration_and_offset():
    cfg = StandaloneTestConfiguration(
        mode="Sine", current_slew_a_s=3.0,
        sine_amplitude=0.4, sine_frequency_hz=1.25,
        sine_duration_s=8.0, sine_offset=0.5,
    )
    assert cfg.start_fields() == {
        "mode": 3,
        "slew_ma_s": 3000,
        "bypass_slew": 0,
        "amplitude_milli": 400,
        "frequency_millihz": 1250,
        "duration_ms": 8000,
        "offset_milli": 500,
    }


def test_bypass_slew_is_encoded_as_explicit_step_request():
    cfg = StandaloneTestConfiguration(bypass_slew=True)
    assert cfg.start_fields()["bypass_slew"] == 1
