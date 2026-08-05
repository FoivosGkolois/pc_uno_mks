from pc.config_model import ToolConfig
from pc.standalone_test_configuration import StandaloneTestConfiguration


def test_standalone_test_configuration_collects_only_temporary_test_settings():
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
        "effort_milli": -750,
        "duration_ms": 2500,
        "slew_ma_s": 6000,
        "rise_profile": 0,
        "fall_profile": 0,
    }
    assert not hasattr(test_cfg, "voltage_limit_v")
    assert not hasattr(test_cfg, "iq_limit_a")
    assert not hasattr(test_cfg, "p_q")
    assert not hasattr(test_cfg, "link_dq")
