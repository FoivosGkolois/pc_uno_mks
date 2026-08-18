from __future__ import annotations

import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")

from pc.plot_generator_code.csv_trial_browser import discover_trials, filter_trials, load_trial_data
from pc.plot_generator_code.plot_builder import (
    PRESETS,
    available_signal_keys,
    build_plot_figure,
)
from pc.plot_generator_code.plot_save_manager import default_output_path, save_figure


def _write_csv(path: Path, fieldnames: list[str], rows: list[dict[str, object]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def _trial(root: Path, date: str, name: str, *, telemetry: bool = True) -> Path:
    folder = root / date / name
    rows = [
        {
            "time_s": "0.0",
            "effort_cmd": "0.0",
            "thread_force_N": "1.0",
            "target_iq_a": "0.0",
            "iq_a": "0.0",
            "knee_angle_deg": "10.0",
        },
        {
            "time_s": "0.01",
            "effort_cmd": "0.2",
            "thread_force_N": "2.0",
            "target_iq_a": "0.5",
            "iq_a": "0.4",
            "knee_angle_deg": "11.0",
        },
    ]
    name_csv = "telemetry.csv" if telemetry else "characterization.csv"
    _write_csv(folder / name_csv, list(rows[0]), rows)
    return folder


def test_discovery_is_latest_first_and_uses_compact_date_trial_label(tmp_path: Path) -> None:
    _trial(tmp_path, "17_08_2026", "trial_7_2359_pulse")
    newest = _trial(tmp_path, "18_08_2026", "trial_2_1301_sine")
    _trial(tmp_path, "18_08_2026", "trial_1_1254_staircase")

    trials = discover_trials(tmp_path)
    assert trials[0].folder == newest
    assert trials[0].display_name == "18_08_2026 | trial_2_1301_sine"
    assert filter_trials(trials, "sine") == [trials[0]]


def test_loader_prefers_telemetry_and_falls_back_to_characterization(tmp_path: Path) -> None:
    full = _trial(tmp_path, "18_08_2026", "trial_1_1254_sine", telemetry=True)
    rows, source = load_trial_data(full)
    assert source == "telemetry.csv"
    assert len(rows) == 2

    fallback = _trial(tmp_path, "18_08_2026", "trial_2_1301_pulse", telemetry=False)
    rows, source = load_trial_data(fallback)
    assert source == "characterization.csv"
    assert len(rows) == 2


def test_characterization_preset_and_available_signals(tmp_path: Path) -> None:
    folder = _trial(tmp_path, "18_08_2026", "trial_1_1254_sine")
    rows, _ = load_trial_data(folder)
    available = available_signal_keys(rows)
    assert {"effort_cmd", "thread_force_N", "knee_angle_deg"} <= available
    assert PRESETS["Characterization"] == (
        "effort_cmd",
        "thread_force_N",
        "knee_angle_deg",
    )


def test_plot_builder_keeps_selected_signals_on_one_axis(tmp_path: Path) -> None:
    folder = _trial(tmp_path, "18_08_2026", "trial_1_1254_sine")
    rows, _ = load_trial_data(folder)
    figure = build_plot_figure(
        rows,
        ["effort_cmd", "thread_force_N", "knee_angle_deg"],
        title="Trial",
    )
    assert len(figure.axes) == 1
    assert len(figure.axes[0].lines) == 3


def test_export_supports_png_pdf_svg(tmp_path: Path) -> None:
    folder = _trial(tmp_path, "18_08_2026", "trial_1_1254_sine")
    rows, _ = load_trial_data(folder)
    figure = build_plot_figure(rows, ["effort_cmd"], title="My plot")
    for fmt in ("png", "pdf", "svg"):
        path = default_output_path(folder, "My plot", fmt)
        save_figure(figure, path, dpi=100)
        assert path.exists()
