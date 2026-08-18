from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, Mapping, Sequence

from matplotlib.figure import Figure


@dataclass(frozen=True)
class SignalSpec:
    key: str
    label: str
    group: str


SIGNAL_SPECS: tuple[SignalSpec, ...] = (
    SignalSpec("effort_cmd", "Effort command", "Characterization"),
    SignalSpec("thread_force_N", "Thread force [N]", "Characterization"),
    SignalSpec("knee_angle_deg", "Knee angle [deg]", "Characterization"),
    SignalSpec("target_iq_a", "Iq target [A]", "Motor current"),
    SignalSpec("iq_a", "Iq measured [A]", "Motor current"),
    SignalSpec("id_a", "Id measured [A]", "Motor current"),
    SignalSpec("velocity_rad_s", "Motor velocity [rad/s]", "Motor motion"),
    SignalSpec("thread_force_raw_adc", "Thread force raw [ADC]", "Raw / diagnostics"),
    SignalSpec("knee_speed_deg_s", "Knee speed [deg/s]", "Raw / diagnostics"),
    SignalSpec("thigh_ax_g", "Thigh Acc X [g]", "Thigh IMU"),
    SignalSpec("thigh_ay_g", "Thigh Acc Y [g]", "Thigh IMU"),
    SignalSpec("thigh_az_g", "Thigh Acc Z [g]", "Thigh IMU"),
    SignalSpec("thigh_gx_dps", "Thigh Gyro X [deg/s]", "Thigh IMU"),
    SignalSpec("thigh_gy_dps", "Thigh Gyro Y [deg/s]", "Thigh IMU"),
    SignalSpec("thigh_gz_dps", "Thigh Gyro Z [deg/s]", "Thigh IMU"),
    SignalSpec("shank_ax_g", "Shank Acc X [g]", "Shank IMU"),
    SignalSpec("shank_ay_g", "Shank Acc Y [g]", "Shank IMU"),
    SignalSpec("shank_az_g", "Shank Acc Z [g]", "Shank IMU"),
    SignalSpec("shank_gx_dps", "Shank Gyro X [deg/s]", "Shank IMU"),
    SignalSpec("shank_gy_dps", "Shank Gyro Y [deg/s]", "Shank IMU"),
    SignalSpec("shank_gz_dps", "Shank Gyro Z [deg/s]", "Shank IMU"),
)

SIGNAL_BY_KEY: dict[str, SignalSpec] = {spec.key: spec for spec in SIGNAL_SPECS}

PRESETS: dict[str, tuple[str, ...]] = {
    "Characterization": ("effort_cmd", "thread_force_N", "knee_angle_deg"),
    "Effort / Force": ("effort_cmd", "thread_force_N"),
    "Effort / Knee": ("effort_cmd", "knee_angle_deg"),
    "Motor currents": ("target_iq_a", "iq_a", "id_a"),
    "Motor response": ("effort_cmd", "target_iq_a", "iq_a", "velocity_rad_s"),
    "Thigh IMU": (
        "thigh_ax_g", "thigh_ay_g", "thigh_az_g",
        "thigh_gx_dps", "thigh_gy_dps", "thigh_gz_dps",
    ),
    "Shank IMU": (
        "shank_ax_g", "shank_ay_g", "shank_az_g",
        "shank_gx_dps", "shank_gy_dps", "shank_gz_dps",
    ),
    "Main signals": (
        "effort_cmd", "thread_force_N", "target_iq_a", "iq_a",
        "velocity_rad_s", "knee_angle_deg",
    ),
}


def _as_float(value: object) -> float | None:
    if value is None:
        return None
    text = str(value).strip()
    if not text:
        return None
    try:
        result = float(text)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


def time_axis(rows: Sequence[Mapping[str, object]]) -> list[float]:
    time_s = [_as_float(row.get("time_s")) for row in rows]
    finite = [value for value in time_s if value is not None]
    if finite:
        t0 = finite[0]
        return [float("nan") if value is None else value - t0 for value in time_s]

    time_ms = [_as_float(row.get("t_ms")) for row in rows]
    finite_ms = [value for value in time_ms if value is not None]
    if finite_ms:
        t0 = finite_ms[0]
        return [float("nan") if value is None else (value - t0) / 1000.0 for value in time_ms]

    return [float(i) for i in range(len(rows))]


def signal_values(rows: Sequence[Mapping[str, object]], key: str) -> list[float]:
    return [
        float("nan") if (value := _as_float(row.get(key))) is None else value
        for row in rows
    ]


def signal_has_finite_data(rows: Sequence[Mapping[str, object]], key: str) -> bool:
    return any(_as_float(row.get(key)) is not None for row in rows)


def available_signal_keys(rows: Sequence[Mapping[str, object]]) -> set[str]:
    return {spec.key for spec in SIGNAL_SPECS if signal_has_finite_data(rows, spec.key)}


def grouped_signal_specs() -> list[tuple[str, list[SignalSpec]]]:
    groups: dict[str, list[SignalSpec]] = {}
    for spec in SIGNAL_SPECS:
        groups.setdefault(spec.group, []).append(spec)
    return list(groups.items())


def build_plot_figure(
    rows: Sequence[Mapping[str, object]],
    selected_keys: Iterable[str],
    *,
    title: str = "Characterization trial",
    show_legend: bool = True,
    figure: Figure | None = None,
) -> Figure:
    """Build one master-style multi-signal time plot on a single Y axis.

    Mixed units intentionally stay on the same Y axis, matching the established
    Thesis_master plot-generator semantics. The operator chooses which signals
    are meaningful to overlay.
    """
    if figure is None:
        figure = Figure(figsize=(10.5, 6.3), dpi=100)
    else:
        figure.clear()

    ax = figure.add_subplot(111)
    x = time_axis(rows)
    plotted = 0

    for key in selected_keys:
        spec = SIGNAL_BY_KEY.get(key)
        if spec is None or not signal_has_finite_data(rows, key):
            continue
        ax.plot(x, signal_values(rows, key), label=spec.label, linewidth=1.35)
        plotted += 1

    ax.set_title(title.strip() or "Characterization trial")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Value")
    ax.grid(True, alpha=0.25)
    ax.margins(x=0.01)

    if plotted == 0:
        ax.text(
            0.5,
            0.5,
            "Select at least one signal with recorded data",
            ha="center",
            va="center",
            transform=ax.transAxes,
        )
    elif show_legend:
        ax.legend(loc="best")

    figure.tight_layout()
    return figure
