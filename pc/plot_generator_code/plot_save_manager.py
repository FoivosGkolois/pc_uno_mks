from __future__ import annotations

from pathlib import Path
import re

from matplotlib.figure import Figure

SUPPORTED_FORMATS = ("png", "pdf", "svg")
SUPPORTED_DPI = (100, 160, 300, 600)


def _safe_stem(value: str) -> str:
    text = re.sub(r"[^A-Za-z0-9._-]+", "_", value.strip())
    text = text.strip("._-")
    return text or "plot"


def default_output_path(trial_folder: Path, title: str, fmt: str) -> Path:
    suffix = fmt.lower().lstrip(".")
    if suffix not in SUPPORTED_FORMATS:
        raise ValueError(f"Unsupported export format: {fmt}")
    plots = trial_folder / "plots"
    plots.mkdir(parents=True, exist_ok=True)
    return plots / f"{_safe_stem(title)}.{suffix}"


def save_figure(figure: Figure, path: Path, *, dpi: int = 300) -> Path:
    suffix = path.suffix.lower().lstrip(".")
    if suffix not in SUPPORTED_FORMATS:
        raise ValueError(f"Unsupported export format: {path.suffix}")
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path, dpi=int(dpi), bbox_inches="tight")
    return path
