"""Offline characterization plot generator, adapted from the Thesis_master workflow."""

from .csv_trial_browser import TrialInfo, discover_trials, load_trial_data
from .plot_builder import build_plot_figure

__all__ = ["TrialInfo", "discover_trials", "load_trial_data", "build_plot_figure"]
