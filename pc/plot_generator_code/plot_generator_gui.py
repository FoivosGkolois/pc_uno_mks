from __future__ import annotations

from pathlib import Path
import os
import subprocess
import sys
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure

from .csv_trial_browser import (
    TrialInfo,
    discover_trials,
    filter_trials,
    load_config_snapshot,
    load_trial_data,
)
from .plot_builder import (
    PRESETS,
    SIGNAL_SPECS,
    available_signal_keys,
    build_plot_figure,
    grouped_signal_specs,
)
from .plot_save_manager import SUPPORTED_DPI, SUPPORTED_FORMATS, default_output_path, save_figure

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_RECORDINGS_ROOT = ROOT / "recordings"


class PlotGeneratorApp:
    def __init__(self, root: tk.Tk, recordings_root: Path = DEFAULT_RECORDINGS_ROOT):
        self.root = root
        self.recordings_root = recordings_root
        self.root.title("Characterization Plot Generator")
        self.root.geometry("1500x860")
        self.root.minsize(1180, 700)

        self.all_trials: list[TrialInfo] = []
        self.visible_trials: list[TrialInfo] = []
        self.current_trial: TrialInfo | None = None
        self.current_rows: list[dict[str, str]] = []
        self.current_csv_name = ""
        self.available_signals: set[str] = set()
        self.figure = Figure(figsize=(9.0, 5.8), dpi=100)
        self._preview_job: str | None = None
        self._updating_signal_vars = False

        self.search_var = tk.StringVar()
        self.summary_var = tk.StringVar(value="Select a trial")
        self.preset_var = tk.StringVar(value="Characterization")
        self.title_var = tk.StringVar(value="Characterization trial")
        self.legend_var = tk.BooleanVar(value=True)
        self.format_var = tk.StringVar(value="png")
        self.dpi_var = tk.StringVar(value="300")
        self.status_var = tk.StringVar(value="Ready")
        self.signal_vars: dict[str, tk.BooleanVar] = {}
        self.signal_checks: dict[str, ttk.Checkbutton] = {}

        self._build_ui()
        self._bind_events()
        self.refresh_trials()

    def _build_ui(self) -> None:
        self.root.columnconfigure(0, weight=0, minsize=335)
        self.root.columnconfigure(1, weight=0, minsize=320)
        self.root.columnconfigure(2, weight=1)
        self.root.rowconfigure(0, weight=1)

        # Left: trial browser
        left = ttk.Frame(self.root, padding=10)
        left.grid(row=0, column=0, sticky="nsew")
        left.columnconfigure(0, weight=1)
        left.rowconfigure(3, weight=1)

        ttk.Label(left, text="Trials", font=("TkDefaultFont", 13, "bold")).grid(
            row=0, column=0, sticky="w", pady=(0, 8)
        )
        search = ttk.Entry(left, textvariable=self.search_var, font=("TkDefaultFont", 11))
        search.grid(row=1, column=0, sticky="ew", pady=(0, 8))

        browser_actions = ttk.Frame(left)
        browser_actions.grid(row=2, column=0, sticky="ew", pady=(0, 6))
        browser_actions.columnconfigure(0, weight=1)
        ttk.Button(browser_actions, text="Refresh", command=self.refresh_trials).grid(
            row=0, column=0, sticky="w"
        )
        ttk.Button(browser_actions, text="Open folder", command=self.open_trial_folder).grid(
            row=0, column=1, sticky="e"
        )

        list_frame = ttk.Frame(left)
        list_frame.grid(row=3, column=0, sticky="nsew")
        list_frame.columnconfigure(0, weight=1)
        list_frame.rowconfigure(0, weight=1)
        self.trial_list = tk.Listbox(
            list_frame,
            exportselection=False,
            activestyle="dotbox",
            font=("TkDefaultFont", 11),
            height=18,
        )
        trial_scroll = ttk.Scrollbar(list_frame, orient="vertical", command=self.trial_list.yview)
        self.trial_list.configure(yscrollcommand=trial_scroll.set)
        self.trial_list.grid(row=0, column=0, sticky="nsew")
        trial_scroll.grid(row=0, column=1, sticky="ns")

        summary_box = ttk.LabelFrame(left, text="Trial summary", padding=8)
        summary_box.grid(row=4, column=0, sticky="ew", pady=(10, 0))
        ttk.Label(
            summary_box,
            textvariable=self.summary_var,
            justify="left",
            wraplength=300,
        ).grid(row=0, column=0, sticky="w")

        # Center: presets and grouped signal selector
        center = ttk.Frame(self.root, padding=(0, 10, 10, 10))
        center.grid(row=0, column=1, sticky="nsew")
        center.columnconfigure(0, weight=1)
        center.rowconfigure(4, weight=1)

        ttk.Label(center, text="Signals", font=("TkDefaultFont", 13, "bold")).grid(
            row=0, column=0, sticky="w", pady=(0, 8)
        )
        ttk.Label(center, text="Preset").grid(row=1, column=0, sticky="w")
        self.preset_combo = ttk.Combobox(
            center,
            textvariable=self.preset_var,
            values=list(PRESETS.keys()),
            state="readonly",
            font=("TkDefaultFont", 11),
        )
        self.preset_combo.grid(row=2, column=0, sticky="ew", pady=(2, 8))

        selector_frame = ttk.Frame(center)
        selector_frame.grid(row=4, column=0, sticky="nsew")
        selector_frame.columnconfigure(0, weight=1)
        selector_frame.rowconfigure(0, weight=1)

        canvas = tk.Canvas(selector_frame, highlightthickness=0)
        scrollbar = ttk.Scrollbar(selector_frame, orient="vertical", command=canvas.yview)
        self.signal_container = ttk.Frame(canvas)
        self.signal_container.columnconfigure(0, weight=1)
        window_id = canvas.create_window((0, 0), window=self.signal_container, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)
        canvas.grid(row=0, column=0, sticky="nsew")
        scrollbar.grid(row=0, column=1, sticky="ns")

        def _sync_scroll_region(_event: tk.Event) -> None:
            canvas.configure(scrollregion=canvas.bbox("all"))

        def _sync_width(event: tk.Event) -> None:
            canvas.itemconfigure(window_id, width=event.width)

        self.signal_container.bind("<Configure>", _sync_scroll_region)
        canvas.bind("<Configure>", _sync_width)

        row = 0
        for group_name, specs in grouped_signal_specs():
            group = ttk.LabelFrame(self.signal_container, text=group_name, padding=6)
            group.grid(row=row, column=0, sticky="ew", pady=(0, 7))
            group.columnconfigure(0, weight=1)
            row += 1
            for idx, spec in enumerate(specs):
                var = tk.BooleanVar(value=False)
                check = ttk.Checkbutton(
                    group,
                    text=spec.label,
                    variable=var,
                    command=self._manual_signal_change,
                )
                check.grid(row=idx, column=0, sticky="w", pady=1)
                self.signal_vars[spec.key] = var
                self.signal_checks[spec.key] = check

        # Right: preview and export
        right = ttk.Frame(self.root, padding=(0, 10, 10, 10))
        right.grid(row=0, column=2, sticky="nsew")
        right.columnconfigure(0, weight=1)
        right.rowconfigure(3, weight=1)

        title_row = ttk.Frame(right)
        title_row.grid(row=0, column=0, sticky="ew", pady=(0, 6))
        title_row.columnconfigure(1, weight=1)
        ttk.Label(title_row, text="Title").grid(row=0, column=0, padx=(0, 6))
        ttk.Entry(title_row, textvariable=self.title_var, font=("TkDefaultFont", 11)).grid(
            row=0, column=1, sticky="ew"
        )
        ttk.Checkbutton(title_row, text="Legend", variable=self.legend_var, command=self.schedule_preview).grid(
            row=0, column=2, padx=(10, 0)
        )

        preview_frame = ttk.LabelFrame(right, text="Preview", padding=4)
        preview_frame.grid(row=3, column=0, sticky="nsew")
        preview_frame.columnconfigure(0, weight=1)
        preview_frame.rowconfigure(0, weight=1)
        self.canvas = FigureCanvasTkAgg(self.figure, master=preview_frame)
        self.canvas.get_tk_widget().grid(row=0, column=0, sticky="nsew")
        toolbar_frame = ttk.Frame(preview_frame)
        toolbar_frame.grid(row=1, column=0, sticky="ew")
        self.toolbar = NavigationToolbar2Tk(self.canvas, toolbar_frame, pack_toolbar=False)
        self.toolbar.update()
        self.toolbar.pack(side="left", fill="x")

        export = ttk.LabelFrame(right, text="Export", padding=8)
        export.grid(row=4, column=0, sticky="ew", pady=(8, 0))
        export.columnconfigure(6, weight=1)
        ttk.Label(export, text="Format").grid(row=0, column=0, padx=(0, 4))
        ttk.Combobox(
            export,
            textvariable=self.format_var,
            values=list(SUPPORTED_FORMATS),
            state="readonly",
            width=7,
        ).grid(row=0, column=1, padx=(0, 12))
        ttk.Label(export, text="DPI").grid(row=0, column=2, padx=(0, 4))
        ttk.Combobox(
            export,
            textvariable=self.dpi_var,
            values=[str(value) for value in SUPPORTED_DPI],
            state="readonly",
            width=7,
        ).grid(row=0, column=3, padx=(0, 12))
        ttk.Button(export, text="Save to trial", command=self.save_to_trial).grid(row=0, column=4, padx=(0, 6))
        ttk.Button(export, text="Save as…", command=self.save_as).grid(row=0, column=5)
        ttk.Label(export, textvariable=self.status_var, anchor="e").grid(
            row=0, column=6, sticky="e", padx=(12, 0)
        )

    def _bind_events(self) -> None:
        self.search_var.trace_add("write", lambda *_: self.apply_filter())
        self.preset_combo.bind("<<ComboboxSelected>>", lambda _event: self.apply_preset())
        self.trial_list.bind("<<ListboxSelect>>", self._trial_selected)
        self.title_var.trace_add("write", lambda *_: self.schedule_preview())

    def refresh_trials(self) -> None:
        self.all_trials = discover_trials(self.recordings_root)
        self.apply_filter(select_first=True)

    def apply_filter(self, *, select_first: bool = False) -> None:
        previous_folder = self.current_trial.folder if self.current_trial else None
        self.visible_trials = filter_trials(self.all_trials, self.search_var.get())
        self.trial_list.delete(0, tk.END)
        for trial in self.visible_trials:
            self.trial_list.insert(tk.END, trial.display_name)

        target_index: int | None = None
        if previous_folder is not None:
            for index, item in enumerate(self.visible_trials):
                if item.folder == previous_folder:
                    target_index = index
                    break
        if target_index is None and self.visible_trials and (select_first or previous_folder is None):
            target_index = 0
        if target_index is not None:
            self.trial_list.selection_clear(0, tk.END)
            self.trial_list.selection_set(target_index)
            self.trial_list.activate(target_index)
            self.trial_list.see(target_index)
            self._load_trial(self.visible_trials[target_index])

    def _trial_selected(self, _event: tk.Event | None = None) -> None:
        selection = self.trial_list.curselection()
        if not selection:
            return
        index = int(selection[0])
        if 0 <= index < len(self.visible_trials):
            self._load_trial(self.visible_trials[index])

    def _load_trial(self, trial: TrialInfo) -> None:
        self.current_trial = trial
        try:
            rows, csv_name = load_trial_data(trial.folder)
        except ValueError as exc:
            self.current_rows = []
            self.current_csv_name = ""
            self.available_signals = set()
            self.summary_var.set(
                f"{trial.trial_name}\nMode: {trial.mode}\nRecorded rows: 0\n\n{exc}"
            )
            self._update_signal_states()
            self.schedule_preview()
            return

        self.current_rows = rows
        self.current_csv_name = csv_name
        self.available_signals = available_signal_keys(rows)
        duration = trial.duration_s
        if duration is None and rows:
            # Discovery may have inspected an empty/stale CSV before data changed;
            # keep the summary deterministic without rescanning the full tree.
            duration_text = "n/a"
        else:
            duration_text = "n/a" if duration is None else f"{duration:.2f} s"
        self.summary_var.set(
            f"{trial.trial_name}\n"
            f"Mode: {trial.mode}\n"
            f"Time: {trial.time_text}\n"
            f"Source: {csv_name}\n"
            f"Rows: {len(rows)}\n"
            f"Duration: {duration_text}"
        )
        self.title_var.set(trial.trial_name)
        self._update_signal_states()
        self.apply_preset()

    def _update_signal_states(self) -> None:
        for key, check in self.signal_checks.items():
            if key in self.available_signals:
                check.state(["!disabled"])
            else:
                self.signal_vars[key].set(False)
                check.state(["disabled"])

    def apply_preset(self) -> None:
        wanted = set(PRESETS.get(self.preset_var.get(), ()))
        self._updating_signal_vars = True
        try:
            for key, var in self.signal_vars.items():
                var.set(key in wanted and key in self.available_signals)
        finally:
            self._updating_signal_vars = False
        self.schedule_preview()

    def _manual_signal_change(self) -> None:
        if not self._updating_signal_vars:
            self.schedule_preview()

    def selected_keys(self) -> list[str]:
        return [spec.key for spec in SIGNAL_SPECS if self.signal_vars[spec.key].get()]

    def schedule_preview(self) -> None:
        if self._preview_job is not None:
            try:
                self.root.after_cancel(self._preview_job)
            except tk.TclError:
                pass
        self._preview_job = self.root.after(120, self.update_preview)

    def update_preview(self) -> None:
        self._preview_job = None
        build_plot_figure(
            self.current_rows,
            self.selected_keys(),
            title=self.title_var.get(),
            show_legend=self.legend_var.get(),
            figure=self.figure,
        )
        self.canvas.draw_idle()

    def open_trial_folder(self) -> None:
        if self.current_trial is None:
            return
        path = self.current_trial.folder.resolve()
        try:
            if os.name == "nt":
                os.startfile(path)  # type: ignore[attr-defined]
            elif sys.platform == "darwin":
                subprocess.Popen(["open", str(path)])
            else:
                subprocess.Popen(["xdg-open", str(path)])
        except OSError as exc:
            messagebox.showerror("Open folder", str(exc), parent=self.root)

    def _save(self, path: Path) -> None:
        try:
            dpi = int(self.dpi_var.get())
            save_figure(self.figure, path, dpi=dpi)
        except Exception as exc:
            messagebox.showerror("Export failed", str(exc), parent=self.root)
            return
        self.status_var.set(f"Saved: {path.name}")

    def save_to_trial(self) -> None:
        if self.current_trial is None:
            messagebox.showinfo("Export", "Select a trial first.", parent=self.root)
            return
        path = default_output_path(
            self.current_trial.folder,
            self.title_var.get(),
            self.format_var.get(),
        )
        self._save(path)

    def save_as(self) -> None:
        if self.current_trial is None:
            messagebox.showinfo("Export", "Select a trial first.", parent=self.root)
            return
        fmt = self.format_var.get().lower()
        default = default_output_path(self.current_trial.folder, self.title_var.get(), fmt)
        path_text = filedialog.asksaveasfilename(
            parent=self.root,
            title="Save plot as",
            initialdir=str(default.parent),
            initialfile=default.name,
            defaultextension=f".{fmt}",
            filetypes=[
                ("PNG image", "*.png"),
                ("PDF document", "*.pdf"),
                ("SVG vector image", "*.svg"),
                ("All files", "*.*"),
            ],
        )
        if path_text:
            self._save(Path(path_text))


def main() -> int:
    root = tk.Tk()
    try:
        style = ttk.Style(root)
        if "vista" in style.theme_names():
            style.theme_use("vista")
    except tk.TclError:
        pass
    PlotGeneratorApp(root)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
