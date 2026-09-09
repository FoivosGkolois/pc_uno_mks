from __future__ import annotations

import queue
import time
from collections import deque
from pathlib import Path
import tkinter as tk
from tkinter import messagebox, ttk

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

if __package__:
    from .config_model import ToolConfig, load_config, save_config
    from .motor_configuration import MotorConfiguration
    from .motor_command_interface import MotorCommandInterface
    from .standalone_test_configuration import StandaloneTestConfiguration
    from .standalone_test_controller import StandaloneTestController
    from .protocol import build_command, milli, parse_line
    from .serial_client import SerialClient
    from .session_logger import SessionLogger
else:
    from config_model import ToolConfig, load_config, save_config
    from motor_configuration import MotorConfiguration
    from motor_command_interface import MotorCommandInterface
    from standalone_test_configuration import StandaloneTestConfiguration
    from standalone_test_controller import StandaloneTestController
    from protocol import build_command, milli, parse_line
    from serial_client import SerialClient
    from session_logger import SessionLogger

ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = ROOT / "config" / "user_settings.json"
RECORDINGS_ROOT = ROOT / "recordings"

BG = "#06090d"
PANEL = "#0f151c"
CONTROL = "#161f29"
CONTROL_ALT = "#233140"
TEXT = "#f1f5f9"
MUTED = "#98a7b6"
BORDER = "#364555"

IMU_ACCEL_G_PER_LSB = 0.000061
IMU_GYRO_DPS_PER_LSB = 0.00875


class ScrollableFrame(ttk.Frame):
    def __init__(self, parent):
        super().__init__(parent)
        self.canvas = tk.Canvas(self, bg=BG, highlightthickness=0)
        self.scrollbar = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas)
        self.window_id = self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=self.scrollbar.set)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        self.scrollbar.grid(row=0, column=1, sticky="ns")
        self.rowconfigure(0, weight=1)
        self.columnconfigure(0, weight=1)
        self.inner.bind("<Configure>", self._on_inner)
        self.canvas.bind("<Configure>", self._on_canvas)
        self.canvas.bind_all("<MouseWheel>", self._on_wheel)

    def _on_inner(self, _event):
        self.canvas.configure(scrollregion=self.canvas.bbox("all"))

    def _on_canvas(self, event):
        self.canvas.itemconfigure(self.window_id, width=event.width)

    def _on_wheel(self, event):
        if self.winfo_ismapped():
            self.canvas.yview_scroll(int(-event.delta / 120), "units")


class RuntimeApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("UNO R4 WiFi → MKS Deterministic Current Runtime — V3")
        self.configure(bg=BG)
        self._fit_to_screen()

        self.rx: queue.Queue[dict[str, object]] = queue.Queue()
        self.client = SerialClient(self.rx.put)
        self.cfg = load_config(CONFIG_PATH)
        self.logger = SessionLogger(RECORDINGS_ROOT)

        self.pending_ack: dict[int, tuple[object, float, str]] = {}
        self.pending_done: dict[int, tuple[object, float, str]] = {}
        self.initialized = False
        self.enabled = False
        self.fault = "NONE"
        self.last_plot = 0.0
        self.plot_active = False
        self.plot_finish_pending = False
        self.test_data_dump_active = False
        self.plot_finish_deadline = 0.0
        self.plot_t0_mks_ms: int | None = None
        self.last_sample_seq: int | None = None
        self.last_pc_ascii_seq: int | None = None
        self.dropped_samples = 0
        self.pc_ascii_drops = 0
        self.session_sync_complete = False
        self.pre_sync_discarded = 0
        self.latest_live_text = "No telemetry yet"
        self.last_live_update = 0.0
        self.vars: dict[str, tk.Variable] = {}

        self.t0_host = time.monotonic()
        # Keep the complete high-resolution test trace. At 100 Hz this covers
        # up to five minutes, well above the configured standalone test window.
        self.t = deque(maxlen=30000)
        self.iq_target = deque(maxlen=30000)
        self.iq = deque(maxlen=30000)
        self.id_current = deque(maxlen=30000)
        self.velocity = deque(maxlen=30000)
        self.effort_cmd = deque(maxlen=30000)
        self.thread_force = deque(maxlen=30000)
        self.knee_angle = deque(maxlen=30000)

        self._build_style()
        self._build_ui()
        self.motor_commands = MotorCommandInterface(
            send_command=self._send,
            motor_config_provider=self._motor_configuration,
            test_config_provider=self._standalone_test_configuration,
        )
        self.standalone_test_controller = StandaloneTestController(
            send_command=self._send,
            test_config_provider=self._standalone_test_configuration,
            motor_config_provider=self._motor_configuration,
            set_status=self.status_var.set,
        )
        self._load_config()
        self.refresh_ports()
        self.after(20, self._pump_serial)
        self.after(50, self._periodic)
        self.protocol("WM_DELETE_WINDOW", self.close)

    def _set_enabled_state(self, enabled: bool) -> None:
        self.enabled = bool(enabled)
        self.client.set_keepalive_enabled(self.enabled)

    def _fit_to_screen(self):
        self.update_idletasks()
        sw = self.winfo_screenwidth()
        sh = self.winfo_screenheight()
        width = max(1050, min(int(sw * 0.94), sw - 30))
        height = max(680, min(int(sh * 0.90), sh - 60))
        self.geometry(f"{width}x{height}+{max(0, (sw-width)//2)}+{max(0, (sh-height)//3)}")
        self.minsize(min(1050, sw - 30), min(680, sh - 60))

    def _build_style(self):
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure(".", background=BG, foreground=TEXT, fieldbackground=PANEL)
        style.configure("TFrame", background=BG)
        style.configure("TLabelframe", background=BG, foreground=TEXT,
                        bordercolor=BORDER, relief="solid")
        style.configure("TLabelframe.Label", background=BG, foreground=TEXT)
        style.configure("TLabel", background=BG, foreground=TEXT)
        style.configure("Muted.TLabel", background=BG, foreground=MUTED)
        style.configure("TButton", padding=7, background=CONTROL, foreground=TEXT,
                        bordercolor=BORDER, lightcolor=CONTROL, darkcolor=CONTROL)
        style.map("TButton",
                  background=[("active", CONTROL_ALT), ("pressed", "#0e141b"),
                              ("disabled", PANEL)],
                  foreground=[("disabled", MUTED)])
        style.configure("TEntry", fieldbackground=CONTROL, foreground=TEXT,
                        insertcolor=TEXT, bordercolor=BORDER)
        style.configure("TCombobox", fieldbackground=CONTROL, foreground=TEXT,
                        background=CONTROL, arrowcolor=TEXT, bordercolor=BORDER)
        style.map("TCombobox", fieldbackground=[("readonly", CONTROL)],
                  foreground=[("readonly", TEXT)],
                  selectbackground=[("readonly", CONTROL_ALT)],
                  selectforeground=[("readonly", TEXT)])
        style.configure("TCheckbutton", background=BG, foreground=TEXT)
        style.map("TCheckbutton", background=[("active", BG)], foreground=[("active", TEXT)])
        style.configure("TNotebook", background=BG, borderwidth=0)
        style.configure("TNotebook.Tab", background=PANEL, foreground=TEXT, padding=(8, 4))
        style.map("TNotebook.Tab", background=[("selected", CONTROL_ALT), ("active", CONTROL)])

    def _build_ui(self):
        self.rowconfigure(1, weight=1)
        self.columnconfigure(0, weight=1)

        top = ttk.Frame(self)
        top.grid(row=0, column=0, sticky="ew", padx=10, pady=8)
        top.columnconfigure(8, weight=1)

        ttk.Label(top, text="UNO R4 WiFi USB port").grid(row=0, column=0)
        self.port_combo = ttk.Combobox(top, width=18, state="readonly")
        self.port_combo.grid(row=0, column=1, padx=5)
        ttk.Button(top, text="Refresh", command=self.refresh_ports).grid(row=0, column=2, padx=4)
        ttk.Button(top, text="Connect", command=self.connect).grid(row=0, column=3, padx=4)
        ttk.Button(top, text="Disconnect", command=self.disconnect).grid(row=0, column=4, padx=4)
        ttk.Button(top, text="STOP", command=self.stop).grid(row=0, column=5, padx=(14, 4))
        self.status_var = tk.StringVar(value="DISCONNECTED")
        ttk.Label(top, textvariable=self.status_var).grid(row=0, column=9, sticky="e")

        main = ttk.Panedwindow(self, orient="horizontal")
        main.grid(row=1, column=0, sticky="nsew", padx=10, pady=(0, 10))
        controls = ScrollableFrame(main)
        right = ttk.Frame(main)
        main.add(controls, weight=1)
        main.add(right, weight=3)
        self._build_controls(controls.inner)
        self._build_right(right)

    def _entry(self, parent, row: int, key: str, label: str):
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", padx=6, pady=3)
        var = tk.StringVar()
        self.vars[key] = var
        entry = ttk.Entry(parent, textvariable=var)
        entry.grid(row=row, column=1, sticky="ew", padx=6, pady=3)
        return entry

    def _build_controls(self, parent):
        parent.columnconfigure(0, weight=1)

        init = ttk.Labelframe(parent, text="1. Exclusive initialization")
        init.grid(row=0, column=0, sticky="ew", pady=4)
        init.columnconfigure(1, weight=1)
        self._entry(init, 0, "voltage_limit_v", "Voltage limit [V]")
        self.init_button = ttk.Button(init, text="APPLY CONFIG + INITIALIZE FOC",
                                      command=self.initialize_foc)
        self.init_button.grid(row=1, column=0, columnspan=2, sticky="ew", padx=6, pady=7)
        ttk.Label(init,
                  text="Alignment may move the rotor. Successful init ends with the motor disabled.",
                  style="Muted.TLabel", wraplength=390).grid(
            row=2, column=0, columnspan=2, sticky="w", padx=6, pady=(0, 7)
        )

        pi = ttk.Labelframe(parent, text="2. Current-mode PI")
        pi.grid(row=1, column=0, sticky="ew", pady=4)
        pi.columnconfigure(1, weight=1)
        ttk.Label(pi, text="Preset").grid(row=0, column=0, sticky="w", padx=6, pady=3)
        self.preset_var = tk.StringVar(value="Current V10 values")
        preset = ttk.Combobox(
            pi, textvariable=self.preset_var, state="readonly",
            values=["Current V10 values", "Observed V2 candidate", "Gentle", "Custom"]
        )
        preset.grid(row=0, column=1, sticky="ew", padx=6, pady=3)
        preset.bind("<<ComboboxSelected>>", self._apply_preset)

        self.link_dq = tk.BooleanVar(value=True)
        self.vars["link_dq"] = self.link_dq
        ttk.Checkbutton(pi, text="Link d/q gains", variable=self.link_dq,
                        command=self._update_link).grid(
            row=1, column=0, columnspan=2, sticky="w", padx=6
        )
        self._entry(pi, 2, "p_q", "Q-axis P")
        self._entry(pi, 3, "i_q", "Q-axis I")
        self._entry(pi, 4, "tf_q_s", "Q current LPF Tf [s]")
        self.d_entries = [
            self._entry(pi, 5, "p_d", "D-axis P"),
            self._entry(pi, 6, "i_d", "D-axis I"),
            self._entry(pi, 7, "tf_d_s", "D current LPF Tf [s]"),
        ]
        for key in ("p_q", "i_q", "tf_q_s"):
            self.vars[key].trace_add("write", lambda *_: self._mirror_q_to_d())
        ttk.Button(pi, text="APPLY CURRENT PI", command=self.apply_pi).grid(
            row=8, column=0, columnspan=2, sticky="ew", padx=6, pady=7
        )

        manual = ttk.Labelframe(parent, text="3. Deterministic effort profile")
        manual.grid(row=2, column=0, sticky="ew", pady=4)
        manual.columnconfigure(1, weight=1)

        ttk.Label(manual, text="Profile mode").grid(row=0, column=0, sticky="w", padx=6, pady=3)
        self.test_mode = tk.StringVar(value="Legacy")
        self.vars["test_mode"] = self.test_mode
        mode_combo = ttk.Combobox(
            manual,
            textvariable=self.test_mode,
            state="readonly",
            values=["Legacy", "Pulse", "Staircase", "Sine"],
        )
        mode_combo.grid(row=0, column=1, sticky="ew", padx=6, pady=3)
        mode_combo.bind("<<ComboboxSelected>>", self._update_test_mode)

        self._entry(manual, 1, "iq_limit_a", "User Iq limit [A]")
        self._entry(manual, 2, "current_slew_a_s", "Ramp Iq slew [A/s]")
        self.bypass_slew = tk.BooleanVar(value=False)
        self.vars["bypass_slew"] = self.bypass_slew
        ttk.Checkbutton(
            manual,
            text="Bypass slew — Step command",
            variable=self.bypass_slew,
        ).grid(row=2, column=2, sticky="w", padx=(2, 6), pady=3)

        self.profile_frames: dict[str, ttk.Frame] = {}

        legacy = ttk.Frame(manual)
        legacy.columnconfigure(1, weight=1)
        self._entry(legacy, 0, "effort", "Effort command [-1, +1]")
        self._entry(legacy, 1, "test_duration_s", "Target hold duration [s]")
        self.profile_frames["Legacy"] = legacy

        pulse = ttk.Frame(manual)
        pulse.columnconfigure(1, weight=1)
        self._entry(pulse, 0, "pulse_effort", "Effort target [-1, +1]")
        self._entry(pulse, 1, "pulse_hold_s", "Hold after Iq target [s]")
        self._entry(pulse, 2, "pulse_zero_s", "Time at zero [s]")
        self._entry(pulse, 3, "pulse_count", "Pulse count")
        self.profile_frames["Pulse"] = pulse

        staircase = ttk.Frame(manual)
        staircase.columnconfigure(1, weight=1)
        self._entry(staircase, 0, "staircase_max_effort", "Max effort [-1, +1]")
        self._entry(staircase, 1, "staircase_effort_step", "Effort step")
        self._entry(staircase, 2, "staircase_hold_s", "Step hold after Iq target [s]")
        self.profile_frames["Staircase"] = staircase

        sine = ttk.Frame(manual)
        sine.columnconfigure(1, weight=1)
        self._entry(sine, 0, "sine_amplitude", "Amplitude")
        self._entry(sine, 1, "sine_frequency_hz", "Frequency [Hz]")
        self._entry(sine, 2, "sine_duration_s", "Active sine duration [s]")
        self._entry(sine, 3, "sine_offset", "Effort offset [-1, +1]")
        ttk.Label(
            sine,
            text="Sine starts after ramp-to-offset + fixed 2 s stabilization.",
            style="Muted.TLabel",
            wraplength=360,
        ).grid(row=4, column=0, columnspan=2, sticky="w", padx=6, pady=(2, 4))
        self.profile_frames["Sine"] = sine

        for frame in self.profile_frames.values():
            frame.grid(row=3, column=0, columnspan=2, sticky="ew", padx=0, pady=(4, 0))

        ttk.Button(manual, text="ENABLE MOTOR AT ZERO", command=self.enable_motor).grid(
            row=4, column=0, columnspan=2, sticky="ew", padx=6, pady=(7, 3)
        )
        ttk.Button(manual, text="START TEST", command=self.start_test).grid(
            row=5, column=0, columnspan=2, sticky="ew", padx=6, pady=3
        )
        ttk.Button(manual, text="ABORT TEST — RAMP TO ZERO", command=self.abort_test).grid(
            row=6, column=0, columnspan=2, sticky="ew", padx=6, pady=3
        )
        ttk.Button(manual, text="DISABLE MOTOR", command=self.disable_motor).grid(
            row=7, column=0, columnspan=2, sticky="ew", padx=6, pady=3
        )
        ttk.Button(manual, text="RESET LATCHED FAULT", command=self.reset_fault).grid(
            row=8, column=0, columnspan=2, sticky="ew", padx=6, pady=(3, 7)
        )
        self.profile_help = ttk.Label(
            manual,
            text="",
            style="Muted.TLabel", wraplength=390,
        )
        self.profile_help.grid(row=9, column=0, columnspan=2, sticky="w", padx=6, pady=(0, 7))
        self._update_test_mode()

    def _build_right(self, parent):
        parent.rowconfigure(1, weight=1)
        parent.columnconfigure(0, weight=1)

        live = ttk.Labelframe(parent, text="Live values")
        live.grid(row=0, column=0, sticky="ew", pady=(0, 5))
        self.live_text = tk.Text(live, height=11, bg="#090d12", fg=TEXT,
                                 insertbackground=TEXT, relief="flat", wrap="word")
        self.live_text.pack(fill="both", expand=True, padx=5, pady=5)

        notebook = ttk.Notebook(parent)
        notebook.grid(row=1, column=0, sticky="nsew")
        characterization_tab = ttk.Frame(notebook)
        current_tab = ttk.Frame(notebook)
        command_tab = ttk.Frame(notebook)
        force_tab = ttk.Frame(notebook)
        knee_tab = ttk.Frame(notebook)
        events_tab = ttk.Frame(notebook)
        notebook.add(characterization_tab, text="Characterization")
        notebook.add(current_tab, text="DQ current")
        notebook.add(command_tab, text="Effort / Iq")
        notebook.add(force_tab, text="Effort / force")
        notebook.add(knee_tab, text="Knee angle")
        notebook.add(events_tab, text="Events")

        self.characterization_fig = Figure(figsize=(8, 6), dpi=100)
        self.characterization_effort_ax = self.characterization_fig.add_subplot(311)
        self.characterization_force_ax = self.characterization_fig.add_subplot(312)
        self.characterization_knee_ax = self.characterization_fig.add_subplot(313)
        self.characterization_canvas = FigureCanvasTkAgg(
            self.characterization_fig, master=characterization_tab
        )
        self.characterization_canvas.get_tk_widget().pack(fill="both", expand=True)

        self.current_fig = Figure(figsize=(8, 5), dpi=100)
        self.current_ax = self.current_fig.add_subplot(111)
        self.current_canvas = FigureCanvasTkAgg(self.current_fig, master=current_tab)
        self.current_canvas.get_tk_widget().pack(fill="both", expand=True)

        self.command_fig = Figure(figsize=(8, 5), dpi=100)
        self.command_ax = self.command_fig.add_subplot(111)
        self.command_iq_ax = self.command_ax.twinx()
        self.command_canvas = FigureCanvasTkAgg(self.command_fig, master=command_tab)
        self.command_canvas.get_tk_widget().pack(fill="both", expand=True)

        self.force_fig = Figure(figsize=(8, 5), dpi=100)
        self.force_ax = self.force_fig.add_subplot(111)
        self.force_effort_ax = self.force_ax.twinx()
        self.force_canvas = FigureCanvasTkAgg(self.force_fig, master=force_tab)
        self.force_canvas.get_tk_widget().pack(fill="both", expand=True)

        self.knee_fig = Figure(figsize=(8, 5), dpi=100)
        self.knee_ax = self.knee_fig.add_subplot(111)
        self.knee_canvas = FigureCanvasTkAgg(self.knee_fig, master=knee_tab)
        self.knee_canvas.get_tk_widget().pack(fill="both", expand=True)
        self._style_axis(self.knee_fig, self.knee_ax, "MKS test time [s]", "Knee angle [deg]")
        self.knee_fig.tight_layout()
        self.knee_canvas.draw_idle()

        self.log_text = tk.Text(events_tab, bg="#090d12", fg=TEXT,
                                insertbackground=TEXT, relief="flat", wrap="none")
        self.log_text.pack(fill="both", expand=True)

    @staticmethod
    def _style_axis(fig, ax, xlabel: str, ylabel: str):
        fig.patch.set_facecolor(BG)
        ax.set_facecolor("#0b1016")
        ax.tick_params(colors=TEXT)
        ax.xaxis.label.set_color(TEXT)
        ax.yaxis.label.set_color(TEXT)
        for spine in ax.spines.values():
            spine.set_color(MUTED)
        ax.set_xlabel(xlabel)
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.2)

    def _update_test_mode(self, _event=None):
        mode = self.test_mode.get() if hasattr(self, "test_mode") else "Legacy"
        for name, frame in self.profile_frames.items():
            if name == mode:
                frame.grid()
            else:
                frame.grid_remove()

        help_text = {
            "Legacy": "Existing single target test is preserved unchanged.",
            "Pulse": "0 → target → hold → 0 → zero wait → repeat. Hold starts only after Iq reaches target.",
            "Staircase": "Steps are generated automatically up to max effort and back to zero. Each hold starts after Iq reaches its step target.",
            "Sine": "0 → offset using ramp slew → 2 s stabilization → sine without extra slew shaping → safe ramp to zero.",
        }.get(mode, "")
        self.profile_help.configure(text=help_text)

    def _load_config(self):
        for key, value in self.cfg.to_dict().items():
            if key == "link_dq":
                self.link_dq.set(bool(value))
            elif key == "bypass_slew":
                self.bypass_slew.set(bool(value))
            elif key == "test_mode":
                self.test_mode.set(str(value))
            elif key in self.vars:
                self.vars[key].set(str(value))
        self._update_link()
        self._update_test_mode()

    def _read_config(self) -> ToolConfig:
        cfg = ToolConfig(
            voltage_limit_v=float(self.vars["voltage_limit_v"].get()),
            link_dq=bool(self.link_dq.get()),
            p_q=float(self.vars["p_q"].get()),
            i_q=float(self.vars["i_q"].get()),
            tf_q_s=float(self.vars["tf_q_s"].get()),
            p_d=float(self.vars["p_d"].get()),
            i_d=float(self.vars["i_d"].get()),
            tf_d_s=float(self.vars["tf_d_s"].get()),
            test_mode=self.test_mode.get(),
            effort=float(self.vars["effort"].get()),
            test_duration_s=float(self.vars["test_duration_s"].get()),
            iq_limit_a=float(self.vars["iq_limit_a"].get()),
            current_slew_a_s=float(self.vars["current_slew_a_s"].get()),
            bypass_slew=bool(self.bypass_slew.get()),
            pulse_effort=float(self.vars["pulse_effort"].get()),
            pulse_hold_s=float(self.vars["pulse_hold_s"].get()),
            pulse_zero_s=float(self.vars["pulse_zero_s"].get()),
            pulse_count=int(self.vars["pulse_count"].get()),
            staircase_max_effort=float(self.vars["staircase_max_effort"].get()),
            staircase_effort_step=float(self.vars["staircase_effort_step"].get()),
            staircase_hold_s=float(self.vars["staircase_hold_s"].get()),
            sine_amplitude=float(self.vars["sine_amplitude"].get()),
            sine_frequency_hz=float(self.vars["sine_frequency_hz"].get()),
            sine_duration_s=float(self.vars["sine_duration_s"].get()),
            sine_offset=float(self.vars["sine_offset"].get()),
        )
        cfg.validate()
        return cfg

    def _save_current_config(self):
        self.cfg = self._read_config()
        save_config(CONFIG_PATH, self.cfg)

    def _apply_preset(self, _event=None):
        values = {
            "Current V10 values": (100.0, 20.0, 0.002),
            "Observed V2 candidate": (10.0, 2.0, 0.002),
            "Gentle": (0.8, 0.3, 0.002),
        }.get(self.preset_var.get())
        if values is None:
            return
        self.vars["p_q"].set(str(values[0]))
        self.vars["i_q"].set(str(values[1]))
        self.vars["tf_q_s"].set(str(values[2]))
        self._mirror_q_to_d()

    def _mirror_q_to_d(self):
        if not self.link_dq.get():
            return
        for source, target in (("p_q", "p_d"), ("i_q", "i_d"), ("tf_q_s", "tf_d_s")):
            value = self.vars[source].get()
            if self.vars[target].get() != value:
                self.vars[target].set(value)

    def _update_link(self):
        self._mirror_q_to_d()
        state = "disabled" if self.link_dq.get() else "normal"
        for entry in self.d_entries:
            entry.configure(state=state)

    def _reset_live_data(self):
        self.t0_host = time.monotonic()
        self.t.clear()
        self.iq_target.clear()
        self.iq.clear()
        self.id_current.clear()
        self.velocity.clear()
        self.effort_cmd.clear()
        self.thread_force.clear()
        self.knee_angle.clear()
        self.plot_t0_mks_ms = None
        self.last_sample_seq = None
        self.dropped_samples = 0
        self.plot_finish_pending = False
        self.test_data_dump_active = False
        self.plot_finish_deadline = 0.0

    def refresh_ports(self):
        ports = self.client.available_ports()
        self.port_combo["values"] = ports
        if ports and not self.port_combo.get():
            self.port_combo.set(ports[0])

    def connect(self):
        try:
            self._save_current_config()
            if self.client.connected:
                self._safe_stop_before_disconnect()
                self.client.disconnect()
            self.pending_ack.clear()
            self.pending_done.clear()
            self.initialized = False
            self._set_enabled_state(False)
            self.fault = "NONE"
            self.last_pc_ascii_seq = None
            self.pc_ascii_drops = 0
            self.session_sync_complete = False
            self.pre_sync_discarded = 0
            self._reset_live_data()
            self.client.connect(self.port_combo.get())
            self.status_var.set("CONNECTED — requesting safe state")
            self._send("RESET_SESSION", on_ack=self._after_reset_session)
        except Exception as exc:
            self.client.disconnect()
            messagebox.showerror("Connection failed", str(exc))

    def _after_reset_session(self, ok: bool, values: dict[str, object]):
        if not ok:
            self.status_var.set(f"SAFE SYNC FAILED: {values.get('reason')}")
            return
        # RESET_SESSION is the boundary of the new run. Ignore any boot or
        # previous-session telemetry that arrived before this ACK, and start
        # all displayed sequence counters from the synchronized session only.
        self.session_sync_complete = True
        self.last_pc_ascii_seq = None
        self.pc_ascii_drops = 0
        self._reset_live_data()
        self._log_local(
            f"SESSION_SYNC_COMPLETE,discarded_pre_sync={self.pre_sync_discarded}"
        )
        self.status_var.set(
            "READY — MOTOR DISABLED" if self.initialized else "CONNECTED — SAFE IDLE"
        )

    def disconnect(self):
        self._safe_stop_before_disconnect()
        self.client.disconnect()
        self.pending_ack.clear()
        self.pending_done.clear()
        self.initialized = False
        self._set_enabled_state(False)
        self.last_sample_seq = None
        self.status_var.set("DISCONNECTED")
        self.logger.event("DISCONNECTED")
        self.logger.close()

    def _safe_stop_before_disconnect(self):
        if not self.client.connected:
            return
        try:
            self.client.send(build_command(self.client.next_id(), "STOP"))
            time.sleep(0.08)
        except Exception:
            pass

    def _send(self, name: str, on_ack=None, on_done=None,
              timeout_s: float = 3.0, **values: object) -> int:
        command_id = self.client.next_id()
        if on_ack is not None:
            self.pending_ack[command_id] = (on_ack, time.monotonic() + timeout_s, name)
        if on_done is not None:
            self.pending_done[command_id] = (on_done, time.monotonic() + max(timeout_s, 20.0), name)
        self.client.send(build_command(command_id, name, **values))
        return command_id

    def _motor_configuration(self) -> MotorConfiguration:
        return MotorConfiguration.from_tool_config(self.cfg)

    def _standalone_test_configuration(self) -> StandaloneTestConfiguration:
        return StandaloneTestConfiguration.from_tool_config(self.cfg)

    def initialize_foc(self):
        try:
            if not self.client.connected:
                raise RuntimeError("Connect first")
            if self.enabled:
                raise RuntimeError("Disable the motor first")
            if self.initialized:
                raise RuntimeError("MKS is already initialized")
            self._save_current_config()
            self.motor_commands.configure_initialization(on_ack=self._after_init_config)
            self.status_var.set("CONFIGURING")
        except Exception as exc:
            messagebox.showerror("Cannot initialize", str(exc))

    def _after_init_config(self, ok: bool, values: dict[str, object]):
        if not ok:
            self.status_var.set(f"CONFIG FAILED: {values.get('reason')}")
            return
        self.motor_commands.initialize_foc(on_done=self._after_init_done, timeout_s=60.0)
        self.status_var.set("INITIALIZING — rotor may move")
        self.init_button.state(["disabled"])

    def _after_init_done(self, ok: bool, values: dict[str, object]):
        self.initialized = ok
        self._set_enabled_state(False)
        reason = str(values.get("reason", "UNKNOWN"))
        if ok:
            self.status_var.set("FOC INITIALIZED — MOTOR DISABLED")
            title = "FOC initialization complete"
        else:
            self.init_button.state(["!disabled"])
            if reason in {"FOC_INIT_RESULT_NOT_CONFIRMED", "PC_TIMEOUT_WAITING_INIT_RESULT"}:
                self.status_var.set("FOC RESULT NOT CONFIRMED — COMMUNICATION FAILURE")
                title = "FOC result not confirmed"
            else:
                self.status_var.set(f"FOC INITIALIZATION FAILED: {reason}")
                title = "FOC initialization failed"
        messagebox.showinfo(
            title,
            f"Result: {values.get('result')}\nReason: {reason}\n"
            f"Sensor direction: {values.get('sensor_direction')}\n"
            f"Electrical zero [µrad]: {values.get('zero_el_urad')}",
        )

    def apply_pi(self):
        try:
            if not self.initialized:
                raise RuntimeError("Initialize first")
            if self.enabled:
                raise RuntimeError("Disable the motor before changing PI")
            self._save_current_config()
            self.motor_commands.apply_current_pi(on_done=self._after_pi)
            self.status_var.set("APPLYING PI")
        except Exception as exc:
            messagebox.showerror("Cannot apply PI", str(exc))

    def _after_pi(self, ok: bool, values: dict[str, object]):
        self.status_var.set("READY — PI APPLIED" if ok else f"PI FAILED: {values.get('reason')}")

    def enable_motor(self):
        try:
            if not self.initialized:
                raise RuntimeError("Initialize first")
            if self.enabled:
                raise RuntimeError("Motor is already enabled")
            if self.fault not in {"", "NONE"}:
                raise RuntimeError(
                    f"Fault is active: {self.fault}. Use RESET LATCHED FAULT first."
                )
            self._save_current_config()
            # Start the session heartbeat before ENABLE is sent so the UNO R4
            # supervisor is covered during ENABLE_PENDING as well as ENABLED.
            self.client.set_keepalive_enabled(True)
            self.motor_commands.enable_at_zero(on_ack=self._after_enable)
            self.status_var.set("ENABLING AT ZERO")
        except Exception as exc:
            self.client.set_keepalive_enabled(False)
            messagebox.showerror("Cannot enable motor", str(exc))

    def _after_enable(self, ok: bool, values: dict[str, object]):
        self._set_enabled_state(ok)
        if ok:
            self.status_var.set("MOTOR ENABLED — TARGET ZERO")
        else:
            self.status_var.set(f"ENABLE FAILED: {values.get('reason')}")

    def start_test(self):
        try:
            if not self.enabled:
                raise RuntimeError("Enable the motor first")
            if self.plot_active:
                raise RuntimeError("A test is already active")
            self._save_current_config()
            recording_config = self.cfg.to_dict()
            recording_config.update({
                "recording_kind": "characterization_trial",
                "thread_force_pin": "A3",
                "thread_force_adc_bits": 10,
                "thread_force_fixed_resistor_ohm": 3300.0,
                "knee_angle_source": "2x_LSM6DSOX_Wire1_Qwiic",
                "thigh_imu_i2c_address": "0x6A",
                "shank_imu_i2c_address": "0x6B",
                "imu_odr_hz": 104,
                "imu_accel_range_g": 2,
                "imu_gyro_range_dps": 250,
                "knee_angle_rotation_axis": "X",
                "knee_angle_straight_leg_offset_deg": 0.0,
                "knee_angle_filter_alpha_stable": 0.90,
                "knee_angle_filter_alpha_dynamic": 0.975,
            })
            folder = self.logger.start(
                recording_config,
                label=f"{self.cfg.test_mode.lower()}_trial",
            )
            self._reset_live_data()
            self._log_local(f"TRIAL_FOLDER {folder}")
            self.standalone_test_controller.start()
        except Exception as exc:
            self.logger.close()
            messagebox.showerror("Cannot start test", str(exc))

    def abort_test(self):
        if not self.enabled:
            return
        try:
            self.standalone_test_controller.abort()
        except Exception as exc:
            messagebox.showerror("Cannot abort test", str(exc))

    # Compatibility aliases for old automated checks and operator habits.
    def apply_effort(self):
        self.start_test()

    def set_zero(self):
        self.abort_test()

    def disable_motor(self):
        if not self.client.connected:
            return
        try:
            self.motor_commands.disable(on_ack=self._after_disable)
            self.status_var.set("DISABLE REQUESTED")
        except Exception as exc:
            messagebox.showerror("Cannot disable motor", str(exc))

    def _after_disable(self, ok: bool, values: dict[str, object]):
        self._set_enabled_state(False)
        self.status_var.set("READY — MOTOR DISABLED" if ok else f"DISABLE FAILED: {values.get('reason')}")

    def reset_fault(self):
        if not self.client.connected:
            return
        if self.enabled:
            messagebox.showerror("Cannot reset fault", "Disable the motor first")
            return
        try:
            self.motor_commands.reset_fault(on_ack=self._after_reset_fault)
            self.status_var.set("RESETTING LATCHED FAULT")
        except Exception as exc:
            messagebox.showerror("Cannot reset fault", str(exc))

    def _after_reset_fault(self, ok: bool, values: dict[str, object]):
        if ok:
            self.fault = "NONE"
            self._set_enabled_state(False)
            self.status_var.set(
                "READY — MOTOR DISABLED" if self.initialized else "CONNECTED — SAFE IDLE"
            )
        else:
            self.status_var.set(f"FAULT RESET FAILED: {values.get('reason')}")

    def stop(self):
        if not self.client.connected:
            return
        try:
            self.motor_commands.stop(on_ack=self._after_stop)
            self._set_enabled_state(False)
            self.status_var.set("STOP REQUESTED — WAITING FOR CONFIRMATION")
        except Exception as exc:
            self._set_enabled_state(False)
            self.status_var.set(f"STOP SEND FAILED: {exc}")

    def _after_stop(self, ok: bool, values: dict[str, object]):
        self._set_enabled_state(False)
        self.status_var.set(
            "STOP CONFIRMED — MOTOR DISABLED"
            if ok else f"STOP NOT CONFIRMED: {values.get('reason')}"
        )

    def _pump_serial(self):
        # Bound GUI-thread work per callback. The serial reader remains fully
        # independent; a temporary backlog is drained over successive callbacks
        # instead of freezing Tkinter in one unbounded loop.
        processed = 0
        while processed < 500:
            try:
                record = self.rx.get_nowait()
            except queue.Empty:
                break
            self._handle_transport_record(record)
            processed += 1
        self.after(1 if not self.rx.empty() else 20, self._pump_serial)

    def _handle_transport_record(self, record: dict[str, object]):
        kind = str(record.get("kind", ""))
        if kind == "ascii_rx":
            self._handle_line(str(record.get("line", "")))
            return
        if kind == "binary_rx":
            frame_type = str(record.get("frame_type", ""))
            frame_sequence = int(record.get("frame_sequence", 0))
            values = dict(record.get("values", {}))
            values["pc_frame_seq"] = frame_sequence
            if not self.session_sync_complete:
                self.pre_sync_discarded += 1
                return
            self.logger.pc_uno({
                "direction": "UNO_TO_PC",
                "transport": "BINARY_V1",
                "record_type": frame_type,
                "frame_seq": frame_sequence,
                "status": "CRC_OK",
            })
            self._track_pc_ascii_frame(values)
            if frame_type == "TELEMETRY":
                self._handle_sample(values)
            elif frame_type == "TELEMETRY_BATCH":
                for sample in values.get("samples", []):
                    self._handle_sample(dict(sample))
            elif frame_type == "LINK_DIAGNOSTICS":
                self._handle_link_diagnostics(values)
            return
        if kind == "ascii_tx":
            line = str(record.get("line", ""))
            parsed = parse_line(line)
            command_id = parsed.values.get("id", "") if parsed else ""
            self.logger.pc_uno({
                "direction": "PC_TO_UNO",
                "transport": "ASCII",
                "record_type": "COMMAND",
                "command_id": command_id,
                "status": "WRITE_OK",
                "detail": record.get("source", ""),
                "raw": line,
            })
            return
        if kind == "transport_error":
            code = str(record.get("code", "TRANSPORT_ERROR"))
            detail = str(record.get("detail", ""))
            self.logger.pc_uno({
                "direction": "UNO_TO_PC",
                "transport": "ASCII_STREAM",
                "record_type": "ERROR",
                "status": code,
                "detail": detail,
            })
            self._log_local(f"{code},detail={detail}")
            if code == "CLIENT_ERROR":
                self._set_enabled_state(False)
                self.status_var.set(f"SERIAL ERROR: {detail}")

    def _log_local(self, line: str):
        stamp = time.strftime("%H:%M:%S")
        self.log_text.insert("end", f"{stamp} {line}\n")
        self.log_text.see("end")
        self.logger.event(line)

    def _handle_line(self, line: str):
        parsed = parse_line(line)

        # Before RESET_SESSION is acknowledged, bytes can still belong to a
        # previous USB session or to the UNO R4 boot banner. They must not enter
        # the new run's telemetry logs or sequence counters. ACK/NACK and the
        # readable handshake/status records are still accepted so synchronization
        # can complete normally.
        if not self.session_sync_complete:
            if parsed is None or parsed.tag in {"SAMPLE", "T", "L", "EVENT"}:
                self.pre_sync_discarded += 1
                return

        command_id = parsed.values.get("id", "") if parsed else ""
        frame_seq = parsed.values.get("pc_frame_seq", "") if parsed else ""
        transport = "ASCII_COMPACT" if parsed and parsed.tag in {"T", "L"} else "ASCII"
        self.logger.pc_uno({
            "direction": "UNO_TO_PC",
            "transport": transport,
            "record_type": parsed.tag if parsed else "UNPARSED",
            "frame_seq": frame_seq,
            "command_id": command_id,
            "status": "PARSE_OK" if parsed else "PARSE_FAIL",
            "raw": line,
        })
        if parsed is None:
            self._log_local(f"ASCII_PARSE_FAIL,raw={line}")
            return
        values = parsed.values
        if parsed.tag not in {"SAMPLE", "T", "L"}:
            self._log_local(line)

        if parsed.tag == "CLIENT_ERROR":
            self._set_enabled_state(False)
            self.status_var.set(f"SERIAL ERROR: {values.get('message')}")
            return

        if parsed.tag == "ACK":
            command_id = int(values.get("id", 0))
            pending = self.pending_ack.pop(command_id, None)
            if pending:
                callback, _, _ = pending
                callback(True, values)
            return

        if parsed.tag == "NACK":
            command_id = int(values.get("id", 0))
            ack = self.pending_ack.pop(command_id, None)
            done = self.pending_done.pop(command_id, None)
            if ack:
                ack[0](False, values)
            if done:
                done[0](False, values)
            if values.get("name") == "ENABLE":
                self._set_enabled_state(False)
            if values.get("name") == "START_TEST":
                self.logger.event("TRIAL_REJECTED")
                self.logger.close()
            messagebox.showerror("Command rejected",
                                 f"{values.get('name')}: {values.get('reason')}")
            return

        if parsed.tag == "DONE":
            command_id = int(values.get("id", 0))
            pending = self.pending_done.pop(command_id, None)
            ok = str(values.get("result")) == "PASS"
            if pending:
                pending[0](ok, values)
            return

        if parsed.tag == "GATEWAY_STATUS":
            self._update_state(values)
            return

        if parsed.tag in {"SAMPLE", "T"}:
            if parsed.tag == "T":
                self._track_pc_ascii_frame(values)
            self._handle_sample(dict(values))
            return

        if parsed.tag == "L":
            self._track_pc_ascii_frame(values)
            self._handle_link_diagnostics(values)
            return

        if parsed.tag == "EVENT":
            level = str(values.get("level", ""))
            name = str(values.get("name", ""))
            detail = str(values.get("detail", ""))
            if name == "INIT_STARTED":
                self._refresh_pending_done("INIT_FOC", 60.0)
                self.status_var.set("FOC ALIGNMENT STARTED — rotor may move")
            elif name == "INIT_PROGRESS":
                self._refresh_pending_done("INIT_FOC", 25.0)
                self.status_var.set(f"FOC INITIALIZING — {detail}")
            elif name == "TEST_STARTED":
                self._reset_live_data()
                self.plot_active = True
                self.plot_finish_pending = False
                self.plot_finish_deadline = 0.0
                self.status_var.set("TEST RUNNING — RAMP UP")
            elif name == "TEST_HOLD_STARTED":
                self.status_var.set("TEST RUNNING — HOLD")
            elif name == "TEST_RAMP_DOWN_STARTED":
                self.status_var.set("TEST RUNNING — RAMP DOWN")
            elif name in {"TEST_COMPLETE", "TEST_ABORTED"}:
                self.plot_finish_pending = True
                self.plot_finish_deadline = time.monotonic() + 60.0
                self.status_var.set(
                    "TEST COMPLETE — RECEIVING FULL TRACE"
                    if name == "TEST_COMPLETE"
                    else "TEST ABORTED — RECEIVING PARTIAL TRACE"
                )
            elif name == "TEST_DATA_BEGIN":
                self.test_data_dump_active = True
                self.plot_active = True
                self.plot_finish_pending = True
                self.plot_finish_deadline = time.monotonic() + 60.0
                self.status_var.set(f"RECEIVING TEST DATA — {detail}")
            elif name == "TEST_DATA_END":
                self.test_data_dump_active = False
                self._finalize_plot()
                self.status_var.set(f"TEST DATA COMPLETE — {detail}")
            elif name == "MOTOR_DISABLED_EXTERNALLY":
                self.plot_active = False
                self._set_enabled_state(False)
                self.status_var.set("MOTOR DISABLED EXTERNALLY")
                self._redraw()
            elif level == "FAULT" or name in {"PC_TIMEOUT", "COMMAND_TIMEOUT", "MKS_LINK_TIMEOUT"}:
                self.plot_active = False
                self._set_enabled_state(False)
                self.fault = name
                self.status_var.set(f"FAULT: {name} — MOTOR DISABLED")
                self._redraw()
            return

    def _track_pc_ascii_frame(self, values: dict[str, object]) -> None:
        sequence = int(values.get("pc_frame_seq", 0))
        if sequence <= 0:
            return
        if self.last_pc_ascii_seq is not None:
            expected = (self.last_pc_ascii_seq + 1) & 0xFFFF
            gap = (sequence - expected) & 0xFFFF
            if 0 < gap < 0x8000:
                self.pc_ascii_drops += gap
        self.last_pc_ascii_seq = sequence

    def _handle_link_diagnostics(self, values: dict[str, object]) -> None:
        self.logger.uno_mks({
            "record_type": "LINK_DIAGNOSTICS",
            "direction": "BIDIRECTIONAL_SUMMARY",
            "mks_t_ms": values.get("t_ms", ""),
            "sequence": values.get("mks_telemetry_last_seq", ""),
            "last_control_sequence": values.get("mks_last_control_seq_received", ""),
            "control_frames_sent": values.get("uno_control_frames_sent", ""),
            "control_frames_received": values.get("mks_control_frames_received", ""),
            "sequence_gaps": values.get("mks_telemetry_gaps", ""),
            "uno_rx_errors": values.get("uno_mks_rx_error_total", ""),
            "mks_rx_errors": values.get("mks_rx_error_total", ""),
            "uno_tx_errors": values.get("uno_link_tx_errors", ""),
            "mks_tx_errors": values.get("mks_tx_errors", ""),
            "max_control_gap_us": values.get("uno_max_control_gap_us", ""),
            "command_age_ms": values.get("mks_command_age_ms", ""),
            "usb_frames_produced": values.get("usb_ascii_frames_produced", ""),
            "usb_frames_sent": values.get("usb_ascii_frames_sent", ""),
            "usb_frames_dropped": values.get("usb_ascii_frames_dropped", ""),
            "status": "OK",
        })

    def _update_state(self, values: dict[str, object]):
        if "initialized" in values:
            self.initialized = bool(int(values.get("initialized", 0)))
        if "motor_enabled" in values:
            remote_enabled = bool(int(values.get("motor_enabled", 0)))
            if remote_enabled != self.enabled:
                self._set_enabled_state(remote_enabled)
        if "fault" in values:
            self.fault = str(values.get("fault", "NONE"))
        state = str(values.get("state", values.get("mks_state", "GATEWAY_STATUS")))
        if self.fault not in {"", "NONE"}:
            self.status_var.set(f"{state} — FAULT {self.fault}")
        elif self.enabled:
            self.status_var.set("MOTOR ENABLED")
        elif self.initialized:
            self.status_var.set("READY — MOTOR DISABLED")
        else:
            self.status_var.set(state)

    def _handle_sample(self, sample: dict[str, object]):
        sequence = int(sample.get("seq", 0))
        gap = 0
        if self.last_sample_seq is not None:
            expected = (self.last_sample_seq + 1) & 0xFFFF
            gap = (sequence - expected) & 0xFFFF
            if 0 < gap < 0x8000:
                self.dropped_samples += gap
            else:
                gap = 0
        self.last_sample_seq = sequence

        target_iq = float(sample.get("target_iq_ma", 0)) / 1000.0
        iq = float(sample.get("iq_ma", 0)) / 1000.0
        id_current = float(sample.get("id_ma", 0)) / 1000.0
        velocity = float(sample.get("velocity_mrad_s", 0)) / 1000.0
        effort_cmd = float(sample.get("effort_milli", 0)) / 1000.0
        thread_force_raw_adc = int(sample.get("thread_force_raw_adc", 0))
        thread_force_N = float(sample.get("thread_force_mN", 0)) / 1000.0

        imu_status = int(sample.get("imu_status", 0))
        thigh_imu_configured = int(sample.get("thigh_imu_configured", 0))
        thigh_imu_ok = int(sample.get("thigh_imu_ok", 0))
        shank_imu_configured = int(sample.get("shank_imu_configured", 0))
        shank_imu_ok = int(sample.get("shank_imu_ok", 0))
        knee_angle_valid = int(sample.get("knee_angle_valid", 0))
        knee_angle_deg = (
            float(sample.get("knee_angle_mdeg", 0)) / 1000.0
            if knee_angle_valid else None
        )
        knee_speed_deg_s = (
            float(sample.get("knee_speed_mdeg_s", 0)) / 1000.0
            if knee_angle_valid else None
        )

        imu_raw = {
            key: int(sample.get(key, 0))
            for key in (
                "thigh_gx_raw", "thigh_gy_raw", "thigh_gz_raw",
                "thigh_ax_raw", "thigh_ay_raw", "thigh_az_raw",
                "shank_gx_raw", "shank_gy_raw", "shank_gz_raw",
                "shank_ax_raw", "shank_ay_raw", "shank_az_raw",
            )
        }
        fault = str(sample.get("fault", "NONE"))
        if fault not in {"", "NONE"}:
            self.fault = fault
            self._set_enabled_state(False)
            self.plot_active = False
            self.plot_finish_pending = False
            self.status_var.set(f"FAULT: {fault} — MOTOR DISABLED")

        relative_s: float | str = ""
        if self.plot_active:
            t_ms = int(sample.get("t_ms", 0))
            if self.plot_t0_mks_ms is None:
                self.plot_t0_mks_ms = t_ms
            relative_s = ((t_ms - self.plot_t0_mks_ms) & 0xFFFFFFFF) / 1000.0
            self.t.append(relative_s)
            self.iq_target.append(target_iq)
            self.iq.append(iq)
            self.id_current.append(id_current)
            self.velocity.append(velocity)
            self.effort_cmd.append(effort_cmd)
            self.thread_force.append(thread_force_N)
            self.knee_angle.append(
                knee_angle_deg if knee_angle_deg is not None else float("nan")
            )

        self.logger.sample({
            "pc_frame_seq": sample.get("pc_frame_seq", ""),
            "seq": sequence,
            "t_ms": sample.get("t_ms", ""),
            "time_s": relative_s,
            "fault": fault,
            "effort_cmd": effort_cmd,
            "target_iq_a": target_iq,
            "iq_a": iq,
            "id_a": id_current,
            "velocity_rad_s": velocity,
            "thread_force_raw_adc": thread_force_raw_adc,
            "thread_force_N": thread_force_N,
            "imu_status": imu_status,
            "thigh_imu_configured": thigh_imu_configured,
            "thigh_imu_ok": thigh_imu_ok,
            "shank_imu_configured": shank_imu_configured,
            "shank_imu_ok": shank_imu_ok,
            "knee_angle_valid": knee_angle_valid,
            "knee_angle_deg": "" if knee_angle_deg is None else knee_angle_deg,
            "knee_speed_deg_s": "" if knee_speed_deg_s is None else knee_speed_deg_s,
            **imu_raw,
            "thigh_gx_dps": imu_raw["thigh_gx_raw"] * IMU_GYRO_DPS_PER_LSB if thigh_imu_ok else "",
            "thigh_gy_dps": imu_raw["thigh_gy_raw"] * IMU_GYRO_DPS_PER_LSB if thigh_imu_ok else "",
            "thigh_gz_dps": imu_raw["thigh_gz_raw"] * IMU_GYRO_DPS_PER_LSB if thigh_imu_ok else "",
            "thigh_ax_g": imu_raw["thigh_ax_raw"] * IMU_ACCEL_G_PER_LSB if thigh_imu_ok else "",
            "thigh_ay_g": imu_raw["thigh_ay_raw"] * IMU_ACCEL_G_PER_LSB if thigh_imu_ok else "",
            "thigh_az_g": imu_raw["thigh_az_raw"] * IMU_ACCEL_G_PER_LSB if thigh_imu_ok else "",
            "shank_gx_dps": imu_raw["shank_gx_raw"] * IMU_GYRO_DPS_PER_LSB if shank_imu_ok else "",
            "shank_gy_dps": imu_raw["shank_gy_raw"] * IMU_GYRO_DPS_PER_LSB if shank_imu_ok else "",
            "shank_gz_dps": imu_raw["shank_gz_raw"] * IMU_GYRO_DPS_PER_LSB if shank_imu_ok else "",
            "shank_ax_g": imu_raw["shank_ax_raw"] * IMU_ACCEL_G_PER_LSB if shank_imu_ok else "",
            "shank_ay_g": imu_raw["shank_ay_raw"] * IMU_ACCEL_G_PER_LSB if shank_imu_ok else "",
            "shank_az_g": imu_raw["shank_az_raw"] * IMU_ACCEL_G_PER_LSB if shank_imu_ok else "",
            "mks_last_control_seq": sample.get("mks_last_control_seq", ""),
            "dropped_samples_total": self.dropped_samples,
        })
        self.logger.uno_mks({
            "record_type": "TELEMETRY",
            "direction": "MKS_TO_UNO_TO_PC",
            "mks_t_ms": sample.get("t_ms", ""),
            "sequence": sequence,
            "last_control_sequence": sample.get("mks_last_control_seq", ""),
            "sequence_gaps": gap,
            "status": "OK",
        })

        self.latest_live_text = (
            f"Motor enabled: {self.enabled} | fault={fault}\n"
            f"Iq target / measured / Id: {target_iq:+.4f} / {iq:+.4f} / {id_current:+.4f} A\n"
            f"Encoder velocity: {velocity:+.4f} rad/s\n"
            f"Effort command: {effort_cmd:+.3f}\n"
            f"Thread force: {thread_force_N:.3f} N | raw ADC={thread_force_raw_adc}\n"
            f"Knee angle: {knee_angle_deg if knee_angle_deg is not None else 'INVALID'}"
            f" deg | IMU thigh={thigh_imu_ok}/{thigh_imu_configured} "
            f"shank={shank_imu_ok}/{shank_imu_configured}\n"
            f"MKS telemetry sequence: {sequence} | missing MKS samples: {self.dropped_samples}\n"
            f"PC ASCII sequence gaps: {self.pc_ascii_drops}\n"
            f"Last control sequence seen by MKS: {int(sample.get('mks_last_control_seq', 0))}\n"
        )

        if (self.plot_finish_pending and not self.test_data_dump_active and
                int(sample.get("target_iq_ma", 0)) == 0):
            self._finalize_plot()

    def _finalize_plot(self):
        self.plot_active = False
        self.plot_finish_pending = False
        self.plot_finish_deadline = 0.0
        self.status_var.set("TEST COMPLETE — TARGET ZERO")
        self._redraw()
        if self.logger.active:
            self.logger.event("TRIAL_RECORDING_COMPLETE")
            self.logger.close()

    def _periodic(self):
        now = time.monotonic()
        if self.link_dq.get():
            self._mirror_q_to_d()

        self._expire_pending(now)
        if self.plot_finish_pending and now >= self.plot_finish_deadline:
            self._finalize_plot()
        if now - self.last_live_update >= 0.05:
            self.live_text.delete("1.0", "end")
            self.live_text.insert("end", self.latest_live_text)
            self.last_live_update = now
        # Show acquisition while keeping GUI work bounded. The plot view is
        # decimated to at most 1500 points and refreshed at 2 Hz; logging and
        # serial parsing still keep every telemetry sample.
        if self.plot_active and self.t and now - self.last_plot >= 0.5:
            self._redraw(live=True)
            self.last_plot = now
        self.after(50, self._periodic)

    def _refresh_pending_done(self, name: str, extra_s: float):
        now = time.monotonic()
        for command_id, (callback, _, pending_name) in list(self.pending_done.items()):
            if pending_name == name:
                self.pending_done[command_id] = (callback, now + extra_s, pending_name)

    def _expire_pending(self, now: float):
        for pending_map in (self.pending_ack, self.pending_done):
            expired = [command_id for command_id, (_, deadline, _) in pending_map.items()
                       if now >= deadline]
            for command_id in expired:
                callback, _, name = pending_map.pop(command_id)
                reason = ("PC_TIMEOUT_WAITING_INIT_RESULT"
                          if name == "INIT_FOC" else "PC_TIMEOUT_WAITING_REPLY")
                callback(False, {"id": command_id, "name": name, "reason": reason})
                if name == "INIT_FOC":
                    self.status_var.set("FOC RESULT NOT CONFIRMED — COMMUNICATION TIMEOUT")
                else:
                    self.status_var.set(f"TIMEOUT WAITING FOR {name}")

    def _plot_view(self, values, max_points: int | None = None):
        t_values = list(self.t)
        y_values = list(values)
        if max_points is None or len(t_values) <= max_points:
            return t_values, y_values
        step = max(1, len(t_values) // max_points)
        return t_values[::step], y_values[::step]

    def _redraw(self, live: bool = False):
        if not self.t:
            return
        max_points = 1500 if live else None

        t_effort, effort = self._plot_view(self.effort_cmd, max_points)
        _, force = self._plot_view(self.thread_force, max_points)
        _, knee = self._plot_view(self.knee_angle, max_points)

        # Main characterization view: the three fields requested for each trial.
        for ax in (
            self.characterization_effort_ax,
            self.characterization_force_ax,
            self.characterization_knee_ax,
        ):
            ax.clear()
        self._style_axis(
            self.characterization_fig, self.characterization_effort_ax, "", "Effort command"
        )
        self._style_axis(
            self.characterization_fig, self.characterization_force_ax, "", "Thread force [N]"
        )
        self._style_axis(
            self.characterization_fig, self.characterization_knee_ax, "Time [s]", "Knee angle [deg]"
        )
        self.characterization_effort_ax.plot(t_effort, effort, linewidth=1.2)
        self.characterization_effort_ax.set_ylim(-1.05, 1.05)
        self.characterization_force_ax.plot(t_effort, force, linewidth=1.2)
        self.characterization_knee_ax.plot(t_effort, knee, linewidth=1.2)
        for ax in (
            self.characterization_effort_ax,
            self.characterization_force_ax,
            self.characterization_knee_ax,
        ):
            ax.margins(x=0.01)
        self.characterization_fig.tight_layout()
        self.characterization_canvas.draw_idle()

        t_current, iq_target = self._plot_view(self.iq_target, max_points)
        _, iq = self._plot_view(self.iq, max_points)
        _, id_current = self._plot_view(self.id_current, max_points)
        self.current_ax.clear()
        self._style_axis(self.current_fig, self.current_ax, "Time [s]", "Current [A]")
        self.current_ax.plot(t_current, iq_target, label="Iq target", linewidth=1.4)
        self.current_ax.plot(t_current, iq, label="Iq measured", linewidth=1.2)
        self.current_ax.plot(t_current, id_current, label="Id", linewidth=1.0)
        self.current_ax.margins(x=0.01)
        self.current_ax.legend(facecolor=PANEL, labelcolor=TEXT)
        self.current_fig.tight_layout()
        self.current_canvas.draw_idle()

        self.command_ax.clear()
        self.command_iq_ax.clear()
        self._style_axis(self.command_fig, self.command_ax, "Time [s]", "Effort command")
        self.command_ax.set_ylim(-1.05, 1.05)
        self.command_iq_ax.set_ylabel("Iq target [A]", labelpad=10)
        self.command_iq_ax.tick_params(axis="y", colors=TEXT)
        self.command_iq_ax.yaxis.label.set_color(TEXT)
        for spine in self.command_iq_ax.spines.values():
            spine.set_color(MUTED)
        effort_line = self.command_ax.plot(
            t_effort, effort, label="Effort command", linewidth=1.3
        )[0]
        iq_target_line = self.command_iq_ax.plot(
            t_current, iq_target, label="Iq target [A]", linewidth=1.2
        )[0]
        self.command_ax.margins(x=0.01)
        self.command_ax.legend(
            [effort_line, iq_target_line],
            [effort_line.get_label(), iq_target_line.get_label()],
            facecolor=PANEL, labelcolor=TEXT,
        )
        self.command_fig.tight_layout()
        self.command_canvas.draw_idle()

        self.force_ax.clear()
        self.force_effort_ax.clear()
        self._style_axis(self.force_fig, self.force_ax, "Time [s]", "Thread force [N]")
        self.force_effort_ax.set_ylabel("Effort command", labelpad=10)
        self.force_effort_ax.tick_params(axis="y", colors=TEXT)
        self.force_effort_ax.yaxis.label.set_color(TEXT)
        for spine in self.force_effort_ax.spines.values():
            spine.set_color(MUTED)
        force_line = self.force_ax.plot(
            t_effort, force, label="Thread force [N]", linewidth=1.3
        )[0]
        effort_line = self.force_effort_ax.plot(
            t_effort, effort, label="Effort command", linewidth=1.1
        )[0]
        self.force_effort_ax.set_ylim(-1.05, 1.05)
        self.force_ax.margins(x=0.01)
        self.force_ax.legend(
            [force_line, effort_line],
            [force_line.get_label(), effort_line.get_label()],
            facecolor=PANEL, labelcolor=TEXT,
        )
        self.force_fig.tight_layout()
        self.force_canvas.draw_idle()

        self.knee_ax.clear()
        self._style_axis(self.knee_fig, self.knee_ax, "Time [s]", "Knee angle [deg]")
        self.knee_ax.plot(t_effort, knee, label="Knee angle [deg]", linewidth=1.3)
        self.knee_ax.margins(x=0.01)
        self.knee_ax.legend(facecolor=PANEL, labelcolor=TEXT)
        self.knee_fig.tight_layout()
        self.knee_canvas.draw_idle()

    def close(self):
        self._safe_stop_before_disconnect()
        self.logger.event("APPLICATION_CLOSE")
        self.logger.close()
        self.client.disconnect()
        self.destroy()


if __name__ == "__main__":
    RuntimeApp().mainloop()
