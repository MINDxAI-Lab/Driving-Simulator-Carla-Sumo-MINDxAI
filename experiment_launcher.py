#!/usr/bin/env python
"""Small GUI launcher for the CARLA/SUMO experiment workflow."""

from __future__ import annotations

import os
import queue
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Callable, Optional
from tkinter import END, BOTH, LEFT, RIGHT, X, Y, BooleanVar, Frame, Label, StringVar, Text, Tk, Toplevel, filedialog, font, messagebox
from tkinter import ttk


PROJECT_DIR = Path(__file__).resolve().parent
CARLA_ROOT = PROJECT_DIR.parent
CARLA_UTIL_DIR = CARLA_ROOT / "PythonAPI" / "util"
CARLA_MAPS_DIR = CARLA_ROOT / "CarlaUE4" / "Content" / "Carla" / "Maps"
CARLA_CONTENT_DIR = CARLA_ROOT / "CarlaUE4" / "Content"
SUMO_DIR = PROJECT_DIR / "Co-Simulation" / "Sumo"
SUMO_NET_DIR = SUMO_DIR / "util" / "net"
DEFAULT_MAP = "Town06"


COLORS = {
    "bg":             "#f4f6fb",   # window background
    "surface":        "#ffffff",   # cards
    "surface_alt":    "#eef1f7",   # subtle inputs / hover
    "border":         "#e1e5ee",
    "border_strong":  "#cdd3e0",
    "text":           "#1a1f36",
    "text_secondary": "#5b6478",
    "text_muted":     "#9099ab",
    "primary":        "#5b6cff",
    "primary_hover":  "#4a5af0",
    "primary_active": "#3d4cd6",
    "primary_text":   "#ffffff",
    "danger":         "#e5484d",
    "danger_hover":   "#d23a3f",
    "success":        "#22c55e",
    "warning":        "#f59e0b",
    "accent":         "#0ea5e9",
    "console_bg":     "#f7f9fd",   # subtle off-white code block
    "console_fg":     "#1a1f36",
    "console_dim":    "#8b94a8",
    "console_accent": "#3d4cd6",
    "console_warn":   "#b45309",
    "console_error":  "#b91c1c",
    "console_sel":    "#dde3f3",
    "source_map":     "#2563eb",
    "source_cosim":   "#15803d",
    "tooltip_bg":     "#1f2330",
    "tooltip_fg":     "#e8ecf5",
}

HELP_TEXTS = {
    "runtime": (
        "Runtime",
        "Map selects the CARLA town and the matching SUMO .sumocfg.\n\n"
        "SUMO GUI starts sumo-gui instead of headless sumo.\n\n"
        "Python controls how scripts are launched. The recommended setting is conda run with "
        "the simulator_3.9 environment."
    ),
    "actions": (
        "Actions",
        "Switch Map runs CARLA's config.py for the selected town.\n\n"
        "Switch Map + Start Co-Simulation does that first, then starts SUMO/CARLA synchronization.\n\n"
        "Start Co-Simulation is useful when CARLA is already on the correct map."
    ),
    "step_length": (
        "Step Length",
        "Fixed simulation step in seconds. 0.03 is about 33.3 Hz and matches the current workflow.\n\n"
        "Smaller values give finer time resolution but cost more CPU and create larger logs."
    ),
    "tls": (
        "TLS Manager",
        "Controls traffic lights during co-simulation.\n\n"
        "none: do not synchronize traffic light states.\n"
        "sumo: SUMO controls traffic lights and CARLA follows.\n"
        "carla: CARLA controls traffic lights and SUMO follows."
    ),
    "vehicle_sync": (
        "Vehicle Sync",
        "Sync color copies vehicle color between simulators.\n\n"
        "Sync lights copies signal/brake/light state when possible.\n\n"
        "Sync all enables both. Leave these off unless the experiment needs visual consistency."
    ),
    "debug": (
        "Debug",
        "Enables verbose Python logging in run_synchronization.py. Use this when diagnosing spawn, "
        "mapping, or synchronization issues."
    ),
    "output_dir": (
        "Output Directory",
        "Base directory for SUMO-generated output files. Each co-simulation run creates a timestamped "
        "subfolder inside this directory.\n\n"
        "Default is this project's log folder."
    ),
    "output_prefix": (
        "Output Prefix",
        "Optional run/file prefix for generated SUMO logs. If empty, the SUMO config name is used.\n\n"
        "Example: participant01_trial03 creates a folder like participant01_trial03_20260508_160501."
    ),
    "weave_interval": (
        "Weave Interval",
        "Forced lateral-aggression events: every aggressive AV (sessions 3/4) anywhere on the "
        "corridor is commanded to attempt a lane change on average every N seconds, on top of "
        "the emergent lane changes from the SUMO parameters. This makes the session's "
        "lane-change frequency a directly controlled, speed-independent parameter that is "
        "identical for sessions 3 and 4.\n\n"
        "Smaller = more weaving. At 90 s each aggressive AV performs ~0.67 forced changes per "
        "minute (~every 4 s one manoeuvre within a 300 m bubble at experiment density). "
        "0 disables forcing.\n\n"
        "Only affects vTypes Aggressive_car_type2/3, so sessions 1/2 are untouched."
    ),
    "sync_radius": (
        "Actor Radius",
        "Performance: SUMO always simulates the full traffic demand, but CARLA only renders "
        "(materializes) vehicles within this distance of the hero/ego vehicle. Vehicles leaving "
        "the bubble are removed from CARLA and re-appear when they come back in range.\n\n"
        "Smaller radius = fewer CARLA actors = higher FPS. 300 m keeps everything a participant "
        "can meaningfully see. 0 disables the limit (renders all vehicles, old behaviour).\n\n"
        "Until a hero/ego vehicle exists, no traffic is materialized in CARLA at all - start "
        "co-simulation first, then spawn the ego."
    ),
    "global_aggression": (
        "Global Aggression (debug)",
        "Normally lateral aggression is a BUBBLE property: in sessions 3/4 the aggressive AVs "
        "drive normally everywhere and only turn aggressive within the ego's vicinity, so the "
        "rest of the corridor flows like a normal highway. Enable this to make EVERY session "
        "3/4 AV aggressive across the whole corridor (promoted everywhere, never demoted), with "
        "NO ego required.\n\n"
        "Use it for debugging: start the co-simulation and watch the surrounding vehicles' "
        "lane-change behaviour in SUMO-GUI (or set Actor radius to 0 to render them all in "
        "CARLA) without having to drive an ego. The ego-directed cut-ins and the commitment "
        "latch stay off until an ego exists, so this shows the emergent + forced-weave "
        "behaviour.\n\n"
        "Turn it OFF for real experiment runs - the bubble is what keeps the corridor smooth."
    ),
    "auto_restart": (
        "Auto-restart on Crash",
        "The CARLA 0.9.15 python client can corrupt its own heap under heavy actor churn and the "
        "co-simulation dies with a native access violation (an upstream bug). During a real "
        "experiment that must not strand the participant on a dead road, so the launcher "
        "automatically relaunches after such a CRASH (max 3 times / 10 min).\n\n"
        "It is OFF by default, so the co-simulation stays closed once it ends (clean stop, error, "
        "closing a window, or a crash) -- nothing reopens. CHECK this box for a real experiment "
        "run if you want the launcher to auto-recover from a mid-experiment native crash; even "
        "then it triggers ONLY on a genuine native crash, not a manual stop."
    ),
    "session": (
        "Traffic Session",
        "Selects the experiment session route file (<map>_id1..4.rou.xml) for the current map.\n\n"
        "Before launching, the launcher rewrites <route-files> inside <map>.sumocfg to point at the "
        "selected session. \"(keep cfg)\" launches whatever the .sumocfg currently references.\n\n"
        "id1 non-aggressive AV · id2 longitudinal aggression · id3 lateral aggression · id4 both."
    ),
    "lanechange": (
        "Lane-Change Output",
        "Records every lane change: time, vehicle, from/to lane, reason, longitudinal and lateral gaps, "
        "plus manoeuvre start/end times.\n\n"
        "Primary output for verifying that lateral aggression is actually happening "
        "(lane-change frequency, accepted-gap and TTC analysis)."
    ),
    "fcd": (
        "FCD Output",
        "Floating Car Data. Records vehicle position, speed, lane, angle, and related per-timestep data.\n\n"
        "This is the most useful SUMO output for reconstructing surrounding vehicles, but it can get large."
    ),
    "tripinfo": (
        "Tripinfo Output",
        "Per-vehicle trip summary: depart/arrival, duration, route length, waiting time, and related totals.\n\n"
        "Good for summary metrics, not detailed surrounding-vehicle reconstruction."
    ),
    "summary": (
        "Summary Output",
        "Network-level simulation summary over time, such as running/loaded/waiting vehicles.\n\n"
        "Good for checking overall traffic state."
    ),
    "vehroute": (
        "Vehroute Output",
        "Records routes used by vehicles. Useful when you need to audit route choices or replay route plans."
    ),
    "emission": (
        "Emission Output",
        "Records SUMO emission/energy-related values. Enable it only when those metrics are part of the analysis."
    ),
    "sumo_log": (
        "Message Log File",
        "Writes SUMO messages to a text file. Useful for diagnosing SUMO warnings or route/spawn problems.\n\n"
        "This is not the opposite of suppressing step console logs; both options can be enabled together."
    ),
    "no_step_log": (
        "Hide Step Console Log",
        "Suppresses SUMO's per-step console output in the launcher window.\n\n"
        "Recommended for normal runs because the GUI output stays readable. This does not disable SUMO output files."
    ),
}


class ToolTip:
    def __init__(self, widget, text: str):
        self.widget = widget
        self.text = text
        self.window = None
        widget.bind("<Enter>", self.show)
        widget.bind("<Leave>", self.hide)

    def show(self, _event=None) -> None:
        if self.window is not None:
            return
        x = self.widget.winfo_rootx() + 20
        y = self.widget.winfo_rooty() + self.widget.winfo_height() + 10
        self.window = Toplevel(self.widget)
        self.window.wm_overrideredirect(True)
        self.window.wm_geometry(f"+{x}+{y}")
        self.window.configure(background=COLORS["border_strong"])

        inner = Frame(self.window, background=COLORS["tooltip_bg"])
        inner.pack(padx=1, pady=1)

        if "\n\n" in self.text:
            title, body = self.text.split("\n\n", 1)
        else:
            title, body = self.text, ""

        Label(
            inner,
            text=title,
            justify="left",
            background=COLORS["tooltip_bg"],
            foreground=COLORS["tooltip_fg"],
            font=("Segoe UI Semibold", 9),
            anchor="w",
        ).pack(fill=X, padx=12, pady=(8, 2))

        if body:
            Label(
                inner,
                text=body,
                justify="left",
                background=COLORS["tooltip_bg"],
                foreground="#b8c0d4",
                font=("Segoe UI", 9),
                wraplength=420,
                anchor="w",
            ).pack(fill=X, padx=12, pady=(0, 10))

    def hide(self, _event=None) -> None:
        if self.window is not None:
            self.window.destroy()
            self.window = None


class ProcessRunner:
    """Run one subprocess and stream its output back to Tk safely."""

    def __init__(self, name: str, command: list[str], cwd: Path, output_queue: queue.Queue):
        self.name = name
        self.command = command
        self.cwd = cwd
        self.output_queue = output_queue
        self.process: Optional[subprocess.Popen] = None
        self.thread: Optional[threading.Thread] = None
        self.returncode: Optional[int] = None

    @property
    def running(self) -> bool:
        return self.process is not None and self.process.poll() is None

    def start(self, on_finish: Optional[Callable[[Optional[int]], None]] = None) -> None:
        self.thread = threading.Thread(target=self._run, args=(on_finish,), daemon=True)
        self.thread.start()

    def stop(self) -> None:
        if not self.running:
            return

        assert self.process is not None
        self.output_queue.put((self.name, "Stopping process..."))
        try:
            if os.name == "nt":
                try:
                    self.process.send_signal(signal.CTRL_BREAK_EVENT)
                except Exception:
                    self.process.terminate()
            else:
                self.process.send_signal(signal.SIGTERM)
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.output_queue.put((self.name, "Process did not exit, killing it."))
            self.process.kill()
        except Exception as exc:  # pragma: no cover - defensive GUI path
            self.output_queue.put((self.name, f"Could not stop process: {exc}"))

    def _run(self, on_finish: Optional[Callable[[Optional[int]], None]] = None) -> None:
        self.output_queue.put((self.name, f"$ {' '.join(self.command)}"))
        self.output_queue.put((self.name, f"cwd: {self.cwd}"))
        creationflags = 0
        if os.name == "nt":
            creationflags = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)

        try:
            self.process = subprocess.Popen(
                self.command,
                cwd=str(self.cwd),
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                creationflags=creationflags,
            )
            assert self.process.stdout is not None
            for line in self.process.stdout:
                self.output_queue.put((self.name, line.rstrip()))
            self.returncode = self.process.wait()
            self.output_queue.put((self.name, f"Finished with exit code {self.returncode}."))
        except FileNotFoundError as exc:
            self.returncode = 127
            self.output_queue.put((self.name, f"Command not found: {exc}"))
        except Exception as exc:  # pragma: no cover - defensive GUI path
            self.returncode = 1
            self.output_queue.put((self.name, f"Failed: {exc}"))
        finally:
            if on_finish is not None:
                on_finish(self.returncode)


class ExperimentLauncher(Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title("CARLA / SUMO Experiment Launcher")
        self.geometry("1180x820")
        self.minsize(1000, 680)
        self.configure(background=COLORS["bg"])

        self._setup_fonts()
        self._setup_styles()

        self.output_queue: queue.Queue = queue.Queue()
        self.map_runner: Optional[ProcessRunner] = None
        self.cosim_runner: Optional[ProcessRunner] = None
        self._closing = False
        self.map_catalog = self._discover_map_catalog()

        self.map_var = StringVar(value=DEFAULT_MAP)
        self.sumo_gui_var = BooleanVar(value=True)
        self.traffic_session_var = StringVar(value="(keep cfg)")
        self.sync_radius_var = StringVar(value="300")
        self.weave_interval_var = StringVar(value="35")
        self.global_aggression_var = BooleanVar(value=False)
        self.auto_restart_var = BooleanVar(value=False)
        self._user_stopped = False
        self._auto_restart_times: list[float] = []
        self.python_mode_var = StringVar(value="conda run")
        self.conda_env_var = StringVar(value="simulator_3.9")
        self.step_length_var = StringVar(value="0.03")
        self.tls_manager_var = StringVar(value="none")
        self.sync_vehicle_color_var = BooleanVar(value=False)
        self.sync_vehicle_lights_var = BooleanVar(value=True)
        self.sync_vehicle_all_var = BooleanVar(value=False)
        self.debug_var = BooleanVar(value=False)
        self.sumo_output_dir_var = StringVar(value=str(PROJECT_DIR / "log"))
        self.sumo_output_prefix_var = StringVar(value="")
        self.sumo_fcd_output_var = BooleanVar(value=True)
        self.sumo_lanechange_output_var = BooleanVar(value=True)
        self.sumo_tripinfo_output_var = BooleanVar(value=True)
        self.sumo_summary_output_var = BooleanVar(value=True)
        # vehroute/emission default OFF: they write hundreds of MB per run
        # and the disk I/O drags the co-simulation below real time
        self.sumo_vehroute_output_var = BooleanVar(value=False)
        self.sumo_emission_output_var = BooleanVar(value=False)
        self.sumo_log_output_var = BooleanVar(value=True)
        self.sumo_no_step_log_var = BooleanVar(value=True)

        self._build_ui()
        self._bind_option_updates()
        self._refresh_command_preview()
        self.protocol("WM_DELETE_WINDOW", self.close)
        self.after(100, self._drain_output_queue)

    def report_callback_exception(self, exc, val, tb) -> None:
        if exc is KeyboardInterrupt:
            self.close()
            return
        super().report_callback_exception(exc, val, tb)

    def close(self) -> None:
        if self._closing:
            return
        self._closing = True

        if self.map_runner is not None:
            self.map_runner.stop()
        if self.cosim_runner is not None:
            self.cosim_runner.stop()

        self.destroy()

    def _setup_fonts(self) -> None:
        base_family = "Segoe UI"
        self._font_base = font.Font(family=base_family, size=10)
        self._font_label = font.Font(family=base_family, size=10)
        self._font_label_strong = font.Font(family=base_family, size=10, weight="bold")
        self._font_section = font.Font(family=base_family, size=10, weight="bold")
        self._font_title = font.Font(family=base_family, size=18, weight="bold")
        self._font_subtitle = font.Font(family=base_family, size=10)
        self._font_button = font.Font(family=base_family, size=10, weight="bold")
        self._font_mono = font.Font(family="Cascadia Mono", size=10)
        self._font_mono_small = font.Font(family="Cascadia Mono", size=9)
        # Fallback: if Cascadia Mono is missing, Tk maps to its default monospace.
        try:
            available = set(font.families())
            for candidate in ("Cascadia Mono", "Consolas", "JetBrains Mono", "Courier New"):
                if candidate in available:
                    self._font_mono.configure(family=candidate)
                    self._font_mono_small.configure(family=candidate)
                    break
        except Exception:
            pass

    def _setup_styles(self) -> None:
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except Exception:
            pass

        bg = COLORS["bg"]
        surface = COLORS["surface"]
        border = COLORS["border"]
        text = COLORS["text"]
        text_secondary = COLORS["text_secondary"]
        primary = COLORS["primary"]
        primary_hover = COLORS["primary_hover"]
        primary_active = COLORS["primary_active"]
        primary_text = COLORS["primary_text"]
        surface_alt = COLORS["surface_alt"]

        style.configure(".", background=bg, foreground=text, font=self._font_base)

        style.configure("TFrame", background=bg)
        style.configure("Surface.TFrame", background=surface)
        style.configure("Card.TFrame", background=surface, relief="flat", borderwidth=0)
        style.configure("Header.TFrame", background=bg)

        style.configure("TLabel", background=bg, foreground=text, font=self._font_label)
        style.configure("Surface.TLabel", background=surface, foreground=text, font=self._font_label)
        style.configure("Muted.TLabel", background=surface, foreground=text_secondary, font=self._font_label)
        style.configure("BgMuted.TLabel", background=bg, foreground=text_secondary, font=self._font_label)
        style.configure("Title.TLabel", background=bg, foreground=text, font=self._font_title)
        style.configure("Subtitle.TLabel", background=bg, foreground=text_secondary, font=self._font_subtitle)
        style.configure("SectionTitle.TLabel", background=surface, foreground=text, font=self._font_section)
        style.configure("Help.TLabel", background=surface, foreground=COLORS["accent"],
                        font=self._font_label_strong)
        style.configure("Status.TLabel", background=bg, foreground=text_secondary, font=self._font_label)
        style.configure("StatusDot.TLabel", background=bg, foreground=COLORS["text_muted"],
                        font=("Segoe UI", 14))

        style.configure(
            "TButton",
            background=surface,
            foreground=text,
            bordercolor=COLORS["border_strong"],
            lightcolor=COLORS["border_strong"],
            darkcolor=COLORS["border_strong"],
            focusthickness=0,
            focuscolor=surface,
            relief="flat",
            padding=(14, 8),
            font=self._font_button,
        )
        style.map(
            "TButton",
            background=[("active", surface_alt), ("disabled", surface)],
            foreground=[("disabled", COLORS["text_muted"])],
            bordercolor=[("active", COLORS["border_strong"])],
        )

        style.configure(
            "Primary.TButton",
            background=primary,
            foreground=primary_text,
            bordercolor=primary,
            lightcolor=primary,
            darkcolor=primary,
            focusthickness=0,
            relief="flat",
            padding=(16, 9),
            font=self._font_button,
        )
        style.map(
            "Primary.TButton",
            background=[("disabled", "#aeb6e8"), ("pressed", primary_active), ("active", primary_hover)],
            bordercolor=[("disabled", "#aeb6e8"), ("pressed", primary_active), ("active", primary_hover)],
            foreground=[("disabled", "#ffffff")],
        )

        style.configure(
            "Danger.TButton",
            background=COLORS["danger"],
            foreground=primary_text,
            bordercolor=COLORS["danger"],
            lightcolor=COLORS["danger"],
            darkcolor=COLORS["danger"],
            focusthickness=0,
            relief="flat",
            padding=(14, 8),
            font=self._font_button,
        )
        style.map(
            "Danger.TButton",
            background=[("disabled", "#f3b4b6"), ("pressed", "#bf3338"), ("active", COLORS["danger_hover"])],
            bordercolor=[("disabled", "#f3b4b6"), ("pressed", "#bf3338"), ("active", COLORS["danger_hover"])],
            foreground=[("disabled", "#ffffff")],
        )

        style.configure(
            "Ghost.TButton",
            background=bg,
            foreground=text_secondary,
            bordercolor=bg,
            lightcolor=bg,
            darkcolor=bg,
            focusthickness=0,
            relief="flat",
            padding=(10, 6),
            font=self._font_label,
        )
        style.map(
            "Ghost.TButton",
            background=[("active", surface_alt)],
            foreground=[("active", text)],
        )

        style.configure(
            "TEntry",
            fieldbackground=surface,
            background=surface,
            foreground=text,
            bordercolor=COLORS["border_strong"],
            lightcolor=COLORS["border_strong"],
            darkcolor=COLORS["border_strong"],
            insertcolor=text,
            relief="flat",
            padding=6,
        )
        style.map(
            "TEntry",
            bordercolor=[("focus", primary)],
            lightcolor=[("focus", primary)],
            darkcolor=[("focus", primary)],
        )

        style.configure(
            "TCombobox",
            fieldbackground=surface,
            background=surface,
            foreground=text,
            bordercolor=COLORS["border_strong"],
            lightcolor=COLORS["border_strong"],
            darkcolor=COLORS["border_strong"],
            arrowcolor=text_secondary,
            relief="flat",
            padding=5,
        )
        style.map(
            "TCombobox",
            bordercolor=[("focus", primary), ("readonly", COLORS["border_strong"])],
            lightcolor=[("focus", primary)],
            darkcolor=[("focus", primary)],
            fieldbackground=[("readonly", surface)],
            background=[("readonly", surface)],
        )
        self.option_add("*TCombobox*Listbox.background", surface)
        self.option_add("*TCombobox*Listbox.foreground", text)
        self.option_add("*TCombobox*Listbox.selectBackground", primary)
        self.option_add("*TCombobox*Listbox.selectForeground", primary_text)
        self.option_add("*TCombobox*Listbox.font", self._font_label)
        self.option_add("*TCombobox*Listbox.borderWidth", 0)

        style.configure(
            "TCheckbutton",
            background=surface,
            foreground=text,
            focuscolor=surface,
            font=self._font_label,
            padding=2,
        )
        style.map(
            "TCheckbutton",
            background=[("active", surface)],
            foreground=[("disabled", COLORS["text_muted"])],
            indicatorcolor=[
                ("selected", primary),
                ("!selected", surface),
                ("disabled", surface_alt),
            ],
            indicatorbackground=[("selected", primary)],
        )

        style.configure(
            "TLabelframe",
            background=surface,
            foreground=text,
            bordercolor=border,
            lightcolor=border,
            darkcolor=border,
            relief="flat",
            padding=14,
        )
        style.configure(
            "TLabelframe.Label",
            background=surface,
            foreground=text,
            font=self._font_section,
        )

        style.configure(
            "Vertical.TScrollbar",
            background=bg,
            troughcolor=bg,
            bordercolor=bg,
            arrowcolor=text_secondary,
            lightcolor=bg,
            darkcolor=bg,
            relief="flat",
        )
        style.map(
            "Vertical.TScrollbar",
            background=[("active", surface_alt)],
        )

        style.configure(
            "TSeparator",
            background=border,
        )

        # Notebook (tabbed) — modernized to fit the launcher palette.
        style.configure(
            "TNotebook",
            background=bg,
            borderwidth=0,
            tabmargins=(0, 0, 0, 0),
        )
        style.configure(
            "TNotebook.Tab",
            background=surface_alt,
            foreground=text_secondary,
            padding=(20, 10),
            font=self._font_button,
            borderwidth=0,
            focuscolor=surface_alt,
        )
        style.map(
            "TNotebook.Tab",
            background=[("selected", surface), ("active", "#e3e7f1")],
            foreground=[("selected", text), ("active", text)],
        )

    def _make_card(self, parent, title: str, subtitle: str = "") -> Frame:
        """A card-style container with a soft border and a title row."""
        wrapper = Frame(parent, background=COLORS["border"])
        inner = ttk.Frame(wrapper, style="Card.TFrame", padding=(18, 14, 18, 16))
        inner.pack(fill=BOTH, expand=True, padx=1, pady=1)

        header = ttk.Frame(inner, style="Card.TFrame")
        header.pack(fill=X)

        title_lbl = ttk.Label(header, text=title, style="SectionTitle.TLabel")
        title_lbl.pack(side=LEFT)
        if subtitle:
            ttk.Label(header, text=subtitle, style="Muted.TLabel").pack(side=LEFT, padx=(10, 0))

        body = ttk.Frame(inner, style="Card.TFrame")
        body.pack(fill=BOTH, expand=True, pady=(12, 0))
        wrapper.body = body  # type: ignore[attr-defined]
        return wrapper

    def _build_ui(self) -> None:
        root = ttk.Frame(self, padding=(22, 18, 22, 18))
        root.pack(fill=BOTH, expand=True)
        root.columnconfigure(0, weight=1)

        # Header
        header = ttk.Frame(root, style="Header.TFrame")
        header.pack(fill=X, pady=(0, 16))

        title_col = ttk.Frame(header, style="Header.TFrame")
        title_col.pack(side=LEFT, fill=X, expand=True)
        ttk.Label(title_col, text="CARLA / SUMO Experiment Launcher", style="Title.TLabel").pack(anchor="w")
        ttk.Label(
            title_col,
            text="Configure the run, launch co-simulation, and stream output in one place.",
            style="Subtitle.TLabel",
        ).pack(anchor="w", pady=(2, 0))

        # Quick status pill on the right
        self.status_var = StringVar(value="Ready")
        self._status_state = "idle"
        status_pill = ttk.Frame(header, style="Header.TFrame")
        status_pill.pack(side=RIGHT)
        self.status_dot = ttk.Label(status_pill, text="●", style="StatusDot.TLabel")
        self.status_dot.pack(side=LEFT, padx=(0, 6))
        ttk.Label(status_pill, textvariable=self.status_var, style="Status.TLabel").pack(side=LEFT)

        # Tabbed content area. "Run" hosts the original launcher controls and
        # output console; "Route Setup" hosts the embedded RoutePanel.
        notebook = ttk.Notebook(root)
        notebook.pack(fill=BOTH, expand=True)
        self._notebook = notebook

        run_tab = ttk.Frame(notebook, padding=(0, 12, 0, 0))
        notebook.add(run_tab, text="Run")
        run_tab.columnconfigure(0, weight=1)

        # Launch Setup card
        setup_card = self._make_card(run_tab, "Launch Setup", "Map, Python runtime, and SUMO mode")
        setup_card.pack(fill=X)
        setup_body = setup_card.body  # type: ignore[attr-defined]
        setup_body.columnconfigure(7, weight=1)

        ttk.Label(setup_body, text="Map", style="Surface.TLabel").grid(row=0, column=0, sticky="w")
        map_box = ttk.Frame(setup_body, style="Card.TFrame")
        map_box.grid(row=0, column=1, sticky="w", padx=(10, 22))
        self.map_combo = ttk.Combobox(
            map_box,
            textvariable=self.map_var,
            values=self._discover_maps(),
            state="readonly",
            width=24,
        )
        self.map_combo.pack(side=LEFT)
        self.map_combo.bind("<<ComboboxSelected>>",
                            lambda _event: self._on_map_changed())
        # rescan for newly-cooked maps without restarting the launcher
        ttk.Button(map_box, text="↻", width=3, style="Ghost.TButton",
                   command=self._refresh_maps).pack(side=LEFT, padx=(4, 0))

        ttk.Checkbutton(
            setup_body,
            text="SUMO GUI",
            variable=self.sumo_gui_var,
            command=self._refresh_command_preview,
        ).grid(row=0, column=2, sticky="w", padx=(0, 22))

        ttk.Label(setup_body, text="Python", style="Surface.TLabel").grid(row=0, column=3, sticky="w")
        self.python_mode = ttk.Combobox(
            setup_body,
            textvariable=self.python_mode_var,
            values=("current", "conda run"),
            state="readonly",
            width=12,
        )
        self.python_mode.grid(row=0, column=4, sticky="w", padx=(10, 14))
        self.python_mode.bind("<<ComboboxSelected>>", lambda _event: self._refresh_command_preview())

        ttk.Label(setup_body, text="Env", style="Surface.TLabel").grid(row=0, column=5, sticky="w")
        ttk.Entry(setup_body, textvariable=self.conda_env_var, width=18).grid(
            row=0, column=6, sticky="w", padx=(10, 10))
        self._help_button(setup_body, "runtime").grid(row=0, column=8, sticky="e")

        ttk.Label(setup_body, text="Session", style="Surface.TLabel").grid(
            row=1, column=0, sticky="w", pady=(10, 0))
        self.session_combo = ttk.Combobox(
            setup_body,
            textvariable=self.traffic_session_var,
            values=("(keep cfg)", "1 · non-aggressive", "2 · longitudinal",
                    "3 · lateral", "4 · both"),
            state="readonly",
            width=28,
        )
        self.session_combo.grid(row=1, column=1, sticky="w", padx=(10, 22), pady=(10, 0))
        self._help_button(setup_body, "session").grid(row=1, column=2, sticky="w", pady=(10, 0))

        # Actions row
        action_frame = ttk.Frame(run_tab)
        action_frame.pack(fill=X, pady=(14, 14))

        self.switch_button = ttk.Button(action_frame, text="Switch Map", command=self.switch_map)
        self.switch_button.pack(side=LEFT, padx=(0, 8))

        self.start_both_button = ttk.Button(
            action_frame,
            text="Switch Map  +  Start Co-Simulation",
            command=self.switch_map_then_start_cosim,
        )
        self.start_both_button.pack(side=LEFT, padx=(0, 8))

        self.start_cosim_button = ttk.Button(
            action_frame,
            text="Start Co-Simulation",
            command=self.start_cosim,
        )
        self.start_cosim_button.pack(side=LEFT, padx=(0, 8))

        self.stop_cosim_button = ttk.Button(
            action_frame,
            text="Stop Co-Simulation",
            style="Danger.TButton",
            command=self.stop_cosim,
            state="disabled",
        )
        self.stop_cosim_button.pack(side=LEFT, padx=(0, 8))
        self._help_button(action_frame, "actions", on_surface=False).pack(side=LEFT, padx=(2, 0))
        ttk.Button(action_frame, text="Clear Output", style="Ghost.TButton",
                   command=self.clear_output).pack(side=RIGHT)

        # Two-column options row (Co-Simulation + SUMO Output)
        options_frame = ttk.Frame(run_tab)
        options_frame.pack(fill=X, pady=(0, 14))
        options_frame.columnconfigure(0, weight=1)
        options_frame.columnconfigure(1, weight=1)

        cosim_card = self._make_card(options_frame, "Co-Simulation", "Stepping, lights, sync, debug")
        cosim_card.grid(row=0, column=0, sticky="nsew", padx=(0, 7))
        cosim_options = cosim_card.body  # type: ignore[attr-defined]

        output_card = self._make_card(options_frame, "SUMO Output", "Where logs land and what to record")
        output_card.grid(row=0, column=1, sticky="nsew", padx=(7, 0))
        output_options = output_card.body  # type: ignore[attr-defined]

        for column in (1, 4):
            cosim_options.columnconfigure(column, weight=1)

        ttk.Label(cosim_options, text="Step length", style="Surface.TLabel").grid(
            row=0, column=0, sticky="w", pady=(0, 10))
        ttk.Entry(cosim_options, textvariable=self.step_length_var, width=12).grid(
            row=0, column=1, sticky="w", padx=(10, 6), pady=(0, 10))
        self._help_button(cosim_options, "step_length").grid(row=0, column=2, sticky="w", padx=(0, 28), pady=(0, 10))

        ttk.Label(cosim_options, text="Traffic lights", style="Surface.TLabel").grid(
            row=0, column=3, sticky="w", pady=(0, 10))
        ttk.Combobox(
            cosim_options,
            textvariable=self.tls_manager_var,
            values=("none", "sumo", "carla"),
            state="readonly",
            width=8,
        ).grid(row=0, column=4, sticky="w", padx=(10, 6), pady=(0, 10))
        self._help_button(cosim_options, "tls").grid(row=0, column=5, sticky="w", pady=(0, 10))

        self.sync_color_check = ttk.Checkbutton(
            cosim_options,
            text="Sync color",
            variable=self.sync_vehicle_color_var,
        )
        self.sync_color_check.grid(row=1, column=0, sticky="w", pady=(6, 0))
        self.sync_lights_check = ttk.Checkbutton(
            cosim_options,
            text="Sync lights",
            variable=self.sync_vehicle_lights_var,
        )
        self.sync_lights_check.grid(row=1, column=1, sticky="w", pady=(6, 0))
        ttk.Checkbutton(
            cosim_options,
            text="Sync all",
            variable=self.sync_vehicle_all_var,
            command=self._on_sync_all_changed,
        ).grid(row=1, column=2, sticky="w", pady=(6, 0))
        self._help_button(cosim_options, "vehicle_sync").grid(row=1, column=3, sticky="w", padx=(0, 28), pady=(6, 0))
        ttk.Checkbutton(
            cosim_options,
            text="Debug",
            variable=self.debug_var,
        ).grid(row=1, column=4, sticky="w", pady=(6, 0))
        self._help_button(cosim_options, "debug").grid(row=1, column=5, sticky="w", pady=(6, 0))

        ttk.Label(cosim_options, text="Actor radius (m)", style="Surface.TLabel").grid(
            row=2, column=0, sticky="w", pady=(10, 0))
        ttk.Entry(cosim_options, textvariable=self.sync_radius_var, width=12).grid(
            row=2, column=1, sticky="w", padx=(10, 6), pady=(10, 0))
        self._help_button(cosim_options, "sync_radius").grid(
            row=2, column=2, sticky="w", pady=(10, 0))

        ttk.Label(cosim_options, text="Weave interval (s)", style="Surface.TLabel").grid(
            row=2, column=3, sticky="w", pady=(10, 0))
        ttk.Entry(cosim_options, textvariable=self.weave_interval_var, width=8).grid(
            row=2, column=4, sticky="w", padx=(10, 6), pady=(10, 0))
        self._help_button(cosim_options, "weave_interval").grid(
            row=2, column=5, sticky="w", pady=(10, 0))

        ttk.Checkbutton(
            cosim_options,
            text="Global aggression (debug, no ego)",
            variable=self.global_aggression_var,
        ).grid(row=3, column=0, columnspan=3, sticky="w", pady=(10, 0))
        self._help_button(cosim_options, "global_aggression").grid(
            row=3, column=3, sticky="w", pady=(10, 0))

        ttk.Checkbutton(
            cosim_options,
            text="Auto-restart on crash",
            variable=self.auto_restart_var,
        ).grid(row=4, column=0, columnspan=3, sticky="w", pady=(10, 0))
        self._help_button(cosim_options, "auto_restart").grid(
            row=4, column=3, sticky="w", pady=(10, 0))

        output_options.columnconfigure(1, weight=1)
        ttk.Label(output_options, text="Directory", style="Surface.TLabel").grid(
            row=0, column=0, sticky="w", pady=(0, 10))
        ttk.Entry(output_options, textvariable=self.sumo_output_dir_var, width=42).grid(
            row=0, column=1, columnspan=5, sticky="ew", padx=(10, 8), pady=(0, 10))
        ttk.Button(output_options, text="Browse", style="Ghost.TButton",
                   command=self.choose_sumo_output_dir).grid(
            row=0, column=6, sticky="e", pady=(0, 10))
        self._help_button(output_options, "output_dir").grid(row=0, column=7, sticky="w", padx=(8, 0), pady=(0, 10))

        ttk.Label(output_options, text="Prefix", style="Surface.TLabel").grid(
            row=1, column=0, sticky="w", pady=(6, 0))
        ttk.Entry(output_options, textvariable=self.sumo_output_prefix_var, width=18).grid(
            row=1, column=1, sticky="w", padx=(10, 6), pady=(6, 0))
        self._help_button(output_options, "output_prefix").grid(
            row=1, column=2, sticky="w", padx=(0, 28), pady=(6, 0))

        self._output_checkbox(output_options, "FCD", self.sumo_fcd_output_var, "fcd", 2, 0)
        self._output_checkbox(output_options, "Tripinfo", self.sumo_tripinfo_output_var, "tripinfo", 2, 2)
        self._output_checkbox(output_options, "Summary", self.sumo_summary_output_var, "summary", 2, 4)
        self._output_checkbox(output_options, "Lane changes", self.sumo_lanechange_output_var, "lanechange", 2, 6)
        self._output_checkbox(output_options, "Vehroute", self.sumo_vehroute_output_var, "vehroute", 3, 0)
        self._output_checkbox(output_options, "Emission", self.sumo_emission_output_var, "emission", 3, 2)
        self._output_checkbox(output_options, "Message log", self.sumo_log_output_var, "sumo_log", 3, 4)
        ttk.Checkbutton(output_options, text="Hide step console log",
                        variable=self.sumo_no_step_log_var).grid(
            row=4, column=0, sticky="w", pady=(12, 0))
        self._help_button(output_options, "no_step_log").grid(row=4, column=1, sticky="w", pady=(12, 0))

        # Command preview card (dark style)
        preview_wrapper = Frame(run_tab, background=COLORS["border"])
        preview_wrapper.pack(fill=X, pady=(0, 14))
        preview_inner = ttk.Frame(preview_wrapper, style="Card.TFrame", padding=(16, 12, 16, 14))
        preview_inner.pack(fill=BOTH, expand=True, padx=1, pady=1)

        preview_header = ttk.Frame(preview_inner, style="Card.TFrame")
        preview_header.pack(fill=X, pady=(0, 8))
        ttk.Label(preview_header, text="Command Preview", style="SectionTitle.TLabel").pack(side=LEFT)
        ttk.Label(preview_header, text="What will run when you press a launch button",
                  style="Muted.TLabel").pack(side=LEFT, padx=(10, 0))

        preview_box = Frame(preview_inner, background=COLORS["console_bg"],
                            highlightthickness=1, highlightbackground=COLORS["border"])
        preview_box.pack(fill=X)
        self.preview_text = Text(
            preview_box,
            height=5,
            wrap="none",
            background=COLORS["console_bg"],
            foreground=COLORS["console_fg"],
            insertbackground=COLORS["console_fg"],
            selectbackground=COLORS["console_sel"],
            selectforeground=COLORS["console_fg"],
            borderwidth=0,
            highlightthickness=0,
            relief="flat",
            padx=14,
            pady=10,
            font=self._font_mono_small,
        )
        self.preview_text.pack(fill=X)
        self.preview_text.tag_configure("heading", foreground=COLORS["console_accent"],
                                        font=(self._font_mono_small.cget("family"), 9, "bold"))
        self.preview_text.tag_configure("cwd", foreground=COLORS["console_dim"])
        self.preview_text.configure(state="disabled")

        # Output console card (light style)
        output_wrapper = Frame(run_tab, background=COLORS["border"])
        output_wrapper.pack(fill=BOTH, expand=True)
        output_inner = ttk.Frame(output_wrapper, style="Card.TFrame", padding=(16, 12, 16, 16))
        output_inner.pack(fill=BOTH, expand=True, padx=1, pady=1)

        out_header = ttk.Frame(output_inner, style="Card.TFrame")
        out_header.pack(fill=X, pady=(0, 10))
        ttk.Label(out_header, text="Output", style="SectionTitle.TLabel").pack(side=LEFT)
        ttk.Label(out_header, text="Live stdout/stderr from CARLA and SUMO",
                  style="Muted.TLabel").pack(side=LEFT, padx=(10, 0))

        console_frame = Frame(output_inner, background=COLORS["console_bg"],
                              highlightthickness=1, highlightbackground=COLORS["border"])
        console_frame.pack(fill=BOTH, expand=True)

        scroll = ttk.Scrollbar(console_frame)
        scroll.pack(side=RIGHT, fill=Y)
        self.output_text = Text(
            console_frame,
            wrap="word",
            yscrollcommand=scroll.set,
            background=COLORS["console_bg"],
            foreground=COLORS["console_fg"],
            insertbackground=COLORS["console_fg"],
            selectbackground=COLORS["console_sel"],
            selectforeground=COLORS["console_fg"],
            borderwidth=0,
            highlightthickness=0,
            relief="flat",
            padx=14,
            pady=10,
            font=self._font_mono,
        )
        self.output_text.pack(side=LEFT, fill=BOTH, expand=True)
        scroll.configure(command=self.output_text.yview)
        self.output_text.tag_configure("timestamp", foreground=COLORS["console_dim"])
        self.output_text.tag_configure(
            "source-map",
            foreground=COLORS["source_map"],
            font=(self._font_mono.cget("family"), int(self._font_mono.cget("size")), "bold"),
        )
        self.output_text.tag_configure(
            "source-cosim",
            foreground=COLORS["source_cosim"],
            font=(self._font_mono.cget("family"), int(self._font_mono.cget("size")), "bold"),
        )
        self.output_text.tag_configure("warn", foreground=COLORS["console_warn"])
        self.output_text.tag_configure("error", foreground=COLORS["console_error"])
        self.output_text.tag_configure("info", foreground=COLORS["console_fg"])

        # --- Route Setup tab (embedded route editor) ---
        try:
            from route_planner_ui import RoutePanel
        except ImportError as exc:
            # If the module is missing for any reason, fall back to a stub tab
            # so the launcher still loads. Route configuration just won't work.
            route_tab = ttk.Frame(self._notebook, padding=(0, 12, 0, 0))
            self._notebook.add(route_tab, text="Route Setup")
            ttk.Label(route_tab, style="BgMuted.TLabel",
                      text=f"Route editor unavailable: {exc}").pack(pady=20)
            self.route_panel = None
        else:
            route_tab = ttk.Frame(self._notebook, padding=(0, 12, 0, 0))
            self._notebook.add(route_tab, text="Route Setup")
            # The panel discovers the loaded town from CARLA itself — no
            # map_name from the launcher's combo (which reflects user intent,
            # not what the server has loaded).
            self.route_panel = RoutePanel(
                route_tab,
                on_save=self._on_route_saved,
            )
            self.route_panel.pack(fill=BOTH, expand=True)

    def _help_button(self, parent, key: str, on_surface: bool = True):
        title, body = HELP_TEXTS[key]
        bg = COLORS["surface"] if on_surface else COLORS["bg"]
        widget = Label(
            parent,
            text="ⓘ",
            background=bg,
            foreground=COLORS["accent"],
            font=("Segoe UI", 11),
            cursor="question_arrow",
        )
        ToolTip(widget, f"{title}\n\n{body}")
        return widget

    def _output_checkbox(self, parent, text: str, variable: BooleanVar, help_key: str, row: int, column: int) -> None:
        ttk.Checkbutton(parent, text=text, variable=variable).grid(
            row=row, column=column, sticky="w", pady=(10, 0))
        self._help_button(parent, help_key).grid(
            row=row, column=column + 1, sticky="w", padx=(2, 18), pady=(10, 0))

    def _bind_option_updates(self) -> None:
        variables = [
            self.map_var,
            self.sumo_gui_var,
            self.python_mode_var,
            self.conda_env_var,
            self.step_length_var,
            self.tls_manager_var,
            self.sync_vehicle_color_var,
            self.sync_vehicle_lights_var,
            self.sync_vehicle_all_var,
            self.debug_var,
            self.sumo_output_dir_var,
            self.sumo_output_prefix_var,
            self.sumo_fcd_output_var,
            self.sumo_lanechange_output_var,
            self.sync_radius_var,
            self.weave_interval_var,
            self.global_aggression_var,
            self.sumo_tripinfo_output_var,
            self.sumo_summary_output_var,
            self.sumo_vehroute_output_var,
            self.sumo_emission_output_var,
            self.sumo_log_output_var,
            self.sumo_no_step_log_var,
        ]
        for variable in variables:
            variable.trace_add("write", lambda *_args: self._refresh_command_preview())

    def _on_sync_all_changed(self) -> None:
        if self.sync_vehicle_all_var.get():
            self.sync_vehicle_color_var.set(True)
            self.sync_vehicle_lights_var.set(True)
            self.sync_color_check.configure(state="disabled")
            self.sync_lights_check.configure(state="disabled")
        else:
            self.sync_color_check.configure(state="normal")
            self.sync_lights_check.configure(state="normal")

    def choose_sumo_output_dir(self) -> None:
        selected = filedialog.askdirectory(
            initialdir=self.sumo_output_dir_var.get() or str(PROJECT_DIR),
            title="Choose SUMO output directory",
        )
        if selected:
            self.sumo_output_dir_var.set(selected)

    def _on_map_changed(self) -> None:
        """Hook invoked when the user picks a new map in the Run tab.

        Only refreshes the command preview. The Route Setup panel tracks the
        **server's** loaded map (not the dropdown), so it isn't reloaded here —
        that happens after Switch Map completes successfully.
        """
        self._refresh_command_preview()

    def _on_route_saved(self, cfg: dict) -> None:
        """Called by RoutePanel after a successful save to route_config.json."""
        n_wp = len(cfg.get("waypoints", []))
        bits = []
        bits.append("spawn ✓" if "spawn" in cfg else "spawn ✗")
        bits.append("dest ✓" if "destination" in cfg else "dest ✗")
        bits.append(f"{n_wp} waypoint{'s' if n_wp != 1 else ''}")
        self._set_status(f"Route saved ({', '.join(bits)})", "ok")

    def _refresh_maps(self) -> None:
        """Re-scan CARLA Content + SUMO net folders and refresh the Map
        dropdown in place -- so a map cooked after the launcher started (e.g.
        Highway_v1) shows up without a restart."""
        current = self.map_var.get()
        self.map_catalog = self._discover_map_catalog()
        maps = self._discover_maps()
        self.map_combo["values"] = maps
        if current in maps:
            self.map_var.set(current)        # keep the user's selection
        self._set_status("Map list refreshed - %d maps found." % len(maps),
                         "ok")
        self._refresh_command_preview()

    def _discover_maps(self) -> tuple[str, ...]:
        if hasattr(self, "map_catalog"):
            return tuple(sorted(self.map_catalog.keys(), key=str.lower))
        return (DEFAULT_MAP,)

    def _discover_map_catalog(self) -> dict[str, dict[str, Optional[str]]]:
        catalog: dict[str, dict[str, Optional[str]]] = {}

        def add_entry(display_name: str, carla_arg: str, sumo_name: Optional[str]) -> None:
            if display_name in catalog and catalog[display_name]["carla_arg"] != carla_arg:
                display_name = carla_arg
            catalog[display_name] = {
                "carla_arg": carla_arg,
                "sumo_name": sumo_name,
            }

        if CARLA_MAPS_DIR.exists():
            for map_file in CARLA_MAPS_DIR.rglob("*.umap"):
                relative_path = map_file.relative_to(CARLA_MAPS_DIR)
                parts = set(relative_path.parts[:-1])
                if parts & {"Sublevels", "Nav", "TM", "OpenDrive"}:
                    continue

                map_name = map_file.stem
                if "_Tile_" in map_name or map_name.endswith("_Opt") or map_name.endswith("_BuiltData"):
                    continue

                is_main_town_map = map_name.startswith("Town") and (
                    len(relative_path.parts) == 1 or map_file.parent.name == map_name
                )
                is_utility_map = map_name in {"OpenDriveMap", "EmptyMap"}
                if not is_main_town_map and not is_utility_map:
                    continue

                carla_arg = relative_path.with_suffix("").as_posix()
                display_name = map_name
                sumo_name = map_name if carla_arg == map_name and (SUMO_NET_DIR / map_name).exists() else None
                add_entry(display_name, carla_arg, sumo_name)

        # Custom (RoadRunner-imported) maps live under Content/<pkg>/Maps/<map>/<map>.umap
        # (pkg != Carla). They must be loaded via their FULL /Game path, not a bare
        # town name, so carla_arg keeps the leading "/Game/..." here.
        if CARLA_CONTENT_DIR.exists():
            for pkg_dir in sorted(CARLA_CONTENT_DIR.iterdir()):
                if not pkg_dir.is_dir() or pkg_dir.name == "Carla":
                    continue
                maps_dir = pkg_dir / "Maps"
                if not maps_dir.is_dir():
                    continue
                for map_file in maps_dir.rglob("*.umap"):
                    sub = set(map_file.relative_to(maps_dir).parts[:-1])
                    if sub & {"Sublevels", "Nav", "TM", "OpenDrive"}:
                        continue
                    map_name = map_file.stem
                    if "_Tile_" in map_name or map_name.endswith("_Opt") or map_name.endswith("_BuiltData"):
                        continue
                    rel = map_file.relative_to(CARLA_CONTENT_DIR).with_suffix("").as_posix()
                    # co-simulation works for custom maps too, as long as a
                    # SUMO net folder exists (same rule as official towns)
                    sumo_name = map_name if (SUMO_NET_DIR / map_name).exists() else None
                    add_entry(map_name, "/Game/" + rel, sumo_name)

        if SUMO_NET_DIR.exists():
            for child in SUMO_NET_DIR.iterdir():
                if child.is_dir() and child.name.startswith("Town"):
                    add_entry(
                        child.name,
                        catalog.get(child.name, {}).get("carla_arg", child.name),
                        child.name,
                    )

        if DEFAULT_MAP not in catalog:
            add_entry(DEFAULT_MAP, DEFAULT_MAP, DEFAULT_MAP if (SUMO_NET_DIR / DEFAULT_MAP).exists() else None)

        return catalog

    def _selected_map_entry(self) -> dict[str, Optional[str]]:
        selected = self.map_var.get()
        return self.map_catalog.get(selected, {"carla_arg": selected, "sumo_name": selected})

    def _selected_carla_map_arg(self) -> str:
        return self._selected_map_entry().get("carla_arg") or self.map_var.get()

    def _selected_sumo_map_name(self) -> Optional[str]:
        return self._selected_map_entry().get("sumo_name")

    def _quote_cmd_arg(self, value: str) -> str:
        return subprocess.list2cmdline([value])

    def _find_conda_activate_bat(self) -> Optional[Path]:
        candidates = []
        conda_prefix = os.environ.get("CONDA_PREFIX")
        if conda_prefix:
            candidates.append(Path(conda_prefix).parent / "Scripts" / "activate.bat")

        user_profile = Path(os.environ.get("USERPROFILE", ""))
        local_app_data = Path(os.environ.get("LOCALAPPDATA", ""))
        program_data = Path(os.environ.get("PROGRAMDATA", r"C:\ProgramData"))
        candidates.extend(
            [
                user_profile / "anaconda3" / "Scripts" / "activate.bat",
                user_profile / "miniconda3" / "Scripts" / "activate.bat",
                local_app_data / "anaconda3" / "Scripts" / "activate.bat",
                local_app_data / "miniconda3" / "Scripts" / "activate.bat",
                program_data / "anaconda3" / "Scripts" / "activate.bat",
                program_data / "miniconda3" / "Scripts" / "activate.bat",
            ]
        )

        for candidate in candidates:
            if candidate.exists():
                return candidate
        return None

    def _script_command(self, script: Path, args: list[str]) -> list[str]:
        if self.python_mode_var.get() == "conda run":
            env_name = self.conda_env_var.get().strip()
            if os.name == "nt":
                activate_bat = self._find_conda_activate_bat()
                if activate_bat is not None:
                    python_call = subprocess.list2cmdline(["python", "-u", str(script)] + args)
                    command = (
                        f"call {self._quote_cmd_arg(str(activate_bat))} {self._quote_cmd_arg(env_name)}"
                        f" && {python_call}"
                    )
                    return ["cmd.exe", "/d", "/c", command]

            conda_exe = shutil.which("conda")
            if conda_exe:
                return [
                    conda_exe,
                    "run",
                    "--no-capture-output",
                    "-n",
                    env_name,
                    "python",
                    "-u",
                    str(script),
                ] + args

            return ["python", "-u", str(script)] + args

        conda_prefix = os.environ.get("CONDA_PREFIX")
        if conda_prefix:
            conda_python = Path(conda_prefix) / ("python.exe" if os.name == "nt" else "bin/python")
            if conda_python.exists():
                return [str(conda_python), "-u", str(script)] + args

        if sys.executable and Path(sys.executable).exists():
            return [sys.executable, "-u", str(script)] + args

        return ["python", "-u", str(script)] + args

    def _map_command(self) -> tuple[list[str], Path]:
        command = self._script_command(CARLA_UTIL_DIR / "config.py", ["--map", self._selected_carla_map_arg()])
        return command, CARLA_UTIL_DIR

    def _cosim_command(self) -> tuple[list[str], Path]:
        map_name = self._selected_sumo_map_name() or self.map_var.get().replace("\\", "/").split("/")[-1]
        sumo_cfg = SUMO_NET_DIR / map_name / f"{map_name}.sumocfg"
        args = [str(sumo_cfg.relative_to(SUMO_DIR))]
        if self.sumo_gui_var.get():
            args.append("--sumo-gui")
        args.extend(["--step-length", self.step_length_var.get().strip()])
        args.extend(["--tls-manager", self.tls_manager_var.get()])
        args.extend(["--sync-radius", self.sync_radius_var.get().strip() or "300"])
        args.extend(["--weave-interval", self.weave_interval_var.get().strip() or "45"])
        if self.global_aggression_var.get():
            args.append("--global-aggression")

        if self.sync_vehicle_all_var.get():
            args.append("--sync-vehicle-all")
        else:
            if self.sync_vehicle_color_var.get():
                args.append("--sync-vehicle-color")
            if self.sync_vehicle_lights_var.get():
                args.append("--sync-vehicle-lights")

        if self.sumo_no_step_log_var.get():
            args.append("--sumo-no-step-log")
        if self.debug_var.get():
            args.append("--debug")

        output_flags = self._selected_sumo_output_flags()
        if output_flags:
            args.extend(["--sumo-output-dir", self.sumo_output_dir_var.get().strip()])
            prefix = self.sumo_output_prefix_var.get().strip()
            if prefix:
                args.extend(["--sumo-output-prefix", prefix])
            args.extend(output_flags)

        command = self._script_command(SUMO_DIR / "run_synchronization.py", args)
        return command, SUMO_DIR

    def _selected_sumo_output_flags(self) -> list[str]:
        flags = []
        if self.sumo_fcd_output_var.get():
            flags.append("--sumo-fcd-output")
        if self.sumo_lanechange_output_var.get():
            flags.append("--sumo-lanechange-output")
        if self.sumo_tripinfo_output_var.get():
            flags.append("--sumo-tripinfo-output")
        if self.sumo_summary_output_var.get():
            flags.append("--sumo-summary-output")
        if self.sumo_vehroute_output_var.get():
            flags.append("--sumo-vehroute-output")
        if self.sumo_emission_output_var.get():
            flags.append("--sumo-emission-output")
        if self.sumo_log_output_var.get():
            flags.append("--sumo-log-output")
        return flags

    def _validate_paths(self, for_cosim: bool = False) -> bool:
        if self.python_mode_var.get() == "conda run" and not self.conda_env_var.get().strip():
            messagebox.showerror("Missing conda environment", "Please enter a conda environment name.")
            return False

        config_script = CARLA_UTIL_DIR / "config.py"
        if not config_script.exists():
            messagebox.showerror("Missing file", f"Cannot find {config_script}")
            return False
        if for_cosim:
            try:
                step_length = float(self.step_length_var.get().strip())
            except ValueError:
                messagebox.showerror("Invalid step length", "Step length must be a number, for example 0.03.")
                return False
            if step_length <= 0:
                messagebox.showerror("Invalid step length", "Step length must be greater than 0.")
                return False
            try:
                sync_radius = float(self.sync_radius_var.get().strip() or "300")
            except ValueError:
                messagebox.showerror("Invalid actor radius", "Actor radius must be a number, for example 300.")
                return False
            if sync_radius < 0:
                messagebox.showerror("Invalid actor radius", "Actor radius must be 0 or greater.")
                return False
            try:
                weave_interval = float(self.weave_interval_var.get().strip() or "90")
            except ValueError:
                messagebox.showerror("Invalid weave interval", "Weave interval must be a number, for example 90.")
                return False
            if weave_interval < 0:
                messagebox.showerror("Invalid weave interval", "Weave interval must be 0 or greater.")
                return False

            map_name = self._selected_sumo_map_name()
            if map_name is None:
                messagebox.showerror(
                    "Missing SUMO config",
                    f"{self.map_var.get()} can be loaded in CARLA, but no matching SUMO net folder was found.",
                )
                return False

            sumo_cfg = SUMO_NET_DIR / map_name / f"{map_name}.sumocfg"
            if not sumo_cfg.exists():
                messagebox.showerror(
                    "Missing SUMO config",
                    f"Cannot find {sumo_cfg}\n\nThis map can be loaded in CARLA, but co-simulation needs a .sumocfg file.",
                )
                return False

            if self._selected_sumo_output_flags():
                output_dir = Path(self.sumo_output_dir_var.get().strip())
                try:
                    output_dir.mkdir(parents=True, exist_ok=True)
                except OSError as exc:
                    messagebox.showerror("Invalid output directory", f"Cannot create {output_dir}\n\n{exc}")
                    return False
        return True

    def _refresh_command_preview(self) -> None:
        map_command, map_cwd = self._map_command()
        cosim_command, cosim_cwd = self._cosim_command()
        self.preview_text.configure(state="normal")
        self.preview_text.delete("1.0", END)
        self.preview_text.insert(END, "▌ Switch map\n", ("heading",))
        self.preview_text.insert(END, f"  cwd  {map_cwd}\n", ("cwd",))
        self.preview_text.insert(END, f"  $    {' '.join(map_command)}\n\n")
        self.preview_text.insert(END, "▌ Co-simulation\n", ("heading",))
        self.preview_text.insert(END, f"  cwd  {cosim_cwd}\n", ("cwd",))
        self.preview_text.insert(END, f"  $    {' '.join(cosim_command)}")
        self.preview_text.configure(state="disabled")

    def _set_busy(self, busy: bool) -> None:
        state = "disabled" if busy else "normal"
        self.switch_button.configure(state=state)
        self.start_both_button.configure(state=state)
        self.start_cosim_button.configure(state=state if not self._cosim_running() else "disabled")
        self.stop_cosim_button.configure(state="normal" if self._cosim_running() else "disabled")

    def _cosim_running(self) -> bool:
        return self.cosim_runner is not None and self.cosim_runner.running

    def _set_status(self, message: str, state: str = "idle") -> None:
        """Update status text and the colored status dot.

        state: idle | busy | running | ok | error
        """
        self.status_var.set(message)
        self._status_state = state
        color_map = {
            "idle":    COLORS["text_muted"],
            "busy":    COLORS["warning"],
            "running": COLORS["success"],
            "ok":      COLORS["success"],
            "error":   COLORS["danger"],
        }
        try:
            self.status_dot.configure(foreground=color_map.get(state, COLORS["text_muted"]))
        except Exception:
            pass

    def switch_map(self, on_success: Optional[Callable[[], None]] = None) -> None:
        if not self._validate_paths(for_cosim=False):
            return
        if self.map_runner is not None and self.map_runner.running:
            messagebox.showinfo("Already running", "Map switch is already running.")
            return

        command, cwd = self._map_command()
        self._set_status(f"Switching to {self.map_var.get()}...", "busy")
        self._set_busy(True)

        def finished(returncode: Optional[int]) -> None:
            self.after(0, lambda: self._on_map_finished(returncode, on_success))

        self.map_runner = ProcessRunner("map", command, cwd, self.output_queue)
        self.map_runner.start(on_finish=finished)

    def _on_map_finished(
        self,
        returncode: Optional[int],
        on_success: Optional[Callable[[], None]] = None,
    ) -> None:
        if returncode == 0:
            self._set_status(f"Map switched to {self.map_var.get()}.", "ok")
            # CARLA has a new town loaded — refresh the route editor so its
            # canvas reflects whatever is actually on the server.
            panel = getattr(self, "route_panel", None)
            if panel is not None:
                panel.reload_from_carla()
            if on_success is not None:
                on_success()
        else:
            self._set_status("Map switch failed. Check output above.", "error")
        self._set_busy(False)

    def switch_map_then_start_cosim(self) -> None:
        if not self._validate_paths(for_cosim=True):
            return
        self.switch_map(on_success=self.start_cosim)

    def _apply_traffic_session(self) -> bool:
        """Point the selected map's .sumocfg at the chosen session route file.

        Returns False (aborting the launch) only when a concrete session was
        selected but cannot be applied.
        """
        selection = self.traffic_session_var.get().strip()
        if not selection or selection.startswith("("):
            return True
        session = selection[0]
        map_name = self._selected_sumo_map_name()
        if map_name is None:
            return True
        sumo_cfg = SUMO_NET_DIR / map_name / f"{map_name}.sumocfg"
        rou_name = f"{map_name}_id{session}.rou.xml"
        if not (SUMO_NET_DIR / map_name / rou_name).exists():
            messagebox.showerror(
                "Missing session file",
                f"Session {session} needs {rou_name} next to {sumo_cfg.name}, but it does not exist.",
            )
            return False
        try:
            text = sumo_cfg.read_text(encoding="utf-8")
            new_text, count = re.subn(
                r'(<route-files\s+value=")[^"]*(")',
                lambda m: m.group(1) + rou_name + m.group(2),
                text,
                count=1,
            )
            if count == 0:
                messagebox.showerror(
                    "Cannot set session",
                    f"No <route-files> entry found in {sumo_cfg}.",
                )
                return False
            if new_text != text:
                sumo_cfg.write_text(new_text, encoding="utf-8")
        except OSError as exc:
            messagebox.showerror("Cannot set session", f"{sumo_cfg}\n\n{exc}")
            return False
        return True

    def start_cosim(self) -> None:
        if not self._validate_paths(for_cosim=True):
            return
        if self._cosim_running():
            messagebox.showinfo("Already running", "Co-simulation is already running.")
            return
        if not self._apply_traffic_session():
            return
        self._user_stopped = False

        # don't let leftovers of the previous run sabotage this one
        rescue = getattr(self, "_rescue_thread", None)
        if rescue is not None and rescue.is_alive():
            self._set_status("Waiting for world cleanup from the previous run...", "busy")
            rescue.join(timeout=30)
        self._kill_stray_sync_clients()

        command, cwd = self._cosim_command()
        self._set_status(f"Starting co-simulation for {self.map_var.get()}...", "running")
        self.cosim_runner = ProcessRunner("cosim", command, cwd, self.output_queue)

        def finished(returncode: Optional[int]) -> None:
            self.after(0, lambda: self._on_cosim_finished(returncode))

        self.cosim_runner.start(on_finish=finished)
        self._set_busy(False)

    @staticmethod
    def _is_native_crash(returncode: Optional[int]) -> bool:
        """True only for a genuine native crash of the CARLA client -- a
        Windows NTSTATUS 'error' code (0xC0000000-0xC0FFFFFF: access violation
        0xC0000005, heap corruption 0xC0000374, ...), which is the upstream
        bug auto-restart exists for. A clean exit (0), a normal Python error
        (1), a Ctrl-C / console-close (0xC000013A), or a launcher Stop must
        NOT count -- otherwise ending the co-simulation makes its SUMO-GUI
        window reopen again and again."""
        if returncode is None:
            return False
        code = returncode & 0xFFFFFFFF
        return 0xC0000000 <= code <= 0xC0FFFFFF and code != 0xC000013A

    def _on_cosim_finished(self, returncode: Optional[int]) -> None:
        state = "ok" if returncode == 0 else "error"
        self._set_status(f"Co-simulation stopped with exit code {returncode}.", state)
        self._restore_carla_world()
        self._set_busy(False)

        # The CARLA 0.9.15 python client occasionally corrupts its own heap
        # under heavy actor churn and the sync process dies with an access
        # violation (upstream bug). During an experiment that must not leave
        # the participant on a dead road: restart automatically (max 3 times
        # per 10 minutes), giving a ~8 s traffic blink instead of a lost trial.
        if (self.auto_restart_var.get() and not self._user_stopped
                and self._is_native_crash(returncode)):
            now = time.time()
            self._auto_restart_times = [t for t in self._auto_restart_times
                                        if now - t < 600.0]
            if len(self._auto_restart_times) < 3:
                self._auto_restart_times.append(now)
                self._set_status(
                    f"Co-simulation crashed (code {returncode}) - restarting in 8 s ...",
                    "busy")
                self.output_queue.put(
                    ("cosim", "[auto-restart] crash detected, relaunching co-simulation"))
                self.after(8000, self._auto_restart_cosim)
            else:
                self._set_status(
                    "Co-simulation crashed repeatedly - not restarting. Restart CARLA.",
                    "error")

    def _auto_restart_cosim(self) -> None:
        if self._user_stopped or self._cosim_running():
            return
        self.start_cosim()

    def _restore_carla_world(self) -> None:
        """Whenever co-simulation ends (cleanly or not), put the CARLA world
        back into asynchronous mode and drop leftover SUMO puppet vehicles.

        A crashed/killed sync client otherwise leaves the world stuck in
        synchronous mode, after which every connection (map switching
        included) times out - it looks like port 2000 is blocked."""
        script = SUMO_DIR / "util" / "rescue_carla_world.py"
        if not script.exists():
            return
        command = self._script_command(script, [])

        def run() -> None:
            try:
                completed = subprocess.run(
                    command,
                    cwd=str(SUMO_DIR),
                    capture_output=True,
                    text=True,
                    timeout=60,
                    shell=isinstance(command, str),
                )
                lines = (completed.stdout or "").strip().splitlines()
                message = lines[-1] if lines else f"exit code {completed.returncode}"
            except Exception as exc:  # noqa: BLE001 - report, never crash the UI
                message = f"failed: {exc}"
            self.output_queue.put(("cosim", f"[world-rescue] {message}"))

        self._rescue_thread = threading.Thread(target=run, daemon=True)
        self._rescue_thread.start()

    def _kill_stray_sync_clients(self) -> None:
        """Terminate orphaned run_synchronization.py processes.

        A leftover sync client from an earlier run keeps ticking the world
        and its eventual cleanup flips the world back to async mode, which
        instantly kills a freshly started co-simulation."""
        script = (
            "Get-CimInstance Win32_Process -Filter \"Name='python.exe'\" | "
            "Where-Object { $_.CommandLine -match 'run_synchronization' } | "
            "ForEach-Object { Stop-Process -Id $_.ProcessId -Force }"
        )
        try:
            subprocess.run(
                ["powershell", "-NoProfile", "-Command", script],
                capture_output=True,
                timeout=15,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
        except Exception:  # noqa: BLE001 - best effort only
            pass

    def stop_cosim(self) -> None:
        self._user_stopped = True
        if self.cosim_runner is not None:
            self.cosim_runner.stop()
        self._set_busy(False)

    def clear_output(self) -> None:
        self.output_text.delete("1.0", END)

    def _drain_output_queue(self) -> None:
        while True:
            try:
                name, line = self.output_queue.get_nowait()
            except queue.Empty:
                break
            timestamp = time.strftime("%H:%M:%S")
            source_tag = "source-map" if name == "map" else "source-cosim"
            lower = line.lower()
            if any(token in lower for token in ("traceback", "error", "exception", "failed")):
                body_tag = "error"
            elif any(token in lower for token in ("warning", "warn:")):
                body_tag = "warn"
            else:
                body_tag = "info"
            self.output_text.insert(END, f"{timestamp}  ", ("timestamp",))
            self.output_text.insert(END, f"{name:>6}", (source_tag,))
            self.output_text.insert(END, "  ", ("timestamp",))
            self.output_text.insert(END, f"{line}\n", (body_tag,))
            self.output_text.see(END)
        self.after(100, self._drain_output_queue)


def main() -> None:
    app = ExperimentLauncher()
    previous_sigint_handler = signal.getsignal(signal.SIGINT)

    def handle_sigint(_signum, _frame) -> None:
        app.after(0, app.close)

    signal.signal(signal.SIGINT, handle_sigint)
    try:
        app.mainloop()
    except KeyboardInterrupt:
        app.close()
    finally:
        signal.signal(signal.SIGINT, previous_sigint_handler)


if __name__ == "__main__":
    main()
