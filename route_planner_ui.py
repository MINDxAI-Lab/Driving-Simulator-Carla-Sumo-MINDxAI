"""Interactive route editor for the experiment launcher.

Renders the road network of the CARLA town **currently loaded on the server**
using ``carla_map.generate_waypoints(2.0)`` — the same source as the in-game
minimap. Route preview uses ``GlobalRoutePlanner`` so it follows actual roads
instead of straight lines between points.

Selected spawn / waypoints / destination are saved to ``route_config.json`` at
the project root. ``simulator_main.py`` picks that file up on startup.

Requirements at runtime:
- ``carla`` Python API importable (works when launcher runs in the
  ``simulator_3.9`` conda env via ``start_experiment_gui_detached.bat``).
- CARLA server reachable on the configured host:port. Defaults to
  ``127.0.0.1:2000``.
"""

from __future__ import annotations

import glob
import json
import math
import os
import sys
import threading
import tkinter as tk
from pathlib import Path
from tkinter import BOTH, LEFT, RIGHT, X, Frame, StringVar, ttk, messagebox
from typing import Callable, Optional

PROJECT_DIR = Path(__file__).resolve().parent
ROUTE_CONFIG_PATH = PROJECT_DIR / "route_config.json"

# ---------------------------------------------------------------------------
# CARLA imports (best-effort — handled at runtime if missing)
# ---------------------------------------------------------------------------

_carla_import_error: Optional[str] = None
carla = None  # type: ignore[assignment]
GlobalRoutePlanner = None  # type: ignore[assignment]
GlobalRoutePlannerDAO = None  # type: ignore[assignment]

try:
    _egg_pattern = "../carla/dist/carla-*{0}.{1}-{2}.egg".format(
        sys.version_info.major,
        sys.version_info.minor,
        "win-amd64" if os.name == "nt" else "linux-x86_64",
    )
    _eggs = glob.glob(str(PROJECT_DIR / _egg_pattern))
    if _eggs:
        sys.path.append(_eggs[0])
    import carla  # type: ignore  # noqa: E402
    from agents.navigation.global_route_planner import GlobalRoutePlanner  # type: ignore  # noqa: E402
    from agents.navigation.global_route_planner_dao import GlobalRoutePlannerDAO  # type: ignore  # noqa: E402
except Exception as _exc:  # pragma: no cover - depends on local env
    _carla_import_error = f"{type(_exc).__name__}: {_exc}"


# ---------------------------------------------------------------------------
# Live CARLA map snapshot
# ---------------------------------------------------------------------------

class CarlaMapData:
    """Snapshot of the road network from the running CARLA server.

    Holds the waypoint-derived polylines (for drawing), the flat list of
    waypoint locations (for snap-to-road), the bounds, and a configured
    ``GlobalRoutePlanner`` (for road-following route tracing).
    """

    SAMPLE_STEP = 2.0  # metres between sampled waypoints

    def __init__(self, host: str = "127.0.0.1", port: int = 2000, timeout: float = 4.0):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.map_name: Optional[str] = None
        self.bounds: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
        # Each entry is a 2-point segment [(x1, y1), (x2, y2)] in CARLA coords.
        self.edges: list[list[tuple[float, float]]] = []
        self.snap_pts: list[tuple[float, float]] = []
        self._planner = None

    def connect_and_load(self) -> None:
        if carla is None or GlobalRoutePlanner is None or GlobalRoutePlannerDAO is None:
            raise RuntimeError(
                f"carla Python API unavailable: {_carla_import_error}"
            )

        client = carla.Client(self.host, self.port)
        client.set_timeout(self.timeout)
        world = client.get_world()
        carla_map = world.get_map()

        # ``Carla/Maps/Town06`` etc. — keep just the leaf name.
        full_name = getattr(carla_map, "name", "") or ""
        self.map_name = full_name.split("/")[-1] if full_name else "Town"

        waypoints = carla_map.generate_waypoints(self.SAMPLE_STEP)
        if not waypoints:
            raise RuntimeError("CARLA map returned no waypoints — is a town loaded?")

        xs = [wp.transform.location.x for wp in waypoints]
        ys = [wp.transform.location.y for wp in waypoints]
        self.bounds = (min(xs), min(ys), max(xs), max(ys))

        self.snap_pts = []
        self.edges = []
        for wp in waypoints:
            start = wp.transform.location
            self.snap_pts.append((start.x, start.y))
            nxt = wp.next(self.SAMPLE_STEP)
            if nxt:
                end = nxt[0].transform.location
                self.edges.append([(start.x, start.y), (end.x, end.y)])

        dao = GlobalRoutePlannerDAO(carla_map, self.SAMPLE_STEP)
        planner = GlobalRoutePlanner(dao, self.SAMPLE_STEP)
        if hasattr(planner, "setup"):
            planner.setup()
        self._planner = planner

    def snap(self, x_carla: float, y_carla: float) -> tuple[tuple[float, float], float]:
        if not self.snap_pts:
            return ((x_carla, y_carla), 0.0)
        best = self.snap_pts[0]
        best_d2 = float("inf")
        for px, py in self.snap_pts:
            d2 = (px - x_carla) ** 2 + (py - y_carla) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best = (px, py)
        return best, math.sqrt(best_d2)

    def trace_route_chain(self, points: list[tuple[float, float]]) -> list[tuple[float, float]]:
        """Trace a road-following polyline through every ``(x, y)`` in order.

        ``points`` may have fewer than 2 entries (returned as-is).
        Failed segments fall back to a straight line so the overall preview
        still appears.
        """
        if not self._planner or len(points) < 2 or carla is None:
            return list(points)

        result: list[tuple[float, float]] = []
        for i in range(len(points) - 1):
            ax, ay = points[i]
            bx, by = points[i + 1]
            try:
                a = carla.Location(x=float(ax), y=float(ay), z=0.0)
                b = carla.Location(x=float(bx), y=float(by), z=0.0)
                seg = self._planner.trace_route(a, b)
            except Exception:
                # Planner failed for this segment — draw a straight line as a
                # visible "something broke" hint instead of dropping it silently.
                if not result:
                    result.append((ax, ay))
                result.append((bx, by))
                continue
            if not seg:
                continue
            if not result:
                result.append((seg[0][0].transform.location.x,
                               seg[0][0].transform.location.y))
            for wp, _ in seg[1:]:
                result.append((wp.transform.location.x, wp.transform.location.y))
        return result or list(points)


# ---------------------------------------------------------------------------
# Route panel (embeddable in the launcher notebook)
# ---------------------------------------------------------------------------

_COLORS = {
    "bg":           "#f4f6fb",
    "surface":      "#ffffff",
    "surface_alt":  "#eef1f7",
    "border":       "#e1e5ee",
    "text":         "#1a1f36",
    "text_muted":   "#8b94a8",
    "primary":      "#5b6cff",
    "primary_text": "#ffffff",
    "road":         "#9aa3b8",
    "road_bg":      "#f7f9fd",
    "spawn":        "#22c55e",
    "destination":  "#e5484d",
    "waypoint":     "#5b6cff",
    "route_line":   "#5b6cff",
}


class RoutePanel(ttk.Frame):
    """Embeddable route editor backed by live CARLA data."""

    MODE_SPAWN = "spawn"
    MODE_DEST = "destination"
    MODE_WAYPOINT = "waypoint"

    def __init__(self, parent,
                 on_save: Optional[Callable[[dict], None]] = None,
                 host: str = "127.0.0.1", port: int = 2000,
                 **frame_kwargs):
        super().__init__(parent, **frame_kwargs)

        self.on_save = on_save
        self.host = host
        self.port = port

        self.mode = self.MODE_SPAWN
        self.spawn: Optional[tuple[float, float]] = None       # CARLA coords
        self.destination: Optional[tuple[float, float]] = None # CARLA coords
        self.waypoints: list[tuple[float, float]] = []         # CARLA coords

        self.map_data: Optional[CarlaMapData] = None
        self.map_name: Optional[str] = None
        self._loading = False
        self._cached_route: list[tuple[float, float]] = []
        self._status_extra: str = ""

        self._build_ui()
        # Defer the initial load so the panel is visible immediately.
        self.after(150, self.reload_from_carla)

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------
    def reload_from_carla(self) -> None:
        """Reconnect to the CARLA server and refresh the map snapshot."""
        if self._loading:
            return
        if carla is None:
            self._show_unavailable_state(
                "carla Python API not importable.\n\n"
                f"{_carla_import_error}\n\n"
                "Run the launcher in the simulator_3.9 conda env "
                "(start_experiment_gui_detached.bat handles this)."
            )
            return
        self._loading = True
        self._set_controls_enabled(False)
        self._show_unavailable_state(
            f"Loading map from CARLA at {self.host}:{self.port}…"
        )
        threading.Thread(target=self._reload_worker, daemon=True).start()

    # ------------------------------------------------------------------
    # Worker / load-completion handlers
    # ------------------------------------------------------------------
    def _reload_worker(self) -> None:
        data = CarlaMapData(host=self.host, port=self.port)
        try:
            data.connect_and_load()
        except Exception as exc:
            msg = str(exc) or type(exc).__name__
            self.after(0, lambda: self._on_reload_failure(msg))
            return
        self.after(0, lambda: self._on_reload_success(data))

    def _on_reload_success(self, data: CarlaMapData) -> None:
        self._loading = False
        self.map_data = data
        self.map_name = data.map_name
        self._title_var.set(f"Route Setup — {data.map_name}")

        # Load any saved route that matches this map.
        existing = _load_route_config()
        if existing and existing.get("map") == data.map_name:
            sp = existing.get("spawn")
            dp = existing.get("destination")
            wps = existing.get("waypoints", [])
            self.spawn = (sp["x"], sp["y"]) if sp else None
            self.destination = (dp["x"], dp["y"]) if dp else None
            self.waypoints = [(w["x"], w["y"]) for w in wps]
        else:
            self.spawn = None
            self.destination = None
            self.waypoints = []

        self._hide_unavailable_state()
        self._set_controls_enabled(True)
        self._compute_route_cache()
        self._draw_network()
        self._redraw_markers()
        self._refresh_status()

    def _on_reload_failure(self, message: str) -> None:
        self._loading = False
        self.map_data = None
        self.map_name = None
        self._title_var.set("Route Setup")
        self.spawn = None
        self.destination = None
        self.waypoints = []
        self._cached_route = []
        self._set_controls_enabled(False)
        self._show_unavailable_state(
            "Could not load map from CARLA:\n"
            f"  {message}\n\n"
            f"Make sure the CARLA server is running on {self.host}:{self.port}\n"
            "and that a town is loaded (use Switch Map in the Run tab).\n\n"
            "Then click Refresh from CARLA."
        )
        self._refresh_status()

    # ------------------------------------------------------------------
    # UI construction
    # ------------------------------------------------------------------
    def _build_ui(self) -> None:
        outer = ttk.Frame(self, padding=(2, 2, 2, 2))
        outer.pack(fill=BOTH, expand=True)

        # Title row
        title_row = ttk.Frame(outer)
        title_row.pack(fill=X, pady=(0, 8))
        self._title_var = StringVar(value="Route Setup")
        ttk.Label(title_row, textvariable=self._title_var,
                  font=("Segoe UI", 13, "bold")).pack(side=LEFT)
        ttk.Label(title_row,
                  text=" Click on the map to place the selected point. Clicks snap to the nearest lane.",
                  foreground=_COLORS["text_muted"]).pack(side=LEFT, padx=(8, 0))

        # Mode + actions row
        toolbar = ttk.Frame(outer)
        toolbar.pack(fill=X, pady=(0, 10))

        self._mode_var = StringVar(value=self.mode)
        self._mode_buttons: list[tk.Radiobutton] = []
        for value, label, color in (
            (self.MODE_SPAWN,    "● Set Spawn",       _COLORS["spawn"]),
            (self.MODE_DEST,     "● Set Destination", _COLORS["destination"]),
            (self.MODE_WAYPOINT, "● Add Waypoint",    _COLORS["waypoint"]),
        ):
            rb = tk.Radiobutton(
                toolbar, text=label, value=value, variable=self._mode_var,
                command=self._on_mode_change,
                indicatoron=False,
                background=_COLORS["surface"], foreground=color,
                selectcolor=_COLORS["surface_alt"],
                activebackground=_COLORS["surface_alt"],
                font=("Segoe UI", 10, "bold"),
                relief="flat", borderwidth=1, padx=14, pady=8,
                cursor="hand2",
            )
            rb.pack(side=LEFT, padx=(0, 6))
            self._mode_buttons.append(rb)

        self._remove_btn = ttk.Button(toolbar, text="Remove Last Waypoint",
                                      command=self._on_remove_last_waypoint)
        self._remove_btn.pack(side=LEFT, padx=(16, 6))
        self._clear_btn = ttk.Button(toolbar, text="Clear All",
                                     command=self._on_clear_all)
        self._clear_btn.pack(side=LEFT, padx=(0, 6))

        self._save_button = ttk.Button(toolbar, text="Save Route",
                                       command=self._on_save,
                                       style="Primary.TButton")
        self._save_button.pack(side=RIGHT, padx=(0, 0))
        self._refresh_button = ttk.Button(toolbar, text="Refresh from CARLA",
                                          command=self.reload_from_carla)
        self._refresh_button.pack(side=RIGHT, padx=(0, 8))

        # Canvas
        canvas_wrap = Frame(outer, background=_COLORS["border"])
        canvas_wrap.pack(fill=BOTH, expand=True)
        self.canvas = tk.Canvas(
            canvas_wrap, background=_COLORS["road_bg"],
            highlightthickness=0, borderwidth=0,
        )
        self.canvas.pack(fill=BOTH, expand=True, padx=1, pady=1)
        self.canvas.bind("<Configure>", self._on_canvas_resize)
        self.canvas.bind("<Button-1>", self._on_click)
        self.canvas.bind("<Motion>", self._on_motion)
        self.canvas.bind("<Leave>", self._on_leave)

        # Status footer
        self._status_var = StringVar(value="")
        ttk.Label(outer, textvariable=self._status_var,
                  foreground=_COLORS["text_muted"]).pack(fill=X, pady=(10, 0))

    # ------------------------------------------------------------------
    # Coordinate / drawing helpers
    # ------------------------------------------------------------------
    def _compute_transform(self) -> None:
        self.canvas.update_idletasks()
        w = max(self.canvas.winfo_width(), 100)
        h = max(self.canvas.winfo_height(), 100)
        assert self.map_data is not None
        xmin, ymin, xmax, ymax = self.map_data.bounds
        net_w = max(xmax - xmin, 1.0)
        net_h = max(ymax - ymin, 1.0)
        pad = 18
        s = min((w - 2 * pad) / net_w, (h - 2 * pad) / net_h)
        self._scale = s
        rendered_w = net_w * s
        rendered_h = net_h * s
        # Centre the network within the canvas. Match minimap.py's final
        # rendering: y_carla increases downward on screen (no flip).
        self._margin_x = (w - rendered_w) / 2 - xmin * s
        self._margin_y_top = (h - rendered_h) / 2 - ymin * s

    def _carla_to_px(self, x_c: float, y_c: float) -> tuple[float, float]:
        return (x_c * self._scale + self._margin_x,
                y_c * self._scale + self._margin_y_top)

    def _px_to_carla(self, px: float, py: float) -> tuple[float, float]:
        return ((px - self._margin_x) / self._scale,
                (py - self._margin_y_top) / self._scale)

    def _draw_network(self) -> None:
        self.canvas.delete("network")
        if self.map_data is None:
            return
        self._compute_transform()
        for seg in self.map_data.edges:
            (x1, y1), (x2, y2) = seg[0], seg[1]
            p1 = self._carla_to_px(x1, y1)
            p2 = self._carla_to_px(x2, y2)
            self.canvas.create_line(p1[0], p1[1], p2[0], p2[1],
                                    fill=_COLORS["road"], width=1.4,
                                    tags="network")

    def _compute_route_cache(self) -> None:
        if self.map_data is None:
            self._cached_route = []
            return
        ordered: list[tuple[float, float]] = []
        if self.spawn is not None:
            ordered.append(self.spawn)
        ordered.extend(self.waypoints)
        if self.destination is not None:
            ordered.append(self.destination)
        if len(ordered) < 2:
            self._cached_route = []
            return
        self._cached_route = self.map_data.trace_route_chain(ordered)

    def _redraw_markers(self) -> None:
        self.canvas.delete("marker")
        self.canvas.delete("route")
        if self.map_data is None:
            return

        # Road-following route polyline (replaces the old straight-line preview).
        if len(self._cached_route) >= 2:
            px_pts: list[float] = []
            for x_c, y_c in self._cached_route:
                px, py = self._carla_to_px(x_c, y_c)
                px_pts.extend([px, py])
            self.canvas.create_line(*px_pts, fill=_COLORS["route_line"],
                                    width=3.0, tags="route")

        if self.spawn is not None:
            self._draw_marker(self.spawn, _COLORS["spawn"], "S")
        if self.destination is not None:
            self._draw_marker(self.destination, _COLORS["destination"], "D")
        for i, wp in enumerate(self.waypoints, start=1):
            self._draw_marker(wp, _COLORS["waypoint"], str(i))

    def _draw_marker(self, carla_xy: tuple[float, float], color: str, label: str) -> None:
        px, py = self._carla_to_px(*carla_xy)
        r = 9
        self.canvas.create_oval(px - r, py - r, px + r, py + r,
                                fill=color, outline=_COLORS["surface"], width=2,
                                tags="marker")
        self.canvas.create_text(px, py, text=label, fill=_COLORS["primary_text"],
                                font=("Segoe UI", 9, "bold"), tags="marker")

    def _show_unavailable_state(self, message: str) -> None:
        self.canvas.delete("all")
        self._save_button.configure(state="disabled")

        def _draw():
            w = max(self.canvas.winfo_width(), 200)
            h = max(self.canvas.winfo_height(), 100)
            self.canvas.delete("unavailable")
            self.canvas.create_text(
                w / 2, h / 2, text=message,
                fill=_COLORS["text_muted"], font=("Segoe UI", 11),
                justify="center", tags="unavailable",
            )

        self.after_idle(_draw)
        self._status_var.set("")

    def _hide_unavailable_state(self) -> None:
        self.canvas.delete("unavailable")

    def _set_controls_enabled(self, enabled: bool) -> None:
        state = "normal" if enabled else "disabled"
        # tk.Radiobutton uses raw state attribute.
        for rb in getattr(self, "_mode_buttons", []):
            rb.configure(state=state)
        for btn in (self._remove_btn, self._clear_btn, self._save_button):
            btn.configure(state=state)
        # Refresh button stays clickable so the user can retry after a failure.

    # ------------------------------------------------------------------
    # Event handlers
    # ------------------------------------------------------------------
    def _on_canvas_resize(self, _event=None) -> None:
        if self.map_data is None:
            if self.canvas.find_withtag("unavailable"):
                msg_id = self.canvas.find_withtag("unavailable")[0]
                msg_text = self.canvas.itemcget(msg_id, "text")
                self._show_unavailable_state(msg_text)
            return
        self._draw_network()
        self._redraw_markers()

    def _on_click(self, event) -> None:
        if self.map_data is None:
            return
        x_c, y_c = self._px_to_carla(event.x, event.y)
        snap_xy, dist = self.map_data.snap(x_c, y_c)

        if self.mode == self.MODE_SPAWN:
            self.spawn = snap_xy
        elif self.mode == self.MODE_DEST:
            self.destination = snap_xy
        else:
            self.waypoints.append(snap_xy)

        self._compute_route_cache()
        self._redraw_markers()
        self._refresh_status(extra=f"snap distance {dist:.1f} m")

    def _on_motion(self, event) -> None:
        if self.map_data is None:
            return
        x_c, y_c = self._px_to_carla(event.x, event.y)
        self._status_extra = f"cursor: CARLA ({x_c:+.1f}, {y_c:+.1f})"
        self._refresh_status()

    def _on_leave(self, _event=None) -> None:
        self._status_extra = ""
        self._refresh_status()

    def _on_mode_change(self) -> None:
        self.mode = self._mode_var.get()

    def _on_remove_last_waypoint(self) -> None:
        if self.waypoints:
            self.waypoints.pop()
            self._compute_route_cache()
            self._redraw_markers()
            self._refresh_status()

    def _on_clear_all(self) -> None:
        if not (self.spawn or self.destination or self.waypoints):
            return
        if messagebox.askyesno("Clear route",
                               "Clear spawn, destination, and all waypoints?",
                               parent=self.winfo_toplevel()):
            self.spawn = None
            self.destination = None
            self.waypoints.clear()
            self._cached_route = []
            self._redraw_markers()
            self._refresh_status()

    def _on_save(self) -> None:
        if self.map_data is None or self.map_name is None:
            return
        cfg = self._build_config()
        try:
            ROUTE_CONFIG_PATH.write_text(json.dumps(cfg, indent=2), encoding="utf-8")
        except OSError as exc:
            messagebox.showerror("Save failed",
                                 f"Cannot write {ROUTE_CONFIG_PATH}\n\n{exc}",
                                 parent=self.winfo_toplevel())
            return
        if self.on_save is not None:
            self.on_save(cfg)
        self._refresh_status(extra=f"saved to {ROUTE_CONFIG_PATH.name}")

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    def _refresh_status(self, extra: str = "") -> None:
        parts: list[str] = []
        if self.map_name:
            parts.append(f"map: {self.map_name}")
        if self.spawn is not None:
            parts.append(f"spawn ({self.spawn[0]:+.1f}, {self.spawn[1]:+.1f})")
        else:
            parts.append("spawn —")
        parts.append(f"waypoints: {len(self.waypoints)}")
        if self.destination is not None:
            parts.append(f"dest ({self.destination[0]:+.1f}, {self.destination[1]:+.1f})")
        else:
            parts.append("dest —")
        text = "  ·  ".join(parts)
        if extra:
            text = f"{text}    [{extra}]"
        if self._status_extra:
            text = f"{text}    {self._status_extra}"
        self._status_var.set(text)

    def _build_config(self) -> dict:
        cfg: dict = {"map": self.map_name}
        if self.spawn is not None:
            cfg["spawn"] = {"x": round(self.spawn[0], 3),
                            "y": round(self.spawn[1], 3),
                            "z": 0.5}
        if self.destination is not None:
            cfg["destination"] = {"x": round(self.destination[0], 3),
                                  "y": round(self.destination[1], 3),
                                  "z": 0.0}
        cfg["waypoints"] = [{"x": round(x, 3), "y": round(y, 3)}
                            for (x, y) in self.waypoints]
        return cfg


# ---------------------------------------------------------------------------
# Helpers used by simulator_main.py and the launcher
# ---------------------------------------------------------------------------

def _load_route_config() -> Optional[dict]:
    if not ROUTE_CONFIG_PATH.exists():
        return None
    try:
        return json.loads(ROUTE_CONFIG_PATH.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None


def has_route_config_for(map_name: str) -> bool:
    cfg = _load_route_config()
    return bool(cfg and cfg.get("map") == map_name)
