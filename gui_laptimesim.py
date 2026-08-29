"""
Simple desktop GUI (Tkinter) for the laptimesim lap time simulator.

Lets you pick a track and a vehicle, tweak the most common options, run the
simulation, and view the results (lap time, sector times, velocity profile,
and a track map colored by speed) without touching the console.

Run with:
    python3 gui_laptimesim.py
"""

import os
import queue
import subprocess
import sys
import threading
import tkinter as tk
import configparser
import json
from tkinter import ttk, messagebox

import numpy as np
import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from matplotlib.colors import Normalize

import laptimesim
import main_laptimesim
import main_aero_sweep

REPO_PATH = os.path.dirname(os.path.abspath(__file__))
TRACKS_PATH = os.path.join(REPO_PATH, "laptimesim", "input", "tracks", "racelines")
TRACK_PARS_PATH = os.path.join(REPO_PATH, "laptimesim", "input", "tracks", "track_pars.ini")
VEHICLES_PATH = os.path.join(REPO_PATH, "laptimesim", "input", "vehicles")
VERIFIED_MARK = " ✓"  # appended to the display name of tracks with real, confirmed X-mode zone data


def list_tracks() -> list:
    names = set()
    for fname in os.listdir(TRACKS_PATH):
        if fname.endswith(".csv"):
            name = fname[:-4]
            if name.endswith("_pit"):
                name = name[:-4]
            names.add(name)
    return sorted(names)


def load_verified_tracks() -> set:
    """Returns the set of track names that have real, FIA-confirmed X-mode zone data in track_pars.ini's
    "xmode_zones" (non-empty list) -- read directly from the ini so this stays accurate automatically as more
    tracks get real data, with nothing to keep in sync by hand."""

    parser = configparser.ConfigParser()

    if not parser.read(TRACK_PARS_PATH):
        return set()

    pars_track_all = json.loads(parser.get("TRACK_PARS", "track_pars"))

    return {name for name, pars in pars_track_all.items() if pars.get("xmode_zones")}


def trackname_from_display(display: str) -> str:
    """Strips the verified-track marker (see VERIFIED_MARK) off a combobox display string to recover the real
    track name usable as track_opts["trackname"]."""

    if display.endswith(VERIFIED_MARK):
        return display[:-len(VERIFIED_MARK)]

    return display


def list_vehicles() -> list:
    return sorted(f for f in os.listdir(VEHICLES_PATH) if f.endswith(".ini"))


def is_2026_vehicle(vehicle_filename: str) -> bool:
    """Only 2026-spec vehicles are selectable in this build -- DRS is removed and replaced by the automatic,
    coordinated front+rear X-Mode/Z-Mode active aero system (see main_laptimesim.build_lap_objects and
    Track.frontwing_mode), which only CarHybrid2026 implements."""

    return vehicle_filename.upper().startswith("F1_2026")


def series_from_vehicle(vehicle_filename: str) -> str:
    name_upper = vehicle_filename.upper()

    if name_upper.startswith("FE"):
        return "FE"
    elif name_upper.startswith("F1_2026"):
        return "F1_2026"
    else:
        return "F1"


def load_vehicle_aoa_values(vehicle_filename: str) -> np.ndarray:
    """Reads a vehicle's rear wing AoA map and returns the exact AoA values (in deg) it was tested at. Since
    aero_map.lookup_aero_map() requires an exact match (no interpolation), these are the only AoA values that
    can be used in an AoA sweep for this vehicle."""

    parfilepath = os.path.join(VEHICLES_PATH, vehicle_filename)
    parser = configparser.ConfigParser()
    parser.read(parfilepath)
    pars = json.loads(parser.get("VEH_PARS", "veh_pars"))

    aero_map_filepath = os.path.join(VEHICLES_PATH, "aero_maps", pars["general"]["rearwing_aero_map_file"])
    aero_map = laptimesim.src.aero_map.load_aero_map(aero_map_filepath)

    return aero_map["aoa_deg"]


class LapTimeSimGUI(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Lap Time Simulator")
        self.geometry("1200x750")

        self.result_queue = queue.Queue()
        self.aoa_table_values = None
        self._plot_registry = {}
        self._build_widgets()
        self._refresh_aoa_values()
        self.after(100, self._poll_queue)

    # ------------------------------------------------------------------ UI
    def _build_widgets(self):
        root = ttk.Frame(self, padding=10)
        root.pack(fill=tk.BOTH, expand=True)

        controls = ttk.Frame(root, padding=(0, 0, 15, 0))
        controls.pack(side=tk.LEFT, fill=tk.Y)

        results = ttk.Frame(root)
        results.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # --- Track / vehicle selection ---
        ttk.Label(controls, text="Track (✓ = confirmed X-mode zone data)", font=("", 11, "bold")).grid(
            row=0, column=0, sticky="w", pady=(0, 2))
        self.track_var = tk.StringVar()
        tracks = list_tracks()
        verified_tracks = load_verified_tracks()
        track_display = [name + VERIFIED_MARK if name in verified_tracks else name for name in tracks]
        self.track_combo = ttk.Combobox(controls, textvariable=self.track_var, values=track_display,
                                         state="readonly", width=28)
        if tracks:
            self.track_combo.current(tracks.index("Shanghai") if "Shanghai" in tracks else 0)
        self.track_combo.grid(row=1, column=0, columnspan=2, sticky="we", pady=(0, 10))

        ttk.Label(controls, text="Vehicle", font=("", 11, "bold")).grid(row=2, column=0, sticky="w", pady=(0, 2))
        self.vehicle_var = tk.StringVar()
        vehicles = list_vehicles()
        vehicles_2026 = [v for v in vehicles if is_2026_vehicle(v)]
        self.vehicle_combo = ttk.Combobox(controls, textvariable=self.vehicle_var, values=vehicles,
                                           state="readonly", width=28)
        default_vehicle = vehicles_2026[0] if vehicles_2026 else (vehicles[0] if vehicles else "")

        if default_vehicle:
            self.vehicle_combo.current(vehicles.index(default_vehicle))

        self._last_valid_vehicle = default_vehicle
        self.vehicle_combo.grid(row=3, column=0, columnspan=2, sticky="we", pady=(0, 10))
        self.vehicle_combo.bind("<<ComboboxSelected>>", self._on_vehicle_change)

        if len(vehicles_2026) < len(vehicles):
            ttk.Label(controls, text="(only 2026-spec vehicles are selectable -- DRS removed, X/Z active aero)",
                     wraplength=220, foreground="#888", font=("", 8)).grid(
                row=3, column=0, columnspan=2, sticky="w", pady=(28, 0))

        self.series_var = tk.StringVar(value=series_from_vehicle(default_vehicle) if default_vehicle else "F1_2026")
        ttk.Label(controls, textvariable=tk.StringVar(value="Series (auto-detected):")).grid(
            row=4, column=0, sticky="w")
        ttk.Label(controls, textvariable=self.series_var, font=("", 10, "bold")).grid(
            row=4, column=1, sticky="w")

        ttk.Separator(controls, orient="horizontal").grid(row=5, column=0, columnspan=2, sticky="we", pady=10)

        # --- Track options ---
        ttk.Label(controls, text="Track options", font=("", 11, "bold")).grid(row=6, column=0, sticky="w")

        self.flip_track_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(controls, text="Flip track direction", variable=self.flip_track_var).grid(
            row=7, column=0, columnspan=2, sticky="w")

        ttk.Label(controls, text="Active Aero: Standard X/Z Mode", foreground="#555").grid(
            row=8, column=0, columnspan=2, sticky="w")
        ttk.Label(controls, text="(automatic per corner/straight, FIA 2026 -- DRS removed)",
                 wraplength=220, foreground="#888", font=("", 8)).grid(
            row=9, column=0, columnspan=2, sticky="w")

        ttk.Label(controls, text="Weather grip factor mu (0.4-1.0)").grid(row=10, column=0, columnspan=2, sticky="w",
                                                                           pady=(6, 0))
        self.mu_weather_var = tk.DoubleVar(value=1.0)
        ttk.Scale(controls, from_=0.4, to=1.0, variable=self.mu_weather_var, orient="horizontal").grid(
            row=11, column=0, columnspan=2, sticky="we")
        ttk.Label(controls, textvariable=self._fmt_var(self.mu_weather_var)).grid(row=12, column=0, sticky="w")

        ttk.Separator(controls, orient="horizontal").grid(row=13, column=0, columnspan=2, sticky="we", pady=10)

        # --- Driver options ---
        ttk.Label(controls, text="Driver options", font=("", 11, "bold")).grid(row=14, column=0, sticky="w")

        self.em_strategy_var = tk.StringVar(value="FCFB")
        ttk.Label(controls, text="EM strategy").grid(row=15, column=0, sticky="w", pady=(6, 0))
        ttk.Combobox(controls, textvariable=self.em_strategy_var, values=["FCFB", "LBP", "LS", "NONE"],
                     state="readonly", width=10).grid(row=16, column=0, columnspan=2, sticky="w")

        self.use_lift_coast_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(controls, text="Use lift & coast", variable=self.use_lift_coast_var).grid(
            row=17, column=0, columnspan=2, sticky="w", pady=(6, 0))

        self.use_recuperation_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(controls, text="Use recuperation", variable=self.use_recuperation_var).grid(
            row=18, column=0, columnspan=2, sticky="w")

        ttk.Separator(controls, orient="horizontal").grid(row=19, column=0, columnspan=2, sticky="we", pady=10)

        self.run_button = ttk.Button(controls, text="Run Simulation", command=self._on_run)
        self.run_button.grid(row=20, column=0, columnspan=2, sticky="we", pady=(0, 5))

        ttk.Separator(controls, orient="horizontal").grid(row=21, column=0, columnspan=2, sticky="we", pady=10)

        # --- Rear wing AoA sweep ---
        ttk.Label(controls, text="Rear Wing AoA Sweep", font=("", 11, "bold")).grid(
            row=22, column=0, columnspan=2, sticky="w")
        ttk.Label(controls, text="Finds the best rear wing AoA per track segment (straight/corner) and\n"
                                 "builds a corner-by-corner active-aero schedule. The sweep always uses every\n"
                                 "AoA the selected vehicle's wing map was actually tested at -- no interpolated\n"
                                 "or made-up values are used.",
                 wraplength=220, foreground="#555").grid(row=23, column=0, columnspan=2, sticky="w", pady=(0, 4))

        ttk.Label(controls, text="Tested AoA values (deg):").grid(row=24, column=0, columnspan=2, sticky="w",
                                                                    pady=(4, 0))
        self.aoa_values_var = tk.StringVar(value="(select a vehicle)")
        ttk.Label(controls, textvariable=self.aoa_values_var, wraplength=220, foreground="#555",
                 font=("Courier", 9)).grid(row=25, column=0, columnspan=2, sticky="w")

        self.sweep_button = ttk.Button(controls, text="Run AoA Sweep", command=self._on_run_aero_sweep)
        self.sweep_button.grid(row=26, column=0, columnspan=2, sticky="we", pady=(6, 5))

        self.status_var = tk.StringVar(value="Ready.")
        ttk.Label(controls, textvariable=self.status_var, wraplength=220, foreground="#555").grid(
            row=27, column=0, columnspan=2, sticky="w")

        controls.columnconfigure(0, weight=1)
        controls.columnconfigure(1, weight=1)

        # --- Results area ---
        self.results_notebook = ttk.Notebook(results)
        self.results_notebook.pack(fill=tk.BOTH, expand=True)

        lap_tab = ttk.Frame(self.results_notebook, padding=(10, 10, 0, 0))
        self.results_notebook.add(lap_tab, text="Lap Results")

        self.summary_var = tk.StringVar(value="Select a track and vehicle, then click Run Simulation.")
        ttk.Label(lap_tab, textvariable=self.summary_var, font=("Courier", 11), justify="left").pack(
            anchor="w", pady=(0, 5))

        self.figure = Figure(figsize=(8, 6.5), dpi=100)
        self.canvas = FigureCanvasTkAgg(self.figure, master=lap_tab)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.canvas.mpl_connect("button_press_event", self._on_plot_click)

        sweep_tab = ttk.Frame(self.results_notebook, padding=(10, 10, 0, 0))
        self.results_notebook.add(sweep_tab, text="AoA Sweep")

        sweep_paned = ttk.Panedwindow(sweep_tab, orient=tk.HORIZONTAL)
        sweep_paned.pack(fill=tk.BOTH, expand=True)

        report_frame = ttk.Frame(sweep_paned)
        sweep_paned.add(report_frame, weight=1)

        self.sweep_report_text = tk.Text(report_frame, font=("Courier", 9), width=58, wrap="none")
        self.sweep_report_text.pack(fill=tk.BOTH, expand=True)
        self.sweep_report_text.insert("1.0", "Click 'Run AoA Sweep' to compute a corner-by-corner "
                                            "active-aero schedule.")
        self.sweep_report_text.configure(state="disabled")

        sweep_plot_frame = ttk.Frame(sweep_paned)
        sweep_paned.add(sweep_plot_frame, weight=1)

        self.sweep_figure = Figure(figsize=(6, 6.5), dpi=100)
        self.sweep_canvas = FigureCanvasTkAgg(self.sweep_figure, master=sweep_plot_frame)
        self.sweep_canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.sweep_canvas.mpl_connect("button_press_event", self._on_plot_click)

        energy_tab = ttk.Frame(self.results_notebook, padding=(10, 10, 0, 0))
        self.results_notebook.add(energy_tab, text="Energy Deployment")

        self.energy_summary_var = tk.StringVar(
            value="Run a simulation to see where the battery is deployed/recuperated around the lap.")
        ttk.Label(energy_tab, textvariable=self.energy_summary_var, font=("Courier", 11), justify="left").pack(
            anchor="w", pady=(0, 5))

        self.energy_figure = Figure(figsize=(8, 6.5), dpi=100)
        self.energy_canvas = FigureCanvasTkAgg(self.energy_figure, master=energy_tab)
        self.energy_canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.energy_canvas.mpl_connect("button_press_event", self._on_plot_click)

    def _fmt_var(self, double_var: tk.DoubleVar) -> tk.StringVar:
        s = tk.StringVar()

        def update(*_args):
            s.set("%.2f" % double_var.get())

        double_var.trace_add("write", update)
        update()
        return s

    def _on_vehicle_change(self, _event=None):
        vehicle = self.vehicle_var.get()

        if not is_2026_vehicle(vehicle):
            # only 2026-spec vehicles are supported -- DRS is removed and replaced by X/Z active aero, which
            # only CarHybrid2026 implements. ttk.Combobox can't disable individual dropdown entries, so revert
            # the selection instead and explain why.
            self.vehicle_var.set(self._last_valid_vehicle)
            self.status_var.set(
                "Only 2026-spec vehicles are supported in this build (DRS removed, replaced by X/Z active "
                "aero) -- reverted to %s." % self._last_valid_vehicle)
            return

        self._last_valid_vehicle = vehicle
        self.series_var.set(series_from_vehicle(vehicle))
        self._refresh_aoa_values()

    def _refresh_aoa_values(self):
        """Loads the selected vehicle's rear wing AoA map and updates the sweep controls to reflect exactly the
        AoA values it was tested at (the only values a sweep can legally use, since interpolation is disabled)."""

        vehicle = self.vehicle_var.get()

        if not vehicle:
            self.aoa_table_values = None
            self.aoa_values_var.set("(select a vehicle)")
            return

        try:
            self.aoa_table_values = load_vehicle_aoa_values(vehicle)
            self.aoa_values_var.set(", ".join("%g" % v for v in self.aoa_table_values))
        except Exception as exc:  # noqa: BLE001 - surface any error to the GUI
            self.aoa_table_values = None
            self.aoa_values_var.set("(failed to load: %s)" % exc)

    # --------------------------------------------------------------- run
    def _build_opts(self):
        """Builds the track/solver/driver option dicts shared by both the normal lap run and the AoA sweep."""

        track_opts = {
            "trackname": trackname_from_display(self.track_var.get()),
            "flip_track": self.flip_track_var.get(),
            "mu_weather": self.mu_weather_var.get(),
            "interp_stepsize_des": 5.0,
            "curv_filt_width": 10.0,
            # DRS is unused for 2026 vehicles -- main_laptimesim.build_lap_objects forces these off and applies
            # the Standard X/Z Mode active aero schedule instead. Kept here only because Track still reads the
            # keys.
            "use_drs1": False,
            "use_drs2": False,
            "use_pit": False,
        }

        series = self.series_var.get()

        solver_opts = {
            "vehicle": self.vehicle_var.get(),
            "series": series,
            "limit_braking_weak_side": "FA",
            "v_start": 100.0 / 3.6,
            "find_v_start": True,
            "max_no_em_iters": 5,
            "es_diff_max": 1.0,
        }

        driver_opts = {
            "vel_subtr_corner": 0.5,
            "vel_lim_glob": None,
            "yellow_s1": False,
            "yellow_s2": False,
            "yellow_s3": False,
            "yellow_throttle": 0.3,
            "initial_energy": 4.58e6 if series == "FE" else 4.0e6,
            "em_strategy": self.em_strategy_var.get(),
            "use_recuperation": self.use_recuperation_var.get(),
            "use_lift_coast": self.use_lift_coast_var.get(),
            "lift_coast_dist": 10.0,
        }

        return track_opts, solver_opts, driver_opts

    def _on_run(self):
        if not self.track_var.get() or not self.vehicle_var.get():
            messagebox.showwarning("Missing selection", "Please select both a track and a vehicle.")
            return

        self.run_button.state(["disabled"])
        self.status_var.set("Running simulation... this can take a little while.")

        track_opts, solver_opts, driver_opts = self._build_opts()

        sa_opts = {"use_sa": False, "sa_type": "mass", "range_1": [733.0, 833.0, 5], "range_2": None}

        debug_opts = {
            "use_plot": False,
            "use_debug_plots": False,
            "use_plot_comparison_tph": False,
            "use_print": False,
            "use_print_result": True,
        }

        thread = threading.Thread(
            target=self._run_simulation,
            args=(track_opts, solver_opts, driver_opts, sa_opts, debug_opts),
            daemon=True,
        )
        thread.start()

    def _run_simulation(self, track_opts, solver_opts, driver_opts, sa_opts, debug_opts):
        try:
            lap = main_laptimesim.main(
                track_opts=track_opts,
                solver_opts=solver_opts,
                driver_opts=driver_opts,
                sa_opts=sa_opts,
                debug_opts=debug_opts,
            )
            self.result_queue.put(("ok", lap))
        except Exception as exc:  # noqa: BLE001 - surface any error to the GUI
            self.result_queue.put(("error", exc))

    # --------------------------------------------------------- aero sweep
    def _on_run_aero_sweep(self):
        if not self.track_var.get() or not self.vehicle_var.get():
            messagebox.showwarning("Missing selection", "Please select both a track and a vehicle.")
            return

        if self.aoa_table_values is None or self.aoa_table_values.size < 2:
            messagebox.showwarning("No AoA data",
                                   "The selected vehicle's rear wing AoA map has fewer than 2 tested angles, so "
                                   "no meaningful sweep can be run.")
            return

        self.sweep_button.state(["disabled"])
        self.status_var.set("Running AoA sweep... this can take a little while (one lap per AoA value).")

        track_opts, solver_opts, driver_opts = self._build_opts()

        debug_opts = {
            "use_plot": False,
            "use_debug_plots": False,
            "use_plot_comparison_tph": False,
            "use_print": False,
            "use_print_result": False,
        }

        # sweep exactly the AoA values the vehicle's wing was tested at -- interpolation is disabled everywhere
        # in the simulator, so any other value would raise an error
        aoa_range = self.aoa_table_values

        thread = threading.Thread(
            target=self._run_aero_sweep_worker,
            args=(track_opts, solver_opts, driver_opts, debug_opts, aoa_range),
            daemon=True,
        )
        thread.start()

    def _run_aero_sweep_worker(self, track_opts, solver_opts, driver_opts, debug_opts, aoa_range):
        try:
            data = main_aero_sweep.run_aero_sweep(
                track_opts=track_opts,
                solver_opts=solver_opts,
                driver_opts=driver_opts,
                debug_opts=debug_opts,
                aoa_range=aoa_range,
            )
            data["track_opts"] = track_opts
            data["solver_opts"] = solver_opts
            self.result_queue.put(("aero_ok", data))
        except Exception as exc:  # noqa: BLE001 - surface any error to the GUI
            self.result_queue.put(("aero_error", exc))

    def _poll_queue(self):
        try:
            status, payload = self.result_queue.get_nowait()
        except queue.Empty:
            pass
        else:
            if status == "ok":
                self.run_button.state(["!disabled"])
                self._show_results(payload)
                self.status_var.set("Done.")
            elif status == "error":
                self.run_button.state(["!disabled"])
                self.status_var.set("Failed.")
                messagebox.showerror("Simulation failed", str(payload))
            elif status == "aero_ok":
                self.sweep_button.state(["!disabled"])
                self._show_aero_sweep_results(payload)
                self.status_var.set("AoA sweep done.")
            elif status == "aero_error":
                self.sweep_button.state(["!disabled"])
                self.status_var.set("AoA sweep failed.")
                messagebox.showerror("AoA sweep failed", str(payload))

        self.after(100, self._poll_queue)

    # ----------------------------------------------------------- results
    # ------------------------------------------------------- shared plot infrastructure
    def _draw_xmode_zone_markers(self, ax, track, offset_m=15.0):
        """Draws a dashed red line running alongside the track (offset perpendicular to it, like a real
        F1 track-map graphic's "Straight Mode Zone" marking) for the full length of every contiguous
        X-mode zone, labeled once per zone. Degrades gracefully for pre-2026 vehicles (frontwing_mode is
        uniform there, so no zone -- or one zone covering the whole lap -- is drawn)."""

        modes = track.frontwing_mode
        x = track.raceline[:, 0]
        y = track.raceline[:, 1]
        n = len(x)

        if n < 3:
            return

        is_x = (modes == "X")
        change_idx = np.where(is_x[:-1] != is_x[1:])[0] + 1
        run_bounds = [0] + list(change_idx) + [n]

        for start, end in zip(run_bounds[:-1], run_bounds[1:]):
            if not is_x[start] or end - start < 2:
                continue

            idxs = np.arange(start, end)
            i_prev = np.clip(idxs - 1, 0, n - 1)
            i_next = np.clip(idxs + 1, 0, n - 1)
            tangents = np.column_stack([x[i_next] - x[i_prev], y[i_next] - y[i_prev]])
            norms = np.linalg.norm(tangents, axis=1)
            norms[norms < 1e-9] = 1.0
            tangents = tangents / norms[:, None]
            perp = np.column_stack([-tangents[:, 1], tangents[:, 0]]) * offset_m

            zone_x = x[start:end] + perp[:, 0]
            zone_y = y[start:end] + perp[:, 1]
            ax.plot(zone_x, zone_y, color="red", linewidth=1.6, linestyle=(0, (4, 3)), zorder=5)

            mid = len(zone_x) // 2
            ax.annotate("X-MODE", (zone_x[mid], zone_y[mid]), fontsize=6, color="red",
                       ha="center", va="center", zorder=6,
                       bbox=dict(boxstyle="round,pad=0.1", fc="white", ec="none", alpha=0.7))

    def _clear_plot_registry(self, fig):
        """Drops registry entries belonging to a figure that's about to be cleared and repopulated, so
        stale (destroyed) Axes never linger as dict keys."""

        for ax in list(self._plot_registry):
            if ax.figure is fig:
                del self._plot_registry[ax]

    def _register_plot(self, ax, draw_func, title, *args, **kwargs):
        """Remembers how to redraw this Axes' content (bigger) in a popup -- see _on_plot_click()."""

        self._plot_registry[ax] = (draw_func, title, args, kwargs)

    def _on_plot_click(self, event):
        entry = self._plot_registry.get(event.inaxes)

        if entry is not None:
            draw_func, title, args, kwargs = entry
            self._open_enlarged_popup(draw_func, title, args, kwargs)

    def _open_enlarged_popup(self, draw_func, title, args, kwargs):
        popup = tk.Toplevel(self)
        popup.title(title)
        popup.geometry("900x700")

        fig = Figure(figsize=(9, 7), dpi=100)
        ax = fig.add_subplot(111)
        draw_func(fig, ax, *args, **kwargs)
        fig.tight_layout()

        canvas = FigureCanvasTkAgg(fig, master=popup)
        canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        canvas.draw()

        ttk.Button(popup, text="Close", command=popup.destroy).pack(pady=6)

    # ------------------------------------------------------- lap results tab
    def _draw_speed_trace(self, fig, ax, track, t_lap, vel_kph):
        dists = track.dists_cl[:-1]
        ax.plot(dists, vel_kph, color="tab:blue")
        ax.set_xlabel("distance in m")
        ax.set_ylabel("velocity in km/h")
        ax.set_title("%s | %s (%s) | lap time %.3f s" %
                     (self.track_var.get(), self.vehicle_var.get(), self.series_var.get(), t_lap))
        ax.grid(True, alpha=0.3)

    def _draw_track_map_velocity(self, fig, ax, track, vel_kph):
        x = track.raceline[:, 0]
        y = track.raceline[:, 1]
        sc = ax.scatter(x, y, c=vel_kph[:len(x)], cmap="RdYlGn", s=6)
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("x in m")
        ax.set_ylabel("y in m")
        fig.colorbar(sc, ax=ax, label="velocity in km/h", shrink=0.8)
        self._draw_xmode_zone_markers(ax, track)

    def _show_results(self, lap):
        track = lap.trackobj

        t_lap = lap.t_cl[-1]
        t_s1 = lap.t_cl[track.zone_inds["s12"]]
        t_s2 = lap.t_cl[track.zone_inds["s23"]] - lap.t_cl[track.zone_inds["s12"]]
        t_s3 = lap.t_cl[-1] - lap.t_cl[track.zone_inds["s23"]]
        v_start = lap.vel_cl[0] * 3.6
        v_final = lap.vel_cl[-1] * 3.6

        summary = (
            "Lap time: %.3f s   |   S1: %.3f s   S2: %.3f s   S3: %.3f s\n"
            "Start vel: %.1f km/h   Final vel: %.1f km/h   |   "
            "Fuel: %.2f kg/lap   Energy: %.2f kJ/lap\n"
            "Active aero: Standard X/Z Mode (automatic per corner/straight -- run an AoA Sweep to optimize "
            "further)"
            % (t_lap, t_s1, t_s2, t_s3, v_start, v_final, lap.fuel_cons_cl[-1], lap.e_cons_cl[-1] / 1000.0)
        )
        self.summary_var.set(summary)

        self.figure.clear()
        self._clear_plot_registry(self.figure)

        vel_kph = lap.vel_cl[:-1] * 3.6

        ax_vel = self.figure.add_subplot(211)
        self._draw_speed_trace(self.figure, ax_vel, track, t_lap, vel_kph)
        self._register_plot(ax_vel, self._draw_speed_trace, "Speed Trace", track, t_lap, vel_kph)

        ax_map = self.figure.add_subplot(212)
        self._draw_track_map_velocity(self.figure, ax_map, track, vel_kph)
        self._register_plot(ax_map, self._draw_track_map_velocity, "Track Map (Speed)", track, vel_kph)

        self.figure.tight_layout()
        self.canvas.draw()

        self._show_energy_results(lap)

    # ------------------------------------------------------- energy deployment tab
    def _draw_battery_energy(self, fig, ax, track, es_kj):
        dists = track.dists_cl[:-1]
        ax.plot(dists, es_kj, color="tab:purple")
        ax.set_xlabel("distance in m")
        ax.set_ylabel("battery energy in kJ")
        ax.set_title("Battery energy state", fontsize=9)
        ax.grid(True, alpha=0.3)

    def _draw_deployment_recuperation(self, fig, ax, track, net_power_kw):
        dists = track.dists_cl[:-1]
        ax.axhline(0.0, color="k", linewidth=0.8)
        ax.fill_between(dists, net_power_kw, 0.0, where=(net_power_kw < 0.0),
                        color="tab:red", alpha=0.6, step=None, interpolate=True, label="deploying")
        ax.fill_between(dists, net_power_kw, 0.0, where=(net_power_kw >= 0.0),
                        color="tab:green", alpha=0.6, step=None, interpolate=True, label="recuperating")
        ax.set_xlabel("distance in m")
        ax.set_ylabel("net battery power in kW")
        ax.set_title("Deployment (red) / recuperation (green)", fontsize=9)
        ax.legend(fontsize="small")
        ax.grid(True, alpha=0.3)

    def _draw_track_map_power(self, fig, ax, track, net_power_kw):
        # track map colored by net battery power -- red where the battery is being deployed, green/blue
        # where it is recuperating, so it's visible at a glance which corners/straights draw down vs.
        # refill the battery
        x = track.raceline[:, 0]
        y = track.raceline[:, 1]
        pow_abs_max = float(np.max(np.abs(net_power_kw))) if net_power_kw.size else 1.0
        norm = Normalize(vmin=-pow_abs_max, vmax=pow_abs_max) if pow_abs_max > 0.0 else None
        sc = ax.scatter(x, y, c=net_power_kw[:len(x)], cmap="RdYlGn", norm=norm, s=6)
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("x in m")
        ax.set_ylabel("y in m")
        ax.set_title("Deployment by track position", fontsize=9)
        fig.colorbar(sc, ax=ax, label="net battery power in kW", shrink=0.8)
        self._draw_xmode_zone_markers(ax, track)

    def _draw_em_torque(self, fig, ax, track, m_e_motor):
        dists = track.dists_cl[:-1]
        ax.plot(dists, m_e_motor, color="tab:orange")
        ax.set_xlabel("distance in m")
        ax.set_ylabel("e-motor torque in Nm")
        ax.set_title("E-motor torque command", fontsize=9)
        ax.grid(True, alpha=0.3)

    def _show_energy_results(self, lap):
        track = lap.trackobj

        es_kj = lap.es_cl[:-1] / 1000.0

        # net power into/out of the battery over each step: positive = net recuperation (charging),
        # negative = net deployment (discharging) -- derived directly from the energy-storage state the solver
        # already tracks, so it reflects every recuperation/deployment path the car has (braking regen, MGU-H
        # proxy if present, etc.) without needing to know the specific powertrain's internals
        dt = np.diff(lap.t_cl)
        net_power_kw = np.diff(lap.es_cl) / dt / 1000.0

        es_deltas = np.diff(lap.es_cl)
        e_deployed_kj = -np.sum(es_deltas[es_deltas < 0.0]) / 1000.0
        e_recup_kj = np.sum(es_deltas[es_deltas > 0.0]) / 1000.0

        summary = (
            "Battery energy: start %.0f kJ -> end %.0f kJ   |   Deployed: %.0f kJ   Recuperated: %.0f kJ"
            % (es_kj[0], lap.es_cl[-1] / 1000.0, e_deployed_kj, e_recup_kj)
        )
        self.energy_summary_var.set(summary)

        self.energy_figure.clear()
        self._clear_plot_registry(self.energy_figure)

        ax_es = self.energy_figure.add_subplot(221)
        self._draw_battery_energy(self.energy_figure, ax_es, track, es_kj)
        self._register_plot(ax_es, self._draw_battery_energy, "Battery Energy State", track, es_kj)

        ax_pow = self.energy_figure.add_subplot(222)
        self._draw_deployment_recuperation(self.energy_figure, ax_pow, track, net_power_kw)
        self._register_plot(ax_pow, self._draw_deployment_recuperation, "Deployment / Recuperation",
                           track, net_power_kw)

        ax_map = self.energy_figure.add_subplot(223)
        self._draw_track_map_power(self.energy_figure, ax_map, track, net_power_kw)
        self._register_plot(ax_map, self._draw_track_map_power, "Track Map (Battery Power)",
                           track, net_power_kw)

        ax_torque = self.energy_figure.add_subplot(224)
        self._draw_em_torque(self.energy_figure, ax_torque, track, lap.m_e_motor)
        self._register_plot(ax_torque, self._draw_em_torque, "E-Motor Torque", track, lap.m_e_motor)

        self.energy_figure.tight_layout()
        self.energy_canvas.draw()

    # ------------------------------------------------------- AoA sweep tab
    def _draw_xz_schedule(self, fig, ax, track, title):
        dists = track.dists_cl[:-1]
        ax.plot(dists, track.rearwing_aoa, color="tab:orange")
        ax.set_xlabel("distance in m")
        ax.set_ylabel("AoA in deg")
        ax.set_title(title, fontsize=8)
        ax.grid(True, alpha=0.3)

    def _draw_sweep_speed_trace(self, fig, ax, track, vel_kph):
        dists = track.dists_cl[:-1]
        ax.plot(dists, vel_kph, color="tab:blue")
        ax.set_xlabel("distance in m")
        ax.set_ylabel("speed in km/h")
        ax.set_title("Resulting speed trace", fontsize=8)
        ax.grid(True, alpha=0.3)

    def _draw_track_map_aoa(self, fig, ax, track):
        # track map colored by the scheduled rear wing AoA at each point
        x = track.raceline[:, 0]
        y = track.raceline[:, 1]
        aoa_min = float(np.min(track.rearwing_aoa))
        aoa_max = float(np.max(track.rearwing_aoa))
        norm = None if aoa_min == aoa_max else Normalize(vmin=aoa_min, vmax=aoa_max)
        sc = ax.scatter(x, y, c=track.rearwing_aoa[:len(x)], cmap="coolwarm", norm=norm, s=6)
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("x in m")
        ax.set_ylabel("y in m")
        ax.set_title("AoA schedule by track position", fontsize=8)
        fig.colorbar(sc, ax=ax, label="AoA in deg", shrink=0.8)
        self._draw_xmode_zone_markers(ax, track)

    def _draw_segment_sensitivity(self, fig, ax, segments, trial_log):
        final_pass = max(row["pass"] for row in trial_log)

        for segment in segments:
            rows = [row for row in trial_log if row["segment_id"] == segment["id"] and row["pass"] == final_pass]
            rows.sort(key=lambda row: row["aoa_deg"])
            ax.plot([row["aoa_deg"] for row in rows], [row["t_lap"] for row in rows], linewidth=0.8)

        ax.set_xlabel("AoA in deg")
        ax.set_ylabel("whole-lap time in s")
        ax.set_title("Whole-lap time vs. this segment's AoA (others fixed)", fontsize=8)
        ax.grid(True, alpha=0.3)

    def _show_aero_sweep_results(self, data):
        track = data["track"]
        lap = data["lap"]
        segments = data["segments"]
        trial_log = data["trial_log"]

        report = main_aero_sweep.format_report(data)

        self.sweep_report_text.configure(state="normal")
        self.sweep_report_text.delete("1.0", tk.END)
        self.sweep_report_text.insert("1.0", report)
        self.sweep_report_text.configure(state="disabled")

        self.sweep_figure.clear()
        self._clear_plot_registry(self.sweep_figure)

        vel_kph = lap.vel_cl[:-1] * 3.6
        aoa_title = ("%s | %s\nOptimized %.3f s (Binary X/Z %.3f s, best const. %.3f s)" %
                     (data["track_opts"]["trackname"], data["solver_opts"]["vehicle"],
                      data["t_lap_schedule"], data["t_lap_binary"], data["t_lap_best_const"]))

        ax_aoa = self.sweep_figure.add_subplot(221)
        self._draw_xz_schedule(self.sweep_figure, ax_aoa, track, aoa_title)
        self._register_plot(ax_aoa, self._draw_xz_schedule, "Optimized X/Z Schedule", track, aoa_title)

        ax_vel = self.sweep_figure.add_subplot(222)
        self._draw_sweep_speed_trace(self.sweep_figure, ax_vel, track, vel_kph)
        self._register_plot(ax_vel, self._draw_sweep_speed_trace, "Speed Trace", track, vel_kph)

        ax_map = self.sweep_figure.add_subplot(223)
        self._draw_track_map_aoa(self.sweep_figure, ax_map, track)
        self._register_plot(ax_map, self._draw_track_map_aoa, "Track Map (AoA)", track)

        ax_seg = self.sweep_figure.add_subplot(224)
        self._draw_segment_sensitivity(self.sweep_figure, ax_seg, segments, trial_log)
        self._register_plot(ax_seg, self._draw_segment_sensitivity, "Segment AoA Sensitivity",
                           segments, trial_log)

        self.sweep_figure.tight_layout()
        self.sweep_canvas.draw()

        self.results_notebook.select(1)


def _bring_to_front(app: tk.Tk) -> None:
    """Force the window to the foreground (macOS often opens it behind other apps
    with no error when launched from a terminal)."""
    app.lift()
    app.attributes("-topmost", True)
    app.after(300, lambda: app.attributes("-topmost", False))
    app.focus_force()

    if sys.platform == "darwin":
        try:
            subprocess.run(
                ["osascript", "-e",
                 'tell application "System Events" to set frontmost of '
                 '(first process whose unix id is %d) to true' % os.getpid()],
                check=False,
                capture_output=True,
            )
        except Exception:
            pass


if __name__ == "__main__":
    app = LapTimeSimGUI()
    app.after(100, lambda: _bring_to_front(app))
    app.mainloop()
