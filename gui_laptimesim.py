"""
Simple desktop GUI (Tkinter) for the laptimesim lap time simulator.

Lets you pick a track and a vehicle, tweak the most common options, run the
simulation, and view the results (lap time, sector times, velocity profile,
and a track map colored by speed) without touching the console.

Run with:
    python3 gui_laptimesim.py
"""

import math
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


def list_tracks() -> list:
    names = set()
    for fname in os.listdir(TRACKS_PATH):
        if fname.endswith(".csv"):
            name = fname[:-4]
            if name.endswith("_pit"):
                name = name[:-4]
            names.add(name)
    return sorted(names)


def load_track_pars() -> dict:
    """Reads track_pars.ini and returns {trackname: {..., drs1_act, drs1_deact, drs2_act, drs2_deact, ...}}."""

    parser = configparser.ConfigParser()
    parser.read(TRACK_PARS_PATH)
    return json.loads(parser.get("TRACK_PARS", "track_pars"))


def track_has_drs_zone(track_pars_entry: dict, zone: int) -> bool:
    """A DRS zone only actually exists for a track if both its activation and deactivation distances are
    set to something other than the 0.0/0.0 placeholder used for tracks with no DRS (see track_pars.ini's
    own comment: 'set 0.0 if there is no DRS, e.g. in FE')."""

    act = track_pars_entry.get("drs%d_act" % zone, 0.0)
    deact = track_pars_entry.get("drs%d_deact" % zone, 0.0)
    return not (math.isclose(act, 0.0) and math.isclose(deact, 0.0))


def list_vehicles() -> list:
    return sorted(f for f in os.listdir(VEHICLES_PATH) if f.endswith(".ini"))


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
        self.track_pars = load_track_pars()
        self._build_widgets()
        self._refresh_aoa_values()
        self._on_track_change()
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
        ttk.Label(controls, text="Track", font=("", 11, "bold")).grid(row=0, column=0, sticky="w", pady=(0, 2))
        self.track_var = tk.StringVar()
        tracks = list_tracks()
        self.track_combo = ttk.Combobox(controls, textvariable=self.track_var, values=tracks,
                                         state="readonly", width=28)
        if tracks:
            self.track_combo.current(tracks.index("Shanghai") if "Shanghai" in tracks else 0)
        self.track_combo.grid(row=1, column=0, columnspan=2, sticky="we", pady=(0, 10))
        self.track_combo.bind("<<ComboboxSelected>>", self._on_track_change)

        ttk.Label(controls, text="Vehicle", font=("", 11, "bold")).grid(row=2, column=0, sticky="w", pady=(0, 2))
        self.vehicle_var = tk.StringVar()
        vehicles = list_vehicles()
        self.vehicle_combo = ttk.Combobox(controls, textvariable=self.vehicle_var, values=vehicles,
                                           state="readonly", width=28)
        if vehicles:
            self.vehicle_combo.current(0)
        self.vehicle_combo.grid(row=3, column=0, columnspan=2, sticky="we", pady=(0, 10))
        self.vehicle_combo.bind("<<ComboboxSelected>>", self._on_vehicle_change)

        self.series_var = tk.StringVar(value=series_from_vehicle(vehicles[0]) if vehicles else "F1")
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

        self.use_drs1_var = tk.BooleanVar(value=True)
        self.use_drs1_check = ttk.Checkbutton(controls, text="Use DRS zone 1", variable=self.use_drs1_var)
        self.use_drs1_check.grid(row=8, column=0, columnspan=2, sticky="w")

        self.use_drs2_var = tk.BooleanVar(value=True)
        self.use_drs2_check = ttk.Checkbutton(controls, text="Use DRS zone 2", variable=self.use_drs2_var)
        self.use_drs2_check.grid(row=9, column=0, columnspan=2, sticky="w")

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

        energy_tab = ttk.Frame(self.results_notebook, padding=(10, 10, 0, 0))
        self.results_notebook.add(energy_tab, text="Energy Deployment")

        self.energy_summary_var = tk.StringVar(
            value="Run a simulation to see where the battery is deployed/recuperated around the lap.")
        ttk.Label(energy_tab, textvariable=self.energy_summary_var, font=("Courier", 11), justify="left").pack(
            anchor="w", pady=(0, 5))

        self.energy_figure = Figure(figsize=(8, 6.5), dpi=100)
        self.energy_canvas = FigureCanvasTkAgg(self.energy_figure, master=energy_tab)
        self.energy_canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    def _fmt_var(self, double_var: tk.DoubleVar) -> tk.StringVar:
        s = tk.StringVar()

        def update(*_args):
            s.set("%.2f" % double_var.get())

        double_var.trace_add("write", update)
        update()
        return s

    def _on_vehicle_change(self, _event=None):
        self.series_var.set(series_from_vehicle(self.vehicle_var.get()))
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

    def _on_track_change(self, _event=None):
        """Greys out the "Use DRS zone 1/2" checkboxes when the selected track has no DRS zone defined in
        track_pars.ini (drs*_act/drs*_deact both 0.0), since ticking them would do nothing but print a
        console warning -- see track.py's __get_zone_bounds()."""

        track_pars_entry = self.track_pars.get(self.track_var.get(), {})

        for zone, var, check in ((1, self.use_drs1_var, self.use_drs1_check),
                                 (2, self.use_drs2_var, self.use_drs2_check)):
            if track_has_drs_zone(track_pars_entry, zone):
                if check.instate(["disabled"]):
                    var.set(True)  # re-entering a DRS-capable track restores the default-on state
                check.state(["!disabled"])
            else:
                var.set(False)
                check.state(["disabled"])

    # --------------------------------------------------------------- run
    def _build_opts(self):
        """Builds the track/solver/driver option dicts shared by both the normal lap run and the AoA sweep."""

        track_opts = {
            "trackname": self.track_var.get(),
            "flip_track": self.flip_track_var.get(),
            "mu_weather": self.mu_weather_var.get(),
            "interp_stepsize_des": 5.0,
            "curv_filt_width": 10.0,
            "use_drs1": self.use_drs1_var.get(),
            "use_drs2": self.use_drs2_var.get(),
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
            "Fuel: %.2f kg/lap   Energy: %.2f kJ/lap"
            % (t_lap, t_s1, t_s2, t_s3, v_start, v_final, lap.fuel_cons_cl[-1], lap.e_cons_cl[-1] / 1000.0)
        )
        self.summary_var.set(summary)

        self.figure.clear()

        dists = track.dists_cl[:-1]
        vel_kph = lap.vel_cl[:-1] * 3.6

        ax_vel = self.figure.add_subplot(211)
        ax_vel.plot(dists, vel_kph, color="tab:blue")
        ax_vel.set_xlabel("distance in m")
        ax_vel.set_ylabel("velocity in km/h")
        ax_vel.set_title("%s | %s (%s) | lap time %.3f s" %
                          (self.track_var.get(), self.vehicle_var.get(), self.series_var.get(), t_lap))
        ax_vel.grid(True, alpha=0.3)

        ax_map = self.figure.add_subplot(212)
        x = track.raceline[:, 0]
        y = track.raceline[:, 1]
        sc = ax_map.scatter(x, y, c=vel_kph[:len(x)], cmap="RdYlGn", s=6)
        ax_map.set_aspect("equal", adjustable="datalim")
        ax_map.set_xlabel("x in m")
        ax_map.set_ylabel("y in m")
        self.figure.colorbar(sc, ax=ax_map, label="velocity in km/h", shrink=0.8)

        self.figure.tight_layout()
        self.canvas.draw()

        self._show_energy_results(lap)

    def _show_energy_results(self, lap):
        track = lap.trackobj

        dists = track.dists_cl[:-1]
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

        ax_es = self.energy_figure.add_subplot(221)
        ax_es.plot(dists, es_kj, color="tab:purple")
        ax_es.set_xlabel("distance in m")
        ax_es.set_ylabel("battery energy in kJ")
        ax_es.set_title("Battery energy state", fontsize=9)
        ax_es.grid(True, alpha=0.3)

        ax_pow = self.energy_figure.add_subplot(222)
        ax_pow.axhline(0.0, color="k", linewidth=0.8)
        ax_pow.fill_between(dists, net_power_kw, 0.0, where=(net_power_kw < 0.0),
                            color="tab:red", alpha=0.6, step=None, interpolate=True, label="deploying")
        ax_pow.fill_between(dists, net_power_kw, 0.0, where=(net_power_kw >= 0.0),
                            color="tab:green", alpha=0.6, step=None, interpolate=True, label="recuperating")
        ax_pow.set_xlabel("distance in m")
        ax_pow.set_ylabel("net battery power in kW")
        ax_pow.set_title("Deployment (red) / recuperation (green)", fontsize=9)
        ax_pow.legend(fontsize="small")
        ax_pow.grid(True, alpha=0.3)

        # track map colored by net battery power -- red where the battery is being deployed, green/blue where
        # it is recuperating, so it's visible at a glance which corners/straights draw down vs. refill the battery
        ax_map = self.energy_figure.add_subplot(223)
        x = track.raceline[:, 0]
        y = track.raceline[:, 1]
        pow_abs_max = float(np.max(np.abs(net_power_kw))) if net_power_kw.size else 1.0
        norm = Normalize(vmin=-pow_abs_max, vmax=pow_abs_max) if pow_abs_max > 0.0 else None
        sc = ax_map.scatter(x, y, c=net_power_kw[:len(x)], cmap="RdYlGn", norm=norm, s=6)
        ax_map.set_aspect("equal", adjustable="datalim")
        ax_map.set_xlabel("x in m")
        ax_map.set_ylabel("y in m")
        ax_map.set_title("Deployment by track position", fontsize=9)
        self.energy_figure.colorbar(sc, ax=ax_map, label="net battery power in kW", shrink=0.8)

        ax_torque = self.energy_figure.add_subplot(224)
        ax_torque.plot(dists, lap.m_e_motor, color="tab:orange")
        ax_torque.set_xlabel("distance in m")
        ax_torque.set_ylabel("e-motor torque in Nm")
        ax_torque.set_title("E-motor torque command", fontsize=9)
        ax_torque.grid(True, alpha=0.3)

        self.energy_figure.tight_layout()
        self.energy_canvas.draw()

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

        dists = track.dists_cl[:-1]

        ax_aoa = self.sweep_figure.add_subplot(221)
        ax_aoa.plot(dists, track.rearwing_aoa, color="tab:orange")
        ax_aoa.set_xlabel("distance in m")
        ax_aoa.set_ylabel("AoA in deg")
        ax_aoa.set_title("%s | %s\nschedule %.3f s (binary %.3f s, best const. %.3f s)" %
                         (data["track_opts"]["trackname"], data["solver_opts"]["vehicle"],
                          data["t_lap_schedule"], data["t_lap_binary"], data["t_lap_best_const"]),
                         fontsize=8)
        ax_aoa.grid(True, alpha=0.3)

        ax_vel = self.sweep_figure.add_subplot(222)
        ax_vel.plot(dists, lap.vel_cl[:-1] * 3.6, color="tab:blue")
        ax_vel.set_xlabel("distance in m")
        ax_vel.set_ylabel("speed in km/h")
        ax_vel.set_title("Resulting speed trace", fontsize=8)
        ax_vel.grid(True, alpha=0.3)

        # track map colored by the scheduled rear wing AoA at each point
        ax_map = self.sweep_figure.add_subplot(223)
        x = track.raceline[:, 0]
        y = track.raceline[:, 1]
        aoa_min = float(np.min(track.rearwing_aoa))
        aoa_max = float(np.max(track.rearwing_aoa))
        norm = None if aoa_min == aoa_max else Normalize(vmin=aoa_min, vmax=aoa_max)
        sc = ax_map.scatter(x, y, c=track.rearwing_aoa[:len(x)], cmap="coolwarm", norm=norm, s=6)
        ax_map.set_aspect("equal", adjustable="datalim")
        ax_map.set_xlabel("x in m")
        ax_map.set_ylabel("y in m")
        ax_map.set_title("AoA schedule by track position", fontsize=8)
        self.sweep_figure.colorbar(sc, ax=ax_map, label="AoA in deg", shrink=0.8)

        ax_seg = self.sweep_figure.add_subplot(224)
        final_pass = max(row["pass"] for row in trial_log)

        for segment in segments:
            rows = [row for row in trial_log if row["segment_id"] == segment["id"] and row["pass"] == final_pass]
            rows.sort(key=lambda row: row["aoa_deg"])
            ax_seg.plot([row["aoa_deg"] for row in rows], [row["t_lap"] for row in rows], linewidth=0.8)

        ax_seg.set_xlabel("AoA in deg")
        ax_seg.set_ylabel("whole-lap time in s")
        ax_seg.set_title("Whole-lap time vs. this segment's AoA (others fixed)", fontsize=8)
        ax_seg.grid(True, alpha=0.3)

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
