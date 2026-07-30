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
from tkinter import ttk, messagebox

import numpy as np
import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from matplotlib.colors import Normalize

import main_laptimesim
import main_aero_sweep

REPO_PATH = os.path.dirname(os.path.abspath(__file__))
TRACKS_PATH = os.path.join(REPO_PATH, "laptimesim", "input", "tracks", "racelines")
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


def list_vehicles() -> list:
    return sorted(f for f in os.listdir(VEHICLES_PATH) if f.endswith(".ini"))


def series_from_vehicle(vehicle_filename: str) -> str:
    return "FE" if vehicle_filename.upper().startswith("FE") else "F1"


class LapTimeSimGUI(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Lap Time Simulator")
        self.geometry("1200x750")

        self.result_queue = queue.Queue()
        self._build_widgets()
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
        ttk.Checkbutton(controls, text="Use DRS zone 1", variable=self.use_drs1_var).grid(
            row=8, column=0, columnspan=2, sticky="w")

        self.use_drs2_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(controls, text="Use DRS zone 2", variable=self.use_drs2_var).grid(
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
                                 "builds a corner-by-corner active-aero schedule.",
                 wraplength=220, foreground="#555").grid(row=23, column=0, columnspan=2, sticky="w", pady=(0, 4))

        ttk.Label(controls, text="AoA min (deg)").grid(row=24, column=0, sticky="w")
        self.aoa_min_var = tk.DoubleVar(value=-10.0)
        ttk.Entry(controls, textvariable=self.aoa_min_var, width=8).grid(row=24, column=1, sticky="w")

        ttk.Label(controls, text="AoA max (deg)").grid(row=25, column=0, sticky="w")
        self.aoa_max_var = tk.DoubleVar(value=15.0)
        ttk.Entry(controls, textvariable=self.aoa_max_var, width=8).grid(row=25, column=1, sticky="w")

        ttk.Label(controls, text="AoA steps").grid(row=26, column=0, sticky="w")
        self.aoa_steps_var = tk.IntVar(value=6)
        ttk.Entry(controls, textvariable=self.aoa_steps_var, width=8).grid(row=26, column=1, sticky="w")

        self.sweep_button = ttk.Button(controls, text="Run AoA Sweep", command=self._on_run_aero_sweep)
        self.sweep_button.grid(row=27, column=0, columnspan=2, sticky="we", pady=(6, 5))

        self.status_var = tk.StringVar(value="Ready.")
        ttk.Label(controls, textvariable=self.status_var, wraplength=220, foreground="#555").grid(
            row=28, column=0, columnspan=2, sticky="w")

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

    def _fmt_var(self, double_var: tk.DoubleVar) -> tk.StringVar:
        s = tk.StringVar()

        def update(*_args):
            s.set("%.2f" % double_var.get())

        double_var.trace_add("write", update)
        update()
        return s

    def _on_vehicle_change(self, _event=None):
        self.series_var.set(series_from_vehicle(self.vehicle_var.get()))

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
            "initial_energy": 4.0e6 if series == "F1" else 4.58e6,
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

        aoa_min = self.aoa_min_var.get()
        aoa_max = self.aoa_max_var.get()
        aoa_steps = self.aoa_steps_var.get()

        if aoa_steps < 2 or aoa_min >= aoa_max:
            messagebox.showwarning("Invalid AoA range",
                                   "AoA min must be less than AoA max, and steps must be at least 2.")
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

        aoa_range = np.linspace(aoa_min, aoa_max, aoa_steps)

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

    def _show_aero_sweep_results(self, data):
        track = data["track"]
        lap = data["lap"]
        segments = data["segments"]
        results = data["results"]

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
        ax_aoa.set_title("%s | %s\nschedule %.3f s (default %.3f s, best const. %.3f s)" %
                         (data["track_opts"]["trackname"], data["solver_opts"]["vehicle"],
                          data["t_lap_schedule"], data["t_lap_default"], data["t_lap_best_const"]),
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

        for segment in segments:
            rows = [row for row in results if row["segment_id"] == segment["id"]]
            rows.sort(key=lambda row: row["aoa_deg"])
            ax_seg.plot([row["aoa_deg"] for row in rows], [row["t_seg"] for row in rows], linewidth=0.8)

        ax_seg.set_xlabel("AoA in deg")
        ax_seg.set_ylabel("segment time in s")
        ax_seg.set_title("Segment time vs. AoA (one line per segment)", fontsize=8)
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
