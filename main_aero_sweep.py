import os
import csv
import numpy as np
import matplotlib.pyplot as plt
import laptimesim
import main_laptimesim

"""
.. description::
Corner-by-corner rear wing AoA sweep: for a given track/vehicle, builds an active-aero schedule via
coordinate descent (laptimesim.src.segments.refine_schedule_coordinate_descent) -- every candidate change is
verified by re-simulating the real, complete lap, so the result can never end up slower than where it started.
Also reports the best single whole-lap-constant AoA for comparison, and starts the refinement from there.

Front wing X/Z mode and rear wing AoA are independent: front wing mode is fixed once, at Track construction,
directly from the track's real, fixed X-mode zones (track_pars.ini's "xmode_zones"/track.xmode_zone, see
Track.__init__) and this sweep never reads, seeds from, or writes to it. This sweep only ever touches the
rear wing (track.rearwing_aoa), regardless of where the front wing's X-mode zones are.

Also reports, purely for comparison, what a naive "Binary" rear wing would give -- one that just copies the
front wing's real X-mode zones (lowest tested AoA inside a zone, highest outside, see
segments.build_zone_schedule()). This comparison point is report-only: it is simulated and its lap time is
shown alongside the sweep's result, but it never seeds or constrains the coordinate descent itself.
"""


def run_aero_sweep(track_opts: dict, solver_opts: dict, driver_opts: dict, debug_opts: dict, aoa_range,
                   repo_path: str = None, n_passes: int = 2) -> dict:
    """
    Pure computation part of the AoA sweep (no printing/plotting/file export, so it can be reused by both the CLI
    entry point below and e.g. a GUI). Returns a dict with everything needed to report/plot the results:
    track, car, driver, lap, segments, trial_log (coordinate-descent trial-by-trial log), best_per_segment
    (final per-segment schedule table), aoa_binary_min, aoa_binary_max, t_lap_binary, vel_cl_binary,
    t_cl_binary (the Binary X/Z-mode rear wing's per-point speed/time arrays, kept for trace comparisons --
    e.g. the GUI's Presentation tab -- since the returned track/lap objects otherwise only retain the final
    optimized-schedule run), best_const_aoa, t_lap_best_const, t_lap_schedule.
    """

    if repo_path is None:
        repo_path = os.path.dirname(os.path.abspath(__file__))

    # build track/car/driver/lap instances
    track, car, driver, lap = main_laptimesim.build_lap_objects(track_opts=track_opts,
                                                                solver_opts=solver_opts,
                                                                driver_opts=driver_opts,
                                                                debug_opts=debug_opts,
                                                                repo_path=repo_path)

    segments = laptimesim.src.segments.identify_segments(track)
    segments = laptimesim.src.segments.label_segments(segments)

    # report-only comparison point: a naive rear wing that just copies the front wing's real X-mode zones
    # (see module docstring / segments.build_zone_schedule()) -- simulated and reported, but never fed into
    # the sweep's own starting point or search below
    binary_schedule = laptimesim.src.segments.build_zone_schedule(segments, track.xmode_zone,
                                                                   car.pars_general["rearwing_aero_map"])
    aoa_binary_min = min(binary_schedule.values())
    aoa_binary_max = max(binary_schedule.values())

    track.set_aoa_schedule(segments, binary_schedule)
    lap.simulate_lap()
    t_lap_binary = lap.t_cl[-1]
    vel_cl_binary = lap.vel_cl.copy()
    t_cl_binary = lap.t_cl.copy()
    lap.reset_lap()

    # comparison point: best single whole-lap-constant rear wing AoA (each honestly simulated as one full,
    # uniform lap, front wing X/Z mode fixed throughout at its real X-mode-zone value) -- also the coordinate
    # descent's starting point, so the refined schedule is guaranteed (by construction) to be at least as
    # fast as it
    t_lap_per_aoa = {}

    for aoa in aoa_range:
        track.set_aoa_uniform(aoa)
        lap.simulate_lap()
        t_lap_per_aoa[float(aoa)] = lap.t_cl[-1]
        lap.reset_lap()

    best_const_aoa = min(t_lap_per_aoa, key=t_lap_per_aoa.get)
    t_lap_best_const = t_lap_per_aoa[best_const_aoa]

    initial_schedule = {segment["id"]: best_const_aoa for segment in segments}

    schedule, t_lap_schedule, best_per_segment, trial_log = laptimesim.src.segments.\
        refine_schedule_coordinate_descent(track=track,
                                          car=car,
                                          driver=driver,
                                          lap=lap,
                                          segments=segments,
                                          aoa_range=aoa_range,
                                          initial_schedule=initial_schedule,
                                          n_passes=n_passes)

    return {"track": track,
           "car": car,
           "driver": driver,
           "lap": lap,
           "segments": segments,
           "trial_log": trial_log,
           "best_per_segment": best_per_segment,
           "aoa_binary_min": aoa_binary_min,
           "aoa_binary_max": aoa_binary_max,
           "t_lap_binary": t_lap_binary,
           "vel_cl_binary": vel_cl_binary,
           "t_cl_binary": t_cl_binary,
           "best_const_aoa": best_const_aoa,
           "t_lap_best_const": t_lap_best_const,
           "t_lap_schedule": t_lap_schedule}


def format_report(data: dict) -> str:
    """Formats the console/GUI-friendly text report (lap time comparison + per-segment schedule table) from the
    dict returned by run_aero_sweep()."""

    lines = []
    lines.append("-" * 70)
    lines.append("Binary (X-mode/Z-mode) rear wing (%.1f deg in zone / %.1f deg outside): lap time %.3f s" %
                 (data["aoa_binary_min"], data["aoa_binary_max"], data["t_lap_binary"]))
    lines.append("Best single whole-lap-constant AoA: %.1f deg -> lap time %.3f s" %
                 (data["best_const_aoa"], data["t_lap_best_const"]))
    lines.append("-" * 70)
    lines.append("Optimized per-segment AoA schedule: lap time %.3f s" % data["t_lap_schedule"])
    lines.append("  vs. Binary (X-mode/Z-mode): %+.3f s" % (data["t_lap_schedule"] - data["t_lap_binary"]))
    lines.append("  vs. best constant AoA: %+.3f s" % (data["t_lap_schedule"] - data["t_lap_best_const"]))
    lines.append("-" * 70)
    lines.append("%-22s %10s %10s %8s %8s %8s %10s %8s %8s" %
                 ("segment", "dist_start", "dist_end", "best_aoa", "fw_mode", "cz_a_r", "cw_a_r", "bal_f_%", "L/D"))

    for row in data["best_per_segment"]:
        lines.append("%-22s %10.0f %10.0f %8.1f %8s %8.3f %10.3f %8.1f %8.2f" %
                     (row["name"], row["dist_start"], row["dist_end"], row["aoa_deg"], row["frontwing_mode"],
                      row["cz_a_r"], row["cw_a_r"], row["aero_balance_front_pct"], row["l_over_d"]))

    return "\n".join(lines)


def export_csv(data: dict, output_path: str, trackname: str) -> None:
    """Writes the coordinate-descent trial log and the final per-segment schedule table to CSV in output_path."""

    os.makedirs(output_path, exist_ok=True)

    sweep_csv_path = os.path.join(output_path, "aero_sweep_" + trackname.lower() + ".csv")

    with open(sweep_csv_path, "w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(data["trial_log"][0].keys()))
        writer.writeheader()
        writer.writerows(data["trial_log"])

    schedule_csv_path = os.path.join(output_path, "aero_schedule_" + trackname.lower() + ".csv")

    with open(schedule_csv_path, "w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(data["best_per_segment"][0].keys()))
        writer.writeheader()
        writer.writerows(data["best_per_segment"])


def plot_results(data: dict) -> None:
    """Pops up the three matplotlib figures for CLI use (whole-lap time vs. AoA per segment's final refinement
    pass, AoA schedule + speed trace, aero balance vs. distance). Not used by the GUI, which embeds its own
    figure instead."""

    track = data["track"]
    car = data["car"]
    lap = data["lap"]
    segments = data["segments"]
    trial_log = data["trial_log"]

    # whole-lap time vs. AoA for each segment's *final* refinement pass, one line per segment -- earlier passes
    # are excluded since they were measured before other segments had reached their final values
    fig = plt.figure()
    ax = fig.add_subplot(111)
    final_pass = max(row["pass"] for row in trial_log)

    for segment in segments:
        rows = [row for row in trial_log if row["segment_id"] == segment["id"] and row["pass"] == final_pass]
        rows.sort(key=lambda row: row["aoa_deg"])
        ax.plot([row["aoa_deg"] for row in rows], [row["t_lap"] for row in rows], label=segment["name"])

    ax.set_title("Whole-lap time vs. this segment's rear wing AoA (other segments fixed)")
    ax.set_xlabel("AoA in deg")
    ax.set_ylabel("whole-lap time in s")
    ax.legend(fontsize="small", ncol=2)
    plt.grid()
    plt.show()

    # AoA schedule + resulting speed trace
    fig, (ax1, ax2) = plt.subplots(nrows=2, ncols=1, sharex=True)
    ax1.plot(track.dists_cl[:-1], track.rearwing_aoa)
    ax1.set_ylabel("AoA in deg")
    ax1.set_title("Optimized X/Z Schedule (rear wing AoA) and resulting speed trace")
    ax1.grid()

    ax2.plot(track.dists_cl[:-1], lap.vel_cl[:-1] * 3.6)
    ax2.set_xlabel("distance s in m")
    ax2.set_ylabel("speed in km/h")
    ax2.grid()

    plt.show()

    # track map with X-mode zones highlighted -- reporting is driven solely by frontwing_mode (the actual X/Z
    # designation), never by the rear wing's AoA value, and only X-mode is drawn (matching the real 2026 track
    # map graphics, which mark where Straight Mode is active, not a continuous AoA gradient); Z-mode is simply
    # "everywhere else" and isn't rendered
    fig = plt.figure()
    ax = fig.add_subplot(111)
    x = track.raceline[:, 0]
    y = track.raceline[:, 1]
    is_x = track.frontwing_mode == "X"

    ax.plot(x, y, color="lightgray", linewidth=2.0, zorder=1)
    ax.scatter(x[is_x], y[is_x], color="tab:green", s=8, zorder=2, label="X-mode")
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_title("X-mode zones by track position")
    ax.set_xlabel("x in m")
    ax.set_ylabel("y in m")
    ax.legend(loc="upper right")
    plt.show()

    # aero balance (front %) vs. distance for the chosen schedule -- front downforce now varies with
    # frontwing_mode (X/Z), so it's looked up per point rather than assumed to be the fixed X-mode baseline
    cz_a_r, _ = laptimesim.src.aero_map.lookup_aero_map(track.rearwing_aoa, car.pars_general["rearwing_aero_map"])
    cz_a_f = np.array([car.get_frontwing_aero(mode)[0] for mode in track.frontwing_mode])
    balance_front_pct = 100.0 * cz_a_f / (cz_a_f + cz_a_r)

    fig = plt.figure()
    ax = fig.add_subplot(111)
    ax.plot(track.dists_cl[:-1], balance_front_pct)
    ax.set_title("Front/rear aero balance (front share of downforce)")
    ax.set_xlabel("distance s in m")
    ax.set_ylabel("front downforce share in %")
    plt.grid()
    plt.show()


def main(track_opts: dict, solver_opts: dict, driver_opts: dict, debug_opts: dict, aoa_range) -> None:
    repo_path = os.path.dirname(os.path.abspath(__file__))

    data = run_aero_sweep(track_opts=track_opts,
                          solver_opts=solver_opts,
                          driver_opts=driver_opts,
                          debug_opts=debug_opts,
                          aoa_range=aoa_range,
                          repo_path=repo_path)

    print(format_report(data))

    output_path = os.path.join(repo_path, "laptimesim", "output", "aero_sweep")
    export_csv(data, output_path, track_opts["trackname"])

    if debug_opts["use_plot"]:
        plot_results(data)

    data["lap"].reset_lap()


# ----------------------------------------------------------------------------------------------------------------------
# MAIN FUNCTION CALL ---------------------------------------------------------------------------------------------------
# ----------------------------------------------------------------------------------------------------------------------

if __name__ == '__main__':
    track_opts_ = {"trackname": "Spa",
                  "flip_track": False,
                  "mu_weather": 1.0,
                  "interp_stepsize_des": 5.0,
                  "curv_filt_width": 10.0,
                  "use_drs1": True,
                  "use_drs2": True,
                  "use_pit": False}

    solver_opts_ = {"vehicle": "F1_SPA_2025.ini",
                   "series": "F1",
                   "limit_braking_weak_side": 'FA',
                   "v_start": 100.0 / 3.6,
                   "find_v_start": True,
                   "max_no_em_iters": 5,
                   "es_diff_max": 1.0}

    driver_opts_ = {"vel_subtr_corner": 0.5,
                   "vel_lim_glob": None,
                   "yellow_s1": False,
                   "yellow_s2": False,
                   "yellow_s3": False,
                   "yellow_throttle": 0.3,
                   "initial_energy": 4.0e6,
                   "em_strategy": "FCFB",
                   "use_recuperation": True,
                   "use_lift_coast": False,
                   "lift_coast_dist": 10.0}

    debug_opts_ = {"use_plot": True,
                  "use_debug_plots": False,
                  "use_plot_comparison_tph": False,
                  "use_print": False,
                  "use_print_result": False}

    aoa_range_ = np.linspace(-10.0, 15.0, 6)  # deg, matches the placeholder aero map's AoA range

    main(track_opts=track_opts_,
        solver_opts=solver_opts_,
        driver_opts=driver_opts_,
        debug_opts=debug_opts_,
        aoa_range=aoa_range_)
