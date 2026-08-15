import os
import csv
import numpy as np
import matplotlib.pyplot as plt
import laptimesim
import main_laptimesim

"""
.. description::
Corner-by-corner rear wing AoA sweep: for a given track/vehicle, sweeps a range of rear wing AoA values, finds the
best AoA per track segment (straight/corner) from the resulting lap-time/aero data, assembles those per-segment
choices into one active-aero schedule, and simulates the full lap with that schedule applied. Also reports the
best single whole-lap-constant AoA and the vehicle's default fixed AoA for comparison.
"""


def run_aero_sweep(track_opts: dict, solver_opts: dict, driver_opts: dict, debug_opts: dict, aoa_range,
                   repo_path: str = None) -> dict:
    """
    Pure computation part of the AoA sweep (no printing/plotting/file export, so it can be reused by both the CLI
    entry point below and e.g. a GUI). Returns a dict with everything needed to report/plot the results:
    track, car, driver, lap, segments, results (phase 1 sweep table), best_per_segment (phase 2 schedule table),
    aoa_default, t_lap_default, best_const_aoa, t_lap_best_const, t_lap_schedule.
    """

    if repo_path is None:
        repo_path = os.path.dirname(os.path.abspath(__file__))

    # build track/car/driver/lap instances
    track, car, driver, lap = main_laptimesim.build_lap_objects(track_opts=track_opts,
                                                                solver_opts=solver_opts,
                                                                driver_opts=driver_opts,
                                                                debug_opts=debug_opts,
                                                                repo_path=repo_path)

    aoa_default = car.pars_general["rearwing_aoa_deg_default"]

    # baseline: default fixed AoA
    track.set_aoa_uniform(aoa_default)
    lap.simulate_lap()
    t_lap_default = lap.t_cl[-1]
    lap.reset_lap()

    # phase 1: per-segment AoA sweep
    segments = laptimesim.src.segments.identify_segments(track)
    segments = laptimesim.src.segments.label_segments(segments)

    results = laptimesim.src.segments.sweep_segment_aoa(track=track,
                                                        car=car,
                                                        driver=driver,
                                                        lap=lap,
                                                        segments=segments,
                                                        aoa_range=aoa_range)

    # best single whole-lap-constant AoA (sum of all segment times per AoA == whole lap time)
    t_lap_per_aoa = {}

    for row in results:
        t_lap_per_aoa[row["aoa_deg"]] = t_lap_per_aoa.get(row["aoa_deg"], 0.0) + row["t_seg"]

    best_const_aoa = min(t_lap_per_aoa, key=t_lap_per_aoa.get)
    t_lap_best_const = t_lap_per_aoa[best_const_aoa]

    # phase 2: build and simulate the corner-by-corner schedule
    best_per_segment = laptimesim.src.segments.pick_best_aoa_per_segment(results)
    aoa_by_segment = {row["segment_id"]: row["aoa_deg"] for row in best_per_segment}

    track.set_aoa_schedule(segments, aoa_by_segment)
    lap.simulate_lap()
    t_lap_schedule = lap.t_cl[-1]

    return {"track": track,
           "car": car,
           "driver": driver,
           "lap": lap,
           "segments": segments,
           "results": results,
           "best_per_segment": best_per_segment,
           "aoa_default": aoa_default,
           "t_lap_default": t_lap_default,
           "best_const_aoa": best_const_aoa,
           "t_lap_best_const": t_lap_best_const,
           "t_lap_schedule": t_lap_schedule}


def format_report(data: dict) -> str:
    """Formats the console/GUI-friendly text report (lap time comparison + per-segment schedule table) from the
    dict returned by run_aero_sweep()."""

    lines = []
    lines.append("-" * 70)
    lines.append("Baseline (default fixed AoA = %.1f deg): lap time %.3f s" %
                 (data["aoa_default"], data["t_lap_default"]))
    lines.append("Best single whole-lap-constant AoA: %.1f deg -> lap time %.3f s" %
                 (data["best_const_aoa"], data["t_lap_best_const"]))
    lines.append("-" * 70)
    lines.append("Active-aero schedule: lap time %.3f s" % data["t_lap_schedule"])
    lines.append("  vs. default fixed AoA: %+.3f s" % (data["t_lap_schedule"] - data["t_lap_default"]))
    lines.append("  vs. best constant AoA: %+.3f s" % (data["t_lap_schedule"] - data["t_lap_best_const"]))
    lines.append("-" * 70)
    lines.append("%-22s %10s %10s %8s %8s %10s %8s %8s" %
                 ("segment", "dist_start", "dist_end", "best_aoa", "cz_a_r", "cw_a_r", "bal_f_%", "L/D"))

    for row in data["best_per_segment"]:
        lines.append("%-22s %10.0f %10.0f %8.1f %8.3f %10.3f %8.1f %8.2f" %
                     (row["name"], row["dist_start"], row["dist_end"], row["aoa_deg"],
                      row["cz_a_r"], row["cw_a_r"], row["aero_balance_front_pct"], row["l_over_d"]))

    return "\n".join(lines)


def export_csv(data: dict, output_path: str, trackname: str) -> None:
    """Writes the phase-1 sweep table and the final per-segment schedule table to CSV in output_path."""

    os.makedirs(output_path, exist_ok=True)

    sweep_csv_path = os.path.join(output_path, "aero_sweep_" + trackname.lower() + ".csv")

    with open(sweep_csv_path, "w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(data["results"][0].keys()))
        writer.writeheader()
        writer.writerows(data["results"])

    schedule_csv_path = os.path.join(output_path, "aero_schedule_" + trackname.lower() + ".csv")

    with open(schedule_csv_path, "w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(data["best_per_segment"][0].keys()))
        writer.writeheader()
        writer.writerows(data["best_per_segment"])


def plot_results(data: dict) -> None:
    """Pops up the three matplotlib figures for CLI use (segment time vs. AoA, AoA schedule + speed trace, aero
    balance vs. distance). Not used by the GUI, which embeds its own figure instead."""

    track = data["track"]
    car = data["car"]
    lap = data["lap"]
    segments = data["segments"]
    results = data["results"]

    # segment time vs. AoA, one line per segment
    fig = plt.figure()
    ax = fig.add_subplot(111)

    for segment in segments:
        rows = [row for row in results if row["segment_id"] == segment["id"]]
        rows.sort(key=lambda row: row["aoa_deg"])
        ax.plot([row["aoa_deg"] for row in rows], [row["t_seg"] for row in rows], label=segment["name"])

    ax.set_title("Segment time vs. rear wing AoA")
    ax.set_xlabel("AoA in deg")
    ax.set_ylabel("segment time in s")
    ax.legend(fontsize="small", ncol=2)
    plt.grid()
    plt.show()

    # AoA schedule + resulting speed trace
    fig, (ax1, ax2) = plt.subplots(nrows=2, ncols=1, sharex=True)
    ax1.plot(track.dists_cl[:-1], track.rearwing_aoa)
    ax1.set_ylabel("AoA in deg")
    ax1.set_title("Active-aero AoA schedule and resulting speed trace")
    ax1.grid()

    ax2.plot(track.dists_cl[:-1], lap.vel_cl[:-1] * 3.6)
    ax2.set_xlabel("distance s in m")
    ax2.set_ylabel("speed in km/h")
    ax2.grid()

    plt.show()

    # track map colored by the scheduled rear wing AoA at each point
    fig = plt.figure()
    ax = fig.add_subplot(111)
    x = track.raceline[:, 0]
    y = track.raceline[:, 1]
    aoa_min = float(np.min(track.rearwing_aoa))
    aoa_max = float(np.max(track.rearwing_aoa))
    norm = None if aoa_min == aoa_max else plt.Normalize(vmin=aoa_min, vmax=aoa_max)
    sc = ax.scatter(x, y, c=track.rearwing_aoa[:len(x)], cmap="coolwarm", norm=norm, s=8)
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_title("AoA schedule by track position")
    ax.set_xlabel("x in m")
    ax.set_ylabel("y in m")
    fig.colorbar(sc, ax=ax, label="AoA in deg", shrink=0.8)
    plt.show()

    # aero balance (front %) vs. distance for the chosen schedule
    cz_a_r, _ = laptimesim.src.aero_map.lookup_aero_map(track.rearwing_aoa, car.pars_general["rearwing_aero_map"])
    c_z_a_f = car.pars_general["c_z_a_f"]
    balance_front_pct = 100.0 * c_z_a_f / (c_z_a_f + cz_a_r)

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
