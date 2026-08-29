import numpy as np
from laptimesim.src import aero_map


def identify_segments(trackobj, kappa_thresh: float = 0.002, min_len_m: float = 150.0,
                      kappa_hairpin_thresh: float = 0.01) -> list:
    """
    Splits the track into "corner"/"straight" segments based on the existing curvature array
    (trackobj.kappa). Every point is classified by whether its absolute curvature exceeds
    kappa_thresh, consecutive points with the same classification are merged into one segment, and
    segments shorter than min_len_m are merged into a neighboring segment (to avoid tiny
    noise-driven slivers) -- *unless* that short segment is a genuine hairpin (see kappa_hairpin_thresh
    below), which is never folded away regardless of length. Returns a list of dicts, each with "id",
    "label" ("corner"/"straight"), "ind_start", "ind_end" (indices into trackobj's arrays, e.g.
    dists_cl/kappa/vel_cl), and "dist_start"/"dist_end" in meters.

    This is not used to *place* X-mode zones -- those come from the track's real, fixed
    pars_track["xmode_zones"] data, resolved once at Track construction (see Track.__init__ /
    Track.frontwing_mode) -- it only discretizes the lap into segments for
    refine_schedule_coordinate_descent() (the rear wing AoA sweep) and for reporting. The AoA sweep is a
    separate what-if tool with no knowledge of or effect on the real X-mode zones. Defaults (min_len_m=150m,
    kappa_hairpin_thresh=0.01) are kept broadly sensible for that purpose but are no longer tuned against
    real zone counts, since zone placement isn't guessed anymore.

    kappa_hairpin_thresh is a correctness guard, not a tuning knob: without it, a genuinely tight hairpin
    (e.g. Spa's La Source, Suzuka's final hairpin) that happens to be shorter than min_len_m gets silently
    folded into whichever segment precedes it -- *keeping the predecessor's label* -- so a fast straight
    followed by a brief hairpin becomes one long segment still labeled "straight", with the hairpin's
    hard-cornering points hidden inside it. Radius 100m (kappa 0.01) is comfortably inside genuine hairpin
    territory and well above the mild sweeping curves (125m+ radius) that legitimately belong folded into
    a fast straight, so this guard only ever preserves real hard corners, not gentle ones.
    """

    kappa = trackobj.kappa
    dists_cl = trackobj.dists_cl
    no_points = trackobj.no_points

    is_corner = np.abs(kappa) > kappa_thresh

    # run-length encode into raw segments
    raw_segments = []
    start = 0

    for i in range(1, no_points):
        if is_corner[i] != is_corner[start]:
            raw_segments.append([start, i, "corner" if is_corner[start] else "straight"])
            start = i

    raw_segments.append([start, no_points, "corner" if is_corner[start] else "straight"])

    def _is_hairpin(seg: list) -> bool:
        return seg[2] == "corner" and np.max(np.abs(kappa[seg[0]:seg[1]])) >= kappa_hairpin_thresh

    # merge segments shorter than min_len_m into the previous one (keeping the previous segment's label) --
    # unless the short segment is itself a hairpin, which must never be absorbed and hidden
    merged = [raw_segments[0]]

    for seg in raw_segments[1:]:
        length_m = dists_cl[seg[1]] - dists_cl[seg[0]]

        if length_m < min_len_m and not _is_hairpin(seg):
            merged[-1][1] = seg[1]
        else:
            merged.append(seg)

    # if the very first segment ended up too short, fold it into the following one (unless it's a hairpin)
    if (len(merged) > 1 and dists_cl[merged[0][1]] - dists_cl[merged[0][0]] < min_len_m
            and not _is_hairpin(merged[0])):
        merged[1][0] = merged[0][0]
        merged.pop(0)

    segments = []

    for seg_id, (ind_start, ind_end, label) in enumerate(merged):
        segments.append({"id": seg_id,
                         "label": label,
                         "ind_start": ind_start,
                         "ind_end": ind_end,
                         "dist_start": float(dists_cl[ind_start]),
                         "dist_end": float(dists_cl[ind_end])})

    return segments


def label_segments(segments: list, name_overrides: dict = None) -> list:
    """Assigns a readable "name" to every segment (e.g. "Corner @ 540m"), used only for reporting.
    name_overrides maps a distance in meters to a custom name (e.g. {540.0: "La Source"}) -> the
    segment whose dist_start is closest to that distance gets that name instead."""

    for segment in segments:
        segment["name"] = "%s @ %.0fm" % (segment["label"].capitalize(), segment["dist_start"])

    if name_overrides:
        for dist, name in name_overrides.items():
            nearest = min(segments, key=lambda s: abs(s["dist_start"] - dist))
            nearest["name"] = name

    return segments


def build_zone_schedule(segments: list, xmode_zone: np.ndarray, rearwing_aero_map: dict) -> dict:
    """
    Builds a two-position REAR WING schedule that mirrors the front wing's real, fixed X-mode zones (see
    Track.frontwing_mode): a segment gets the map's lowest tested AoA if the majority of its points fall
    inside xmode_zone, the map's highest tested AoA otherwise. This is a report-only comparison point (the
    "Binary X-mode/Z-mode" line in main_aero_sweep.format_report()) showing what lap time a naive rear wing
    that simply copies the front wing's zones would give -- it is never used to seed or constrain the actual
    AoA sweep (refine_schedule_coordinate_descent()), which remains fully independent of the X-mode zones.
    Returns {segment_id: aoa_deg}, suitable for Track.set_aoa_schedule().
    """

    aoa_min = float(np.min(rearwing_aero_map["aoa_deg"]))
    aoa_max = float(np.max(rearwing_aero_map["aoa_deg"]))

    schedule = {}

    for segment in segments:
        zone_frac = float(np.mean(xmode_zone[segment["ind_start"]:segment["ind_end"]]))
        schedule[segment["id"]] = aoa_min if zone_frac >= 0.5 else aoa_max

    return schedule


def _segment_aero_row(segment: dict, aoa: float, car, frontwing_mode: str) -> dict:
    """Builds the aero-number columns (cz_a_r, cw_a_r, front wing X/Z mode, aero balance, L/D) reported for a
    segment at a given rear wing AoA, shared by the final per-segment report table. frontwing_mode is read
    directly from the track's fixed X-mode zones (track.frontwing_mode) -- it is never derived from the rear
    wing's AoA, since the two wings are independent (the rear wing sweep has no effect on X-mode placement)."""

    c_z_a_f, c_w_a_f = car.get_frontwing_aero(frontwing_mode)
    c_w_a_body = car.pars_general["c_w_a_body"]

    cz_a_r, cw_a_r = aero_map.lookup_aero_map(aoa, car.pars_general["rearwing_aero_map"])
    total_cl = c_z_a_f + cz_a_r
    total_cd = c_w_a_body + c_w_a_f + cw_a_r

    return {"segment_id": segment["id"],
           "label": segment["label"],
           "name": segment.get("name", segment["label"]),
           "dist_start": segment["dist_start"],
           "dist_end": segment["dist_end"],
           "aoa_deg": float(aoa),
           "frontwing_mode": frontwing_mode,
           "cz_a_r": float(cz_a_r),
           "cw_a_r": float(cw_a_r),
           "aero_balance_front_pct": float(100.0 * c_z_a_f / total_cl),
           "l_over_d": float(total_cl / total_cd)}


def refine_schedule_coordinate_descent(track, car, driver, lap, segments: list, aoa_range,
                                       initial_schedule: dict, n_passes: int = 2) -> tuple:
    """
    Builds a rear wing AoA schedule by coordinate descent, starting from initial_schedule (e.g. a uniform
    schedule at the best whole-lap-constant AoA). For each segment in turn, tries every candidate AoA in
    aoa_range while holding every other segment fixed at its current value, measuring each trial by
    re-simulating the REAL, complete lap (never an isolated per-segment estimate) -- then keeps the
    change only if it actually lowers the true total lap time. Only ever touches the rear wing
    (track.rearwing_aoa via Track.set_aoa_schedule()) -- front wing X/Z mode is fixed from the track's real
    X-mode zones and is completely unaffected by this sweep; the two wings are independent.

    This directly fixes a real flaw the previous per-segment sweep had: measuring each segment's time
    with the *rest of the lap* held at that same single AoA (not at its actual neighbours in the final
    schedule) meant "best in isolation" did not necessarily mean "best once assembled" -- entry speed
    into a segment depends on how the previous segment was actually driven, and braking for a corner
    often starts inside the preceding straight, so segments are not independent. Because every change
    here is verified on the real, complete lap and a change is only ever kept when it truly helps, the
    result can never be slower than initial_schedule -- only equal or faster.

    Returns (schedule, t_lap, per_segment_rows, trial_log):
    - schedule: {segment_id: aoa_deg}, the refined schedule
    - t_lap: the real lap time achieved with that schedule
    - per_segment_rows: one row per segment (final AoA + aero numbers) for reporting
    - trial_log: one row per (segment, candidate AoA) trial actually simulated, each carrying the real
      whole-lap time that trial produced -- for the "AoA sensitivity" plot/export
    """

    schedule = dict(initial_schedule)

    track.set_aoa_schedule(segments, schedule)
    lap.simulate_lap()
    t_lap_current = lap.t_cl[-1]
    lap.reset_lap()

    trial_log = []

    for pass_no in range(n_passes):
        improved_this_pass = False

        for segment in segments:
            seg_id = segment["id"]
            current_aoa = schedule[seg_id]
            best_aoa = current_aoa
            best_t_lap = t_lap_current

            for aoa in aoa_range:
                aoa = float(aoa)

                if aoa == current_aoa:
                    # already known -- this is exactly today's schedule, no need to re-simulate
                    trial_t_lap = t_lap_current
                else:
                    schedule[seg_id] = aoa
                    track.set_aoa_schedule(segments, schedule)
                    lap.simulate_lap()
                    trial_t_lap = lap.t_cl[-1]
                    lap.reset_lap()

                trial_log.append({"segment_id": seg_id,
                                  "label": segment["label"],
                                  "name": segment.get("name", segment["label"]),
                                  "dist_start": segment["dist_start"],
                                  "dist_end": segment["dist_end"],
                                  "aoa_deg": aoa,
                                  "t_lap": float(trial_t_lap),
                                  "pass": pass_no})

                if trial_t_lap < best_t_lap - 1e-9:
                    best_t_lap = trial_t_lap
                    best_aoa = aoa

            if best_aoa != current_aoa:
                improved_this_pass = True

            schedule[seg_id] = best_aoa
            t_lap_current = best_t_lap

        if not improved_this_pass:
            break

    # every trial above resets `lap` immediately after reading its final time, so `lap` is left in a
    # zeroed-out state -- re-simulate once more (without resetting) so the returned lap object actually
    # holds the real vel_cl/t_cl/etc. for the final chosen schedule, not an empty one
    track.set_aoa_schedule(segments, schedule)
    lap.simulate_lap()
    t_lap_current = lap.t_cl[-1]

    per_segment_rows = [_segment_aero_row(segment, schedule[segment["id"]], car,
                                          track.frontwing_mode[segment["ind_start"]]) for segment in segments]

    return schedule, t_lap_current, per_segment_rows, trial_log


# ----------------------------------------------------------------------------------------------------------------------
# TESTING --------------------------------------------------------------------------------------------------------------
# ----------------------------------------------------------------------------------------------------------------------

if __name__ == "__main__":
    pass
