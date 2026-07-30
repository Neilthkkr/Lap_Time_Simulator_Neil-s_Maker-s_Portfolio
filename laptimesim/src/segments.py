import numpy as np
from laptimesim.src import aero_map


def identify_segments(trackobj, kappa_thresh: float = 0.002, min_len_m: float = 50.0) -> list:
    """
    Splits the track into "corner"/"straight" segments based on the existing curvature array
    (trackobj.kappa). Every point is classified by whether its absolute curvature exceeds
    kappa_thresh, consecutive points with the same classification are merged into one segment, and
    segments shorter than min_len_m are merged into a neighboring segment (to avoid tiny
    noise-driven slivers). Returns a list of dicts, each with "id", "label" ("corner"/"straight"),
    "ind_start", "ind_end" (indices into trackobj's arrays, e.g. dists_cl/kappa/vel_cl), and
    "dist_start"/"dist_end" in meters.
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

    # merge segments shorter than min_len_m into the previous one (keeping the previous segment's label)
    merged = [raw_segments[0]]

    for seg in raw_segments[1:]:
        length_m = dists_cl[seg[1]] - dists_cl[seg[0]]

        if length_m < min_len_m:
            merged[-1][1] = seg[1]
        else:
            merged.append(seg)

    # if the very first segment ended up too short, fold it into the following one
    if len(merged) > 1 and dists_cl[merged[0][1]] - dists_cl[merged[0][0]] < min_len_m:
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


def sweep_segment_aoa(track, car, driver, lap, segments: list, aoa_range) -> list:
    """
    Phase 1 of the AoA sweep: for every candidate AoA in aoa_range, run one whole-lap simulation
    with that AoA applied uniformly across the whole track, then record per-segment timing and
    aero numbers at that AoA. Returns a flat list of dicts (one row per segment x AoA) with keys:
    segment_id, label, name, dist_start, dist_end, aoa_deg, t_seg, v_avg, v_min, cz_a_r, cw_a_r,
    aero_balance_front_pct (front share of total downforce), l_over_d (total downforce / total drag).
    """

    results = []

    c_z_a_f = car.pars_general["c_z_a_f"]
    c_w_a_body = car.pars_general["c_w_a_body"]
    rearwing_aero_map = car.pars_general["rearwing_aero_map"]

    for aoa in aoa_range:
        track.set_aoa_uniform(aoa)
        lap.simulate_lap()

        cz_a_r, cw_a_r = aero_map.interp_aero_map(aoa, rearwing_aero_map)
        total_cl = c_z_a_f + cz_a_r
        total_cd = c_w_a_body + cw_a_r

        for segment in segments:
            ind_start = segment["ind_start"]
            ind_end = segment["ind_end"]
            v_slice = lap.vel_cl[ind_start:ind_end]

            results.append({"segment_id": segment["id"],
                            "label": segment["label"],
                            "name": segment.get("name", segment["label"]),
                            "dist_start": segment["dist_start"],
                            "dist_end": segment["dist_end"],
                            "aoa_deg": float(aoa),
                            "t_seg": float(lap.t_cl[ind_end] - lap.t_cl[ind_start]),
                            "v_avg": float(np.mean(v_slice)),
                            "v_min": float(np.min(v_slice)),
                            "cz_a_r": float(cz_a_r),
                            "cw_a_r": float(cw_a_r),
                            "aero_balance_front_pct": float(100.0 * c_z_a_f / total_cl),
                            "l_over_d": float(total_cl / total_cd)})

        lap.reset_lap()

    return results


def pick_best_aoa_per_segment(results: list) -> list:
    """
    Phase 2 input: for every segment, picks the AoA with the lowest segment time (ties broken
    toward the AoA closest to 0 deg, as a mild drag-preference tiebreak). Returns one row per
    segment containing the winning AoA together with the aero numbers (rear Cl/Cd, front/rear
    balance, L/D) that produced it -- so the "why" behind the choice is visible, not just the
    lap-time outcome.
    """

    segment_ids = sorted({row["segment_id"] for row in results})
    best_rows = []

    for segment_id in segment_ids:
        rows = [row for row in results if row["segment_id"] == segment_id]
        min_t_seg = min(row["t_seg"] for row in rows)

        # tolerance to treat near-identical segment times as ties
        candidates = [row for row in rows if row["t_seg"] <= min_t_seg + 1e-9]
        best = min(candidates, key=lambda row: abs(row["aoa_deg"]))

        best_rows.append(dict(best))

    return best_rows


# ----------------------------------------------------------------------------------------------------------------------
# TESTING --------------------------------------------------------------------------------------------------------------
# ----------------------------------------------------------------------------------------------------------------------

if __name__ == "__main__":
    pass
