import numpy as np


def load_aero_map(filepath: str) -> dict:
    """Loads a rear wing AoA -> (Cl * A, Cd * A) map from a CSV file. Expected columns (with header
    comment line starting with '#'): aoa_deg, cz_a_r, cw_a_r. cz_a_r and cw_a_r are already
    reference-area-multiplied (Cl_r * A_rearwing, Cd_r * A_rearwing), consistent with how c_z_a_r
    was used before this map was introduced. Output arrays are sorted by aoa_deg."""

    data = np.loadtxt(filepath, comments='#', delimiter=',')

    if data.ndim == 1:
        data = data.reshape(1, -1)

    order = np.argsort(data[:, 0])

    return {"aoa_deg": data[order, 0],
            "cz_a_r": data[order, 1],
            "cw_a_r": data[order, 2]}


def lookup_aero_map(aoa_deg, aero_map: dict, tol: float = 1e-6) -> tuple:
    """Looks up cz_a_r and cw_a_r at the given AoA (scalar or ndarray, in degrees). No interpolation or
    extrapolation is performed -- the requested AoA must exactly match one of the map's tabulated values
    (within floating-point tolerance tol). Raises ValueError listing the available AoA values otherwise, so a
    request for an AoA the wing hasn't actually been evaluated at fails loudly instead of guessing."""

    aoa_arr = np.atleast_1d(np.asarray(aoa_deg, dtype=float))
    aoa_table = aero_map["aoa_deg"]

    diffs = np.abs(aoa_arr[:, np.newaxis] - aoa_table[np.newaxis, :])
    nearest_idx = np.argmin(diffs, axis=1)
    matched = diffs[np.arange(aoa_arr.size), nearest_idx] <= tol

    if not np.all(matched):
        missing = sorted(set(aoa_arr[~matched].tolist()))
        raise ValueError("Requested rear wing AoA %s not found in the aero map -- interpolation is disabled. "
                         "Available AoA values: %s" % (missing, aoa_table.tolist()))

    cz_a_r = aero_map["cz_a_r"][nearest_idx]
    cw_a_r = aero_map["cw_a_r"][nearest_idx]

    if np.ndim(aoa_deg) == 0:
        return cz_a_r.item(), cw_a_r.item()

    return cz_a_r, cw_a_r


# ----------------------------------------------------------------------------------------------------------------------
# TESTING --------------------------------------------------------------------------------------------------------------
# ----------------------------------------------------------------------------------------------------------------------

if __name__ == "__main__":
    pass
