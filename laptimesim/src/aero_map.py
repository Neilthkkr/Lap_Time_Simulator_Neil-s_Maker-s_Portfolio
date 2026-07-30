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


def interp_aero_map(aoa_deg, aero_map: dict) -> tuple:
    """Interpolates cz_a_r and cw_a_r at the given AoA (scalar or ndarray, in degrees). AoA values
    outside the map's range are clipped to the map's min/max (no extrapolation of CFD data)."""

    aoa_min = aero_map["aoa_deg"][0]
    aoa_max = aero_map["aoa_deg"][-1]

    if np.any(np.less(aoa_deg, aoa_min)) or np.any(np.greater(aoa_deg, aoa_max)):
        print("WARNING: Requested rear wing AoA is outside the aero map range [%.2f, %.2f] deg and will be"
              " clipped!" % (aoa_min, aoa_max))

    cz_a_r = np.interp(aoa_deg, aero_map["aoa_deg"], aero_map["cz_a_r"])
    cw_a_r = np.interp(aoa_deg, aero_map["aoa_deg"], aero_map["cw_a_r"])

    return cz_a_r, cw_a_r


# ----------------------------------------------------------------------------------------------------------------------
# TESTING --------------------------------------------------------------------------------------------------------------
# ----------------------------------------------------------------------------------------------------------------------

if __name__ == "__main__":
    pass
