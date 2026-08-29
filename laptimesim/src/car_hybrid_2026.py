from laptimesim.src.car_hybrid import CarHybrid


class CarHybrid2026(CarHybrid):
    """
    .. description::
    2026-spec F1 hybrid power unit: no MGU-H (exhaust-driven recuperation removed), MGU-K power raised to up to
    350kW, lighter minimum weight, lower fuel flow limit. Reuses all of CarHybrid's underlying control logic
    (ICE power curve, torque distribution, fuel/energy consumption) since the regulations don't change *how*
    torque is split between ICE and e-motor, only the numbers involved and the removal of MGU-H.

    Regulation ceilings enforced here (FIA 2026 Formula 1 Power Unit Technical Regulations):
    - MGU-K (electric motor) power: max 350kW
    - Minimum car weight: 768kg
    - Fuel flow: max 70kg/h
    - MGU-K energy recovery: max 8.5MJ/lap (doubled from the 2021-2025 regs' 4MJ/lap, since the MGU-H that used
      to share part of the recovery duty is gone and the MGU-K now does all of it)

    Active aero: DRS is removed under 2026 regulations, replaced by X-Mode (Straight Mode, low drag)/Z-Mode
    (Corner Mode, high downforce). Front and rear wings are modeled as independent: front wing mode is fixed
    from the track's real, confirmed X-mode zones (Track.frontwing_mode, see get_frontwing_aero() below),
    while the rear wing runs its own AoA (Track.rearwing_aoa), set uniformly or swept per segment with no
    effect on the front wing.
    """

    # ------------------------------------------------------------------------------------------------------------------
    # SLOTS ------------------------------------------------------------------------------------------------------------
    # ------------------------------------------------------------------------------------------------------------------

    __slots__ = "__frontwing_aero"

    # 2026 FIA Power Unit regulation ceilings
    MGUK_POWER_MAX = 350e3          # [W]
    MIN_WEIGHT = 768.0              # [kg]
    FUEL_FLOW_MAX = 70.0 / 3600.0   # [kg/s] (70 kg/h)
    E_REC_MAX = 8.5e6               # [J/lap]

    # ------------------------------------------------------------------------------------------------------------------
    # CONSTRUCTOR ------------------------------------------------------------------------------------------------------
    # ------------------------------------------------------------------------------------------------------------------

    def __init__(self, parfilepath: str):
        CarHybrid.__init__(self, parfilepath=parfilepath)

        # no MGU-H under 2026 regulations -- braking recuperation is the only recovery path, and it isn't
        # sub-capped separately from the overall energy-store swing since there's no MGU-H path competing for the
        # same budget
        self.pars_energy = {"e_rec_max": self.E_REC_MAX}

        # front wing X-mode/Z-mode aero, read from the vehicle .ini's "frontwing_aero" dict (representative,
        # not measured -- see the .ini file's own comment for provenance)
        frontwing_aero = self.pars_general["frontwing_aero"]
        self.__frontwing_aero = {
            "X": (frontwing_aero["xmode"]["cz_a_f"], frontwing_aero["xmode"]["cw_a_f"]),
            "Z": (frontwing_aero["zmode"]["cz_a_f"], frontwing_aero["zmode"]["cw_a_f"]),
        }

        self.__validate_regulations()

    def __validate_regulations(self) -> None:
        """Checks the loaded vehicle parameters against the FIA 2026 Power Unit regulations, so a misconfigured
        vehicle file fails loudly instead of silently running non-compliant numbers."""

        tol = 1e-6

        if self.pars_engine["pow_e_motor"] > self.MGUK_POWER_MAX + tol:
            raise RuntimeError("MGU-K power %.0fW exceeds the 2026 regulation limit of %.0fW!"
                              % (self.pars_engine["pow_e_motor"], self.MGUK_POWER_MAX))

        if self.pars_general["m"] < self.MIN_WEIGHT - tol:
            raise RuntimeError("Vehicle mass %.1fkg is below the 2026 minimum weight of %.1fkg!"
                              % (self.pars_general["m"], self.MIN_WEIGHT))

        if self.pars_engine["be_max"] > self.FUEL_FLOW_MAX + tol:
            raise RuntimeError("Fuel flow %.2fkg/h exceeds the 2026 regulation limit of %.1fkg/h!"
                              % (self.pars_engine["be_max"] * 3600.0, self.FUEL_FLOW_MAX * 3600.0))

    # ------------------------------------------------------------------------------------------------------------------
    # METHODS (CALCULATIONS) -------------------------------------------------------------------------------------------
    # ------------------------------------------------------------------------------------------------------------------

    def recuperation_mguh(self, n: float, m_eng: float, dt: float) -> float:
        """No MGU-H under 2026 regulations -- always returns 0.0 regardless of any eta_etc_re value that might
        still be present in the vehicle .ini (structural enforcement, not just a parameter default)."""

        return 0.0

    def get_frontwing_aero(self, frontwing_mode: str) -> tuple:
        """Returns (cz_a_f, cw_a_f) for the given front wing X/Z mode -- see the vehicle .ini's
        "frontwing_aero" dict for the underlying representative values."""

        return self.__frontwing_aero[frontwing_mode]


# ----------------------------------------------------------------------------------------------------------------------
# TESTING --------------------------------------------------------------------------------------------------------------
# ----------------------------------------------------------------------------------------------------------------------

if __name__ == "__main__":
    pass
