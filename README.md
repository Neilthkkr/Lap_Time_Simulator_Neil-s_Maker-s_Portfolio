<div align="center">

# 🏎️ Active-Aero Lap Time Simulator

### 2026 Formula 1 rear-wing optimisation, energy deployment and a live, servo-driven wing model

![Python](https://img.shields.io/badge/Python-3.11-3776AB?logo=python&logoColor=white)
![Tkinter](https://img.shields.io/badge/GUI-Tkinter-informational)
![Arduino](https://img.shields.io/badge/Hardware-Arduino%20%2B%20Servo-00979D?logo=arduino&logoColor=white)
![License](https://img.shields.io/badge/License-LGPL--3.0-blue)
![Based on](https://img.shields.io/badge/Based%20on-TUMFTM%2Flaptime--simulation-0065BD)

<img src="laptimesim/laptimesim_monza.png" alt="Lap simulation result at Monza" width="760">

</div>

---

> **Credit where it is due.**
> This project is a fork-and-extend of the open-source **[TUMFTM/laptime-simulation](https://github.com/TUMFTM/laptime-simulation)**
> by the **Institute of Automotive Technology, Technical University of Munich (TUM)**.
> The quasi-steady-state solver, track handling, tyre model and raceline optimiser at the core of this repo are their work,
> released under the LGPL-3.0. Everything described under *Features* below is built on top of it.
> The original README is preserved in [`docs/TUM_ORIGINAL_README.md`](docs/TUM_ORIGINAL_README.md).
>
> If you use the underlying simulator in research, please cite the TUM paper:
> *Heilmeier, Geisslinger, Betz — "A Quasi-Steady-State Lap Time Simulation for Electrified Race Cars", EVER 2019,
> [doi:10.1109/ever.2019.8813646](https://doi.org/10.1109/ever.2019.8813646).*

---

## ✨ What this adds to the original

The TUM simulator answers *"how fast is this car around this track?"*. This version asks a harder question:

> **If the rear wing could change its angle of attack (AoA) corner by corner, how much lap time does that buy — and can we show it on a real, physical wing?**

| | Feature | What it does |
|---|---|---|
| 🌀 | **Active rear-wing schedule** | Sweeps the rear wing's AoA per track segment and builds a full-lap schedule that minimises lap time. |
| 🧮 | **Coordinate-descent optimiser** | Each candidate AoA is judged on the *complete* lap, so "best in isolation" can never beat "best when assembled". |
| 🔀 | **2026 X-mode / Z-mode aero** | Front and rear wings are decoupled. Front-wing mode comes from real, FIA-confirmed Straight Mode zones; the rear wing is an independent variable. |
| 🔋 | **2026 power unit model** | `CarHybrid2026`: 350 kW MGU-K, no MGU-H, 8.5 MJ/lap recovery cap, 768 kg / 70 kg·h⁻¹ regulation validation. |
| ⚡ | **Energy Deployment tab** | Shows where the battery is drawn down and recharged around the lap. |
| 🎬 | **Presentation tab** | Real-time lap playback: animated track dot, speed / long-G / lat-G traces, **active AoA vs standard X/Z-mode wing**, shaded where the active schedule wins. |
| 🪽 | **Wing render cross-fade** | Rear-wing pane cross-fades between renders of the tested AoA values, auto-cropped and rescaled so nothing jumps. |
| 🔌 | **Live servo control** | Mirrors the animated AoA onto a physical wing model through an Arduino + hobby servo. |
| ✅ | **Exact-match aero lookup** | No interpolation of the aero map: only CFD/tested angles are ever used. Untested angles raise a clear error. |
| 📖 | **Methodology docs** | A plain-English walk-through of every formula, linked to the function that implements it. |

---

## 🗺️ Version history

Each version is a commit on `master`. The milestone *Final presentation ready version* is also tagged.

```mermaid
timeline
    title From checkpoint to hardware-in-the-loop
    30 Jul 2026 : v1 Checkpoint — rear-wing AoA map & active-aero schedule
    15 Aug 2026 : v2 2026 power unit, exact-match aero, methodology docs
    25 Aug 2026 : v3 DRS fixed, MGU-K to 2026 rules, coordinate descent
    29 Aug 2026 : v4 Real X-mode zones, decoupled front/rear wings
     5 Sep 2026 : v5 Presentation tab (tagged)
    14 Oct 2026 : v6 Servo control for a live physical wing
    27 Oct 2026 : v7 Cross-platform requirements, servo range
```

<details open>
<summary><b>v1 · Checkpoint — Active-aero foundation</b> &nbsp;<code>6eedcce</code> · 30 Jul 2026</summary>

- Adds an **AoA → (Cl, Cd)** map for the rear wing only (front aero unchanged).
- The rear-wing AoA can now vary **per track segment** within one lap (`Track.rearwing_aoa`).
- Automatically segments the track by curvature, finds the best AoA per segment and assembles a **full-lap schedule**
  (`aero_map.py`, `segments.py`, `main_aero_sweep.py`).
- New **AoA Sweep** tab in the GUI next to the standard lap-time view.
</details>

<details>
<summary><b>v2 · 2026 power unit & methodology docs</b> &nbsp;<code>9694754</code> · 15 Aug 2026</summary>

- Introduces `CarHybrid2026` (350 kW MGU-K, no MGU-H, regulation validation). Recuperation logic moves out of the generic
  solver and onto the `Car` class hierarchy so the solver is no longer tied to one regulation era.
- Two 2026 vehicle configs: a **generic** wing and a **custom-designed** wing.
- **Exact-match aero lookup** replaces interpolation; the GUI auto-detects each vehicle's tested AoA values.
- New **Energy Deployment** tab.
- Adds [`docs/METHODOLOGY.md`](docs/METHODOLOGY.md) and an HTML companion.
</details>

<details>
<summary><b>v3 · DRS & MGU-K fixes, coordinate descent</b> &nbsp;<code>c0ac906</code> · 25 Aug 2026</summary>

- MGU-K recovery cap corrected from the 2021-25 value (4 MJ/lap) to the **2026 value (8.5 MJ/lap)**.
- DRS checkboxes are greyed out on tracks with no DRS zone instead of failing silently.
- The sweep's isolated per-segment measurement is replaced by **coordinate descent verified on the real complete lap**,
  fixing a flaw where the best angle in isolation was not the best once assembled.
- Custom wing aero map updated (+15 % downforce / +5 % drag design assumption on the CFD-verified data).
</details>

<details>
<summary><b>v4 · Real X-mode zones, decoupled wings</b> &nbsp;<code>01c6f88</code> · 29 Aug 2026</summary>

- X-mode / Z-mode placement is no longer a curvature-based guess. It is driven by **real FIA-confirmed Straight Mode
  zone distances** in `track_pars.ini` (`xmode_zones`).
- **Front wing** mode is fixed by those zones; **rear wing** AoA is a fully independent variable. Neither affects the other.
- Verified against real track knowledge at **Spa, Suzuka and Monza** (marked ✔ in the GUI's track selector).
- Report table and plots updated; a report-only *Binary X-mode/Z-mode* comparison point mirrors the real zones
  without ever seeding or constraining the sweep.
</details>

<details>
<summary><b>v5 · Presentation tab 🏷️ <code>final-presentation-ready-version</code></b> &nbsp;<code>eb90405</code> · 5 Sep 2026</summary>

- Fourth GUI tab that **plays back a completed lap in real time**: animated dot on the track map synced with speed,
  longitudinal-G and lateral-G traces.
- Each trace compares the **Active AoA schedule** (solid) with the **Standard X/Z-mode wing** (dashed), shaded wherever
  the active schedule is faster. Play, pause, scrub and speed controls.
- Rear-wing render panel cross-fades between renders of the tested AoA values (`wing_renders.py`).
- Interpolation is used for smooth animation only. The AoA lookup itself stays an exact-match step function.
- Methodology Section 11 documents the playback model.
</details>

<details>
<summary><b>v6 · Final working version — live servo control</b> &nbsp;<code>8fece3b</code> · 14 Oct 2026</summary>

- `servo_control.py` + `arduino/wing_servo/wing_servo.ino`: the Presentation tab now **drives a physical wing model**
  over USB serial as the lap plays back.
- Serial I/O runs on a background thread with a one-slot queue, so a slow or flaky link can never stall the GUI.
- Import-safe without `pyserial`: the feature is optional.
</details>

<details>
<summary><b>v7 · Cross-platform requirements & servo range</b> &nbsp;<code>9b13442</code> · 27 Oct 2026 · <i>current</i></summary>

- Default servo maximum changed from 180° to **90°** to suit the physical wing's range.
- Pinned dependencies for **Python 3.11** (tested on Windows and macOS) and a documented macOS `quadprog` workaround.
- `.venv*/` ignored; GUI polish.
</details>

---

## 🪽 The wing, at each tested angle

The custom rear wing was evaluated at five angles of attack. The GUI cross-fades between these during playback.

<div align="center">
<img src="AoA wing images/AoA_0.png" width="18%" alt="AoA 0">
<img src="AoA wing images/AoA_5.png" width="18%" alt="AoA 5">
<img src="AoA wing images/AoA_10.png" width="18%" alt="AoA 10">
<img src="AoA wing images/AoA_15.png" width="18%" alt="AoA 15">
<img src="AoA wing images/AoA_20.png" width="18%" alt="AoA 20">
<br><sub>0° &nbsp;·&nbsp; 5° &nbsp;·&nbsp; 10° &nbsp;·&nbsp; 15° &nbsp;·&nbsp; 20°</sub>
</div>

Low angle = less drag, for straights (X-mode). High angle = more downforce, for corners (Z-mode).

---

## 🖥️ The GUI

Launch it with `python gui_laptimesim.py`. Results appear in four tabs:

| Tab | Shows |
|---|---|
| **Lap Results** | Speed, acceleration, tyre and aero traces, lap time and summary for the selected car and track. |
| **AoA Sweep** | The optimised per-segment AoA schedule, a report table and plots versus the fixed-wing baseline. |
| **Energy Deployment** | Battery state of charge and where energy is deployed or recovered around the lap. |
| **Presentation** | Animated lap playback, active vs standard wing comparison, wing render, and the servo connection panel. |

---

## 🚀 Getting started

```bash
# 1. Python 3.11 virtual environment
python3.11 -m venv .venv311
source .venv311/bin/activate            # Windows: .venv311\Scripts\activate

# 2. Dependencies
pip install -r requirements.txt
# trajectory_planning_helpers pins a quadprog version that does not build on macOS,
# so install it last, without its dependencies:
pip install --no-deps trajectory_planning_helpers==0.79

# 3. Run
python gui_laptimesim.py               # full GUI
python main_laptimesim.py              # original TUM-style script run
python main_aero_sweep.py              # command-line AoA sweep
python main_opt_raceline.py            # raceline optimisation (from TUM)
pytest                                 # tests
```

### Optional: physical wing

1. Flash [`arduino/wing_servo/wing_servo.ino`](arduino/wing_servo/wing_servo.ino) to an Arduino.
2. Wire the servo signal to **pin 9**, with servo power from an external 5-6 V supply sharing ground with the Arduino.
3. In the **Presentation** tab, choose the serial port and connect. Simulator AoA is mapped linearly onto a servo angle
   (`ServoController.set_calibration`, default 0-90°).

---

## 🗂️ Repository layout

```
.
├── gui_laptimesim.py          Tkinter GUI (4 results tabs)
├── main_laptimesim.py         Lap-time simulation script (TUM)
├── main_aero_sweep.py         Active-aero AoA sweep & schedule optimiser
├── main_opt_raceline.py       Minimum-curvature raceline optimiser (TUM)
├── servo_control.py           Threaded serial servo driver
├── wing_renders.py            Wing image loading, cropping, cross-fade
├── arduino/wing_servo/        Arduino sketch for the physical wing
├── laptimesim/
│   ├── src/                   car, car_hybrid_2026, lap, track, segments, aero_map, driver
│   └── input/                 vehicles (.ini + aero maps + renders), tracks, racelines
├── opt_raceline/              Raceline optimisation module (TUM)
├── docs/                      METHODOLOGY.md, HTML companion, original TUM README
└── test_laptimesim.py
```

## 📖 Learn how it works

[`docs/METHODOLOGY.md`](docs/METHODOLOGY.md) explains the model in plain English: track curvature, the tyre friction
ellipse, aerodynamics and the active wing, the forward-backward solver, the powertrain, energy management, the 2026
power unit, model validation and the Presentation tab.

---

## 🙏 Acknowledgements & licence

- **[TUMFTM/laptime-simulation](https://github.com/TUMFTM/laptime-simulation)** — original simulator, solver, tyre model and
  raceline optimiser, by the TUM Institute of Automotive Technology (contact: Alexander Heilmeier).
- Race tracks in the input folder were created by Andressa de Paula Suiti during her semester thesis at TUM.
- Raceline method: Heilmeier et al., *Minimum Curvature Trajectory Planning and Control for an Autonomous Racecar*,
  [doi:10.1080/00423114.2019.1631455](https://doi.org/10.1080/00423114.2019.1631455).

Released under the **GNU LGPL v3.0**, inherited from the original project. See [`LICENSE`](LICENSE).

<div align="center"><sub>Built by Neil Thakkar · Maker's Portfolio</sub></div>
