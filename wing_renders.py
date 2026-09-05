"""
.. description::
Loads the rear wing's 3D render for a given tested AoA value, for the GUI's "Presentation" tab. Since the
aero map lookup has no interpolation (laptimesim.src.aero_map.lookup_aero_map requires an exact match), the
schedule an active-aero lap actually flies only ever takes values from the vehicle's tested AoA list (see
gui_laptimesim.load_vehicle_aoa_values) -- so there is one render per tested angle, no in-between angle to
render. Cross-fading between two of these discrete renders (done in the GUI, see
LapTimeSimGUI._draw_wing_frame) is purely a *temporal* smoothing of the instant that the schedule switches
from one tested AoA to another; it never implies an intermediate physical wing angle.

File convention (one render per tested AoA value, same fixed camera angle):
    laptimesim/input/vehicles/wing_renders/<vehicle_stem>/aoa_<value>.png
where <vehicle_stem> is the vehicle .ini filename without its extension (e.g. "F1_2026_Generic"), and
<value> is the AoA in degrees formatted as "%.1f" (matching the aero map CSV's aoa_deg column), e.g.:
    laptimesim/input/vehicles/wing_renders/F1_2026_Generic/aoa_-10.0.png
    laptimesim/input/vehicles/wing_renders/F1_2026_Generic/aoa_0.0.png
    laptimesim/input/vehicles/wing_renders/F1_2026_Generic/aoa_15.0.png

Until those files exist, load_wing_image() falls back to a procedurally-drawn placeholder wing (a simple
airfoil cross-section rotated to the requested AoA), so the Presentation tab is usable before real renders
are supplied.
"""

import io
import os

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

WING_RENDERS_DIR_NAME = "wing_renders"


def wing_image_filename(aoa_deg: float) -> str:
    """Filename (no directory) for a given tested AoA value -- see module docstring for the convention."""

    return "aoa_%.1f.png" % float(aoa_deg)


def wing_renders_dir(vehicles_path: str, vehicle_filename: str) -> str:
    """Directory holding a given vehicle's wing renders (see module docstring for the convention)."""

    vehicle_stem = os.path.splitext(vehicle_filename)[0]
    return os.path.join(vehicles_path, WING_RENDERS_DIR_NAME, vehicle_stem)


def _draw_placeholder_wing(aoa_deg: float, size_px: tuple) -> Image.Image:
    """Procedurally draws a simple airfoil cross-section rotated to aoa_deg, standing in for a real 3D
    render until one is supplied. Positive AoA tilts the trailing edge up (more downforce-generating stall
    angle), matching the sign convention of the aero map (higher aoa_deg -> higher cz_a_r, see the CSV)."""

    w_in, h_in = size_px[0] / 100.0, size_px[1] / 100.0
    fig = plt.figure(figsize=(w_in, h_in), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(-1.2, 1.2)
    ax.set_ylim(-0.8, 0.8)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.patch.set_alpha(0.0)
    ax.patch.set_alpha(0.0)

    # simple symmetric-ish airfoil outline in its own unrotated frame (chord along x, [-0.9, 0.9])
    x_top = np.linspace(-0.9, 0.9, 60)
    thickness = 0.16 * (1.0 - (x_top / 0.9) ** 2)
    camber = 0.05 * (1.0 - ((x_top + 0.2) / 1.1) ** 2)
    y_top = camber + thickness
    y_bot = camber - thickness

    outline_x = np.concatenate([x_top, x_top[::-1]])
    outline_y = np.concatenate([y_top, y_bot[::-1]])

    theta = -np.radians(aoa_deg)  # negative so positive AoA visually raises the trailing edge
    cos_t, sin_t = np.cos(theta), np.sin(theta)
    rot_x = outline_x * cos_t - outline_y * sin_t
    rot_y = outline_x * sin_t + outline_y * cos_t

    ax.fill(rot_x, rot_y, color="#2b2b2b", edgecolor="black", linewidth=1.2, zorder=2)
    ax.plot([-1.1, 1.1], [-0.55, -0.55], color="#999999", linewidth=1.0, linestyle="--", zorder=1)  # ground ref
    ax.text(0.0, -0.72, "%.1f deg (placeholder render)" % float(aoa_deg), ha="center", va="center",
            fontsize=max(7, size_px[0] // 45), color="#555555")

    buf = io.BytesIO()
    fig.savefig(buf, format="png", transparent=True)
    plt.close(fig)
    buf.seek(0)

    return Image.open(buf).convert("RGBA")


def _autocrop_to_content(img: Image.Image, bg_tol: int = 10) -> Image.Image:
    """Crops a screenshot down to its non-background content, assuming a plain near-white background (as
    produced by a typical 3D-viewer screenshot). Real screenshots supplied for different AoA renders are
    rarely framed identically -- different zoom/crop/camera distance between shots -- so this is the first
    step in normalizing them to a consistent apparent wing size (see _normalize_wing_image)."""

    rgb = img.convert("RGB")
    arr = np.asarray(rgb, dtype=np.int16)
    diff = np.abs(arr - 255).max(axis=2)  # distance of each pixel from pure white
    mask = diff > bg_tol

    if not mask.any():
        return img

    ys, xs = np.where(mask)
    x0, x1 = int(xs.min()), int(xs.max()) + 1
    y0, y1 = int(ys.min()), int(ys.max()) + 1

    return img.crop((x0, y0, x1, y1))


def _normalize_wing_image(img: Image.Image, canvas_size: tuple) -> Image.Image:
    """Auto-crops to content, then fits the result into canvas_size, centered, preserving aspect ratio and
    padded on a white background. This is what makes the wing appear at the same on-screen scale across
    every tested AoA's render regardless of how each screenshot was originally framed, so cross-fading
    between them during playback reads as a wing rotating in place rather than resizing/jumping around."""

    content = _autocrop_to_content(img)
    canvas_w, canvas_h = canvas_size
    scale = min(canvas_w / content.width, canvas_h / content.height)
    new_w = max(1, int(round(content.width * scale)))
    new_h = max(1, int(round(content.height * scale)))
    resized = content.convert("RGBA").resize((new_w, new_h), Image.LANCZOS)

    canvas = Image.new("RGBA", canvas_size, (255, 255, 255, 255))
    offset = ((canvas_w - new_w) // 2, (canvas_h - new_h) // 2)
    canvas.paste(resized, offset, resized)

    return canvas


def load_wing_image(vehicles_path: str, vehicle_filename: str, aoa_deg: float,
                    size_px: tuple = (480, 320)) -> Image.Image:
    """Returns the rear wing render for this vehicle at this exact tested AoA value, as a PIL Image sized to
    size_px. Loads the real file if present (see module docstring for the path convention) and normalizes it
    (see _normalize_wing_image) so it occupies a consistent scale regardless of how the screenshot was
    framed; otherwise draws and returns a placeholder so the Presentation tab works before real renders
    exist."""

    render_path = os.path.join(wing_renders_dir(vehicles_path, vehicle_filename), wing_image_filename(aoa_deg))

    if os.path.isfile(render_path):
        img = Image.open(render_path).convert("RGBA")
        return _normalize_wing_image(img, size_px)

    return _draw_placeholder_wing(aoa_deg, size_px)
