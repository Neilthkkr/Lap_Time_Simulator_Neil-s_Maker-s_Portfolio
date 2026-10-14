"""
Drives a hobby servo over USB serial, via an Arduino running the companion sketch in
arduino/wing_servo/wing_servo.ino, so a physical rear-wing model can mirror the Presentation tab's
animated AoA schedule in real time as the lap plays back.

Protocol: one ASCII line per command, "<angle>\\n", where angle is the *servo* angle in degrees (0-180),
already mapped from the simulator's AoA by set_calibration()/set_target_aoa() below -- the Arduino sketch
itself does no mapping, it just clamps to [0, 180] and calls Servo.write().

Runs in parallel with the GUI's animation: set_target_aoa() only swaps a value into a 1-slot queue and
returns immediately (never touches the serial port itself), while a dedicated background thread
(ServoController._run) does the actual blocking serial I/O. This means a slow/flaky USB-serial link can
never stall the Tkinter mainloop or the playback tick -- at worst the physical wing lags behind or misses
an update, the on-screen animation never does.

This module is import-safe even when pyserial isn't installed -- only connect()/list_ports() need it, and
raise/return gracefully if it's missing, so the rest of the GUI keeps working without this optional
feature (see requirements.txt for the pyserial dependency this feature needs once you do want it).
"""

import queue
import threading
import time


class ServoController:
    def __init__(self):
        self._serial = None
        self._thread = None
        self._write_queue = queue.Queue(maxsize=1)
        self._stop_event = threading.Event()
        self._calib_lock = threading.Lock()
        self._last_requested_angle = None

        # affine mapping from simulator AoA (deg) to servo angle (deg) -- see set_calibration()
        self._aoa_min = 0.0
        self._aoa_max = 1.0
        self._servo_min = 0.0
        self._servo_max = 180.0

    @property
    def is_connected(self) -> bool:
        return self._serial is not None and self._thread is not None and self._thread.is_alive()

    def set_calibration(self, aoa_min: float, aoa_max: float, servo_min: float = 0.0,
                        servo_max: float = 180.0) -> None:
        """Defines how a simulator AoA (deg, typically the selected vehicle's tested AoA range) maps
        linearly onto a servo angle (deg, typically within the servo's safe mechanical range). Safe to call
        at any time, connected or not -- takes effect on the next set_target_aoa() call."""

        with self._calib_lock:
            self._aoa_min = float(aoa_min)
            self._aoa_max = float(aoa_max)
            self._servo_min = float(servo_min)
            self._servo_max = float(servo_max)

    def _aoa_to_servo_angle(self, aoa_deg: float) -> float:
        with self._calib_lock:
            aoa_min, aoa_max = self._aoa_min, self._aoa_max
            servo_min, servo_max = self._servo_min, self._servo_max

        frac = 0.0 if aoa_max == aoa_min else (aoa_deg - aoa_min) / (aoa_max - aoa_min)
        frac = min(1.0, max(0.0, frac))

        return servo_min + frac * (servo_max - servo_min)

    def connect(self, port: str, baud: int = 9600) -> None:
        """Opens the serial port and starts the background write thread, then returns immediately. The
        mandatory ~2s settle time for an Arduino Uno/Nano/Mega (which reboots the instant its serial port
        is opened, via the DTR line) happens inside that background thread, not here -- so this call never
        blocks the GUI, even though the servo won't actually respond for a couple of seconds yet."""

        try:
            import serial  # deliberately lazy -- see module docstring
        except ImportError as exc:
            raise ImportError("pyserial is required for servo control -- install it with "
                              "'pip install pyserial' (see requirements.txt)") from exc

        if self.is_connected:
            self.disconnect()

        self._serial = serial.Serial(port, baud, timeout=1)
        self._stop_event.clear()
        self._last_requested_angle = None

        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        time.sleep(2.0)  # let the Arduino finish its post-reset boot before we start writing to it

        while not self._stop_event.is_set():
            try:
                angle = self._write_queue.get(timeout=0.2)
            except queue.Empty:
                continue

            try:
                self._serial.write(("%.1f\n" % angle).encode("ascii"))
            except Exception:  # noqa: BLE001 -- a dropped/flaky USB connection shouldn't crash the GUI
                break

    def set_target_aoa(self, aoa_deg: float) -> None:
        """Queues the servo angle corresponding to aoa_deg for the background thread to send next. Cheap
        and non-blocking -- safe to call every animation frame. Does nothing if not connected, and
        de-duplicates against the last *requested* angle so an unchanged AoA (the common case, since the
        active-aero schedule is piecewise-constant between segments) doesn't spam the serial link."""

        if not self.is_connected:
            return

        servo_angle = self._aoa_to_servo_angle(aoa_deg)

        if (self._last_requested_angle is not None
                and abs(servo_angle - self._last_requested_angle) < 1e-6):
            return

        self._last_requested_angle = servo_angle

        # keep only the newest pending command -- a target that hasn't been sent yet is stale the instant
        # a newer one replaces it
        try:
            self._write_queue.get_nowait()
        except queue.Empty:
            pass

        try:
            self._write_queue.put_nowait(servo_angle)
        except queue.Full:
            pass

    def disconnect(self) -> None:
        self._stop_event.set()

        if self._thread is not None:
            self._thread.join(timeout=1.0)

        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:  # noqa: BLE001
                pass

        self._serial = None
        self._thread = None
        self._last_requested_angle = None

    @staticmethod
    def list_ports() -> list:
        """Returns available serial port device names (e.g. ["COM3", "COM4"] on Windows, ["/dev/ttyUSB0"]
        on Linux), or an empty list if pyserial isn't installed."""

        try:
            import serial.tools.list_ports as list_ports
        except ImportError:
            return []

        return [p.device for p in list_ports.comports()]
