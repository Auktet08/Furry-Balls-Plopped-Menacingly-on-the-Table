"""Capture from the two Arducam B0332 cameras: find them, open them, read frames in background threads.

Used by the tracker (bouncer/vision/live.py), the camera tools (cam-check, detect-tune, latency-check) and the
spike scripts; interface kept stable:
    WIDTH, HEIGHT, FPS, EXPOSURE_MS, ROTATE_180, NAMES
    open_pair(indexes=None, process_factory=None, **settings) -> [camA, camB]
    Camera: .index .name .cap .process .on_frame .on_result .history .mode
            latest(), history_since(seq), stats(), close()
    find_arducams(), stats_text(cam)

Each camera has a reader thread. It stamps every frame with the laptop clock as it arrives (time.perf_counter,
after decode), converts it to grayscale, optionally turns it upright, and runs `process` on it (the ball detector).
The main thread only reads the newest results, so a slow window never stalls capture. (A separate reader/worker
split was tried on 2026-12-13 and reverted: it did not reduce late stamps; docs/plans/anipose-setup.md.)

Stamps are arrival times, so they are late by the glass-to-stamp latency measured with `bouncer latency-check`
(CAMERAS.md). `bouncer send --stamp-latency-ms` takes it off.
"""

import collections
import logging
import math
import os
import platform
import re
import subprocess
import threading
import time

import cv2
import numpy as np

log = logging.getLogger(__name__)

SYSTEM = platform.system()

# ---- capture settings -------------------------------------------------------------------------------------------

# 800x600 at 2 ms (2026-12-16). Measured glass-to-stamp latency, screen-flash test, 3 interleaved rounds: 1280x800
# ~60 ms, 800x600 ~43, 640x480 ~41, 320x240 ~35. In the sim with each mode's latency, frame rate and pixel-scaled
# noise: 113/200 drops pass at 800x600, 85 at 1280x800, 64 at 640x480, 0 at 320x240
# (results/20261216-220220-camera-mode-choice). The 4:3 modes crop the sides (about 58 deg wide instead of 69)
# and keep the full sensor height. A calibration holds for one mode only.
WIDTH, HEIGHT, FPS = 800, 600, 120
EXPOSURE_MS = 2.0      # None: the camera's auto exposure. Otherwise a fixed exposure in ms (Windows and Linux).
                       # 2 ms keeps blur under ~5 mm at 2.4 m/s; auto chose the ~8 ms maximum indoors.
# Nominal focal length in px for a mode of this height: 2.8 mm lens / 3 um pixels = 933 px at the full 800-row
# sensor, and every mode keeps the full height. Only for scripts without a calibration.
F_PX = 2.8e-3 / 3e-6 * HEIGHT / 800
OPEN_ATTEMPTS = 3      # tries to get a first frame from each camera when it opens
FIRST_FRAME_S = 3.0    # wait per try for that frame, s
ROTATE_180 = False     # 2026-12-14: boards remounted upright (was True: upside down on the bar, 12-12 to 12-13)

# camA is always the first camera and the left panel; "left" and "right" are not used as names because they flip
# with where you stand. camA: right seen from behind the bar, left when facing the cameras (user, 2026-12-13).
NAMES = ("camA", "camB")

# ---- which physical camera is which ------------------------------------------------------------------------------
# Both boards report the same serial (UC762), so each OS tells them apart only by the USB port they are plugged
# into. These keys hold while each camera stays in its port. After moving one, run find_arducams(): it prints the
# keys it sees, to copy here. (None, None) = listing order, with a warning.
ARDUCAM_VID, ARDUCAM_PID = 0x0C45, 0x6366
CAM_KEYS = {
    # macOS unique ID from `ffmpeg -f avfoundation -list_devices true -i ""` (MacBook, 2026-12-13)
    "Darwin": ("0x1100000c456366", "0x1400000c456366"),
    # instance part of the device path (OMEN 16, one camera per USB controller, 2026-12-16)
    "Windows": ("7&2355927a&0&0000", "7&d92fe27&0&0000"),
    # sysfs USB port, e.g. "1-1.2" (none recorded yet)
    "Linux": (None, None),
}


# ---- discovery -------------------------------------------------------------------------------------------------

def _devices_darwin():
    """[(unique ID, OpenCV index)] for the Arducams. ffmpeg's AVFoundation listing gives the IDs, but not in
    OpenCV's order (it swapped the two between calls on 2026-12-13). OpenCV sorts video devices by unique ID, so
    the index is the ID's rank among all camera IDs (screens have none). Checked by matching frames, CAMERAS.md."""
    try:
        listing = subprocess.run(["ffmpeg", "-hide_banner", "-f", "avfoundation", "-list_devices", "true", "-i", ""],
                                 capture_output=True, text=True, timeout=10).stderr
    except (OSError, subprocess.TimeoutExpired):
        return []
    video = listing.split("audio devices")[0]
    all_ids = sorted(re.findall(r"\[uid:([^\]]+)\]", video))
    return [(m.group(1), all_ids.index(m.group(1))) for m in re.finditer(r"\] Arducam[^\[]*\[uid:(\w+)\]", video)]


def _devices_linux():
    """[(USB port, OpenCV index)]. A UVC camera makes two /dev/video nodes, capture (sysfs index 0) and metadata;
    only the capture node gives frames."""
    import glob
    found = []
    for d in sorted(glob.glob("/sys/class/video4linux/video*")):
        try:
            with open(os.path.join(d, "name")) as f:
                name = f.read()
            with open(os.path.join(d, "index")) as f:
                node = int(f.read())
        except (OSError, ValueError):
            continue
        if "arducam" in name.lower() and node == 0:
            port = os.path.basename(os.path.realpath(os.path.join(d, "device", "..")))
            found.append((port, int(re.sub(r"\D", "", os.path.basename(d)))))
    return found


def _devices_windows():
    """[(device-path instance, OpenCV index)] from cv2-enumerate-cameras, which lists the backend's devices with the
    index OpenCV uses. The instance is the third '#' field of the path, e.g. 7&2355927a&0&0000."""
    try:
        from cv2_enumerate_cameras import enumerate_cameras
    except ImportError:
        log.warning("cv2-enumerate-cameras is not installed in this venv; cannot find the Arducams by ID")
        return []
    found = []
    for c in enumerate_cameras(_backend()):
        if (c.vid, c.pid) == (ARDUCAM_VID, ARDUCAM_PID) or "arducam" in (c.name or "").lower():
            parts = (c.path or "").split("#")
            found.append((parts[2] if len(parts) > 2 else c.path, c.index))
    return found


def find_arducams():
    """OpenCV indexes of the Arducams, ordered [camA, camB] by CAM_KEYS. Falls back to listing order (and then to
    [0, 1]) with a warning that prints the keys seen."""
    devices = {"Darwin": _devices_darwin, "Linux": _devices_linux, "Windows": _devices_windows}.get(SYSTEM, list)()
    by_key = dict(devices)
    want = CAM_KEYS.get(SYSTEM, (None, None))
    if all(k in by_key for k in want) and want[0] != want[1]:
        return [by_key[k] for k in want]
    if devices:
        log.warning("Arducam keys %s (OpenCV indexes %s) do not match CAM_KEYS[%r] = %s in "
                    "bouncer/vision/camera.py; opening them in listing order, camA/camB may be swapped",
                    [k for k, _ in devices], [i for _, i in devices], SYSTEM, want)
        return [i for _, i in devices]
    log.warning("no Arducam found by ID; trying OpenCV indexes 0 and 1 (may include the laptop's own webcam)")
    return [0, 1]


# ---- backend ---------------------------------------------------------------------------------------------------

def _backend():
    if SYSTEM == "Darwin":
        return cv2.CAP_AVFOUNDATION
    if SYSTEM == "Windows":
        # DirectShow by default. Media Foundation repeats frames on these cameras (60 unique of ~112 reads/s, gaps
        # to 73 ms), takes ~20 s to open and was no faster (CAMERAS.md, 2026-12-16). BOUNCER_CAM_BACKEND=msmf
        # selects it anyway.
        return cv2.CAP_MSMF if os.environ.get("BOUNCER_CAM_BACKEND", "").lower() == "msmf" else cv2.CAP_DSHOW
    return cv2.CAP_V4L2


def _set_exposure(cap, exposure_ms):
    """Fixed exposure in ms, or back to auto with None. DirectShow keeps a manual exposure on the device after the
    program ends (a camera stalled at 0 fps that way on 2026-12-16), so auto is set explicitly, not left alone.
    Units: DirectShow and Media Foundation take log2(seconds), checked 2026-12-16 (-9 ~ 2 ms, -10 ~ 1 ms, -7 and
    longer all clip at the ~8 ms a 120 fps frame allows); V4L2 takes 100 us steps. AVFoundation has no control."""
    if SYSTEM == "Darwin":
        return
    auto_on, auto_off = (0.75, 0.25) if SYSTEM == "Windows" else (3, 1)   # DirectShow convention / V4L2 menu
    if exposure_ms is None:
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, auto_on)
        return
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, auto_off)
    value = round(math.log2(exposure_ms / 1000)) if SYSTEM == "Windows" else round(exposure_ms * 10)
    cap.set(cv2.CAP_PROP_EXPOSURE, value)


# ---- one camera ------------------------------------------------------------------------------------------------

class Camera:
    """One camera, read continuously in a background thread.

    process: optional function(gray) -> result, run in the reader thread on every frame; the newest result is kept
    with its frame's stamp, and every (seq, t, result) is appended to `history`. on_result: optional
    function(seq, t, result), called in the reader thread right after process (the tracking pipeline's input).
    on_frame: optional function(t, gray), called in the reader thread after that (recording)."""

    def __init__(self, index, width=WIDTH, height=HEIGHT, fps=FPS, process=None, history_len=64,
                 rotate_180=ROTATE_180, name=None, exposure_ms=EXPOSURE_MS):
        self.index = index
        self.name = name or f"index{index}"
        self.rotate_180 = rotate_180
        self.cap = self._open(index, width, height, fps, exposure_ms)
        self.mode = (int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        if self.mode != (width, height):
            log.warning("%s asked for %dx%d and got %dx%d", self.name, width, height, *self.mode)
        self.process = process
        self.on_result = None
        self.on_frame = None
        self.history = collections.deque(maxlen=history_len)
        self._lock = threading.Lock()
        self._frame, self._t, self._seq, self._result = None, 0.0, 0, None
        self._stamps = collections.deque(maxlen=int(fps * 2))
        self._running = True
        self._thread = threading.Thread(target=self._loop, name=self.name, daemon=True)
        self._thread.start()

    def _open(self, index, width, height, fps, exposure_ms, attempts=OPEN_ATTEMPTS):
        """A configured capture that has delivered a frame. On Windows a camera sometimes opens with no mode
        (-1x-1) and never delivers: about 1 open in 5 right after the pair was last closed (2026-12-16). Reopening
        clears it, so each attempt waits up to FIRST_FRAME_S for a frame and otherwise closes and retries."""
        for attempt in range(1, attempts + 1):
            cap = cv2.VideoCapture(index, _backend())
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
                cap.set(cv2.CAP_PROP_FPS, fps)
                # MJPG last: DirectShow falls back to YUY2 (~10 fps) when size or fps is set after it
                # (2026-12-16). AVFoundation ignores it and decodes MJPG itself.
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                _set_exposure(cap, exposure_ms)
                t_end = time.perf_counter() + FIRST_FRAME_S
                while time.perf_counter() < t_end:
                    if cap.read()[0]:
                        return cap
            cap.release()
            if attempt < attempts:
                log.warning("%s (index %d) gave no frame, reopening (%d/%d)", self.name, index, attempt, attempts)
                time.sleep(1.5)
        raise RuntimeError(f"{self.name} (index {index}) gave no frame after {attempts} tries. Close other "
                           "programs using it, or unplug it and plug it back into the same port; on macOS also "
                           "check System Settings > Privacy & Security > Camera for your terminal app.")

    def _loop(self):
        while self._running:
            ok, frame = self.cap.read()
            t = time.perf_counter()
            if not ok:
                time.sleep(0.002)
                continue
            gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            if self.rotate_180:
                gray = cv2.rotate(gray, cv2.ROTATE_180)   # before detection, so ball pixels are upright too
            result = self.process(gray) if self.process else None
            with self._lock:
                self._seq += 1
                seq = self._seq
                self._frame, self._t, self._result = gray, t, result
                self._stamps.append(t)
                self.history.append((seq, t, result))
            on_result, on_frame = self.on_result, self.on_frame   # read once: another thread may clear them
            if on_result is not None:
                on_result(seq, t, result)
            if on_frame is not None:
                on_frame(t, gray)

    def latest(self):
        """(seq, t, gray, result) of the newest frame. seq is 0 until the first frame arrives."""
        with self._lock:
            return self._seq, self._t, self._frame, self._result

    def history_since(self, seq):
        """(seq, t, result) entries newer than seq, oldest first. Safe to call from another thread."""
        with self._lock:
            return [h for h in self.history if h[0] > seq]

    def stats(self):
        """Frame rate and frame-interval spread over the last ~2 s, from arrival stamps."""
        with self._lock:
            stamps = np.array(self._stamps)
        if len(stamps) < 3:
            return {"fps": 0.0, "dt_med_ms": 0.0, "dt_max_ms": 0.0, "late": 0}
        dt = np.diff(stamps) * 1000.0
        med = float(np.median(dt))
        return {"fps": (len(stamps) - 1) / (stamps[-1] - stamps[0]), "dt_med_ms": med,
                "dt_max_ms": float(dt.max()),
                "late": int((dt > 1.5 * med).sum())}   # intervals long enough to hide a skipped frame

    def close(self):
        self._running = False
        self._thread.join(timeout=1.0)
        self.cap.release()


# ---- the pair --------------------------------------------------------------------------------------------------

def open_pair(indexes=None, process_factory=None, **settings):
    """Open camA and camB. process_factory(index) gives each camera its own processing function, or None.
    settings: Camera keyword arguments (width, height, fps, exposure_ms, rotate_180, history_len)."""
    indexes = list(indexes) if indexes else find_arducams()
    if len(indexes) < 2:
        raise RuntimeError(f"Found {len(indexes)} Arducam(s); need 2. Indexes seen: {indexes}")
    cams = []
    try:
        for name, i in zip(NAMES, indexes[:2]):
            cams.append(Camera(i, process=process_factory(i) if process_factory else None, name=name, **settings))
    except Exception:
        for c in cams:
            c.close()
        raise
    return cams


def stats_text(cam):
    s = cam.stats()
    return f"{cam.name}  {s['fps']:5.1f} fps  dt {s['dt_med_ms']:.1f} ms (max {s['dt_max_ms']:.0f})  late {s['late']}"
