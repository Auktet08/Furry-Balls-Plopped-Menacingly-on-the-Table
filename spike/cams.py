"""Camera helpers for the first end-to-end spike: find the two Arducams, open them, grab frames in threads.

Each camera runs its own reader thread. The thread stamps every frame with the laptop clock as it arrives
(time.perf_counter, after decode), converts it to grayscale, and optionally runs a processing function on it
(the ball detector). (A separate reader/worker split was tried on 2026-12-13 and reverted: it didn't reduce the
late stamps; docs/plans/anipose-setup.md "Reader/worker threads".) The main thread only reads the newest results, so a slow window never stalls capture.
"""

import collections
import os
import platform
import re
import subprocess
import threading
import time

import cv2
import numpy as np

WIDTH, HEIGHT, FPS = 1280, 800, 120

# The rig as mounted on the bar (2026-12-12). macOS gives each camera a unique ID built from the USB port it is
# plugged into (both boards report the same serial, UC762), so these hold only while each camera stays in its port.
# After moving a camera to another port, list the IDs with
#   ffmpeg -hide_banner -f avfoundation -list_devices true -i ""
# and update them. If neither ID is found, the cameras open in listing order with a warning.
CAM_A_UID = "0x1100000c456366"  # camA: right seen from behind the bar, left when facing the cameras (user, 2026-12-13)
CAM_B_UID = "0x1400000c456366"  # camB: left seen from behind the bar, right when facing the cameras
ROTATE_180 = False              # 2026-12-14: boards remounted upright (was True: upside down on the bar, 12-12 to 12-13)
# Names used everywhere the cameras are labelled. camA is CAM_A_UID and camB is CAM_B_UID; "left" and "right"
# are not used, because they flip with where you stand. camA is always the first camera and the left panel.
NAMES = ("camA", "camB")


def find_arducams():
    """Return the OpenCV indexes of the Arducam cameras, ordered [camA, camB] (CAM_A_UID, CAM_B_UID).

    On macOS the FaceTime camera, an iPhone (Continuity Camera) and screens also show up as video devices.
    ffmpeg's AVFoundation listing gives each device's unique ID, but its ORDER is not OpenCV's: on 2026-12-13
    ffmpeg swapped the two Arducams between calls while OpenCV kept 0x11... at index 0 and 0x14... at index 1.
    OpenCV's macOS backend sorts the video devices by unique ID, so the OpenCV index is the rank of the ID among
    all listed camera IDs (screens have no ID and are not OpenCV devices). Checked by matching frames from
    ffmpeg-by-ID against OpenCV indexes (CAMERAS.md §6).
    """
    if platform.system() == "Darwin":
        try:
            listing = subprocess.run(
                ["ffmpeg", "-hide_banner", "-f", "avfoundation", "-list_devices", "true", "-i", ""],
                capture_output=True, text=True, timeout=10,
            ).stderr
            video_part = listing.split("audio devices")[0]
            all_uids = sorted(re.findall(r"\[uid:([^\]]+)\]", video_part))      # OpenCV's order
            found = {m.group(1): all_uids.index(m.group(1))
                     for m in re.finditer(r"\] Arducam[^\[]*\[uid:(\w+)\]", video_part)}
            if CAM_A_UID in found and CAM_B_UID in found:
                return [found[CAM_A_UID], found[CAM_B_UID]]
            if found:
                print(f"warning: camera IDs {sorted(found)} do not match CAM_A_UID/CAM_B_UID in cams.py; "
                      "camA/camB order may be wrong")
                return sorted(found.values())
        except (OSError, subprocess.TimeoutExpired):
            pass
    if platform.system() == "Linux":
        found = _linux_arducams()
        if found:
            ports = sorted(found)
            if CAM_A_PORT in found and CAM_B_PORT in found:
                return [found[CAM_A_PORT], found[CAM_B_PORT]]
            print(f"warning: Arducam USB ports {ports} (video indexes {[found[p] for p in ports]}) do not match "
                  "CAM_A_PORT/CAM_B_PORT in cams.py; opening them in port order, camA/camB may be swapped")
            return [found[p] for p in ports]
    if platform.system() == "Windows":
        found = _windows_arducams()
        if found:
            a = [i for p, i in found if CAM_A_WIN and CAM_A_WIN.lower() in p.lower()]
            b = [i for p, i in found if CAM_B_WIN and CAM_B_WIN.lower() in p.lower()]
            if len(a) == 1 and len(b) == 1 and a != b:
                return [a[0], b[0]]
            print("warning: Arducam device paths do not match CAM_A_WIN/CAM_B_WIN in cams.py; opening them in "
                  "listing order, camA/camB may be swapped. Paths (OpenCV index: path):")
            for p, i in found:
                print(f"  {i}: {p}")
            return [i for _, i in found]
        print("warning: no Arducam found (plugged in? cv2-enumerate-cameras installed in this venv?); trying "
              "indexes 0 and 1, which may include the laptop's own webcam")
    return [0, 1]


# Windows: both boards report the same serial, so tell them apart by a piece of the device path that differs
# between them (it follows the USB port). Set these from the paths find_arducams() prints, then keep each camera
# in its port. None = listing order.
# OMEN 16 laptop, 2026-12-16: one camera on each USB controller. Assigned in listing order; check in cam_check
# that camA is the left panel (as you face the cameras) and swap the two strings if not.
CAM_A_WIN = "7&2355927a&"
CAM_B_WIN = "7&d92fe27&"
ARDUCAM_VID, ARDUCAM_PID = 0x0C45, 0x6366   # from the macOS unique IDs above (...0c456366)


def _windows_arducams():
    """-> [(device path, OpenCV index)] for each Arducam on the Windows capture backend, in listing order.

    Uses the cv2-enumerate-cameras package, which lists the backend's devices with the same index OpenCV uses."""
    try:
        from cv2_enumerate_cameras import enumerate_cameras
    except ImportError:
        return []
    return [(c.path, c.index) for c in enumerate_cameras(_backend())
            if (c.vid, c.pid) == (ARDUCAM_VID, ARDUCAM_PID) or "arducam" in (c.name or "").lower()]


# Linux (including WSL2 with usbipd): both boards report the same serial, so a camera is known by the USB port it
# is plugged into, as on macOS. Set these from the warning find_arducams() prints, or from
#   for d in /sys/class/video4linux/video*; do echo $d $(cat $d/name) $(basename $(readlink -f $d/device/..)); done
# Under usbipd the port is the virtual one WSL assigns, which follows attach order: attach camA first.
CAM_A_PORT = None
CAM_B_PORT = None


def _linux_arducams():
    """-> {usb port: OpenCV index} for each Arducam's capture node.

    A UVC camera creates two /dev/video nodes, capture (sysfs `index` 0) and metadata (index 1); only the first
    gives frames, so plain [0, 1] would open the same camera's two nodes."""
    import glob
    import os
    found = {}
    for d in glob.glob("/sys/class/video4linux/video*"):
        try:
            with open(os.path.join(d, "name")) as f:
                name = f.read()
            with open(os.path.join(d, "index")) as f:
                node = int(f.read())
        except (OSError, ValueError):
            continue
        if "arducam" not in name.lower() or node != 0:
            continue
        port = os.path.basename(os.path.realpath(os.path.join(d, "device", "..")))   # e.g. 1-1.2
        found[port] = int(re.sub(r"\D", "", os.path.basename(d)))
    return found


def _backend():
    system = platform.system()
    if system == "Darwin":
        return cv2.CAP_AVFOUNDATION
    if system == "Windows":
        # DirectShow by default: it takes the MJPG/120 fps request reliably. BOUNCER_CAM_BACKEND=msmf tries Media
        # Foundation instead (compare with cam_check --headless if frames come late).
        return cv2.CAP_MSMF if os.environ.get("BOUNCER_CAM_BACKEND", "").lower() == "msmf" else cv2.CAP_DSHOW
    return cv2.CAP_V4L2


class Camera:
    """One camera, read continuously in a background thread.

    process: optional function(gray) -> result. It runs in the reader thread on every frame, and the newest
    result is kept with its frame's timestamp. Every (seq, t, result) is also appended to `history`.
    """

    def __init__(self, index, width=WIDTH, height=HEIGHT, fps=FPS, process=None, history_len=64,
                 rotate_180=ROTATE_180, name=None):
        self.index = index
        self.name = name or f"index{index}"
        self.rotate_180 = rotate_180
        self.cap = cv2.VideoCapture(index, _backend())
        if not self.cap.isOpened():
            raise RuntimeError(
                f"Camera {index} did not open. On macOS, check System Settings > Privacy & Security > Camera "
                "for your terminal app."
            )
        # FOURCC is ignored on macOS (AVFoundation decodes MJPG itself); it matters on Windows and Linux.
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        # Again, last: Windows DirectShow resets the format to YUY2 (~10 fps) when size or fps is set after it
        # (measured 2026-12-16: MJPG set last gives 120 fps, set first gives 11 fps).
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.process = process
        self.on_frame = None  # optional function(t, gray), called in the reader thread after process (recording)
        self.history = collections.deque(maxlen=history_len)  # (seq, t, result), appended by the reader thread
        self._lock = threading.Lock()
        self._frame = None
        self._t = 0.0
        self._seq = 0
        self._result = None
        self._stamps = collections.deque(maxlen=int(fps * 2))
        self._running = True
        self._thread = threading.Thread(target=self._loop, name=self.name, daemon=True)
        self._thread.start()

    def _loop(self):
        while self._running:
            ok, frame = self.cap.read()
            t = time.perf_counter()
            if not ok:
                time.sleep(0.002)
                continue
            gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            if self.rotate_180:
                gray = cv2.rotate(gray, cv2.ROTATE_180)  # before detection, so ball pixels are upright too
            result = self.process(gray) if self.process else None
            with self._lock:
                self._seq += 1
                self._frame, self._t, self._result = gray, t, result
                self._stamps.append(t)
                self.history.append((self._seq, t, result))
            if self.on_frame is not None:
                self.on_frame(t, gray)

    def latest(self):
        """(seq, t, gray, result) of the newest frame. seq is 0 until the first frame arrives."""
        with self._lock:
            return self._seq, self._t, self._frame, self._result

    def history_since(self, seq):
        """(seq, t, result) entries newer than seq, oldest first. Safe to call from another thread."""
        with self._lock:
            return [h for h in self.history if h[0] > seq]

    def stats(self):
        """Frame rate and frame-interval spread over the last ~2 s, from arrival timestamps."""
        with self._lock:
            stamps = np.array(self._stamps)
        if len(stamps) < 3:
            return {"fps": 0.0, "dt_med_ms": 0.0, "dt_max_ms": 0.0, "late": 0}
        dt = np.diff(stamps) * 1000.0
        med = float(np.median(dt))
        return {
            "fps": (len(stamps) - 1) / (stamps[-1] - stamps[0]),
            "dt_med_ms": med,
            "dt_max_ms": float(dt.max()),
            "late": int((dt > 1.5 * med).sum()),  # intervals long enough to hide a skipped frame
        }

    def close(self):
        self._running = False
        self._thread.join(timeout=1.0)
        self.cap.release()


def open_pair(indexes=None, process_factory=None, **kw):
    """Open two cameras. process_factory(i) gives each camera its own processing function, or None."""
    indexes = list(indexes) if indexes else find_arducams()
    if len(indexes) < 2:
        raise RuntimeError(f"Found {len(indexes)} Arducam(s); need 2. Indexes seen: {indexes}")
    cams = []
    try:
        for name, i in zip(NAMES, indexes[:2]):
            cams.append(Camera(i, process=process_factory(i) if process_factory else None, name=name, **kw))
    except Exception:
        for c in cams:
            c.close()
        raise
    return cams


def stats_text(cam):
    s = cam.stats()
    return f"{cam.name}  {s['fps']:5.1f} fps  dt {s['dt_med_ms']:.1f} ms (max {s['dt_max_ms']:.0f})  late {s['late']}"
