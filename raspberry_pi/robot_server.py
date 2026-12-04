#!/usr/bin/env python3
"""
Robot control server - runs on the Raspberry Pi.

Starts automatically on boot and serves a phone-friendly page at
    http://192.168.4.50:5000
(join the "RobotNet" WiFi from your phone first). The page has:
    ENROLL  - takes the face snapshots using the robot's camera
    START   - starts face tracking (the robot begins moving)
    STOP    - stops tracking and the robot immediately (always works)
    GO HOME - drives back to the start spot by replaying its recorded moves in reverse

Tracking does NOT start by itself on boot - nothing moves until you tap START.
Only one of enroll/tracking can use the camera at a time.
"""

import os
import pickle
import signal
import subprocess
import threading
import time

import cv2
import numpy as np
import requests
import face_recognition
from flask import Flask, Response, jsonify, request
from picamera2 import Picamera2

# ═══════════════════════════════════════════════
#  CONFIG
# ═══════════════════════════════════════════════
ROBOT_HOST = "192.168.4.1"            # the ESP32's access-point address
ROBOT_BASE = f"http://{ROBOT_HOST}"
PORT = 5000

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
ENROLL_FILE = os.path.join(BASE_DIR, "enrolled_faces.pkl")

# vision / behaviour - same values as the tested step7 script
FOCAL_LENGTH = 1786.7                 # from step4 calibration
REAL_FACE_WIDTH_MM = 150
MATCH_THRESHOLD = 0.5
YAW_THRESHOLD = 18                    # degrees before "turned away"
CENTRE_DEAD = 0.15                    # horizontal dead zone for steering
# Steering direction while approaching.
#   False: face on the LEFT of the camera picture -> robot sends /L
#   True : swapped - face on the LEFT of the picture -> robot sends /R
# (If the robot turns AWAY from you as you step sideways, flip this.)
SWAP_STEERING = True
STOP_DIST = 1.0                       # metres - stop here
SLOW_DIST = 1.6                       # metres - start slowing here
SPEED_FAST = 100
SPEED_SLOW = 85                       # used for turning/circling
RECHECK_FRAMES = 10                   # full recognition every N frames
MAX_MISSES = 15                       # consecutive misses before "lost"
CONFIRM_FRAMES = 3                    # matches needed before robot moves
CMD_INTERVAL = 0.35                   # seconds between repeated commands
SCALE = 0.5

# low light
LOW_LIGHT_TARGET = 110                # frames darker than this (0-255 average) get brightened
LOW_LIGHT_MIN_GAMMA = 0.4             # limit on brightening - stronger boost = more noise
MAX_EXPOSURE_US = 100000              # camera may expose up to 1/10 s when it is dark

# enrollment
ENROLL_SNAPS = 8
ENROLL_MIN_SNAPS = 3
ENROLL_FIRST_DELAY = 5.0              # time to get into position before snap 1
ENROLL_DELAY = 3.0                    # seconds between snaps
ENROLL_MAX_ATTEMPTS = 24

# go home (retrace): plays the recorded driving back in reverse
HOME_MAX_PAUSE = 0.6                  # cap on replayed stationary pauses (seconds)
HOME_SCALE_MOVE = 1.0                 # >1 drives back further, <1 shorter (forward/back legs)
HOME_SCALE_TURN = 1.0                 # same for turns - turns skid, so tune after a test
DEFAULT_FWD_SPEED = 100               # ESP32 sketch defaults, used if no speed was sent yet
DEFAULT_TURN_SPEED = 85

# tray (two mirrored servos on the ESP32: /TRAYUP and /TRAYDOWN)
#   "identified": tray goes UP the first time the guest is recognised
#   "arrived"   : tray goes UP only once the robot has stopped in front of the guest
TRAY_UP_WHEN = "identified"
TRAY_TRAVEL_S = 2.0                   # time the tray needs to finish moving (90 steps x 15 ms = 1.4 s, plus margin)
INVERSE = {"F": "B", "B": "F", "L": "R", "R": "L", "S": "S"}


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


# ═══════════════════════════════════════════════
#  SHARED STATE (read by the web page)
# ═══════════════════════════════════════════════
state_lock = threading.Lock()
state = {
    "mode": "idle",            # idle | enrolling | tracking
    "message": "Ready.",
    "error": "",
    "enrolled_name": None,
    "enrolled_count": 0,
    "enroll_done": 0,
    "enroll_total": ENROLL_SNAPS,
    "locked": False,
    "distance": None,
    "yaw": None,
    "action": None,
    "robot_ok": False,
    "home_done": 0,
    "home_total": 0,
    "tray": "down",            # down | up
}
stop_flag = threading.Event()


def set_state(**kw):
    with state_lock:
        state.update(kw)


def get_state():
    with state_lock:
        return dict(state)


# ═══════════════════════════════════════════════
#  ENROLLMENT FILE
# ═══════════════════════════════════════════════
def load_enrollment():
    try:
        with open(ENROLL_FILE, "rb") as f:
            data = pickle.load(f)
        return data["name"], list(data["encodings"])
    except (FileNotFoundError, EOFError, KeyError, pickle.UnpicklingError):
        return None, []


def refresh_enrollment_info():
    name, encs = load_enrollment()
    set_state(enrolled_name=name, enrolled_count=len(encs))


# ═══════════════════════════════════════════════
#  ROBOT (ESP32) COMMANDS
# ═══════════════════════════════════════════════
_last = {"cmd": None, "time": 0.0, "speed": None, "turn": None}


class PathRecorder:
    """Remembers every driving command sent to the robot and how long it ran."""

    def __init__(self):
        self.lock = threading.Lock()
        self.segs = []        # closed segments: (cmd, speed, duration_seconds)
        self.cur = None       # open segment: [cmd, speed, start_time]

    def _close(self, now):
        if self.cur:
            cmd, speed, t0 = self.cur
            dur = now - t0
            if dur > 0.05:    # ignore tiny blips
                self.segs.append((cmd, speed, dur))
            self.cur = None

    def note(self, cmd, speed, now):
        with self.lock:
            if self.cur and self.cur[0] == cmd and self.cur[1] == speed:
                return        # same state carries on
            self._close(now)
            self.cur = [cmd, speed, now]

    def snapshot(self):
        with self.lock:
            self._close(time.time())
            return list(self.segs)

    def pop_last(self):
        with self.lock:
            if self.segs:
                self.segs.pop()

    def shrink_last(self, keep_fraction):
        with self.lock:
            if self.segs:
                cmd, speed, dur = self.segs[-1]
                dur *= max(0.0, min(1.0, keep_fraction))
                if dur > 0.05:
                    self.segs[-1] = (cmd, speed, dur)
                else:
                    self.segs.pop()

    def clear(self):
        with self.lock:
            self.segs = []
            self.cur = None

    def stats(self):
        with self.lock:
            moves = [sg for sg in self.segs if sg[0] != "S"]
            n = len(moves)
            secs = sum(sg[2] for sg in moves)
            if self.cur and self.cur[0] != "S":
                n += 1
                secs += time.time() - self.cur[2]
        return {"path_moves": n, "path_secs": round(secs, 1)}


recorder = PathRecorder()


def robot_get(path, timeout=1.0):
    try:
        requests.get(f"{ROBOT_BASE}{path}", timeout=timeout)
        set_state(robot_ok=True)
        return True
    except requests.exceptions.RequestException:
        set_state(robot_ok=False)
        return False


def send_cmd(cmd):
    # once Stop has been pressed, never send a movement command again
    if stop_flag.is_set() and cmd != "S":
        return
    now = time.time()
    if cmd == _last["cmd"] and now - _last["time"] < CMD_INTERVAL:
        return
    _last["cmd"] = cmd
    _last["time"] = now
    if cmd in ("F", "B"):
        spd = _last["speed"] if _last["speed"] is not None else DEFAULT_FWD_SPEED
    elif cmd in ("L", "R"):
        spd = _last["turn"] if _last["turn"] is not None else DEFAULT_TURN_SPEED
    else:
        spd = None
    recorder.note(cmd, spd, now)
    robot_get(f"/{cmd}")


def set_speed(spd):
    if spd == _last["speed"]:
        return
    _last["speed"] = spd
    robot_get(f"/SPD?v={spd}")


def set_turn_speed(spd):
    if spd == _last["turn"]:
        return
    _last["turn"] = spd
    robot_get(f"/TURNSPD?v={spd}")


def force_stop():
    robot_get("/S", timeout=1.5)


_tray_try = {"time": 0.0}


def tray_set(up, retries=2):
    """Moves the tray up/down. Returns True if the ESP32 accepted the command."""
    path = "/TRAYUP" if up else "/TRAYDOWN"
    for _ in range(retries + 1):
        if robot_get(path, timeout=1.5):
            set_state(tray="up" if up else "down")
            log(f"Tray {'UP' if up else 'DOWN'}")
            return True
        time.sleep(0.2)
    log("Tray command failed - robot not reachable")
    return False


def tray_raise_once():
    """Called every frame while tracking; only acts if the tray is still down."""
    if get_state()["tray"] == "up":
        return
    now = time.time()
    if now - _tray_try["time"] < 3.0:          # don't hammer a dead link
        return
    _tray_try["time"] = now
    tray_set(True, retries=0)


def robot_health_loop():
    """Pings the ESP32 every few seconds so the page can show link status."""
    while True:
        robot_get("/SPD", timeout=1.0)    # no argument = read-only, changes nothing
        time.sleep(3)


# ═══════════════════════════════════════════════
#  CAMERA + PREVIEW
# ═══════════════════════════════════════════════
_preview_lock = threading.Lock()
_preview_jpeg = None


def publish_preview(bgr):
    global _preview_jpeg
    ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 70])
    if ok:
        with _preview_lock:
            _preview_jpeg = buf.tobytes()


def _make_placeholder():
    img = np.full((240, 320, 3), 24, dtype=np.uint8)
    cv2.putText(img, "Camera idle", (80, 125), cv2.FONT_HERSHEY_SIMPLEX,
                0.8, (140, 140, 140), 2)
    ok, buf = cv2.imencode(".jpg", img)
    return buf.tobytes()


PLACEHOLDER = _make_placeholder()


def open_camera():
    cam = Picamera2()
    cam.configure(cam.create_preview_configuration(
        main={"size": (640, 480)},
        controls={"FrameDurationLimits": (33333, MAX_EXPOSURE_US)}))   # 30 fps in light, down to 10 fps in the dark
    cam.start()
    time.sleep(2)                          # let auto-exposure settle
    return cam


def close_camera(cam):
    if cam is None:
        return
    for fn in (cam.stop, cam.close):       # close() releases it for the next worker
        try:
            fn()
        except Exception:
            pass


def grab_rgb(cam):
    frame = cam.capture_array()
    return np.ascontiguousarray(frame[:, :, :3])


_clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))


def enhance(rgb):
    """Brightens dim frames (gamma lift + local contrast) so faces are easier to
    find and match. Frames that are already bright are returned untouched."""
    mean = float(rgb[::4, ::4].mean())               # cheap brightness estimate
    if mean >= LOW_LIGHT_TARGET:
        return rgb
    mean = max(mean, 1.0)
    gamma = np.log(LOW_LIGHT_TARGET / 255.0) / np.log(mean / 255.0)   # <1 brightens
    gamma = max(gamma, LOW_LIGHT_MIN_GAMMA)
    table = (np.power(np.arange(256) / 255.0, gamma) * 255).astype(np.uint8)
    out = cv2.LUT(rgb, table)
    # local contrast, faded in gradually as it gets darker (no sudden change at the threshold)
    strength = min(1.0, (LOW_LIGHT_TARGET - mean) / (LOW_LIGHT_TARGET * 0.5))
    if strength > 0.05:
        lab = cv2.cvtColor(out, cv2.COLOR_RGB2LAB)
        l, a, b = cv2.split(lab)
        l = cv2.addWeighted(_clahe.apply(l), strength, l, 1.0 - strength, 0)
        out = cv2.cvtColor(cv2.merge((l, a, b)), cv2.COLOR_LAB2RGB)
    return np.ascontiguousarray(out)


# ═══════════════════════════════════════════════
#  VISION HELPERS (unchanged from step7)
# ═══════════════════════════════════════════════
def estimate_yaw(landmarks):
    left_eye = np.mean(landmarks["left_eye"], axis=0)
    right_eye = np.mean(landmarks["right_eye"], axis=0)
    nose_tip = np.mean(landmarks["nose_tip"], axis=0)
    eye_mid_x = (left_eye[0] + right_eye[0]) / 2
    eye_span = abs(right_eye[0] - left_eye[0])
    if eye_span == 0:
        return 0.0
    return ((nose_tip[0] - eye_mid_x) / (eye_span / 2)) * 45


def speed_for_distance(dist_m):
    if dist_m >= SLOW_DIST:
        return SPEED_FAST
    if dist_m <= STOP_DIST:
        return 0
    t = (dist_m - STOP_DIST) / (SLOW_DIST - STOP_DIST)
    return int(SPEED_SLOW + t * (SPEED_FAST - SPEED_SLOW))


# ═══════════════════════════════════════════════
#  WORKER: ENROLL
# ═══════════════════════════════════════════════
def enroll_worker(name):
    cam = None
    try:
        log(f"Enrollment started for '{name}'")
        cam = open_camera()
        set_state(enroll_done=0, enroll_total=ENROLL_SNAPS, locked=False,
                  distance=None, yaw=None, action=None, error="")
        encodings = []
        attempts = 0
        next_snap = time.time() + ENROLL_FIRST_DELAY
        last_pub = 0.0

        while (not stop_flag.is_set() and len(encodings) < ENROLL_SNAPS
               and attempts < ENROLL_MAX_ATTEMPTS):
            rgb = grab_rgb(cam)
            now = time.time()

            if now < next_snap:                       # waiting / countdown
                if now - last_pub > 0.2:
                    publish_preview(cv2.cvtColor(enhance(rgb), cv2.COLOR_RGB2BGR))
                    last_pub = now
                secs = int(next_snap - now) + 1
                set_state(message=f"Snap {len(encodings) + 1}/{ENROLL_SNAPS} in {secs}s "
                                  f"- face the camera, vary your angle a little")
                continue

            attempts += 1
            rgb = enhance(rgb)                        # brightens dim frames; no-op in good light
            locations = face_recognition.face_locations(rgb, model="hog")
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            if len(locations) == 1:
                encodings.append(face_recognition.face_encodings(rgb, locations)[0])
                t, r, b, l = locations[0]
                cv2.rectangle(bgr, (l, t), (r, b), (0, 255, 0), 2)
                set_state(enroll_done=len(encodings),
                          message=f"Saved snap {len(encodings)}/{ENROLL_SNAPS}")
            else:
                set_state(message=f"Saw {len(locations)} faces (need exactly 1) - retrying")
            publish_preview(bgr)
            last_pub = time.time()
            next_snap = time.time() + ENROLL_DELAY

        if stop_flag.is_set():
            set_state(message="Enrollment cancelled. Previous face kept.")
        elif len(encodings) >= ENROLL_MIN_SNAPS:
            tmp = ENROLL_FILE + ".tmp"               # write-then-rename: no half-written file
            with open(tmp, "wb") as f:
                pickle.dump({"name": name, "encodings": encodings}, f)
            os.replace(tmp, ENROLL_FILE)
            refresh_enrollment_info()
            set_state(message=f"Enrolled '{name}' with {len(encodings)} snaps. Tap START when ready.")
            log(f"Enrolled '{name}' with {len(encodings)} snaps")
        else:
            set_state(message=f"Only {len(encodings)} good snaps (need {ENROLL_MIN_SNAPS}). "
                              f"Check lighting and try again. Previous face kept.")
    except Exception as e:
        log(f"Enrollment error: {e!r}")
        set_state(error=f"Enrollment failed: {e}", message="Enrollment failed.")
    finally:
        close_camera(cam)
        set_state(mode="idle")


# ═══════════════════════════════════════════════
#  WORKER: TRACK  (logic ported 1:1 from step7)
# ═══════════════════════════════════════════════
def tracking_worker():
    cam = None
    try:
        name, known_encodings = load_enrollment()
        if not known_encodings:
            set_state(error="No face enrolled yet.", message="Enroll a face first.")
            return
        log(f"Tracking started for '{name}' ({len(known_encodings)} encodings)")
        cam = open_camera()
        set_state(error="", locked=False, distance=None, yaw=None, action=None,
                  message=f"Tracking {name} - scanning...")

        locked = False
        locked_box = None          # (top, right, bottom, left) in FULL-SIZE coordinates
        miss_count = 0
        confirm_count = 0
        frame_count = 0
        last_pub = 0.0

        while not stop_flag.is_set():
            frame_count += 1
            rgb = grab_rgb(cam)
            small = np.ascontiguousarray(cv2.resize(rgb, (0, 0), fx=SCALE, fy=SCALE))
            small = enhance(small)          # brightens dim frames; no-op in good light

            # live preview (box from the previous iteration) - shows what the robot sees
            now = time.time()
            if now - last_pub > 0.25:
                bgr = cv2.cvtColor(enhance(rgb), cv2.COLOR_RGB2BGR)
                if locked and locked_box:
                    t, r, b, l = locked_box
                    cv2.rectangle(bgr, (l, t), (r, b), (0, 255, 0), 2)
                publish_preview(bgr)
                last_pub = now

            locations = face_recognition.face_locations(small, model="hog")

            if not locations:
                miss_count += 1
                confirm_count = 0
                if not locked:
                    set_state(message=f"Tracking {name} - no face seen "
                                      f"(too dark, too far, or turned away?)")
                if miss_count >= MAX_MISSES:
                    if locked:
                        log(f"Frame {frame_count}: target lost, scanning...")
                    locked = False
                    locked_box = None
                    miss_count = 0
                    send_cmd("S")
                    set_state(locked=False, distance=None, yaw=None, action="scanning",
                              message=f"Tracking {name} - target lost, scanning...")
                continue

            do_full_check = (not locked) or (frame_count % RECHECK_FRAMES == 0)
            chosen = None

            if do_full_check:
                encodings = face_recognition.face_encodings(small, locations)
                best_dist = 999
                best_seen = 999.0
                for loc, enc in zip(locations, encodings):
                    dist = float(np.min(face_recognition.face_distance(known_encodings, enc)))
                    best_seen = min(best_seen, dist)
                    if dist < MATCH_THRESHOLD and dist < best_dist:
                        best_dist = dist
                        chosen = loc

                if chosen:
                    locked = True
                    miss_count = 0
                    t, r, b, l = [int(v / SCALE) for v in chosen]
                    locked_box = (t, r, b, l)
                else:
                    miss_count += 1
                    confirm_count = 0
                    if not locked:
                        set_state(message=f"Tracking {name} - {len(locations)} face(s) seen, "
                                          f"closest match {best_seen:.2f} (needs under {MATCH_THRESHOLD})")
            else:
                # lightweight tracking: pick the face closest to the last known box
                if locked_box:
                    lt, lr, lb, ll = locked_box
                    lcx, lcy = (ll + lr) / 2, (lt + lb) / 2
                    best_d = float("inf")
                    chosen_full = None
                    for loc in locations:
                        t, r, b, l = [int(v / SCALE) for v in loc]
                        cx, cy = (l + r) / 2, (t + b) / 2
                        d = ((cx - lcx) ** 2 + (cy - lcy) ** 2) ** 0.5
                        if d < best_d:
                            best_d = d
                            chosen_full = (t, r, b, l)
                    box_w = lr - ll
                    if chosen_full is not None and best_d < box_w * 1.5:
                        locked_box = chosen_full
                        miss_count = 0
                        chosen = "tracked"
                    else:
                        miss_count += 1
                        confirm_count = 0

            if not locked or chosen is None:
                continue

            confirm_count += 1
            if confirm_count < CONFIRM_FRAMES:
                send_cmd("S")
                continue

            t, r, b, l = locked_box
            box_width_px = max(r - l, 1)
            distance_m = (FOCAL_LENGTH * REAL_FACE_WIDTH_MM) / (box_width_px * 1000)

            # yaw needs landmarks - only recompute on full-check frames to save time
            if do_full_check and chosen != "tracked":
                landmarks_list = face_recognition.face_landmarks(small, [
                    tuple(int(v * SCALE) for v in (t, r, b, l))
                ])
                yaw = estimate_yaw(landmarks_list[0]) if landmarks_list else 0.0
            else:
                yaw = 0.0          # assume facing during lightweight tracking frames

            is_facing = abs(yaw) < YAW_THRESHOLD

            if not is_facing:
                cmd = "R" if yaw > 0 else "L"
                set_turn_speed(SPEED_SLOW)
                action = "circling right" if yaw > 0 else "circling left"
            elif distance_m > STOP_DIST:
                spd = speed_for_distance(distance_m)
                set_speed(spd)
                if spd <= 0:
                    cmd, action = "S", "in position"
                else:
                    frame_cx = 640 / 2
                    face_cx = (l + r) / 2
                    offset = (face_cx - frame_cx) / 640
                    if offset < -CENTRE_DEAD:
                        cmd = "R" if SWAP_STEERING else "L"
                        action = "steer right" if cmd == "R" else "steer left"
                    elif offset > CENTRE_DEAD:
                        cmd = "L" if SWAP_STEERING else "R"
                        action = "steer right" if cmd == "R" else "steer left"
                    else:
                        cmd, action = "F", "approaching"
            else:
                cmd, action = "S", "in position"
                set_speed(0)

            # tray goes up once (the guest has been identified)
            if TRAY_UP_WHEN == "identified" or (TRAY_UP_WHEN == "arrived" and action == "in position"):
                tray_raise_once()

            send_cmd(cmd)
            set_state(locked=True, distance=round(distance_m, 2), yaw=round(float(yaw)),
                      action=action, message=f"Tracking {name}")
            if frame_count % 5 == 0:
                log(f"Frame {frame_count}: {name}  dist={distance_m:.2f}m  "
                    f"yaw={yaw:+.0f}deg  -> {action} ({cmd})")

    except Exception as e:
        log(f"Tracking error: {e!r}")
        set_state(error=f"Tracking failed: {e}", message="Tracking failed - robot stopped.")
    finally:
        recorder.note("S", None, time.time())   # path log: the robot is stopped from here
        force_stop()                       # always the LAST command the robot gets
        close_camera(cam)
        set_state(mode="idle", locked=False, distance=None, yaw=None, action=None)
        log("Tracking stopped")


# ═══════════════════════════════════════════════
#  WORKER: GO HOME (retrace the recorded path in reverse)
# ═══════════════════════════════════════════════
def home_worker():
    try:
        # 1. lower the tray first (before any driving)
        if get_state()["tray"] == "up":
            set_state(error="", message="Lowering the tray...")
            if not tray_set(False):
                set_state(error="Could not lower the tray (robot link down) - not driving.",
                          message="Return cancelled.")
                return
            end = time.time() + TRAY_TRAVEL_S
            while time.time() < end:
                if stop_flag.is_set():
                    set_state(message="Return cancelled. Tap GO HOME to carry on.")
                    return
                time.sleep(0.05)

        # 2. then drive home
        recorder.note("S", None, time.time())      # make sure the open segment is a stop
        segs = recorder.snapshot()
        moves = [sg for sg in segs if sg[0] != "S"]
        if not moves:
            set_state(message="Nothing to retrace - the robot hasn't moved from the start spot.")
            return
        total = len(segs)
        set_state(error="", home_done=0, home_total=total, locked=False, distance=None,
                  yaw=None, action=None,
                  message=f"Returning to start - retracing {len(moves)} moves...")
        log(f"Go home: replaying {total} segments in reverse")

        t_base = time.time()
        elapsed = 0.0
        cancelled = False
        for idx, (cmd, speed, dur) in enumerate(reversed(segs)):
            if stop_flag.is_set():
                cancelled = True
                break
            inv = INVERSE[cmd]
            if inv in ("F", "B"):
                hold = dur * HOME_SCALE_MOVE
                robot_get(f"/SPD?v={speed}")
            elif inv in ("L", "R"):
                hold = dur * HOME_SCALE_TURN
                robot_get(f"/TURNSPD?v={speed}")
            else:
                hold = min(dur, HOME_MAX_PAUSE)
            robot_get(f"/{inv}")
            seg_start = elapsed
            elapsed += hold
            target = t_base + elapsed             # absolute schedule: HTTP delays don't pile up
            while time.time() < target:
                if stop_flag.is_set():
                    cancelled = True
                    break
                time.sleep(0.02)
            if cancelled:
                done = (time.time() - (t_base + seg_start)) / hold if hold > 0 else 0.0
                recorder.shrink_last(1.0 - done)  # keep only the part not yet undone
                break
            recorder.pop_last()                   # this leg is undone - forget it
            set_state(home_done=idx + 1)

        if cancelled:
            set_state(message="Return cancelled. Tap GO HOME to carry on from here.")
        elif not get_state()["robot_ok"]:
            set_state(message="Could not reach the robot during the return.")
        else:
            recorder.clear()
            set_state(message="Back at the start position.")
            log("Go home finished")
    except Exception as e:
        log(f"Go home error: {e!r}")
        set_state(error=f"Return failed: {e}", message="Return failed - robot stopped.")
    finally:
        force_stop()
        set_state(mode="idle", home_done=0, home_total=0)


# ═══════════════════════════════════════════════
#  WORKER MANAGEMENT
# ═══════════════════════════════════════════════
def start_worker(target, mode, *args):
    with state_lock:
        if state["mode"] != "idle":
            return False, f"Busy: currently {state['mode']}. Tap STOP first."
        state["mode"] = mode
        state["error"] = ""
    stop_flag.clear()
    _last.update(cmd=None, speed=None, turn=None)   # re-send speeds on first use
    threading.Thread(target=target, args=args, daemon=True).start()
    return True, ""


# ═══════════════════════════════════════════════
#  WEB PAGE
# ═══════════════════════════════════════════════
PAGE = r"""<!DOCTYPE html>
<html lang="en"><head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Robot Control</title>
<style>
:root{--bg:#0a0a0f;--panel:#12121a;--border:#1e1e2e;--accent:#00c8ff;--accent2:#7c3aed;
--green:#22c55e;--red:#ff4060;--amber:#f59e0b;--text:#e2e8f0;--muted:#64748b}
*{box-sizing:border-box;margin:0;padding:0;-webkit-tap-highlight-color:transparent}
body{background:var(--bg);color:var(--text);font-family:'Segoe UI',system-ui,sans-serif;
min-height:100dvh;display:flex;flex-direction:column;align-items:center;padding:16px;gap:12px}
h1{font-size:1.25rem;font-weight:700;letter-spacing:5px;text-transform:uppercase;
background:linear-gradient(90deg,var(--accent),var(--accent2));-webkit-background-clip:text;
-webkit-text-fill-color:transparent}
.sub{font-size:.62rem;letter-spacing:3px;color:var(--muted);margin-top:-6px}
.card{width:100%;max-width:420px;background:var(--panel);border:1px solid var(--border);
border-radius:14px;padding:12px 14px}
.row{display:flex;align-items:center;justify-content:space-between;gap:10px}
.badge{font-size:.7rem;font-weight:700;letter-spacing:2px;padding:4px 12px;border-radius:999px;
border:1px solid var(--border)}
.badge.idle{color:var(--muted)}.badge.enrolling{color:var(--amber);border-color:var(--amber)}
.badge.tracking{color:var(--green);border-color:var(--green)}
.badge.returning{color:var(--accent);border-color:var(--accent)}
.link{font-size:.65rem;letter-spacing:1.5px;color:var(--muted);display:flex;align-items:center;gap:6px}
.link i{width:9px;height:9px;border-radius:50%;background:var(--red);display:inline-block}
.link.ok i{background:var(--green);box-shadow:0 0 6px var(--green)}
#msg{margin-top:9px;font-size:.85rem;line-height:1.35}
#err{margin-top:6px;font-size:.78rem;color:var(--red);display:none}
.cam{width:100%;max-width:420px;border-radius:14px;overflow:hidden;border:1px solid var(--border);
background:#000;aspect-ratio:4/3}
.cam img{width:100%;height:100%;object-fit:cover;display:block}
label{font-size:.6rem;letter-spacing:2px;text-transform:uppercase;color:var(--muted)}
input{flex:1;min-width:0;background:#0d0d14;border:1px solid var(--border);border-radius:10px;
padding:10px 12px;color:var(--text);font-size:.9rem;outline:none}
input:focus{border-color:var(--accent)}
button{border:none;border-radius:12px;font-weight:700;letter-spacing:1.5px;cursor:pointer;
color:#fff;font-size:.8rem;padding:11px 14px;transition:transform .08s,opacity .15s}
button:active{transform:scale(.96)}button:disabled{opacity:.35;pointer-events:none}
.enroll{background:linear-gradient(135deg,var(--accent2),var(--accent))}
.small{font-size:.7rem;color:var(--muted);margin-top:8px}
.bar{height:6px;background:#1e1e2e;border-radius:99px;margin-top:8px;overflow:hidden}
.bar div{height:100%;width:0;background:linear-gradient(90deg,var(--accent2),var(--accent));
transition:width .3s}
.big{display:flex;gap:10px;width:100%;max-width:420px}
.big button{flex:1;padding:20px 10px;font-size:1.05rem;border-radius:16px}
.start{background:#15803d}.stop{background:#b91c1c}
.homebtn{width:100%;background:linear-gradient(135deg,#0ea5e9,#6366f1);padding:16px 10px;font-size:1rem;border-radius:14px}
.linkbtn{background:none;color:var(--muted);font-weight:600;letter-spacing:0;padding:8px 0 0;font-size:.72rem;text-decoration:underline}
.grid{display:grid;grid-template-columns:repeat(4,1fr);gap:8px;width:100%;max-width:420px}
.grid .card{padding:9px 6px;text-align:center}
.grid .k{font-size:.5rem;letter-spacing:1.5px;text-transform:uppercase;color:var(--muted)}
.grid .v{font-size:.82rem;font-weight:700;margin-top:3px;word-break:break-word}
details{width:100%;max-width:420px;font-size:.75rem;color:var(--muted)}
summary{cursor:pointer;padding:6px 2px}
.pwr{background:#334155;margin-top:6px;width:100%}
</style></head><body>
<h1>Robot Control</h1>
<div class="sub">RASPBERRY PI · FACE TRACKING</div>

<div class="card">
  <div class="row"><span class="badge idle" id="mode">IDLE</span>
  <span class="link" id="link"><i></i>ROBOT LINK</span></div>
  <div id="msg">Connecting...</div><div id="err"></div>
</div>

<div class="cam"><img id="preview" alt="camera"></div>

<div class="card">
  <label>Name to enroll</label>
  <div class="row" style="margin-top:6px">
    <input id="name" value="Navindu" maxlength="40">
    <button class="enroll" id="btnEnroll">ENROLL FACE</button>
  </div>
  <div class="small" id="enrolled">Nobody enrolled yet</div>
  <div class="bar"><div id="bar"></div></div>
</div>

<div class="big">
  <button class="start" id="btnStart">▶ START</button>
  <button class="stop" id="btnStop">■ STOP</button>
</div>

<div class="card">
  <button class="homebtn" id="btnHome">⌂ GO HOME</button>
  <div class="small" id="pathInfo">No path recorded yet</div>
  <div class="bar"><div id="homeBar"></div></div>
  <button class="linkbtn" id="btnSetHome">Set home here (forget the path)</button>
</div>

<div class="card">
  <div class="row"><label>Tray</label><span class="badge idle" id="trayState">DOWN</span></div>
  <div class="row" style="margin-top:8px">
    <button class="enroll" id="btnTrayUp" style="flex:1">TRAY UP</button>
    <button class="enroll" id="btnTrayDown" style="flex:1">TRAY DOWN</button>
  </div>
  <div class="small">Goes up when the guest is found. Goes down automatically when you tap GO HOME.</div>
</div>

<div class="grid">
  <div class="card"><div class="k">Target</div><div class="v" id="gT">-</div></div>
  <div class="card"><div class="k">Distance</div><div class="v" id="gD">-</div></div>
  <div class="card"><div class="k">Yaw</div><div class="v" id="gY">-</div></div>
  <div class="card"><div class="k">Action</div><div class="v" id="gA">-</div></div>
</div>

<details><summary>Power</summary>
<button class="pwr" id="btnOff">SHUT DOWN PI</button></details>

<script>
const $=id=>document.getElementById(id);
let mode='idle', enrolledName=null;

async function post(path, body){
  try{
    const r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify(body||{})});
    return await r.json();
  }catch(e){return {ok:false,error:'Cannot reach the Pi'};}
}
function showErr(t){const e=$('err');e.textContent=t||'';e.style.display=t?'block':'none';}

function render(s){
  mode=s.mode; enrolledName=s.enrolled_name;
  $('mode').textContent=s.mode.toUpperCase(); $('mode').className='badge '+s.mode;
  $('link').className='link'+(s.robot_ok?' ok':'');
  $('msg').textContent=s.message; showErr(s.error);
  $('enrolled').textContent=s.enrolled_name
    ? 'Enrolled: '+s.enrolled_name+' ('+s.enrolled_count+' snaps)' : 'Nobody enrolled yet';
  $('bar').style.width=(s.mode==='enrolling'?(100*s.enroll_done/s.enroll_total):0)+'%';
  $('btnEnroll').disabled = s.mode!=='idle';
  $('btnStart').disabled  = s.mode!=='idle' || !s.enrolled_name;
  $('btnHome').disabled   = s.path_moves<1 || s.mode==='enrolling' || s.mode==='returning';
  $('btnSetHome').disabled = s.mode!=='idle';
  $('pathInfo').textContent = s.path_moves>0
    ? 'Path recorded: '+s.path_secs+' s of driving'
    : 'No path recorded yet - it starts when tracking moves the robot';
  $('homeBar').style.width=(s.mode==='returning' && s.home_total ? 100*s.home_done/s.home_total : 0)+'%';
  $('trayState').textContent = (s.tray||'down').toUpperCase();
  $('trayState').className = 'badge ' + (s.tray==='up' ? 'tracking' : 'idle');
  $('btnTrayUp').disabled   = s.mode==='returning' || s.tray==='up';
  $('btnTrayDown').disabled = s.mode==='returning' || s.tray==='down';
  $('gT').textContent = s.mode==='tracking' ? (s.locked?'LOCKED':'SEARCH') : '-';
  $('gD').textContent = s.distance!=null ? s.distance+' m' : '-';
  $('gY').textContent = s.yaw!=null ? (s.yaw>0?'+':'')+s.yaw+'°' : '-';
  $('gA').textContent = s.action || '-';
}
async function poll(){
  try{const r=await fetch('/status',{cache:'no-store'}); render(await r.json());}
  catch(e){$('msg').textContent='Cannot reach the Pi - check you are on the RobotNet WiFi'; $('link').className='link';}
  setTimeout(poll,700);
}
let loading=false;
function refreshPreview(){
  if(loading) return; loading=true;
  const im=new Image();
  im.onload=()=>{$('preview').src=im.src;loading=false;};
  im.onerror=()=>{loading=false;};
  im.src='/preview.jpg?t='+Date.now();
}
setInterval(refreshPreview, 450);

$('btnEnroll').onclick=async()=>{
  if(enrolledName && !confirm('Replace the enrolled face ('+enrolledName+')?')) return;
  const r=await post('/enroll',{name:$('name').value}); if(!r.ok) showErr(r.error);
};
$('btnStart').onclick=async()=>{const r=await post('/start'); if(!r.ok) showErr(r.error);};
$('btnStop').onclick=async()=>{await post('/stop');};
$('btnTrayUp').onclick=async()=>{const r=await post('/tray/up'); if(!r.ok) showErr(r.error);};
$('btnTrayDown').onclick=async()=>{const r=await post('/tray/down'); if(!r.ok) showErr(r.error);};
async function waitIdle(ms){
  const end=Date.now()+ms;
  while(Date.now()<end){
    try{const r=await fetch('/status',{cache:'no-store'}); const s=await r.json(); if(s.mode==='idle') return true;}catch(e){}
    await new Promise(r=>setTimeout(r,200));
  }
  return false;
}
$('btnHome').onclick=async()=>{
  if(mode==='tracking'){
    await post('/stop');
    if(!await waitIdle(6000)){showErr('Could not stop tracking - tap STOP first'); return;}
  }
  const r=await post('/home'); if(!r.ok) showErr(r.error);
};
$('btnSetHome').onclick=async()=>{
  if(!confirm("Treat the robot's current spot as the new start position? The recorded path will be forgotten.")) return;
  const r=await post('/sethome'); if(!r.ok) showErr(r.error);
};
$('btnOff').onclick=async()=>{
  if(confirm('Shut down the Pi? Wait about 15 seconds, then switch off power.'))
    await post('/shutdown');
};
poll(); refreshPreview();
</script></body></html>
"""

# ═══════════════════════════════════════════════
#  WEB ROUTES
# ═══════════════════════════════════════════════
app = Flask(__name__)


@app.get("/")
def index():
    return Response(PAGE, mimetype="text/html")


@app.get("/status")
def status():
    data = get_state()
    data.update(recorder.stats())
    resp = jsonify(data)
    resp.headers["Cache-Control"] = "no-store"
    return resp


@app.get("/preview.jpg")
def preview():
    with _preview_lock:
        data = _preview_jpeg
    if get_state()["mode"] not in ("enrolling", "tracking") or data is None:
        data = PLACEHOLDER
    return Response(data, mimetype="image/jpeg", headers={"Cache-Control": "no-store"})


@app.post("/enroll")
def enroll():
    body = request.get_json(silent=True) or {}
    name = (body.get("name") or "").strip()[:40] or "Guest"
    ok, msg = start_worker(enroll_worker, "enrolling", name)
    return jsonify(ok=ok, error=msg)


@app.post("/start")
def start():
    if not get_state()["enrolled_name"]:
        return jsonify(ok=False, error="Enroll a face first.")
    ok, msg = start_worker(tracking_worker, "tracking")
    return jsonify(ok=ok, error=msg)


@app.post("/stop")
def stop():
    stop_flag.set()
    if get_state()["mode"] == "tracking":
        recorder.note("S", None, time.time())   # mark exactly when the robot stopped
    force_stop()                  # stop the wheels right now, don't wait for the loop
    return jsonify(ok=True)


@app.post("/tray/up")
def tray_up_route():
    if get_state()["mode"] == "returning":
        return jsonify(ok=False, error="Robot is returning - wait.")
    ok = tray_set(True)
    return jsonify(ok=ok, error="" if ok else "Could not reach the robot.")


@app.post("/tray/down")
def tray_down_route():
    if get_state()["mode"] == "returning":
        return jsonify(ok=False, error="Robot is returning - wait.")
    ok = tray_set(False)
    return jsonify(ok=ok, error="" if ok else "Could not reach the robot.")


@app.post("/home")
def go_home():
    if recorder.stats()["path_moves"] < 1:
        return jsonify(ok=False, error="Nothing recorded - the robot hasn't moved from the start spot.")
    ok, msg = start_worker(home_worker, "returning")
    return jsonify(ok=ok, error=msg)


@app.post("/sethome")
def set_home():
    with state_lock:
        if state["mode"] != "idle":
            return jsonify(ok=False, error=f"Busy: currently {state['mode']}. Tap STOP first.")
    recorder.clear()
    set_state(message="Start position set here. Path forgotten.")
    return jsonify(ok=True, error="")


@app.post("/shutdown")
def shutdown():
    stop_flag.set()
    force_stop()
    threading.Timer(1.0, lambda: subprocess.Popen(["sudo", "-n", "poweroff"])).start()
    return jsonify(ok=True)


# ═══════════════════════════════════════════════
#  MAIN
# ═══════════════════════════════════════════════
def _graceful_exit(signum, frame):
    stop_flag.set()
    force_stop()                  # never leave the robot driving if this process dies
    os._exit(0)


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, _graceful_exit)
    signal.signal(signal.SIGINT, _graceful_exit)
    refresh_enrollment_info()
    threading.Thread(target=robot_health_loop, daemon=True).start()
    log(f"Robot server starting on port {PORT} - robot at {ROBOT_BASE}")
    app.run(host="0.0.0.0", port=PORT, threaded=True, debug=False, use_reloader=False)
