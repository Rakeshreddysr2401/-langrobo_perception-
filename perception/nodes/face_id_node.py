#!/usr/bin/env python3
"""face_id_node.py — names the faces KINO sees: a family member, or "guest".

  ./rover face            starts it (the `face` layer)

Camera colour -> OpenCV YuNet (finds faces, ~20 ms at 448x252 on the Jetson CPU)
-> OpenCV SFace (a 128-number fingerprint per face) -> face_gallery.py (whose?).
Both models are OpenCV Zoo files in models/face/ (see ./rover face for where they
come from); nothing new in the image, no GPU.

Out  /vision/faces        std_msgs/String JSON, every tick (hz), also when empty:
       {"stamp": s, "w": px, "h": px, "faces": [
          {"name": "Amma" | "guest" | null (not sure yet), "seen_as": this frame's guess,
           "score": cosine, "bearing_deg": + = left of centre, "px": face width,
           "box": [x, y, w, h]}]}
In   /vision/face_cmd     std_msgs/String JSON:
       {"cmd": "enroll", "name": "Rakesh", "seconds": 15, "id": "any"}
           one person in front, looking at the robot; turning the head slowly helps
       {"cmd": "forget", "name": "Rakesh", "id": ...}
       {"cmd": "list", "id": ...}          -> names
       {"cmd": "who", "id": ...}           -> names in view (answered after ~1.6 s of looking)
Asleep (no camera frames taken) unless /vision/faces has a subscriber, a face is being
learnt, or a command came in the last 10 s -- or watching (watch_hz > 0, FACE_WATCH_HZ):
it then looks watch_hz times a second for a face (YuNet only, cheap), and at hz while a
face is there, so a family member walking up is named within ~2 s.
Out  /vision/face_event   std_msgs/String JSON, once when a known person appears (not
       stably seen for ARRIVE_GAP_S): {"event": "arrived", "name", "score", "px",
       "bearing_deg", "stamp"} -- the Pi brain greets them (langrobo_core services/greeter.py).
Out  /vision/face_result  std_msgs/String JSON: {"id", "cmd", "ok", "msg", ...}

Privacy: fingerprints + one small face picture per person, in /maps/faces/
(the Jetson's ~/rover/maps, never in git). Nothing leaves the robot from here.
"""
import json
import math
import os
import sys
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import face_gallery as fg  # noqa: E402

# OpenCV's DNN spreads every inference over ALL cores by default: on the shared Jetson
# that pushed the load average from ~6 to ~22 (2027-01-01) and steals bursts from nav.
cv2.setNumThreads(int(os.environ.get("FACE_CV_THREADS", "2")))

WAKE_S = 10.0           # awake this long after any command
WHO_LOOK_S = 1.6        # "who" looks this long first: the name voter needs 2 of 3 frames at 2 Hz

ARRIVE_GAP_S = 120.0    # a name not stably seen this long, then seen: an "arrived" event
FACE_BUSY_S = 4.0       # watching: look at hz (not watch_hz) this long after a face was found

ENROLL_MIN_PX = 40      # a face narrower than this is too small to learn from
ENROLL_MIN_SCORE = 0.9  # YuNet's own confidence for an enrolment look


class FaceId(Node):
    def __init__(self):
        super().__init__("face_id")
        p = lambda n, v: self.declare_parameter(n, v).value          # noqa: E731
        self.color_topic = p("color_topic", "/camera/camera0/color/image_raw")
        info_topic = p("info_topic", "/camera/camera0/color/camera_info")
        self.hz = float(p("hz", 2.0))
        self.enroll_hz = float(p("enroll_hz", 6.0))
        self.watch_hz = float(p("watch_hz", float(os.environ.get("FACE_WATCH_HZ", "0") or 0)))
        self.min_px = int(p("min_face_px", 24))          # smaller faces are reported as found, never named
        self.det_score = float(p("detect_score", 0.75))
        models = p("models", "/models/face")
        self.gallery = fg.Gallery(p("gallery", "/maps/faces/gallery.json"))

        self.det = cv2.FaceDetectorYN.create(
            os.path.join(models, "face_detection_yunet_2022mar.onnx"), "", (320, 320), self.det_score, 0.3, 50)
        self.rec = cv2.FaceRecognizerSF.create(os.path.join(models, "face_recognition_sface_2021dec.onnx"), "")
        self.bridge = CvBridge()
        self.voter = fg.NameVoter()
        self.latest = None
        self.fx = self.cx = None
        self.size = None
        self.enrolling = None        # {"name", "id", "until", "feats", "best": (px, crop), "seen_two"}
        self.last_tick = 0.0
        self.last_faces = []
        self.face_seen_at = -1e9     # last tick that found any face (watching speeds up)
        self.named_at = {}           # name -> last time stably named (arrived events)
        # Asleep unless asked (2027-01-01): with nobody on /vision/faces it cost ~12 % of a
        # Jetson core just receiving 15 colour frames a second. Awake while /vision/faces has
        # a subscriber, while learning a face, or for WAKE_S after any command.
        self.image_sub = None
        self.awake_until = 0.0
        self.pending_who = []        # "who" asked while asleep: answered after WHO_LOOK_S of looking

        self.create_timer(0.5, self._sleep_or_wake)
        # The lens numbers never change while the camera runs: read once, then stop receiving
        # them (15 a second, decoded each time, were most of this node's CPU while asleep).
        self.info_sub = self.create_subscription(CameraInfo, info_topic, self._on_info,
                                                 qos_profile_sensor_data)
        self.create_subscription(String, "/vision/face_cmd", self._on_cmd, 10)
        self.pub = self.create_publisher(String, "/vision/faces", 10)
        self.res = self.create_publisher(String, "/vision/face_result", 10)
        self.events = self.create_publisher(String, "/vision/face_event", 10)
        self.create_timer(1.0 / max(self.hz, self.enroll_hz), self._tick)
        self.get_logger().info(f"face_id up: {len(self.gallery.names())} people known; "
                               f"{self.color_topic} at {self.hz} Hz"
                               + (f", watching at {self.watch_hz} Hz" if self.watch_hz > 0 else ""))

    # -- asleep / awake -------------------------------------------------------
    def _asked(self, now):
        return bool(self.enrolling) or now < self.awake_until or self.pub.get_subscription_count() > 0

    def _wanted(self, now):
        return self._asked(now) or self.watch_hz > 0

    def _sleep_or_wake(self):
        now = time.monotonic()
        if self._wanted(now) and self.image_sub is None:
            # raw=True: 15 frames a second arrive, 1-6 are looked at -- only those are decoded
            self.image_sub = self.create_subscription(Image, self.color_topic, self._on_image,
                                                      qos_profile_sensor_data, raw=True)
        elif not self._wanted(now) and self.image_sub is not None:
            self.destroy_subscription(self.image_sub)
            self.image_sub, self.latest, self.last_faces = None, None, []
            self.voter = fg.NameVoter()

    # -- inputs ---------------------------------------------------------------
    def _on_image(self, msg):
        self.latest = msg

    def _on_info(self, msg):
        self.fx, self.cx = msg.k[0], msg.k[2]
        if self.info_sub is not None and self.fx:
            self.destroy_subscription(self.info_sub)
            self.info_sub = None

    def _reply(self, cmd, ok, msg, **extra):
        self.res.publish(String(data=json.dumps({"id": cmd.get("id"), "cmd": cmd.get("cmd"),
                                                 "ok": ok, "msg": msg, **extra})))

    def _on_cmd(self, msg):
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            return
        what, name = cmd.get("cmd"), str(cmd.get("name", "")).strip()
        self.awake_until = max(self.awake_until, time.monotonic() + WAKE_S)
        self._sleep_or_wake()
        if what == "enroll":
            if not name or fg.slug(name) == fg.GUEST:
                return self._reply(cmd, False, "needs a name")
            if self.enrolling:
                return self._reply(cmd, False, f"already learning {self.enrolling['name']}")
            secs = min(max(float(cmd.get("seconds", 15)), 5.0), 60.0)
            self.enrolling = {"name": name, "cmd": cmd, "until": time.monotonic() + secs,
                              "feats": [], "best": None, "seen_two": 0, "looks": 0}
            self.get_logger().info(f"learning {name} for {secs:.0f} s")
        elif what == "forget":
            ok = self.gallery.forget(name)
            self._reply(cmd, ok, f"forgot {name}" if ok else f"no one called {name}")
        elif what == "list":
            self._reply(cmd, True, "", names=self.gallery.names())
        elif what == "who":
            self.pending_who.append((time.monotonic() + WHO_LOOK_S, cmd))

    def _answer_who(self, now):
        due = [c for t, c in self.pending_who if now >= t]
        self.pending_who = [(t, c) for t, c in self.pending_who if now < t]
        for cmd in due:
            names = sorted({f["name"] for f in self.last_faces if f["name"]})
            self._reply(cmd, True, "", names=names, faces=len(self.last_faces))

    # -- work -----------------------------------------------------------------
    def _tick(self):
        now = time.monotonic()
        self._answer_who(now)
        if self.enrolling:
            rate = self.enroll_hz
        elif self._asked(now) or now - self.face_seen_at < FACE_BUSY_S:
            rate = self.hz
        else:
            rate = self.watch_hz                    # only watching, nobody in view
        if now - self.last_tick < 0.9 / rate or self.latest is None:
            return
        self.last_tick = now
        raw, self.latest = self.latest, None
        msg = deserialize_message(raw, Image)
        img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        h, w = img.shape[:2]
        if self.size != (w, h):
            self.det.setInputSize((w, h))
            self.size = (w, h)
        _, found = self.det.detect(img)
        found = [] if found is None else list(found)

        looks, faces = [], []
        for f in found:
            x, y, fw, fh = (float(v) for v in f[:4])
            bearing = 0.0
            if self.fx:
                bearing = -math.degrees(math.atan2(x + fw / 2 - self.cx, self.fx))
            face = {"name": None, "seen_as": None, "score": 0.0, "bearing_deg": round(bearing, 1),
                    "px": int(fw), "box": [int(x), int(y), int(fw), int(fh)], "_f": f}
            if fw >= self.min_px:
                feat = self.rec.feature(self.rec.alignCrop(img, f)).flatten().tolist()
                face["_feat"] = feat
                name, score, _ = self.gallery.match(feat)
                face.update(seen_as=name, score=round(score, 3))
                looks.append((bearing, name))
            faces.append(face)

        stable = self.voter.update(looks, now)
        named = [f for f in faces if f["seen_as"] is not None]
        for f, s in zip(named, stable):
            f["name"] = s
        if self.enrolling:
            self._enroll_step(img, faces, now)
        for f in faces:
            f.pop("_f", None)
            f.pop("_feat", None)
        self.last_faces = faces
        if faces:
            self.face_seen_at = now
        self._arrivals(faces, now)
        if self.pub.get_subscription_count() == 0:
            return
        self.pub.publish(String(data=json.dumps({"stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                                                 "w": w, "h": h, "faces": faces})))

    def _arrivals(self, faces, now):
        """One "arrived" event per known person appearing (not named for ARRIVE_GAP_S)."""
        for f in faces:
            name = f["name"]
            if not name or fg.slug(name) == fg.GUEST:
                continue
            if now - self.named_at.get(name, -1e9) > ARRIVE_GAP_S:
                self.events.publish(String(data=json.dumps(
                    {"event": "arrived", "name": name, "score": f["score"], "px": f["px"],
                     "bearing_deg": f["bearing_deg"], "stamp": time.time()})))
                self.get_logger().info(f"arrived: {name} ({f['px']} px, cos {f['score']})")
            self.named_at[name] = now

    def _enroll_step(self, img, faces, now):
        e = self.enrolling
        good = [f for f in faces if f["px"] >= ENROLL_MIN_PX and float(f["_f"][14]) >= ENROLL_MIN_SCORE
                and "_feat" in f]
        if len([f for f in faces if f["px"] >= ENROLL_MIN_PX]) > 1:
            e["seen_two"] += 1                      # two big faces: whose is it? skip the frame
        elif good:
            f = good[0]
            e["feats"].append(f["_feat"])
            e["looks"] += 1
            if e["best"] is None or f["px"] > e["best"][0]:
                e["best"] = (f["px"], self.rec.alignCrop(img, f["_f"]))
        if now < e["until"]:
            return
        self.enrolling = None
        cmd = e["cmd"]
        if not e["feats"]:
            why = ("two people were in front of me; only the person being saved, please"
                   if e["seen_two"] else
                   "I could not see a face clearly: come about an arm's length away, in good light")
            return self._reply(cmd, False, why, name=e["name"])
        ok, msg, n = self.gallery.enroll(e["name"], e["feats"])
        if ok and e["best"] is not None:
            cv2.imwrite(self.gallery.thumb_path(self.gallery.find_name(e["name"])), e["best"][1])
            os.chmod(self.gallery.thumb_path(self.gallery.find_name(e["name"])), 0o600)
        self.get_logger().info(f"enrol {e['name']}: {msg} ({e['looks']} looks, {n} kept)")
        self._reply(cmd, ok, msg, name=e["name"], samples=n, looks=e["looks"])


def main():
    rclpy.init()
    node = FaceId()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
