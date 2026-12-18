"""Step 1 (rig) from the terminal: two homed sweeps with every enabled camera, photos taken with the
turntable torque off (holding, the drive hunts 1-3 px), into a 1a camera and a 1b rotation session in
~/.orca_ui/visual_calibration (the UI lists them), solved; applied to calibration.yaml, with fresh
camera references, when no solve has an error. The calibration object on the plate, no hand.

    python -m visual_calibration.rig_run
"""
import json
import time
from pathlib import Path

import cv2

from visual_calibration.checks import verdict
from visual_calibration.rig_config import RigConfig
from visual_calibration.session import Session
from visual_calibration.sweep import Webcam, motion_px, save_reference, REFERENCE_STOP
from visual_calibration.turntable import Turntable
from visual_calibration.uvc import Uvcc, camera_index, ensure, frame_stats

BASE = Path.home() / ".orca_ui" / "visual_calibration"


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)



if __name__ == "__main__":
    rig = RigConfig.load()
    cams = rig.active_cameras
    for c in cams:
        ensure(Uvcc.from_config(rig.cameras[c]["uvc"]), rig.cameras[c]["uvc"], True)
    webcams = {c: Webcam(camera_index(rig.cameras[c]), tuple(rig.cameras[c]["resolution"])) for c in cams}
    for w in webcams.values():
        w.grab()                                              # warm up
    t = Turntable.open(rig.raw["turntable"], calibration_path=rig.turntable_calibration_path)
    settle = max(1.0, float(rig.raw["turntable"]["stops"].get("settle_s", 1.0)))


    def sweep(session: Session) -> None:
        log(f"{session.id}: homing")
        t.home()
        for stop in rig.stops.angles:
            s = t.move(float(stop), settle_s=settle, hold=False)
            for _ in range(5):                                # the plate is still: two frames agree
                a, b = webcams[cams[0]].grab(), webcams[cams[0]].grab()
                m = motion_px(session.detector.detect(a), session.detector.detect(b))
                if m is not None and m < 0.3:
                    break
            angle = t.state().angle
            line = []
            for c in cams:
                img = b if c == cams[0] else webcams[c].grab()
                ok, png = cv2.imencode(".png", img)
                entry, dets = session.add_photo(png.tobytes(), float(stop), "png", plate_deg=angle, camera=c)
                line.append(f"{c}: {entry['tiles']} tiles {entry['corners']} corners")
            log(f"  stop {stop:5.1f} (plate {angle:7.3f}, motion {m if m is None else round(m, 2)} px)  " + " | ".join(line))
        t.release()


    def show(session: Session) -> dict:
        r = session.result()
        fit = r.get("camera_fit") or r.get("fit") or {}
        log(f"{session.id} solved: fit {json.dumps(fit)}")
        for w in r.get("warnings", []):
            log(f"  [{w['severity']}] {w['message']}")
        return r


    try:
        cam_s = Session.create(BASE, "camera")
        sweep(cam_s)
        log("solving 1a (lenses, tiles)...")
        cam_s.solve()
        r1 = show(cam_s)
        rot_s = Session.create(BASE, "rotation")
        sweep(rot_s)
        log("solving 1b (camera poses, axis, stops)...")
        rot_s.solve()
        r2 = show(rot_s)
        v = verdict(rig, r2, (r1.get("camera_fit") or {}).get("held_out_px"), None)
        log("verdict:", json.dumps(v, default=str))
        errors = [w for w in r1.get("warnings", []) + r2.get("warnings", []) if w["severity"] == "error"]
        if errors:
            log(f"NOT applied: {len(errors)} error(s) above")
        else:
            log("applied:", cam_s.apply(), rot_s.apply())
            rig = RigConfig.load()
            t.move(REFERENCE_STOP, settle_s=settle)
            for c in cams:
                g = cv2.cvtColor(webcams[c].grab(), cv2.COLOR_BGR2GRAY)
                det = cam_s.detector
                stats = frame_stats(g, det.detect(g), det.obj, rig.raw["calibration_object"].get("letters"))
                log("reference:", save_reference(rig, {"at_deg": REFERENCE_STOP, "frame": stats}, c))
    finally:
        t.close()
        for w in webcams.values():
            w.close()
        log("torque off, cameras closed")
