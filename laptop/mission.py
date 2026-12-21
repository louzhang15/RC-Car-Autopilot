"""The inspection mission: drive to a place, save a photo, drive Home, and keep a report on disk.

The report is rewritten after every step, so a crash still leaves a record of how far it got.
"""
import json
import time
from datetime import datetime
from pathlib import Path

RUNS = Path(__file__).with_name("runs") / "missions"


class Mission:
    def __init__(self, pilot, place, home="Home", folder=RUNS):
        self.pilot, self.place, self.home = pilot, place, home
        started = datetime.now()
        self.dir = Path(folder) / started.strftime("%Y%m%d-%H%M%S-%f")
        self.dir.mkdir(parents=True)
        self.t0 = time.monotonic()
        self.report = {"place": place, "started": started.isoformat(timespec="seconds"), "steps": [],
                       "step": f"driving to {place}", "outcome": "running", "photo": None, "seconds": 0.0}
        self.arrived_at = None
        self.save()
        pilot.go(place)

    @property
    def active(self):
        return self.report["outcome"] == "running"

    def save(self):
        self.report["seconds"] = round(time.monotonic() - self.t0, 1)
        (self.dir / "report.json").write_text(json.dumps(self.report, indent=2), encoding="utf8")

    def finish(self, outcome):
        """Ends the mission once; the first reason is the one that is kept."""
        if self.active:
            self.report["outcome"] = outcome
            self.save()

    def next_step(self, step):
        self.report["steps"].append({"done": self.report["step"], "seconds": round(time.monotonic() - self.t0, 1)})
        self.report["step"] = step
        self.save()

    def tick(self, now, frame, frame_time):
        """Call after every pilot step. frame_time is when the picture was taken."""
        if not self.active or self.pilot.goal is not None:
            return
        if self.pilot.status != "arrived":  # the pilot stopped for a reason; never resume on its own
            status = self.pilot.status
            self.finish({"stopped: path blocked": "path_blocked", "stopped: position lost": "localization_lost",
                         "stopped by operator": "operator_canceled"}.get(status, status))
        elif self.report["step"] == f"driving to {self.place}":
            self.arrived_at = now
            self.next_step("taking photo")
        elif self.report["step"] == "taking photo":
            if frame and frame_time > self.arrived_at + 1.0:  # taken after the car stopped rolling
                (self.dir / "photo.jpg").write_bytes(frame)
                self.report["photo"] = {"file": "photo.jpg", "taken": datetime.now().isoformat(timespec="seconds")}
                self.next_step(f"driving to {self.home}")
                self.pilot.go(self.home)
            elif now - self.arrived_at > 5.0:
                self.finish("photo_failed")
        else:
            self.next_step("done")
            self.finish("completed")
