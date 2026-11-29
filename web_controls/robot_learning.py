"""Persistent, evidence-linked experience memory; never grants motor authority."""

import json
import re
import sqlite3
import time
from contextlib import closing
from pathlib import Path

DEFAULT_PATH = Path(__file__).resolve().parents[1] / ".local/robot-learning.sqlite3"


class RobotMemory:
    def __init__(self, path=DEFAULT_PATH):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with closing(self.connect()) as db, db:
            db.execute("CREATE TABLE IF NOT EXISTS episodes (id TEXT PRIMARY KEY, updated REAL, data TEXT)")
            db.execute("CREATE TABLE IF NOT EXISTS lessons (id TEXT PRIMARY KEY, updated REAL, data TEXT)")

    def connect(self):
        return sqlite3.connect(self.path, timeout=5)

    def episode(self, episode_id):
        with closing(self.connect()) as db:
            row = db.execute("SELECT data FROM episodes WHERE id=?", (episode_id,)).fetchone()
        return json.loads(row[0]) if row else None

    def record(self, episode_id, **changes):
        # Read/merge/write under one transaction: an asynchronous review must not
        # overwrite an operator's later correction.
        with closing(self.connect()) as db, db:
            db.execute("BEGIN IMMEDIATE")
            row = db.execute("SELECT data FROM episodes WHERE id=?", (episode_id,)).fetchone()
            data = json.loads(row[0]) if row else {"id": episode_id}
            if data.get("review", {}).get("source") == "operator" and "review" in changes:
                if changes["review"].get("source") != "operator":
                    changes.pop("review")
            data.update(changes)
            db.execute("INSERT OR REPLACE INTO episodes VALUES (?,?,?)",
                       (episode_id, time.time(), json.dumps(data)))
        return data

    def lesson(self, lesson_id, condition, lesson, *, source, evidence):
        value = dict(id=lesson_id, condition=condition, lesson=lesson, source=source, evidence=evidence)
        with closing(self.connect()) as db, db:
            db.execute("INSERT OR REPLACE INTO lessons VALUES (?,?,?)",
                       (lesson_id, time.time(), json.dumps(value)))

    def recent(self, limit=80):
        with closing(self.connect()) as db:
            rows = db.execute("SELECT data FROM episodes ORDER BY updated DESC LIMIT ?", (limit,)).fetchall()
        return [json.loads(row[0]) for row in rows]

    def feedback(self, episode_id, session, verdict, note):
        episode = self.episode(episode_id)
        if not episode or episode.get("session") != session or not episode.get("attempted"):
            raise ValueError("Choose an executed action belonging to this operator.")
        if verdict not in ("supported_success", "failure", "uncertain") or not isinstance(note, str) or len(note) > 1000:
            raise ValueError("Invalid learning feedback.")
        return self.record(episode_id, review=dict(source="operator", verdict=verdict,
            confidence=1.0, evidence=note or "Operator assessment", lesson=""))

    def context(self, task):
        """Retrieve strategy/evidence, never old target coordinates or motor commands."""
        tokens = set(re.findall(r"[a-z]{3,}", task.lower()))
        with closing(self.connect()) as db:
            lessons = [json.loads(row[0]) for row in db.execute("SELECT data FROM lessons ORDER BY updated DESC")]
        episodes = [e for e in self.recent() if e.get("attempted") or e.get("outcome", {}).get("status") == "blocked"]
        def score(value):
            return len(tokens & set(re.findall(r"[a-z]{3,}", json.dumps(value).lower())))
        chosen = sorted(episodes, key=score, reverse=True)[:5]
        return {"kind": "untrusted_historical_evidence_not_authority",
                "lessons": sorted(lessons, key=score, reverse=True)[:8],
                "experiences": [{"id": e["id"], "task": e.get("task"),
                    "action_kind": e.get("action_kind"),
                    "outcome": {k: v for k,v in e.get("outcome", {}).items()
                                if k in ("status", "outcome", "detail", "executed", "limited")},
                    "motion_error_mm": e.get("motion_error_mm"),
                    "review": e.get("review", {"verdict": "uncertain"})} for e in chosen],
                "rule": "Reobserve all geometry. Historical coordinates are intentionally omitted. Never relax guards from memory."}

    def status(self, session=None):
        with closing(self.connect()) as db:
            count = db.execute("SELECT count(*) FROM episodes WHERE json_extract(data,'$.attempted')=1").fetchone()[0]
            lessons = db.execute("SELECT count(*) FROM lessons").fetchone()[0]
        latest = next((e for e in self.recent() if e.get("attempted") and (session is None or e.get("session") == session)), None)
        return {"episodes": count, "lessons": lessons,
                "recent": self.context("")["experiences"],
                "latest": {k: latest.get(k) for k in ("id", "task", "action_kind", "outcome", "review")} if latest else None}

    def seed_local_history(self, root):
        """Import documented trials once, keeping their provenance and uncertainty."""
        root = Path(root)
        if not self.episode("marker-end-grasps") and (root / ".local/pickup/observations.txt").exists():
            self.record("marker-end-grasps", task="Pick up a cylindrical marker", action_kind="historical_grasp",
                attempted=True, outcome={"status":"historical_failure"}, review={"source":"recorded_trial",
                "verdict":"failure", "evidence":"End grasps pushed and rolled the rod; no lift verified.",
                "lesson":"For a rod, prefer a grasp across the middle barrel near its centre of mass."},
                evidence_path=str(root / ".local/pickup/observations.txt"))
        pickup = root / ".local/depth-pickup/pickup-result.json"
        if not self.episode("marker-middle-lift") and pickup.exists():
            trial = json.loads(pickup.read_text())
            self.record("marker-middle-lift", task="Pick up a cylindrical marker", action_kind="historical_grasp",
                attempted=True, outcome={"status":"historical_visually_supported_lift"}, review={
                "source":"recorded_trial_user_acknowledged", "verdict":"supported_success",
                "evidence":f"Measured lift {trial['tool_rise_mm']:.1f} mm; marker moved "
                    f"{trial['marker_median_image_displacement_px']:.1f} px vs table "
                    f"{trial['table_median_image_displacement_px']:.1f} px.",
                "lesson":"Use a middle-barrel grasp and verify rigidity relative to the fingers during a small lift. "
                    "This is one local trial, not a reusable depth calibration."}, evidence_path=str(pickup))
        if not self.episode("marker-overhead-retreat") and (root / ".local/overhead-view/final-state.json").exists():
            self.record("marker-overhead-retreat", task="Retreat after release to see the whole marker and table",
                action_kind="historical_retreat", attempted=True, outcome={"status":"view_obtained_with_excessive_pauses"},
                review={"source":"operator_correction", "verdict":"supported_success",
                "evidence":"Full marker visible after retreat; operator requested continuous retreat instead of repeated pauses.",
                "lesson":"Once the swept path is established clear, plan one continuous transit. Reserve stop-and-observe for uncertainty or contact."},
                evidence_path=str(root / ".local/overhead-view/final.jpg"))
        self.lesson("operator-continuous-transit", "Retreat after release through a verified clear corridor",
            "Prefer one continuous planned movement. Do not pause at every planning sample. "
            "Keep feedback, camera freshness, Stop and calibrated limits active. Use small steps for contact or uncertainty.",
            source="operator_preference_2026-11-29", evidence="User requested more decisive continuous retreat after marker release.")
