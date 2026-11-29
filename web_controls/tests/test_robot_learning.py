import tempfile
import unittest
from pathlib import Path

from web_controls.robot_learning import RobotMemory


class MemoryTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / "memory.sqlite3"
        self.memory = RobotMemory(self.path)

    def test_memory_survives_restart_and_retrieves_evidence_without_coordinates(self):
        self.memory.record("e", task="pick up marker", attempted=True, action_kind="move",
            outcome={"outcome":"completed", "record":{"joints":[1,2,3]}},
            review={"verdict":"uncertain", "evidence":"No lift observed", "lesson":"verify a small lift"})
        restored = RobotMemory(self.path)
        context = restored.context("marker")
        self.assertEqual(context["experiences"][0]["id"], "e")
        self.assertNotIn("record", context["experiences"][0]["outcome"])
        self.assertEqual(restored.status()["episodes"], 1)

    def test_relevant_old_failure_is_recalled_ahead_of_unrelated_recent_actions(self):
        self.memory.record("marker", task="marker grasp", attempted=True,
            outcome={"status":"failed"}, review={"verdict":"failure", "lesson":"avoid end grasp"})
        for i in range(8):
            self.memory.record(str(i), task="inspect cable", attempted=True)
        self.assertEqual(self.memory.context("marker grasp")["experiences"][0]["id"], "marker")

    def test_human_correction_survives_later_model_review(self):
        self.memory.record("e", session="owner", attempted=True)
        self.memory.feedback("e", "owner", "failure", "Marker slipped")
        self.memory.record("e", review={"source":"gemini_visual_review", "verdict":"supported_success"})
        self.assertEqual(self.memory.episode("e")["review"]["verdict"], "failure")
        self.assertIn("Marker slipped", str(self.memory.context("marker")))

    def test_other_session_cannot_label_an_experience(self):
        self.memory.record("e", session="owner", attempted=True)
        with self.assertRaises(ValueError):
            self.memory.feedback("e", "other", "failure", "No")

    def test_inspection_cannot_be_labeled_as_executed_success(self):
        self.memory.record("e", session="owner", attempted=False)
        with self.assertRaises(ValueError):
            self.memory.feedback("e", "owner", "supported_success", "")

    def test_proposals_do_not_count_as_actions(self):
        self.memory.record("proposal", attempted=False)
        self.assertEqual(self.memory.status()["episodes"], 0)
        self.assertEqual(self.memory.context("marker")["experiences"], [])


if __name__ == "__main__":
    unittest.main()
