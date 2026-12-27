"""Local-only installation checks. Use temporary Git repositories, never device APIs."""

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import stacks


class StackTests(unittest.TestCase):
    def test_entrypoints(self):
        self.assertEqual(set(stacks.CHECKS), {"pstack", "nstack", "bstack", "gstack"})
        for file in [ROOT / "AGENTS.md", ROOT / ".agents/rules/karv2.md", stacks.PRIMER]:
            contents = file.read_text()
            self.assertIn("scripts/stacks.py begin", contents)
            self.assertIn("scripts/stacks.py finish", contents)

    def test_install_and_reload(self):
        for cmd in ("check", "begin", "list", "finish"):
            output = subprocess.check_output(
                [sys.executable, "scripts/stacks.py", cmd], cwd=ROOT, text=True)
            for name in stacks.CHECKS:
                self.assertIn(f"{name} {stacks.PINS[name][1][:12]}", output)
                if cmd != "list":
                    self.assertIn(stacks.CHECKS[name][1], output)
            if cmd == "list":
                paths = [Path(line) for line in output.splitlines() if line.endswith("/SKILL.md")]
                self.assertEqual(len(paths), 223)
                self.assertTrue(all(p.is_file() for p in paths))
                self.assertEqual(len(set(paths)), len(paths))

    def test_missing_cache_check_never_fetches(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(stacks, "git") as git:
            with self.assertRaisesRegex(ValueError, "Missing checkout"):
                stacks.inventory(Path(tmp))
            git.assert_not_called()

    def test_wrong_pin_or_modified_cache_is_preserved(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            stacks.git(path, "init", "-q")
            file = path / "SKILL.md"
            file.write_text("original")
            stacks.git(path, "add", "SKILL.md")
            stacks.git(path, "-c", "user.name=Test", "-c", "user.email=test@example.invalid",
                       "-c", "commit.gpgSign=false", "commit", "-qm", "fixture")
            revision = stacks.git(path, "rev-parse", "HEAD")
            stacks.verify(path, revision)
            with self.assertRaisesRegex(ValueError, "Wrong revision"):
                stacks.verify(path, "0" * 40)
            file.write_text("local changes")
            with self.assertRaisesRegex(ValueError, "Modified checkout"):
                stacks.verify(path, revision)
            self.assertEqual(file.read_text(), "local changes")
