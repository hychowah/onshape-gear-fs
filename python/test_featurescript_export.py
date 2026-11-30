"""Check the tracked export and exercise the builder outside the repository."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = Path("tools/build_featurescript.py")


class FeatureScriptExportTests(unittest.TestCase):
    def test_tracked_export_is_current(self):
        subprocess.run([sys.executable, ROOT / SCRIPT, "--check"], check=True)

    def test_build_order_and_stale_export(self):
        with tempfile.TemporaryDirectory() as work:
            root = Path(work)
            (root / "tools").mkdir()
            shutil.copyfile(ROOT / SCRIPT, root / SCRIPT)
            source = root / "featurescript"
            source.mkdir()
            (source / "a.fs").write_bytes(b"A\n")
            (source / "b.fs").write_bytes(b"B\n")
            manifest = source / "order.txt"
            manifest.write_text("b.fs\na.fs\n")

            def run(*args):
                return subprocess.run([sys.executable, root / SCRIPT, *args],
                                      cwd=source, capture_output=True).returncode

            self.assertNotEqual(run("--check"), 0)
            self.assertEqual(run(), 0)
            export = root / "gear.fs"
            self.assertEqual(export.read_bytes(), b"B\n\nA\n")
            self.assertEqual(run("--check"), 0)
            (source / "a.fs").write_bytes(b"C\n")
            self.assertNotEqual(run("--check"), 0)
            self.assertEqual(export.read_bytes(), b"B\n\nA\n")
            for invalid in ("b.fs\n", "b.fs\na.fs\na.fs\n", "b.fs\na.fs\nc.fs\n"):
                manifest.write_text(invalid)
                self.assertNotEqual(run(), 0)
                self.assertEqual(export.read_bytes(), b"B\n\nA\n")
