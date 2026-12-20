"""只使用标准库验证轻量索引、参数重建与报告的非覆盖式恢复。"""

import hashlib
import tempfile
import unittest
import zipfile
from pathlib import Path

import reproduce
from restore_reports import unpack


class Restoration(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.base = Path(folder.name).resolve()
        self.dest = self.base / "checkout"
        self.dest.mkdir()
        self.archive = self.base / "bundle.zip"
        self.page = self.dest / "TrayBot-C/run/validated/index.html"
        self.start = self.dest / "打开报告.html"

    def bundle(self, path="TrayBot-C/run/validated/index.html"):
        with zipfile.ZipFile(self.archive, mode="x") as z:
            z.writestr("打开报告.html", b"launch")
            z.writestr(path, b"home")
        return hashlib.sha256(self.archive.read_bytes()).hexdigest()

    def install(self, sha):
        with tempfile.TemporaryDirectory(dir=self.dest) as work:
            return unpack(self.archive, sha, self.dest, Path(work))

    def test_idempotent(self):
        sha = self.bundle()
        self.assertEqual(self.install(sha), 2)
        self.assertEqual(self.install(sha), 0)
        self.assertEqual(self.page.read_bytes(), b"home")

    def test_conflict_leaves_tree_alone(self):
        sha = self.bundle()
        self.page.parent.mkdir(parents=True)
        self.page.write_bytes(b"local")
        with self.assertRaises(FileExistsError):
            self.install(sha)
        self.assertFalse(self.start.exists())
        self.assertEqual(self.page.read_bytes(), b"local")

    def test_wrong_digest(self):
        self.bundle()
        with self.assertRaises(ValueError):
            self.install("0" * 64)
        self.assertEqual(list(self.dest.iterdir()), [])

    def test_reject_path_escape(self):
        with self.assertRaises(ValueError):
            self.install(self.bundle("TrayBot-C/run/../../other"))
        self.assertFalse((self.dest / "other").exists())

    def test_reject_symlink(self):
        (self.dest / "TrayBot-C").symlink_to(self.base, target_is_directory=True)
        with self.assertRaises(ValueError):
            self.install(self.bundle())
        self.assertFalse(self.start.exists())

    def test_all_road_ids(self):
        rows = reproduce.catalog()
        self.assertEqual(sum(int(r["log_frames"]) for r in rows.values()), 181108108)
        for name in rows:
            command = reproduce.options(name)
            self.assertNotIn("--out", command)
            self.assertIn("--headless", command)
        row = rows["delivery/sharp/v2/step-10-left-v3"]
        self.assertEqual((row["pass"], row["end"]), ("False", "rim"))
        with self.assertRaises(ValueError):
            reproduce.compare(row, {**row, "pass": True})


if __name__ == "__main__":
    unittest.main()
