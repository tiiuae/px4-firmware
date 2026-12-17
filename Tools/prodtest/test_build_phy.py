"""Production staging preserves working files and never patches the original tree."""
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from Tools.prodtest import build_phy


def command(root, *args):
    return subprocess.check_output(["git", "-C", str(root), *args], stderr=subprocess.DEVNULL)


class PhyBuildTest(unittest.TestCase):
    def test_native_make_dry_run_does_not_prepare_sources(self):
        root = Path(build_phy.__file__).resolve().parents[2]
        for target in sorted(build_phy.TARGETS):
            with self.subTest(target=target):
                result = subprocess.run(["make", "-n", target], cwd=root,
                                        check=True, capture_output=True, text=True)
                self.assertIn(f'Tools/prodtest/build_phy.py "{target}"', result.stdout)
                self.assertNotIn("Entering directory", result.stdout)

    def test_main_uses_firmware_root_and_forwards_make_arguments(self):
        target = "ssrc_imxrt1180-evk_prodtest"
        with patch("sys.argv", [build_phy.__file__, target, "--", "VERBOSE=1"]), \
             patch.object(build_phy, "build") as build:
            build_phy.main()
        build.assert_called_once_with(Path(build_phy.__file__).resolve().parents[2], target, ["VERBOSE=1"])

    def test_snapshot_preserves_edits_deletions_symlinks_and_submodules(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            source, sub = base / "source", base / "child"
            for root in (source, sub):
                root.mkdir()
                command(root, "init", "-q")
                command(root, "config", "user.name", "fixture")
                command(root, "config", "user.email", "fixture@example.invalid")
                (root / "tracked").write_text("before")
                (root / "deleted").write_text("delete me")
                command(root, "add", ".")
                command(root, "commit", "-qm", "fixture")
            command(source, "-c", "protocol.file.allow=always", "submodule", "add", "-q", str(sub), "child")
            (source / ".gitignore").write_text("ignored\n")
            command(source, "add", ".")
            command(source, "commit", "-qm", "submodule")
            for root in (source, source / "child"):
                (root / "tracked").write_text("local edit")
                (root / "deleted").unlink()
                (root / "new").write_text("untracked")
                (root / "link").symlink_to("tracked")
            (source / "ignored").write_text("must not copy")
            before = command(source, "status", "--porcelain")
            target = base / "stage"
            build_phy.snapshot(source, target)
            for root in (target, target / "child"):
                self.assertEqual((root / "tracked").read_text(), "local edit")
                self.assertEqual((root / "new").read_text(), "untracked")
                self.assertFalse((root / "deleted").exists())
                self.assertTrue((root / "link").is_symlink())
                self.assertTrue((root / ".git").exists())
            self.assertFalse((target / "ignored").exists())
            self.assertEqual(before, command(source, "status", "--porcelain"))

    def test_default_target_never_stages(self):
        with patch.object(build_phy, "snapshot") as snapshot:
            with self.assertRaises(ValueError):
                build_phy.build(Path("/unused"), "ssrc_imxrt1180-evk_default", [])
            snapshot.assert_not_called()

    def test_build_publishes_artifacts_from_a_fresh_stage(self):
        target = "ssrc_imxrt1180-evk_prodtest"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            normal = root / "build/ssrc_imxrt1180-evk_default/marker"
            normal.parent.mkdir(parents=True)
            normal.write_text("normal build")

            def prepare(source, destination):
                self.assertEqual(source, root)
                destination.mkdir()
                (destination / "Makefile").write_text(
                    f"{target}:\n"
                    f"\tmkdir -p build/{target}/src/lib/version build/{target}/bin_debug\n"
                    f"\tprintf firmware > build/{target}/{target}.px4\n"
                    f"\tprintf version > build/{target}/src/lib/version/build_git_version.h\n"
                    f"\tprintf debug > build/{target}/bin_debug/module.elf\n")
                return "revision"

            with patch.object(build_phy, "snapshot", side_effect=prepare), \
                 patch.object(build_phy, "apply_patch", return_value={"sha256": "reviewed"}):
                stages = []
                for _ in range(2):
                    build_phy.build(root, target, [])
                    output = root / "build" / target
                    self.assertEqual((output / f"{target}.px4").read_text(), "firmware")
                    self.assertEqual((output / "bin_debug/module.elf").read_text(), "debug")
                    self.assertEqual((output / "src/lib/version/build_git_version.h").read_text(), "version")
                    provenance = json.loads((output / "prodtest-phy-build.json").read_text())
                    stages.append(provenance["stage"])
                    self.assertTrue((Path(stages[-1]) / ".prodtest-phy-build.json").is_file())
                self.assertNotEqual(*stages)
            self.assertEqual(normal.read_text(), "normal build")

    def test_patch_rejects_hash_and_revision_mismatch(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / build_phy.PATCH).parent.mkdir(parents=True)
            (root / build_phy.PATCH).write_text("invalid patch")
            (root / build_phy.POLICY).write_text(json.dumps({"sha256": "wrong", "nuttx_revision": "wrong"}))
            with self.assertRaisesRegex(RuntimeError, "hash mismatch"):
                build_phy.apply_patch(root)
            import hashlib
            data = {"sha256": hashlib.sha256(b"invalid patch").hexdigest(), "nuttx_revision": "wrong"}
            (root / build_phy.POLICY).write_text(json.dumps(data))
            with patch.object(build_phy, "git", return_value=b"different\n"):
                with self.assertRaisesRegex(RuntimeError, "base changed"):
                    build_phy.apply_patch(root)


if __name__ == "__main__":
    unittest.main()
