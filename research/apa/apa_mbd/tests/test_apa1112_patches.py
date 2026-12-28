"""Strict content, scope, diff, and override-completeness verification for native1112 patches."""
import difflib
import hashlib
import json
from pathlib import Path
import re
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))
import run_apa_spec_fixtures as spec_runner

VENDOR_ROOT = ROOT / "native1112/vendor/apa/apa/module_lib"
PATCH_ROOT = ROOT / "native1112/patches"
OVERRIDES_PATH = ROOT / "tests/spec_fixtures_orig_1112_overrides.json"

APPROVED_PATCHES = {
    "apa_algorithm/apa/apaMocoActuator.c": {
        "vendor_sha256": "63b762b5301f03dec544a18bbd9cb338a06798411c3902779d31864e4d200481",
        "patch_sha256": "8b49cba2aeb40fd36f5f98f53c598b04c5eda7278fdda1929c8286675140da3f",
        "hunk_anchors": (
            "launchBrakeHolding",
            "gravityAlongTravel",
            "effectiveGravity",
            "brakeEngageThreshold",
            "serviceBrakeSpeedMargin",
            "speedAllowsServiceBrake",
        ),
        "max_hunks": 1,
        "line_ranges": ((114, 132),),
    },
    "apa_algorithm/apa/geoLnDirectDisctet.c": {
        "vendor_sha256": "33372db376673a5d2e12743dff57cc54335fdee476bce7a4b0d30567ef3ccede",
        "patch_sha256": "18e0021f6506d7146faafbf7be2e47df22b3400ffa2fcd9a698ae76f97b68289",
        "hunk_anchors": ("if (condReset)", "resetHandled"),
        "max_hunks": 1,
        "line_ranges": ((180, 190),),
    },
    "apa_algorithm/apa/geoPthDiscretCommon.c": {
        "vendor_sha256": "e6b9f36c4d2f2d3b555678a3ca10ccf527f2fe3d1c8df8f856ded13fbcea4414",
        "patch_sha256": "2ba22305bc87c756b26b276d0a070d64ef05a0de74afb2fe1499529f7cefa22c",
        "hunk_anchors": (
            "geoPthDiscretCommonPrefixPreserved",
            "apaPathIntervalIsConsistent",
            "geoPthDiscretCommonPathIntervalsValid",
            "work->St2Idx = 0;",
            "shortcutOutput0.CutApplied != 0",
        ),
        "max_hunks": 5,
        "line_ranges": ((1, 5), (19, 25), (52, 58), (142, 148), (151, 158)),
    },
    "apa_algorithm/apa/geoTrnDirectDisctet.c": {
        "vendor_sha256": "22c1002ef7c32f3b4b902d3b8528be629408aa464d24c14f057e287351e9b40b",
        "patch_sha256": "a2ca0ffdcb5feff88c7c860c8114ab4553ea10f9acbc875b2635027f1b126916",
        "hunk_anchors": ("if (condReset)", "resetHandled"),
        "max_hunks": 1,
        "line_ranges": ((238, 248),),
    },
    "module_lib/apa_parking_search.cpp": {
        "vendor_sha256": "9514bfd0d9045a1d3a63e69aba2e5b60285bb0901843ae5146557d747004a9e9",
        "patch_sha256": "1cb01e68f8ffe8588c83ee31162c74b4e645c97bcb75b8982abb916afde48148",
        "hunk_anchors": (
            "apaTargetSlotConstraint.h",
            "slotConstraint",
            "apaTargetSlotConstraintPoseIsClear",
            "rSlot",
            "useTerminalStraight",
            "buildTerminalTails",
            "rsQualityWithTail",
            "acceptWithTail",
            "hasStraightTail",
            "[APA_SEARCH_TERMINAL_TAILS]",
        ),
        "max_hunks": 14,
        "line_ranges": (
            (1, 5),
            (84, 90),
            (118, 125),
            (154, 160),
            (206, 212),
            (224, 230),
            (244, 250),
            (316, 323),
            (385, 392),
            (438, 445),
            (468, 475),
            (627, 634),
            (738, 745),
            (771, 778),
        ),
    },
}

APPROVED_ORIG_OVERRIDES = {
    "ApaPlanning/long_aligned_uses_native_geometry",
    "ParkingExit/parkout_straight_reverse_single_segment",
}


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


class Native1112PatchOverlayTest(unittest.TestCase):
    def test_patch_overlay_matches_approved_files_hashes_and_scope(self):
        actual_files = sorted(
            p.relative_to(PATCH_ROOT).as_posix()
            for p in PATCH_ROOT.rglob("*")
            if p.is_file() and p.relative_to(PATCH_ROOT).as_posix() != "README.md"
        )
        self.assertEqual(actual_files, sorted(APPROVED_PATCHES.keys()))
        for name, spec in APPROVED_PATCHES.items():
            vendor_rel = name[len("module_lib/"):] if name.startswith("module_lib/") else name
            vendor_path = VENDOR_ROOT / vendor_rel
            patch_path = PATCH_ROOT / name
            self.assertEqual(sha256(vendor_path), spec["vendor_sha256"], f"vendor {name} changed")
            self.assertEqual(sha256(patch_path), spec["patch_sha256"], f"unapproved change in {name}")

            orig_bytes = vendor_path.read_bytes()
            patch_bytes = patch_path.read_bytes()
            self.assertEqual(b"\r\n" in orig_bytes, b"\r\n" in patch_bytes, f"EOL mismatch in {name}")

            orig_lines = orig_bytes.decode("utf-8").splitlines(keepends=True)
            patch_lines = patch_bytes.decode("utf-8").splitlines(keepends=True)
            diff_lines = list(
                difflib.unified_diff(orig_lines, patch_lines, fromfile=f"vendor/{name}", tofile=f"patches/{name}")
            )
            hunks = [line for line in diff_lines if line.startswith("@@")]
            self.assertEqual(len(hunks), spec["max_hunks"], f"unexpected hunks in {name}: {hunks}")
            added_text = "".join(line for line in diff_lines if line.startswith("+"))
            diff_text = "".join(diff_lines)
            for anchor in spec["hunk_anchors"]:
                if anchor.startswith("if ("):
                    self.assertIn(anchor, diff_text, f"{name} hunk did not stay anchored at {anchor}")
                else:
                    self.assertIn(anchor, added_text, f"{name} missing expected addition {anchor}")
            for hunk, (lo, hi) in zip(hunks, spec["line_ranges"]):
                m = re.match(r"@@ -(\d+),(\d+) \+(\d+),(\d+) @@", hunk)
                self.assertIsNotNone(m)
                start_old = int(m.group(1))
                self.assertTrue(
                    lo <= start_old <= hi,
                    f"unexpected line range {start_old} (expected [{lo}, {hi}]) in {name}",
                )

    def test_orig_spec_overrides_complete_and_preserve_common_assertions(self):
        raw_text = OVERRIDES_PATH.read_text(encoding="utf-8")
        overrides = spec_runner.validate_orig_overrides(raw_text, ROOT)
        self.assertEqual(set(overrides.keys()), APPROVED_ORIG_OVERRIDES)

    def test_orig_spec_overrides_reject_deleted_corrupted_or_duplicate_fields(self):
        base_data = json.loads(OVERRIDES_PATH.read_text(encoding="utf-8"))

        # 1. Deleting a common safety assertion must fail.
        mutated = json.loads(json.dumps(base_data))
        del mutated["overrides"]["ApaPlanning/long_aligned_uses_native_geometry"]["plannedPath"]["candidateRejected"]
        with self.assertRaisesRegex(ValueError, "candidateRejected"):
            spec_runner.validate_orig_overrides(json.dumps(mutated), ROOT)

        # 2. Deleting a key diff assertion (e.g. pointCount) must fail.
        mutated = json.loads(json.dumps(base_data))
        del mutated["overrides"]["ParkingExit/parkout_straight_reverse_single_segment"]["candidatePath"]["pointCount"]
        with self.assertRaisesRegex(ValueError, "pointCount"):
            spec_runner.validate_orig_overrides(json.dumps(mutated), ROOT)

        # 3. Altering a common safety assertion value must fail.
        mutated = json.loads(json.dumps(base_data))
        mutated["overrides"]["ApaPlanning/long_aligned_uses_native_geometry"]["errorCode"] = 31
        with self.assertRaisesRegex(ValueError, "errorCode"):
            spec_runner.validate_orig_overrides(json.dumps(mutated), ROOT)

        # 4. Adding an unapproved extra field must fail.
        mutated = json.loads(json.dumps(base_data))
        mutated["overrides"]["ApaPlanning/long_aligned_uses_native_geometry"]["diagnostics"]["extraField"] = 1
        with self.assertRaisesRegex(ValueError, "extraField"):
            spec_runner.validate_orig_overrides(json.dumps(mutated), ROOT)

        # 5. Adding an unapproved extra override case must fail.
        mutated = json.loads(json.dumps(base_data))
        mutated["overrides"]["FakeModule/fake_case"] = {"ok": True}
        with self.assertRaisesRegex(ValueError, "keys mismatch"):
            spec_runner.validate_orig_overrides(json.dumps(mutated), ROOT)

        # 6. Duplicate JSON key must fail.
        dup_text = (
            '{"overrides": {"ApaPlanning/long_aligned_uses_native_geometry": {}, '
            '"ApaPlanning/long_aligned_uses_native_geometry": {}}}'
        )
        with self.assertRaisesRegex(ValueError, "duplicate JSON key"):
            spec_runner.validate_orig_overrides(dup_text, ROOT)


if __name__ == "__main__":
    unittest.main()
