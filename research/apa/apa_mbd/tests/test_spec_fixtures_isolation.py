"""Unit tests for dual-version spec fixture configuration checks and DSO isolation."""
from __future__ import annotations

import json
import os
from pathlib import Path
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))
import run_apa_spec_fixtures as spec_runner


class SpecFixturesIsolationTest(unittest.TestCase):
    def _make_build_dir(self, base: Path, name: str, cache_content: str | None) -> Path:
        build = base / name
        (build / "lib").mkdir(parents=True)
        if cache_content is not None:
            (build / "CMakeCache.txt").write_text(cache_content, encoding="utf-8")
        return build

    def test_detect_and_resolve_modes(self):
        with tempfile.TemporaryDirectory(prefix="apa-iso-test-") as tmp:
            base = Path(tmp)
            fixed = self._make_build_dir(
                base,
                "fixed",
                "APA_USE_FIXED_1112_DISCRETIZATION:BOOL=ON\nCMAKE_CXX_COMPILER:STRING=clang++\n",
            )
            orig = self._make_build_dir(
                base,
                "orig",
                "APA_USE_FIXED_1112_DISCRETIZATION:BOOL=OFF\nCMAKE_CXX_COMPILER:FILEPATH=/usr/bin/clang++\n",
            )
            missing = self._make_build_dir(base, "missing", None)
            malformed = self._make_build_dir(base, "malformed", "APA_USE_FIXED_1112_DISCRETIZATION:BOOL=MAYBE\n")

            self.assertEqual(spec_runner.resolve_discretization_mode(fixed, "auto"), "fixed")
            self.assertEqual(spec_runner.resolve_discretization_mode(fixed, "fixed"), "fixed")
            self.assertEqual(spec_runner.resolve_discretization_mode(orig, "auto"), "orig")
            self.assertEqual(spec_runner.resolve_discretization_mode(orig, "orig"), "orig")

            with self.assertRaisesRegex(ValueError, "mismatch"):
                spec_runner.resolve_discretization_mode(fixed, "orig")
            with self.assertRaisesRegex(ValueError, "mismatch"):
                spec_runner.resolve_discretization_mode(orig, "fixed")
            with self.assertRaisesRegex(ValueError, "missing CMakeCache"):
                spec_runner.resolve_discretization_mode(missing, "auto")
            with self.assertRaisesRegex(ValueError, "missing or invalid"):
                spec_runner.resolve_discretization_mode(malformed, "fixed")

    def test_build_isolated_env_scrubs_apa_dirs_and_preserves_system_dirs(self):
        with tempfile.TemporaryDirectory(prefix="apa-env-test-") as tmp:
            base = Path(tmp)
            fixed_lib = base / "fixed/lib"
            orig_lib = base / "orig/lib"
            sys_lib = base / "sys/lib"
            fixed_lib.mkdir(parents=True)
            orig_lib.mkdir(parents=True)
            sys_lib.mkdir(parents=True)
            (orig_lib / "libApaPlanning.so").write_bytes(b"")
            (sys_lib / "libcustom_sys.so").write_bytes(b"")

            apa_libs = {"libApaPlanning.so", "libApaSupport.so"}
            base_env = {
                "PATH": os.environ.get("PATH", ""),
                "LD_PRELOAD": str(orig_lib / "libApaPlanning.so"),
                "LD_LIBRARY_PATH": os.pathsep.join([str(orig_lib), str(sys_lib), str(fixed_lib)]),
            }
            orig_snapshot = dict(base_env)
            cleaned = spec_runner.build_isolated_env(base_env, fixed_lib, apa_libs)

            self.assertEqual(base_env, orig_snapshot)
            self.assertNotIn("LD_PRELOAD", cleaned)
            self.assertEqual(cleaned.get("LD_LIBRARY_PATH"), str(sys_lib))

            # If only polluted APA directories existed, LD_LIBRARY_PATH is removed entirely.
            only_apa = {"LD_LIBRARY_PATH": str(orig_lib)}
            self.assertNotIn("LD_LIBRARY_PATH", spec_runner.build_isolated_env(only_apa, fixed_lib, apa_libs))

    def test_verify_linked_libs_exist_and_ldd_audit(self):
        with tempfile.TemporaryDirectory(prefix="apa-ldd-test-") as tmp:
            base = Path(tmp)
            fixed_lib = base / "fixed/lib"
            orig_lib = base / "orig/lib"
            fixed_lib.mkdir(parents=True)
            orig_lib.mkdir(parents=True)
            (fixed_lib / "libApaPlanning.so").write_bytes(b"")
            (fixed_lib / "libApaSupport.so").write_bytes(b"")
            (orig_lib / "libApaSupport.so").write_bytes(b"")

            spec_runner.verify_linked_libs_exist(fixed_lib, ["ApaPlanning", "ApaSupport"])
            with self.assertRaisesRegex(ValueError, "missing required APA shared libraries"):
                spec_runner.verify_linked_libs_exist(fixed_lib, ["ApaPlanning", "ApaControl"])

            apa_libs = {"libApaPlanning.so", "libApaSupport.so"}
            good_ldd = (
                f"\tlibApaPlanning.so => {fixed_lib / 'libApaPlanning.so'} (0x01)\n"
                f"\tlibApaSupport.so => {fixed_lib / 'libApaSupport.so'} (0x02)\n"
                "\tlibc.so.6 => /lib/x86_64-linux-gnu/libc.so.6 (0x03)\n"
            )
            verified = spec_runner.parse_and_audit_ldd(good_ldd, fixed_lib, apa_libs)
            self.assertEqual(len(verified), 2)

            bad_indirect = (
                f"\tlibApaPlanning.so => {fixed_lib / 'libApaPlanning.so'} (0x01)\n"
                f"\tlibApaSupport.so => {orig_lib / 'libApaSupport.so'} (0x02)\n"
            )
            with self.assertRaisesRegex(ValueError, "isolation violation"):
                spec_runner.parse_and_audit_ldd(bad_indirect, fixed_lib, apa_libs)

            missing_dep = "\tlibApaSupport.so => not found\n"
            with self.assertRaisesRegex(ValueError, "not found"):
                spec_runner.parse_and_audit_ldd(missing_dep, fixed_lib, apa_libs)

            no_apa = "\tlibc.so.6 => /lib/x86_64-linux-gnu/libc.so.6 (0x03)\n"
            with self.assertRaisesRegex(ValueError, "zero APA libraries"):
                spec_runner.parse_and_audit_ldd(no_apa, fixed_lib, apa_libs)

            # Build path containing parentheses must not be truncated.
            paren_lib = base / "fixed(v3)/lib"
            paren_lib.mkdir(parents=True)
            (paren_lib / "libApaPlanning.so").write_bytes(b"")
            paren_ldd = (
                f"\tlibApaPlanning.so => {paren_lib / 'libApaPlanning.so'} (0x00007f01)\n"
                "\tlibc.so.6 => /lib/x86_64-linux-gnu/libc.so.6 (0x00007f02)\n"
            )
            paren_verified = spec_runner.parse_and_audit_ldd(paren_ldd, paren_lib, apa_libs)
            self.assertEqual(paren_verified, [(paren_lib / "libApaPlanning.so").resolve()])

    def test_fixed_spec_expectations_reject_deleted_or_mutated_diff_fields(self):
        spec_runner.validate_fixed_spec_expectations(ROOT)
        specs = {
            mod: json.loads((ROOT / mod / "doc/mbd" / f"{mod}_spec.json").read_text(encoding="utf-8"))
            for mod in ("ApaPlanning", "ParkingExit")
        }
        # Delete each of the 5 approved fixed diff fields in memory and verify rejection.
        for case_id, diff_fields in spec_runner.APPROVED_FIXED_OVERRIDE_DIFFS.items():
            mod_name, test_id = case_id.split("/", 1)
            for field_path in diff_fields:
                mutated = json.loads(json.dumps(specs))
                target = next(c["output"] for c in mutated[mod_name]["test_cases"] if c["id"] == test_id)
                parts = field_path.split(".")
                node = target
                for part in parts[:-1]:
                    node = node[part]
                del node[parts[-1]]
                with self.assertRaisesRegex(ValueError, field_path.replace(".", r"\.")):
                    spec_runner.validate_fixed_spec_expectations(ROOT, specs_override=mutated)

        # Mutate a fixed diff field value and verify rejection.
        mutated = json.loads(json.dumps(specs))
        target = next(
            c["output"]
            for c in mutated["ApaPlanning"]["test_cases"]
            if c["id"] == "long_aligned_uses_native_geometry"
        )
        target["plannedPath"]["pointCount"] = 44
        with self.assertRaisesRegex(ValueError, "plannedPath.pointCount"):
            spec_runner.validate_fixed_spec_expectations(ROOT, specs_override=mutated)


if __name__ == "__main__":
    unittest.main()
