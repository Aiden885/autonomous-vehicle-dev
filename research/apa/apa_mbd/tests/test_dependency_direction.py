"""Guard strict one-way dependency: MBD modules -> support/3rd-party libs only."""
from __future__ import annotations

from pathlib import Path
import re
import unittest


ROOT = Path(__file__).resolve().parents[1]


def discover_components() -> list[str]:
    return sorted(
        p.parent.parent.parent.name
        for p in ROOT.glob("*/src/mbd/*.cpp")
        if p.stem == p.parent.parent.parent.name
    )


class DependencyDirectionTest(unittest.TestCase):
    def test_support_and_native_headers_do_not_reference_mbd_components(self) -> None:
        components = discover_components()
        self.assertEqual(len(components), 51)
        header_names = {f"{name}.hpp" for name in components}
        comp_pattern = re.compile(r"\b(" + "|".join(re.escape(c) for c in components) + r")\b")
        include_pattern = re.compile(r'#include\s*[<"]([^">]+)[">]')

        source_exts = {".c", ".cc", ".cpp", ".h", ".hpp"}
        excluded_ctest_files = {"candidateExecutionTest.cpp", "recoveryRegression.cpp"}

        # Check common/include, lib/include, lib/src (excluding outer worker shell lib/src/system),
        # and native1112 (excluding vendor; patches excluded only from C struct-member word scan).
        scan_roots = [
            ROOT / "common" / "include",
            ROOT / "lib" / "include",
            ROOT / "lib" / "src",
            ROOT / "native1112",
        ]
        violations: list[str] = []
        for base in scan_roots:
            if not base.exists():
                continue
            for path in sorted(base.rglob("*")):
                if not path.is_file() or path.suffix not in source_exts:
                    continue
                rel = path.relative_to(ROOT)
                if "vendor" in rel.parts or path.name in excluded_ctest_files:
                    continue
                if rel.parts[:3] == ("lib", "src", "system"):
                    continue
                text = path.read_text(encoding="utf-8", errors="replace")
                is_patch_file = rel.parts[:2] == ("native1112", "patches")
                for lineno, line in enumerate(text.splitlines(), 1):
                    m = include_pattern.search(line)
                    if m and Path(m.group(1)).name in header_names:
                        violations.append(f"{rel}:{lineno}: forbidden include: {line.strip()}")
                    if not is_patch_file and comp_pattern.search(line):
                        violations.append(f"{rel}:{lineno}: forbidden MBD ref: {line.strip()}")

        self.assertEqual(violations, [], "\n".join(violations))

    def test_support_and_native_cmake_do_not_depend_on_mbd_components(self) -> None:
        components = discover_components()
        comp_pattern = re.compile(r"\b(" + "|".join(re.escape(c) for c in components) + r")\b")
        cmake_files = [
            ROOT / "lib" / "CMakeLists.txt",
            ROOT / "lib" / "src" / "control" / "CMakeLists.txt",
            ROOT / "lib" / "src" / "recovery" / "CMakeLists.txt",
            ROOT / "native1112" / "admission" / "CMakeLists.txt",
            ROOT / "native1112" / "planning" / "CMakeLists.txt",
            ROOT / "native1112" / "bridge" / "CMakeLists.txt",
            ROOT / "native1112" / "recovery" / "CMakeLists.txt",
            ROOT / "native1112" / "prediction" / "CMakeLists.txt",
        ]
        violations: list[str] = []
        for cm in cmake_files:
            rel = cm.relative_to(ROOT)
            text = cm.read_text(encoding="utf-8")
            for lineno, line in enumerate(text.splitlines(), 1):
                stripped = line.strip()
                if stripped.startswith("#"):
                    continue
                if comp_pattern.search(stripped):
                    violations.append(f"{rel}:{lineno}: forbidden MBD cmake dep: {stripped}")

        # Runtime host should not directly link EvaluateCandidates either.
        runtime_cmake = (ROOT / "runtime" / "CMakeLists.txt").read_text(encoding="utf-8")
        if "EvaluateCandidates" in runtime_cmake:
            violations.append("runtime/CMakeLists.txt: must not link EvaluateCandidates directly")

        self.assertEqual(violations, [], "\n".join(violations))

    def test_worker_header_relocated_and_candidate_eval_present(self) -> None:
        self.assertFalse((ROOT / "lib" / "include" / "ApaPlanningWorker.hpp").exists())
        self.assertTrue((ROOT / "lib" / "src" / "system" / "ApaPlanningWorker.hpp").is_file())
        self.assertTrue((ROOT / "lib" / "include" / "ApaCandidateEvaluation.hpp").is_file())
        self.assertTrue((ROOT / "lib" / "src" / "ApaCandidateEvaluation.cpp").is_file())

    def test_admission_configured_before_mbd_components(self) -> None:
        top_cmake = (ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
        adm_pos = top_cmake.find("add_subdirectory(native1112/admission)")
        first_mbd_pos = top_cmake.find("add_subdirectory(CheckDecisionTimestampAndInput)")
        self.assertGreater(adm_pos, 0)
        self.assertGreater(first_mbd_pos, adm_pos)


if __name__ == "__main__":
    unittest.main()
