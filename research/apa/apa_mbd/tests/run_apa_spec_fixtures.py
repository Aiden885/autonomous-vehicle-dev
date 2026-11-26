"""Replay APA spec cases against an existing CMake build, not against the JSON models."""

import argparse
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from apa_scan import Project, include_dirs, read_json, spec_path
from apa_scan_fixtures import fixture_frames, fixture_values


def cpp_value(kind, value):
    if kind == "Boolean":
        return "true" if value else "false"
    if kind == "Real":
        return repr(float(value))
    if kind in ("UInteger", "std::uint64_t"):
        return f"{value}ULL"
    if kind == "Integer":
        return str(value)
    return f"apa::{value}"


def linked_components(project, modules):
    # Instantiating a composite also references the vtables of its embedded Sub modules.
    pending = list(modules)
    linked = set()
    for name in pending:
        if name not in linked:
            linked.add(name)
            pending.extend(field.type for field in project.components[name].groups["Sub"].values())
    return sorted(linked)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True, help="already built APA CMake directory")
    parser.add_argument("--native-trace", action="store_true", help="show native planner stderr")
    parser.add_argument("components", nargs="*", help="replay these components only (default: all)")
    args = parser.parse_args()
    build = args.build.resolve()
    project = Project(ROOT, "apa")
    modules = args.components or list(project.components)
    if project.errors or set(modules) - project.components.keys():
        parser.error("; ".join(project.errors) or "unknown requested component")
    try:
        linked = linked_components(project, modules)
    except KeyError as exc:
        parser.error(f"missing component required by selected modules: {exc}")
    lines = ["#include <cmath>", "#include <cstdio>",
             *(f'#include "{name}.hpp"' for name in modules),
             "int main() {", "int passed = 0, failed = 0;"]
    total = 0
    for name in modules:
        spec = read_json(spec_path(ROOT, name))
        component = project.components[name]
        cases = spec.get("test_cases")
        if not cases:
            parser.error(f"{name} has no fixtures")
        for case in cases:
            total += 1
            case_id = f"{name}/{case['id']}"
            project.check_case_evidence(case, case_id)
            lines.extend(["{", "bool ok = true;", f"apa::{name} module;",
                          f"apa::{name}Traits::Input input{{}};", f"apa::{name}Traits::Output output{{}};"])
            for index, frame in enumerate(fixture_frames(case)):
                frame_id = json.dumps(f"{case_id} frame {index}")
                inputs = fixture_values(frame["input"], component.groups["Input"],
                                        project.types, project.symbols, "input")
                for access, kind, value in inputs:
                    lines.append(f"{access} = {cpp_value(kind, value)};")
                lines.append("module.run(input, output);")
                outputs = fixture_values(frame["output"], component.groups["Output"],
                                         project.types, project.symbols, "output")
                for access, kind, value in outputs:
                    expected = cpp_value(kind, value)
                    expression = (f"std::abs({access} - ({expected})) <= 1.0e-9"
                                  if kind == "Real" else f"{access} == {expected}")
                    lines.append(f"if (!({expression})) {{ ok = false; std::printf("
                                 f'"%s: %s expected %.17g, got %.17g\\n", {frame_id}, "{access}", '
                                 f"static_cast<double>({expected}), static_cast<double>({access})); }}")
            lines.extend(["passed += ok; failed += !ok;", "}"])
    if project.errors:
        parser.error("; ".join(project.errors))
    lines.extend(['std::printf("%d APA spec cases passed; %d failed\\n", passed, failed);',
                  "return failed != 0;", "}"])
    cache = (build / "CMakeCache.txt").read_text(encoding="utf-8")
    compiler = re.search(r"^CMAKE_CXX_COMPILER:FILEPATH=(.+)$", cache, re.M)[1]
    flags = ["-std=c++2a"]
    version = subprocess.check_output([compiler, "--version"], text=True)
    if "Free Software Foundation" in version:
        major = int(subprocess.check_output([compiler, "-dumpversion"], text=True).split(".")[0])
        if major < 10:
            flags.append("-fconcepts")
    lib = build / "lib"
    with tempfile.TemporaryDirectory(prefix="apa-spec-fixtures-") as tmp:
        binary = Path(tmp) / "replay"
        command = [compiler, *flags, "-x", "c++", "-",
                   *(f"-I{path}" for path in include_dirs(ROOT, "apa")),
                   f"-L{lib}", f"-Wl,-rpath,{lib}", *(f"-l{name}" for name in linked), "-o", str(binary)]
        subprocess.run(command, input="\n".join(lines), text=True, check=True)
        print(f"Replaying {total} cases from {len(modules)} specs against {build}", flush=True)
        diagnostics = None if args.native_trace else subprocess.DEVNULL
        return subprocess.run([str(binary)], stderr=diagnostics, check=False).returncode


if __name__ == "__main__":
    raise SystemExit(main())
