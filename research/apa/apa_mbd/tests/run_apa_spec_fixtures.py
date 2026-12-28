"""Replay APA spec cases against an existing CMake build, not against the JSON models."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from apa_scan import Project, include_dirs, read_json, spec_path
from apa_scan_fixtures import fixture_frames, fixture_values


EXTRA_APA_LIBS = (
    "libApaSupport.so",
    "libApaControlSupport.so",
    "libApaRecoverySupport.so",
    "libApaSystemSupport.so",
    "libApaRuntime.so",
    "libapa_native_candidate_admission.so",
    "libapa1112_typed_prediction.so",
)

APPROVED_ORIG_OVERRIDE_DIFFS = {
    "ApaPlanning/long_aligned_uses_native_geometry": {
        "plannedPath.pointCount": 44,
        "diagnostics.source": 2,
        "diagnostics.nativeSearchAttempted": True,
    },
    "ParkingExit/parkout_straight_reverse_single_segment": {
        "candidatePath.segmentCount": 2,
        "candidatePath.pointCount": 83,
    },
}

APPROVED_FIXED_OVERRIDE_DIFFS = {
    "ApaPlanning/long_aligned_uses_native_geometry": {
        "plannedPath.pointCount": 43,
        "diagnostics.source": 1,
        "diagnostics.nativeSearchAttempted": False,
    },
    "ParkingExit/parkout_straight_reverse_single_segment": {
        "candidatePath.segmentCount": 1,
        "candidatePath.pointCount": 43,
    },
}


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


def detect_build_discretization(build: Path) -> str:
    cache_path = build / "CMakeCache.txt"
    if not cache_path.is_file():
        raise ValueError(f"missing CMakeCache.txt in build directory: {cache_path}")
    cache_text = cache_path.read_text(encoding="utf-8")
    match = re.search(r"^APA_USE_FIXED_1112_DISCRETIZATION:BOOL=(ON|OFF)$", cache_text, re.M)
    if not match:
        raise ValueError(
            f"missing or invalid APA_USE_FIXED_1112_DISCRETIZATION:BOOL=(ON|OFF) in {cache_path}"
        )
    return "fixed" if match[1] == "ON" else "orig"


def resolve_discretization_mode(build: Path, requested: str) -> str:
    if requested not in ("auto", "fixed", "orig"):
        raise ValueError(f"unsupported discretization mode: {requested}")
    build_mode = detect_build_discretization(build)
    if requested != "auto" and requested != build_mode:
        raise ValueError(
            f"discretization mode mismatch: build {build} is '{build_mode}', "
            f"but --discretization '{requested}' was requested"
        )
    return build_mode


def detect_cxx_compiler(cache_text: str) -> str:
    match = re.search(r"^CMAKE_CXX_COMPILER:(?:FILEPATH|STRING)=(.+)$", cache_text, re.M)
    if not match:
        raise ValueError("missing CMAKE_CXX_COMPILER in CMakeCache.txt")
    compiler = match[1].strip()
    if "/" not in compiler:
        resolved = shutil.which(compiler)
        if not resolved:
            raise ValueError(f"compiler not found on PATH: {compiler}")
        return resolved
    return compiler


def apa_library_names(project) -> set[str]:
    return {f"lib{name}.so" for name in project.components} | set(EXTRA_APA_LIBS)


def _is_apa_lib_filename(filename: str, apa_libs: set[str]) -> bool:
    if filename in apa_libs:
        return True
    return any(filename.startswith(f"{lib}.") for lib in apa_libs)


def build_isolated_env(base_env, build_lib: Path, apa_libs: set[str]) -> dict[str, str]:
    env = dict(base_env)
    env.pop("LD_PRELOAD", None)
    raw_ld = env.get("LD_LIBRARY_PATH", "")
    if raw_ld:
        kept = []
        build_lib_resolved = build_lib.resolve()
        for entry in raw_ld.split(os.pathsep):
            if not entry:
                continue
            entry_path = Path(entry)
            try:
                resolved = entry_path.resolve()
            except OSError:
                kept.append(entry)
                continue
            if resolved == build_lib_resolved:
                continue
            contains_apa = False
            if resolved.is_dir():
                try:
                    for item in resolved.iterdir():
                        if _is_apa_lib_filename(item.name, apa_libs):
                            contains_apa = True
                            break
                except OSError:
                    pass
            if not contains_apa:
                kept.append(entry)
        if kept:
            env["LD_LIBRARY_PATH"] = os.pathsep.join(kept)
        else:
            env.pop("LD_LIBRARY_PATH", None)
    return env


def verify_linked_libs_exist(build_lib: Path, linked: list[str]) -> None:
    if not build_lib.is_dir():
        raise ValueError(f"missing build library directory: {build_lib}")
    missing = [f"lib{name}.so" for name in linked if not (build_lib / f"lib{name}.so").is_file()]
    if missing:
        raise ValueError(
            f"missing required APA shared libraries in {build_lib}: {', '.join(missing)}"
        )


def parse_and_audit_ldd(ldd_output: str, build_lib: Path, apa_libs: set[str]) -> list[Path]:
    build_lib_resolved = build_lib.resolve()
    verified = []
    for raw_line in ldd_output.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        if "not found" in line:
            raise ValueError(f"unresolved shared library dependency in ldd output: {line}")
        if "=>" not in line:
            continue
        left, right = line.split("=>", 1)
        soname = left.strip()
        target = right.strip().rsplit("(", 1)[0].strip()
        if not target:
            continue
        target_path = Path(target).resolve()
        if _is_apa_lib_filename(soname, apa_libs) or _is_apa_lib_filename(target_path.name, apa_libs):
            if target_path.parent != build_lib_resolved:
                raise ValueError(
                    f"APA library isolation violation: {soname} resolved to {target_path}, "
                    f"expected directory {build_lib_resolved}"
                )
            verified.append(target_path)
    if not verified:
        raise ValueError(f"ldd audit found zero APA libraries resolved from {build_lib_resolved}")
    return verified


def audit_ldd_closure(binary: Path, build_lib: Path, apa_libs: set[str], env: dict[str, str]) -> list[Path]:
    proc = subprocess.run(["ldd", str(binary)], env=env, text=True, capture_output=True, check=False)
    if proc.returncode != 0:
        raise ValueError(f"ldd failed for {binary}: {proc.stderr.strip() or proc.stdout.strip()}")
    return parse_and_audit_ldd(proc.stdout, build_lib, apa_libs)


def _load_json_no_duplicates(raw_text: str):
    def hook(pairs):
        obj = {}
        for key, value in pairs:
            if key in obj:
                raise ValueError(f"duplicate JSON key detected: {key!r}")
            obj[key] = value
        return obj
    return json.loads(raw_text, object_pairs_hook=hook)


def _flatten_fields(node, prefix="") -> dict[str, object]:
    flat = {}
    if isinstance(node, dict):
        for key, value in node.items():
            path = f"{prefix}.{key}" if prefix else key
            if isinstance(value, dict):
                flat.update(_flatten_fields(value, path))
            else:
                flat[path] = value
    return flat


def validate_fixed_spec_expectations(
    root: Path = ROOT,
    specs_override: dict[str, dict] | None = None,
) -> dict[str, dict]:
    fixed_outputs = {}
    for case_id, expected_diffs in APPROVED_FIXED_OVERRIDE_DIFFS.items():
        mod_name, test_id = case_id.split("/", 1)
        if specs_override is not None and mod_name in specs_override:
            spec = specs_override[mod_name]
        else:
            spec = read_json(spec_path(root, mod_name))
        matched = [c for c in spec.get("test_cases", []) if c.get("id") == test_id]
        if len(matched) != 1:
            raise ValueError(f"fixed spec case {case_id} missing or duplicated in {mod_name}_spec.json")
        fixed_output = matched[0]["output"]
        fixed_flat = _flatten_fields(fixed_output)
        for field_path, approved_val in expected_diffs.items():
            if field_path not in fixed_flat:
                raise ValueError(f"fixed spec {case_id} missing required diff field '{field_path}'")
            if fixed_flat[field_path] != approved_val:
                raise ValueError(
                    f"fixed spec {case_id} diff field '{field_path}' mismatch: "
                    f"expected {approved_val!r}, got {fixed_flat[field_path]!r}"
                )
        fixed_outputs[case_id] = fixed_output
    return fixed_outputs


def validate_orig_overrides(raw_text: str, root: Path = ROOT) -> dict:
    data = _load_json_no_duplicates(raw_text)
    if not isinstance(data, dict) or "overrides" not in data or not isinstance(data["overrides"], dict):
        raise ValueError("overrides JSON must contain an 'overrides' object")
    overrides = data["overrides"]
    expected_keys = set(APPROVED_ORIG_OVERRIDE_DIFFS.keys())
    actual_keys = set(overrides.keys())
    if actual_keys != expected_keys:
        raise ValueError(
            f"overrides keys mismatch: expected {sorted(expected_keys)}, got {sorted(actual_keys)}"
        )
    fixed_outputs = validate_fixed_spec_expectations(root)
    for case_id, allowed_diffs in APPROVED_ORIG_OVERRIDE_DIFFS.items():
        fixed_flat = _flatten_fields(fixed_outputs[case_id])
        orig_flat = _flatten_fields(overrides[case_id])
        if not orig_flat:
            raise ValueError(f"override {case_id} is empty")
        # Require all common (non-allowlisted) fields from fixed output to exist identically in orig.
        for field_path, fixed_val in fixed_flat.items():
            if field_path in allowed_diffs:
                continue
            if field_path not in orig_flat:
                raise ValueError(f"override {case_id} dropped required common assertion '{field_path}'")
            if orig_flat[field_path] != fixed_val:
                raise ValueError(
                    f"override {case_id} modified common assertion '{field_path}': "
                    f"expected {fixed_val!r}, got {orig_flat[field_path]!r}"
                )
        # Require every allowlisted diff field to be present with its approved value.
        for field_path, approved_val in allowed_diffs.items():
            if field_path not in orig_flat:
                raise ValueError(f"override {case_id} missing expected diff field '{field_path}'")
            if orig_flat[field_path] != approved_val:
                raise ValueError(
                    f"override {case_id} diff field '{field_path}' mismatch: "
                    f"expected {approved_val!r}, got {orig_flat[field_path]!r}"
                )
        # Reject any unexpected extra override field.
        allowed_all = set(fixed_flat.keys()) | set(allowed_diffs.keys())
        extra = set(orig_flat.keys()) - allowed_all
        if extra:
            raise ValueError(f"override {case_id} contains unapproved extra fields: {sorted(extra)}")
    return overrides


def _runtime_phdr_guard_cpp(build_lib: Path, apa_libs: set[str]) -> list[str]:
    lib_dir_literal = json.dumps(str(build_lib.resolve()))
    lib_list = ", ".join(json.dumps(name) for name in sorted(apa_libs))
    return [
        "struct PhdrCheckState { std::string expectedDir; std::vector<std::string> apaLibs; bool ok; };",
        "static bool isApaSoName(const std::string& name, const std::vector<std::string>& apaLibs) {",
        "  for (const auto& lib : apaLibs) {",
        "    if (name == lib || (name.size() > lib.size() && name.compare(0, lib.size(), lib) == 0 && name[lib.size()] == '.')) return true;",
        "  }",
        "  return false;",
        "}",
        "static int checkPhdrCallback(struct dl_phdr_info* info, size_t, void* data) {",
        "  if (!info || !info->dlpi_name || info->dlpi_name[0] == '\\0') return 0;",
        "  auto* st = static_cast<PhdrCheckState*>(data);",
        "  std::string path(info->dlpi_name);",
        "  char resolved[PATH_MAX];",
        "  if (realpath(path.c_str(), resolved)) path = resolved;",
        "  auto slash = path.find_last_of('/');",
        "  std::string dir = slash == std::string::npos ? \"\" : path.substr(0, slash);",
        "  std::string base = slash == std::string::npos ? path : path.substr(slash + 1);",
        "  if (isApaSoName(base, st->apaLibs) && dir != st->expectedDir) {",
        "    std::fprintf(stderr, \"RUNTIME APA DSO ISOLATION VIOLATION: %s loaded from %s (expected %s)\\n\", base.c_str(), dir.c_str(), st->expectedDir.c_str());",
        "    st->ok = false;",
        "  }",
        "  return 0;",
        "}",
        "static bool verifyLoadedApaLibraries() {",
        f"  PhdrCheckState st{{{lib_dir_literal}, {{{lib_list}}}, true}};",
        "  dl_iterate_phdr(checkPhdrCallback, &st);",
        "  return st.ok;",
        "}",
    ]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True, help="already built APA CMake directory")
    parser.add_argument("--discretization", choices=("auto", "fixed", "orig"), default="auto",
                        help="select expected outputs for fixed or original 1112 discretization")
    parser.add_argument("--native-trace", action="store_true", help="show native planner stderr")
    parser.add_argument("components", nargs="*", help="replay these components only (default: all)")
    args = parser.parse_args()
    build = args.build.resolve()
    try:
        mode = resolve_discretization_mode(build, args.discretization)
        cache_text = (build / "CMakeCache.txt").read_text(encoding="utf-8")
        compiler = detect_cxx_compiler(cache_text)
    except ValueError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    orig_overrides = {}
    try:
        validate_fixed_spec_expectations(ROOT)
        if mode == "orig":
            overrides_path = ROOT / "tests/spec_fixtures_orig_1112_overrides.json"
            orig_overrides = validate_orig_overrides(overrides_path.read_text(encoding="utf-8"), ROOT)
    except ValueError as exc:
        print(f"ERROR: invalid dual-version spec expectations: {exc}", file=sys.stderr)
        return 2

    project = Project(ROOT, "apa")
    modules = args.components or list(project.components)
    if project.errors or set(modules) - project.components.keys():
        parser.error("; ".join(project.errors) or "unknown requested component")
    try:
        linked = linked_components(project, modules)
    except KeyError as exc:
        parser.error(f"missing component required by selected modules: {exc}")

    lib = (build / "lib").resolve()
    apa_libs = apa_library_names(project)
    try:
        verify_linked_libs_exist(lib, linked)
    except ValueError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    isolated_env = build_isolated_env(os.environ, lib, apa_libs)
    lines = [
        "#include <climits>",
        "#include <cmath>",
        "#include <cstdio>",
        "#include <cstdlib>",
        "#include <link.h>",
        "#include <string>",
        "#include <vector>",
        *(f'#include "{name}.hpp"' for name in modules),
        "#if defined(__GNUC__) || defined(__clang__)",
        "#define APA_SPEC_NOINLINE __attribute__((noinline))",
        "#else",
        "#define APA_SPEC_NOINLINE",
        "#endif",
        *_runtime_phdr_guard_cpp(lib, apa_libs),
    ]
    case_funcs = []
    total = 0
    for name in modules:
        spec = read_json(spec_path(ROOT, name))
        component = project.components[name]
        cases = spec.get("test_cases")
        if not cases:
            parser.error(f"{name} has no fixtures")
        for case in cases:
            func_name = f"runCase_{total}"
            total += 1
            case_id = f"{name}/{case['id']}"
            project.check_case_evidence(case, case_id)
            case_funcs.append(func_name)
            lines.extend([
                f"static APA_SPEC_NOINLINE bool {func_name}() {{",
                "bool ok = true;",
                f"apa::{name} module;",
                f"apa::{name}Traits::Input input{{}};",
                f"apa::{name}Traits::Output output{{}};",
            ])
            for index, frame in enumerate(fixture_frames(case)):
                frame_id = json.dumps(f"{case_id} frame {index}")
                inputs = fixture_values(frame["input"], component.groups["Input"],
                                        project.types, project.symbols, "input")
                for access, kind, value in inputs:
                    lines.append(f"{access} = {cpp_value(kind, value)};")
                lines.append("module.run(input, output);")
                expected_output = orig_overrides.get(case_id, frame["output"])
                outputs = fixture_values(expected_output, component.groups["Output"],
                                         project.types, project.symbols, "output")
                for access, kind, value in outputs:
                    expected = cpp_value(kind, value)
                    expression = (f"std::abs({access} - ({expected})) <= 1.0e-9"
                                  if kind == "Real" else f"{access} == {expected}")
                    lines.append(f"if (!({expression})) {{ ok = false; std::printf("
                                 f'"%s: %s expected %.17g, got %.17g\\n", {frame_id}, "{access}", '
                                 f"static_cast<double>({expected}), static_cast<double>({access})); }}")
            lines.extend(["return ok;", "}"])
    if project.errors:
        parser.error("; ".join(project.errors))
    lines.extend([
        "int main() {",
        "if (!verifyLoadedApaLibraries()) return 2;",
        f"using CaseFn = bool (*)();",
        f"static const CaseFn kCases[] = {{ {', '.join(case_funcs)} }};",
        "int passed = 0, failed = 0;",
        "for (CaseFn fn : kCases) { bool ok = fn(); passed += ok; failed += !ok; }",
        'std::printf("%d APA spec cases passed; %d failed\\n", passed, failed);',
        "return failed != 0;",
        "}",
    ])
    flags = ["-std=c++2a"]
    version = subprocess.check_output([compiler, "--version"], text=True)
    if "Free Software Foundation" in version:
        major = int(subprocess.check_output([compiler, "-dumpversion"], text=True).split(".")[0])
        if major < 10:
            flags.append("-fconcepts")
    with tempfile.TemporaryDirectory(prefix="apa-spec-fixtures-") as tmp:
        binary = Path(tmp) / "replay"
        command = [
            compiler, *flags, "-x", "c++", "-",
            *(f"-I{path}" for path in include_dirs(ROOT, "apa")),
            f"-L{lib}", f"-Wl,-rpath-link,{lib}", f"-Wl,-rpath,{lib}",
            "-Wl,--disable-new-dtags",
            *(f"-l{name}" for name in linked),
            "-o", str(binary),
        ]
        subprocess.run(command, input="\n".join(lines), text=True, check=True, env=isolated_env)
        try:
            verified_libs = audit_ldd_closure(binary, lib, apa_libs, isolated_env)
        except ValueError as exc:
            print(f"ERROR: {exc}", file=sys.stderr)
            return 2
        print(
            f"Replaying {total} cases from {len(modules)} specs against {build} "
            f"(discretization={mode}, verified_apa_libs={len(verified_libs)})",
            flush=True,
        )
        diagnostics = None if args.native_trace else subprocess.DEVNULL
        return subprocess.run([str(binary)], env=isolated_env, stderr=diagnostics, check=False).returncode


if __name__ == "__main__":
    raise SystemExit(main())
