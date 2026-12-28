#!/usr/bin/env python3
"""Local model and spec checks. APA design documents require Poppler's pdftotext."""

import argparse
from collections import Counter
import json
from pathlib import Path
import re
import subprocess

from apa_scan_contract import (Expression, GROUPS, check_type, declaration, put,
                               read_component, read_json, read_payloads, type_name)
from apa_scan_fixtures import fixture_frames, fixture_values


DEFAULT_ROOT = Path(__file__).resolve().parents[1]
CATEGORY_LEVELS = {"apa": range(3), "qing": range(4)}
# Direct children from the 20261120 checklist and subsequent component splits.
APA_CHILDREN = {
    "ApaSystem": ("ApaDecision", "ApaPlanning", "ApaControl"),
    "ApaDecision": ("ValidateDecisionInput", "AdvanceDecisionState", "BuildDecisionOutput"),
    "AdvanceDecisionState": ("CheckDecisionReplayAndClock", "EvaluatePrimaryTransition",
                             "EvaluateRecoveryHandshake", "CommitDecisionSnapshot"),
    "CheckDecisionReplayAndClock": ("DetectDecisionReplay", "UpdateDecisionClockBaseline"),
    "EvaluatePrimaryTransition": ("EvaluateStandbyAndPlan", "EvaluateFollowingAndStall"),
    "EvaluateRecoveryHandshake": ("CheckRecoveryBudget", "ExecuteRecoveryHandshake"),
    "ValidateDecisionInput": ("CheckDecisionTimestampAndInput", "ConfirmStandstill",
                              "ValidateCandidatePlan", "CheckGoalPoseReached"),
    "ApaControl": ("PrepareControlFrame", "ExecuteSafeTracking", "ArbitrateControlOutput"),
    "PrepareControlFrame": ("ValidateNativeTelemetry", "ComputeRoadGravityProjection"),
    "ExecuteSafeTracking": ("CheckControlReplayAndClock", "ComputeSegmentTrackingPose",
                            "ProposeLongitudinalAndSteer", "CheckSafetyAndCommit"),
    "ProposeLongitudinalAndSteer": ("ComputeLongitudinalCommand", "ComputeLateralSteering"),
    "CheckSafetyAndCommit": ("EvaluateSafetyAndStallGuard", "CommitTrackingCommand"),
    "EvaluateSafetyAndStallGuard": ("EvaluateOnlineSafetyGate", "EvaluateStallGuard"),
    "ApaPlanning": ("PreparePlanningScene", "ResolvePlanningRequest", "ClearanceRecoveryPlan",
                    "GenerateCandidates", "SelectUpstreamError", "BuildPlanResult",
                    "EvaluateCandidates", "SelectPlanOutput"),
    "ClearanceRecoveryPlan": ("CheckRecoveryEligibility", "PlanRecoveryTrajectory", "AssembleRecoveryPath"),
    "PreparePlanningScene": ("InitializeScene", "CheckSnapshotStart", "SelectSceneError"),
    "ResolvePlanningRequest": ("ValidateSlotGeometry", "NormalizePlanningFrame", "BuildTargetConstraints",
                               "SelectRequestError"),
    "NormalizePlanningFrame": ("ComputeLocalStartPose", "TransformSlotToLocalFrame"),
    "BuildPlanResult": ("TransformPathToWorld", "AssemblePlanningDiagnostics"),
    "GenerateCandidates": ("ParkingExit", "SelectGeometrySlotKind", "GenerateGeometry",
                           "SearchParkingRoute", "SelectCandidateResult"),
    "GenerateGeometry": ("VerticalTailIn", "ParallelParking", "DiagonalParking", "VerticalHeadIn",
                         "DiscretizeParkingPath"),
    "EvaluateCandidates": ("CheckPathStructure", "CheckCandidateSweep", "SelectPrerequisiteError",
                           "CompareCandidateQuality"),
}
APA_PRIMITIVE_COMPONENTS = frozenset({
    "ConfirmStandstill",
    "BuildDecisionOutput",
    "CheckDecisionTimestampAndInput",
})


def expected_layout():
    layout = {}

    def visit(name, parent, level):
        layout[name] = {"parent": parent, "depth": level}
        for child in APA_CHILDREN.get(name, ()):
            visit(child, name, level + 1)

    visit("ApaSystem", None, 0)
    return layout


def spec_path(root, name):
    return root / name / "doc" / "mbd" / f"{name}_spec.json"


def model_path(root, name):
    return root / name / "models" / f"{name}.json"


def component_paths(name, profile):
    mbd = "mbd/" if profile == "apa" else ""
    return {"header_path": f"include/{mbd}{name}.hpp",
            "source_path": f"src/{mbd}{name}.cpp"}


def include_dirs(root, profile):
    if profile == "qing":
        directories = sorted(root.glob("*/include"))
    else:
        directories = (*sorted(root.glob("*/include/mbd")),
                       root / "common" / "include",
                       root / "lib" / "include")
    return [path for path in directories if path.is_dir()]


def architecture(component):
    return "CompositeComponent" if component.is_block else "Element"


class Project:
    def __init__(self, root, profile):
        self.root = root
        self.profile = profile
        self.layout = expected_layout() if profile == "apa" else {}
        self.components = {}
        self.types = {}
        self.symbols = {}
        self.errors = []
        self.model_count = 0
        self.spec_count = 0
        self.levels = CATEGORY_LEVELS[profile]
        self.includes = {
            path.relative_to(directory).as_posix()
            for directory in include_dirs(root, profile)
            for path in directory.rglob("*")
            if path.suffix in {".h", ".hpp"} and path.is_file()
        }
        for header_name in ("ApaScalarTypes.hpp", "ApaSupportTypes.hpp",
                            "ApaNativePlannerTypes.hpp", "ApaTypes.hpp",
                            "ApaNativePlanningTypes.hpp", "ApaPlanningDiagnostics.hpp"):
            for prefix in ("common/include", "lib/include"):
                name = f"{prefix}/{header_name}"
                path = root / name
                if path.is_file():
                    try:
                        read_payloads(path, self.types, self.symbols)
                    except (OSError, ValueError) as exc:
                        self.error(name, str(exc))
                    break
        header_pattern = component_paths("*", profile)["header_path"]
        for path in sorted(root.glob(f"*/{header_pattern}")):
            if path.relative_to(root).parts[0] != path.stem or path.stem == "lib":
                continue
            try:
                component = read_component(path)
                self.components[component.name] = component
                self.types.update(component.nested_types)
                for group, fields in component.groups.items():
                    self.types[f"{component.name}Traits::{group}"] = fields
            except (OSError, ValueError) as exc:
                self.error(str(path.relative_to(root)), str(exc))
        if not self.components:
            self.error(str(root), "no FuncModule component headers found")

    def error(self, where, message):
        self.errors.append(f"{where}: {message}")

    def mapping(self, value, where):
        if isinstance(value, dict):
            return value
        self.error(where, "expected an object")
        return {}

    def array(self, value, where):
        if isinstance(value, list):
            return value
        self.error(where, "expected an array")
        return []

    def compare_keys(self, actual, expected, where, noun):
        for name in sorted(set(expected) - set(actual)):
            self.error(where, f"missing {noun} {name!r}")
        for name in sorted(set(actual) - set(expected)):
            self.error(where, f"unknown {noun} {name!r}")

    def check_tags(self):
        required = {f"tag_level{i}" for i in self.levels}
        for name, component in self.components.items():
            where = f"{name}/" + component_paths(name, self.profile)["header_path"]
            for tag in sorted(required):
                if not component.tags.get(tag):
                    self.error(where, f"missing @{tag}")
            if self.profile == "apa":
                for tag in sorted(set(component.tags) - required):
                    if re.fullmatch(r"tag_level\d+", tag):
                        self.error(where, f"unexpected @{tag}; APA uses levels 0 through 2")

    def hierarchy(self):
        if self.layout:
            self.compare_keys(self.components, self.layout, "11/20 hierarchy", "component")
        for name, component in self.components.items():
            actual = Counter(port.type for port in component.groups["Sub"].values())
            expects_block = bool(actual) or name in APA_PRIMITIVE_COMPONENTS
            if expects_block != component.is_block:
                self.error(f"{name} Sub", "@type and presence of child instances disagree")
            if name in self.layout:
                expected = Counter(APA_CHILDREN.get(name, ()))
                for child in sorted((expected - actual).elements()):
                    self.error(f"{name} Sub", f"missing 11/20 child {child}")
                for child in sorted((actual - expected).elements()):
                    self.error(f"{name} Sub", f"unexpected 11/20 child {child}")
            for child in sorted(actual.keys() - self.components.keys()):
                self.error(f"{name} Sub", f"no component header for {child}")

    def document(self, path):
        try:
            return read_json(path)
        except (OSError, ValueError) as exc:
            self.error(str(path.relative_to(self.root)), str(exc))
            return None

    def expression(self, value, kind, component, children, available, where, *, parameter=False):
        def resolve(symbol):
            if symbol in self.symbols:
                return self.symbols[symbol]
            if parameter and symbol != "param":
                raise ValueError(f"parameter binding must read param, not {symbol!r}")
            if symbol in {"input", "param", "state"}:
                return component.groups[symbol.title()]
            if symbol.endswith("Out") and symbol[:-3] in children:
                name = symbol[:-3]
                if name not in available:
                    raise ValueError(f"{symbol!r} not produced yet")
                return children[name].groups["Output"]
            raise ValueError(f"unknown source {symbol!r}; use input, param, state or <node>Out")

        try:
            check_type(kind, Expression(value, resolve, self.types).infer())
        except (ValueError, RecursionError) as exc:
            self.error(where, str(exc))

    def bindings(self, raw, destinations, component, children, available, where, *, parameter=False, partial=False):
        bindings = self.mapping(raw, where)
        if not (parameter or partial):
            for target in sorted(destinations.keys() - bindings.keys()):
                self.error(where, f"missing binding {target!r}")
        for target, value in bindings.items():
            if target not in destinations:
                self.error(where, f"unknown target {target!r}")
            else:
                self.expression(value, destinations[target].type, component, children, available,
                                f"{where}.{target}", parameter=parameter)

    def model_ports(self, model, component, where):
        raw = self.mapping(model.get("ports"), f"{where}.ports")
        self.compare_keys(raw, GROUPS, f"{where}.ports", "group")
        for group in GROUPS:
            location = f"{where}.ports.{group}"
            actual = {}
            for value in self.array(raw.get(group, []), location):
                try:
                    if not isinstance(value, str):
                        raise ValueError("expected declaration string")
                    put(actual, declaration(value, scope=component.name + "Traits"))
                except ValueError as exc:
                    self.error(location, str(exc))
            expected = component.groups[group]
            self.compare_keys(actual, expected, location, "field")
            for key in sorted(actual.keys() & expected.keys()):
                found, wanted = actual[key], expected[key]
                if found.type != wanted.type:
                    self.error(location, f"{key!r} expected {wanted.type}, got {found.type}")
                if found.initializer and type_name(found.initializer) != type_name(wanted.initializer):
                    self.error(location, f"default for {key!r} differs from the header")

    def model_nodes(self, model, component, where):
        expected = component.groups["Sub"]
        nodes = {}
        for i, raw in enumerate(self.array(model.get("nodes"), f"{where}.nodes")):
            location = f"{where}.nodes[{i}]"
            item = self.mapping(raw, location)
            name, kind = item.get("name"), item.get("type")
            if not isinstance(name, str) or not name or not isinstance(kind, str):
                self.error(location, "each node needs string name and type")
                continue
            if name in nodes:
                self.error(location, f"duplicate node {name!r}")
                continue
            nodes[name] = kind
            if name in expected and expected[name].type != kind:
                self.error(f"{where}.nodes.{name}", f"expected type {expected[name].type}, got {kind}")
            if kind not in self.components:
                self.error(location, f"unknown component type {kind!r}")
        self.compare_keys(nodes, expected, f"{where}.nodes", "Sub instance")
        if component.name in self.layout:
            counts = Counter(nodes.values())
            wanted = Counter(APA_CHILDREN.get(component.name, ()))
            for child in sorted((wanted - counts).elements()):
                self.error(f"{where}.nodes", f"missing 11/20 child {child}")
            for child in sorted((counts - wanted).elements()):
                self.error(f"{where}.nodes", f"unexpected 11/20 child {child}")
        return nodes

    def model_sequence(self, model, component, nodes, children, where):
        seen = set()
        for i, raw in enumerate(self.array(model.get("execution_sequence"), f"{where}.execution_sequence")):
            location = f"{where}.execution_sequence[{i}]"
            step = self.mapping(raw, location)
            name = step.get("node")
            if not isinstance(name, str) or name not in nodes:
                self.error(location, f"unknown step node {name!r}")
                continue
            if name in seen:
                self.error(location, f"duplicate step {name!r}")
                continue
            if step.get("type") != nodes[name]:
                self.error(location, f"step type must match node type {nodes[name]}")
            if "condition" in step:
                self.expression(step["condition"], "Boolean", component, children, seen,
                                f"{location}.condition")
            if name in children:
                self.bindings(step.get("inputs", {}), children[name].groups["Input"],
                              component, children, seen, f"{location}.inputs")
            seen.add(name)
        for name in sorted(nodes.keys() - seen):
            self.error(f"{where}.execution_sequence", f"missing step for {name!r}")
        return seen

    def check_model(self, component, path):
        self.model_count += 1
        where = str(path.relative_to(self.root))
        model = self.document(path)
        if model is None:
            return
        if model.get("name") != component.name:
            self.error(where, f"model name must be {component.name}")
        includes = self.array(model.get("includes"), f"{where}.includes")
        valid_includes = set()
        for include in includes:
            if not isinstance(include, str) or include not in self.includes:
                self.error(f"{where}.includes", f"unknown local header {include!r}")
            elif include in valid_includes:
                self.error(f"{where}.includes", f"duplicate header {include!r}")
            else:
                valid_includes.add(include)
        for missing in sorted(component.includes - valid_includes):
            self.error(f"{where}.includes", f"missing header {missing!r}")
        self.model_ports(model, component, where)
        nodes = self.model_nodes(model, component, where)
        children = {node: self.components[kind] for node, kind in nodes.items() if kind in self.components}
        seen = self.model_sequence(model, component, nodes, children, where)
        self.bindings(model.get("outputs"), component.groups["Output"], component, children, seen,
                      f"{where}.outputs")
        if "state_updates" in model:
            self.bindings(model["state_updates"], component.groups["State"], component,
                          children, seen, f"{where}.state_updates", partial=True)
        if self.profile == "apa" and component.name == "ApaSystem" and component.groups["State"]:
            worker = (", or the optional planning-worker lifecycle"
                      if "usePlanningWorker" in component.groups["Param"] else "")
            self.error(where, "ordered state effects not verified: flat bindings cannot represent "
                       "task and child resets, fault latching, cached replay, or next-frame plan/control feedback"
                       + worker)
        bindings = self.mapping(model.get("parameter_bindings"), f"{where}.parameter_bindings")
        for node, values in bindings.items():
            location = f"{where}.parameter_bindings.{node}"
            if node not in children:
                self.error(location, "unknown child node")
            else:
                self.bindings(values, children[node].groups["Param"], component, children, set(),
                              location, parameter=True)

    def make_spec(self, component):
        name = component.name
        tags = component.tags
        categories = {f"level_{i}": tags.get(f"tag_level{i}") for i in self.levels}
        interface = {"traits_name": f"{name}Traits", **component_paths(name, self.profile),
                     "path_base": "component_root"}
        if component.is_block:
            interface["model_path"] = f"models/{name}.json"
        for group in GROUPS[:-1]:
            interface[group.lower()] = [field.spec() for field in component.groups[group].values()]
        interface["sub_modules"] = []
        for field in component.groups["Sub"].values():
            child = self.components[field.type]
            interface["sub_modules"].append({
                "instance_name": field.name, "class_name": child.name,
                "type": "CompositeComponent" if child.is_block else "LeafElement",
                **self.child_paths(child.name),
                "description": child.tags["cn_name"],
            })
        spec = {"project_name": "APA_MBD" if self.profile == "apa" else "QingMbdExample_1112",
                "module_name": name, "chinese_name": tags["cn_name"], "version": tags["version"],
                "paradigm": "MBD", "architecture_type": architecture(component), "category": categories}
        if self.profile == "apa" and "author" in tags:
            spec["author"] = tags["author"]
        if name in self.layout:
            spec["expected_hierarchy"] = self.layout[name]
        spec.update(interface=interface, test_cases=[])
        return spec

    def child_paths(self, name):
        return {key: f"../{name}/{path}" for key, path in component_paths(name, self.profile).items()}

    def check_spec(self, component, path):
        self.spec_count += 1
        where = str(path.relative_to(self.root))
        raw = self.document(path)
        if raw is None:
            return
        if raw.get("module_name") != component.name:
            self.error(where, f"module_name must be {component.name}")
        allowed = {architecture(component)}
        if not component.is_block and self.profile == "apa":
            allowed.add("Atomic")  # Existing APA spellings; generated specs use Qing's Element.
        if raw.get("architecture_type") not in tuple(allowed):
            self.error(where, f"architecture_type must be one of {', '.join(sorted(allowed))}")
        category = self.mapping(raw.get("category"), f"{where}.category")
        required = {f"level_{i}" for i in self.levels}
        for key in sorted(required):
            value = category.get(key)
            if not isinstance(value, str) or not value.strip():
                self.error(f"{where}.category.{key}", "missing category label")
        if self.profile == "apa":
            for key, tag in (("author", "author"), ("version", "version"), ("chinese_name", "cn_name")):
                if raw.get(key) != component.tags.get(tag):
                    self.error(f"{where}.{key}", f"differs from the source @{tag}")
            for i in self.levels:
                if category.get(f"level_{i}") != component.tags.get(f"tag_level{i}"):
                    self.error(f"{where}.category.level_{i}", f"differs from @tag_level{i}")
            for key in sorted(set(category) - required):
                if re.fullmatch(r"level_\d+", key):
                    self.error(f"{where}.category.{key}", "unexpected category level")
        if "expected_hierarchy" in raw and component.name in self.layout:
            if raw["expected_hierarchy"] != self.layout[component.name]:
                self.error(f"{where}.expected_hierarchy", "differs from 11/20 hierarchy")
        interface = self.mapping(raw.get("interface"), f"{where}.interface")
        name = component.name
        expected_paths = {"traits_name": f"{name}Traits", **component_paths(name, self.profile)}
        if component.is_block:
            expected_paths["model_path"] = f"models/{name}.json"
        for key, value in expected_paths.items():
            if interface.get(key) != value:
                self.error(f"{where}.interface.{key}", f"expected {value!r}")
        for group in GROUPS:
            self.check_spec_fields(component, interface, group, where)
        cases = raw.get("test_cases")
        if not isinstance(cases, list) or not cases:
            self.error(f"{where}.test_cases", "no behavioral test cases documented")
        else:
            seen = set()
            for index, item in enumerate(cases):
                where_case = f"{where}.test_cases[{index}]"
                case = self.mapping(item, where_case)
                case_id = case.get("id")
                if not isinstance(case_id, str) or not case_id or case_id in seen:
                    self.error(where_case, "expected a unique test case id")
                else:
                    seen.add(case_id)
                if self.profile == "apa":
                    self.check_case_evidence(case, where_case)
                try:
                    for index, frame in enumerate(fixture_frames(case)):
                        prefix = f"follow_up[{index - 1}]." if index else ""
                        for port in ("input", "output"):
                            fixture_values(frame.get(port), component.groups[port.title()], self.types,
                                           self.symbols, prefix + port)
                except ValueError as exc:
                    self.error(where_case, str(exc))

    def check_case_evidence(self, case, where):
        evidence = self.mapping(case.get("evidence"), f"{where}.evidence")
        if evidence.get("kind") not in ("existing_regression", "source_contract"):
            self.error(f"{where}.evidence", "expected existing_regression or source_contract")
        source = evidence.get("source")
        match = (re.fullmatch(r"([^:]+\.(?:c|cc|cpp|h|hpp)):(\d+)(?:-(\d+))?", source)
                 if isinstance(source, str) else None)
        if match is None:
            self.error(f"{where}.evidence", "expected relative source path and line(s)")
        else:
            path = (self.root / match[1]).resolve()
            start, end = int(match[2]), int(match[3] or match[2])
            try:
                path.relative_to(self.root)
                if not 0 < start <= end <= len(path.read_text(encoding="utf-8").splitlines()):
                    raise ValueError("invalid line reference")
            except (OSError, ValueError):
                self.error(f"{where}.evidence", f"unavailable source reference {source!r}")

    @staticmethod
    def uses_target_frame(component):
        return component.name in {"ComputeLocalStartPose", "NormalizePlanningFrame"}

    def check_spec_fields(self, component, interface, group, where):
        key = "sub_modules" if group == "Sub" else group.lower()
        location = f"{where}.interface.{key}"
        found = {}
        for raw in self.array(interface.get(key), location):
            field = self.mapping(raw, location)
            name = field.get("instance_name" if group == "Sub" else "name")
            kind = field.get("class_name" if group == "Sub" else "type")
            if not isinstance(name, str) or not isinstance(kind, str) or name in found:
                self.error(location, "expected unique field names and string types")
                continue
            found[name] = field
        expected = component.groups[group]
        self.compare_keys(found, expected, location, "field")
        for name in sorted(found.keys() & expected.keys()):
            key = "class_name" if group == "Sub" else "type"
            field, declared = found[name], expected[name]
            kind = type_name(field[key])
            if kind in GROUPS:
                kind = f"{component.name}Traits::{kind}"
            if kind != declared.type:
                self.error(location, f"{name!r} expected {declared.type}, got {kind}")
            if group == "Sub" and self.profile == "apa":
                child = self.components.get(declared.type)
                if child:
                    expected_type = "CompositeComponent" if child.is_block else "LeafElement"
                    if field.get("type") != expected_type:
                        self.error(f"{location}.{name}.type", f"expected {expected_type}")
                    if field.get("description") != child.tags.get("cn_name"):
                        self.error(f"{location}.{name}.description", "differs from child @cn_name")
                for path_key, path in self.child_paths(declared.type).items():
                    if field.get(path_key) != path:
                        self.error(f"{location}.{name}.{path_key}", f"expected {path!r}")
            if group in {"Input", "Output", "Param"}:
                description = field.get("description")
                if not isinstance(description, str) or not description.strip():
                    self.error(location, f"{name!r} has no source-backed description")
                elif (group == "Output" and self.uses_target_frame(component)
                      and name in {"localStartX", "localStartY", "localStartYaw"}):
                    if "目标停靠位姿系" not in declared.description or description != declared.description:
                        self.error(f"{location}.{name}", "header and spec must agree on 目标停靠位姿系")
            if group != "Sub" and "default" in field:
                default = declared.spec().get("default")
                if (default is None or field["default"] != default or
                        isinstance(field["default"], bool) != isinstance(default, bool)):
                    self.error(location, f"default for {name!r} differs from the header")
            if group != "Sub" and "cpp_initializer" in field:
                source = field["cpp_initializer"]
                if not isinstance(source, str) or type_name(source) != type_name(declared.initializer):
                    self.error(location, f"initializer for {name!r} differs from the header")

    def check_design_pdf(self, component, path):
        """Verify the visible title, classification and child rows in both APA PDF layouts."""
        where = str(path.relative_to(self.root))
        try:
            text = subprocess.check_output(
                ["pdftotext", "-layout", "-enc", "UTF-8", str(path), "-"],
                stderr=subprocess.PIPE, encoding="utf-8", timeout=10)
        except (OSError, subprocess.SubprocessError, UnicodeError) as exc:
            self.error(where, f"cannot read design PDF using pdftotext (poppler-utils): {exc}")
            return
        tags = component.tags
        front = "".join(text.split("\f", 1)[0].split())
        category = "/".join(tags.get(f"tag_level{i}", "") for i in sorted(self.levels))
        for value in (component.name + "（" + tags.get("cn_name", "") + "）",
                      tags.get("version"), tags.get("author"), category):
            if not value or value not in front:
                self.error(where, f"missing or stale PDF metadata: expected {value!r}")
        if self.uses_target_frame(component):
            compact = "".join(text.split())
            for name in ("localStartX", "localStartY", "localStartYaw"):
                field = component.groups["Output"].get(name)
                if field and "".join(field.description.split()) not in compact:
                    self.error(where, f"{name}: expected the documented target frame from the header")
        for sub in component.groups["Sub"].values():
            child = self.components.get(sub.type)
            if not child:
                continue
            kind = "CompositeComponent" if child.is_block else "LeafElement"
            row = rf"\b{re.escape(sub.name)}\s+{re.escape(sub.type)}\s+(LeafElement|CompositeComponent)\b"
            if any(actual != kind for actual in re.findall(row, text)):
                self.error(where, f"{sub.name}: expected {kind}")

    def check(self):
        self.check_tags()
        self.hierarchy()
        for name, component in self.components.items():
            model = model_path(self.root, name)
            expects_model = (name in APA_CHILDREN or name in APA_PRIMITIVE_COMPONENTS) if self.layout else component.is_block
            if expects_model or component.is_block:
                if model.is_file():
                    self.check_model(component, model)
                else:
                    self.error(str(model.relative_to(self.root)), "missing composite model")
            elif model.exists():
                self.error(str(model.relative_to(self.root)), "atomic component has a composite model")
            spec = spec_path(self.root, name)
            if spec.is_file():
                self.check_spec(component, spec)
                if self.profile == "apa":
                    self.check_design_pdf(component, spec.with_name(name + ".pdf"))
            else:
                self.error(str(spec.relative_to(self.root)), "missing component spec")
        for path in sorted(self.root.glob("*/models/*.json")):
            owner = path.parent.parent.name
            if owner not in self.components or path != model_path(self.root, owner):
                self.error(str(path.relative_to(self.root)), "unexpected model file")

    def generate(self, write, refresh):
        created = refreshed = 0
        if self.profile == "apa":
            self.check_tags()
        for name in sorted(refresh - self.components.keys()):
            self.error("generate-specs", f"unknown --refresh component {name!r}")
        if self.errors:
            return
        for name, component in self.components.items():
            path = spec_path(self.root, name)
            existing = path.exists() or path.is_symlink()
            if existing and name not in refresh:
                continue
            try:
                spec = self.make_spec(component)
                # Refuse symlinked component/doc directories, even when the file is missing.
                if path.is_symlink() or path.parent.resolve() != path.parent:
                    raise ValueError("refusing a symlinked spec directory")
                operation = "write"
                if existing:
                    old = read_json(path)
                    spec = refresh_spec(old, spec)
                    if old == spec:
                        continue
                    operation = "refresh"
                if write:
                    path.parent.mkdir(parents=True, exist_ok=True)
                    with path.open("w" if existing else "x", encoding="utf-8") as output:
                        json.dump(spec, output, ensure_ascii=False, indent=2)
                        output.write("\n")
                action = {"write": "wrote", "refresh": "refreshed"}[operation] if write else f"would {operation}"
                print(f"{action} {path.relative_to(self.root)}")
                refreshed += int(existing)
                created += int(not existing)
            except (OSError, ValueError, KeyError) as exc:
                self.error(str(path.relative_to(self.root)), str(exc))
        print(f"{created} {'new' if write else 'missing'} specs, {refreshed} "
              f"{'refreshed' if write else 'need refresh'}; unselected existing specs left untouched")


def refresh_spec(old, generated):
    """Refresh interface structure; never manufacture cases or discard matching annotations."""
    result = {**old, **generated, "test_cases": old.get("test_cases", [])}
    archived_category = old.get("category", {})
    if isinstance(archived_category, dict):
        for key, value in result["category"].items():
            if value is None:
                result["category"][key] = archived_category.get(key)
    archived_interface = old.get("interface", {})
    if not isinstance(archived_interface, dict):
        raise ValueError("existing spec interface is not an object")
    fresh = result["interface"]
    for group in ("input", "output", "param", "state"):
        old_fields = archived_interface.get(group, [])
        if not isinstance(old_fields, list):
            raise ValueError(f"existing spec interface.{group} is not an array")
        previous = {(field.get("name"), type_name(field["type"])): field
                    for field in old_fields
                    if isinstance(field, dict) and isinstance(field.get("type"), str)
                    and isinstance(field.get("name"), str)}
        for field in fresh[group]:
            old_field = previous.get((field["name"], field["type"]), {})
            for key in ("description", "unit", "constraint"):
                if old_field.get(key) and (key == "constraint" or not field[key] or field[key] == "-"):
                    field[key] = old_field[key]
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=DEFAULT_ROOT)
    parser.add_argument("--profile", choices=("apa", "qing"), default="apa",
                        help="APA enforces the 11/20 tree; Qing checks the reference shape only")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("check", help="check the local static profile (exit 1 on errors)")
    generate = commands.add_parser("generate-specs", help="derive missing interface specs from headers")
    generate.add_argument("--write", action="store_true", help="write changes instead of previewing them")
    generate.add_argument("--refresh", action="append", default=[], metavar="COMPONENT",
                          help="also refresh the named existing spec, preserving its test cases (repeatable)")
    args = parser.parse_args()
    project = Project(args.root.resolve(), args.profile)
    if args.command == "check":
        project.check()
        print(f"components={len(project.components)} models={project.model_count} "
              f"specs={project.spec_count} errors={len(project.errors)}")
    else:
        project.generate(args.write, set(args.refresh))
    for error in project.errors:
        print(error)
    return 1 if project.errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
