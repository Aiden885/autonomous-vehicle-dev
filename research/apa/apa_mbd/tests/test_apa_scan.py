import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
QING = ROOT.parent / "QingMbdExample_1112"
TOOL = ROOT / "tools" / "apa_scan.py"
MODULE = "ApproximateCircleArea"
MODEL = Path(MODULE, "models", MODULE + ".json")
SPEC = Path(MODULE, "doc", "mbd", MODULE + "_spec.json")


class ScanTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        for pattern in ("*/include/*.hpp", "*/models/*.json", "*/doc/mbd/*_spec.json"):
            for path in QING.glob(pattern):
                dest = self.root / path.relative_to(QING)
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(path, dest)

    def run_tool(self, *args, profile="qing", root=None):
        result = subprocess.run(
            [sys.executable, "-B", str(TOOL), "--profile", profile,
             "--root", str(root or self.root), *args],
            text=True, capture_output=True, check=False,
        )
        return result.returncode, result.stdout + result.stderr

    def change_model(self, change):
        path = self.root / MODEL
        model = json.loads(path.read_text(encoding="utf-8"))
        change(model)
        path.write_text(json.dumps(model), encoding="utf-8")

    def test_qing_model_and_specs_pass(self):
        status, log = self.run_tool("check")
        self.assertEqual(status, 0, log)
        self.assertIn("components=4 models=1 specs=4 errors=0", log)

    def test_checks_sources_targets_and_types(self):
        def change(model):
            inputs = model["execution_sequence"][0]["inputs"]
            inputs["radius"] = "input.radiuz"
            inputs["bogus"] = "input.circumference"
            model["outputs"]["returnValue"] = "input.radius"
            model["parameter_bindings"]["rectangleArea"]["sectorCount"] = "input.radius"

        self.change_model(change)
        status, log = self.run_tool("check")
        self.assertEqual(status, 1, log)
        for message in ("unknown field 'radiuz'", "unknown target 'bogus'",
                        "expected Boolean, got Real", "parameter binding must read param"):
            self.assertIn(message, log)

    def test_checks_order_condition_and_missing_inputs(self):
        def change(model):
            seq = model["execution_sequence"]
            seq[0]["inputs"].pop("circumference")
            seq[0]["condition"] = "sectorGeometryOut.sectorChordLength > 0.0"
            seq[1]["condition"] = "input.radius"
            seq.append(seq[1])

        self.change_model(change)
        status, log = self.run_tool("check")
        self.assertEqual(status, 1, log)
        for message in ("missing binding 'circumference'", "not produced yet",
                        "expected Boolean, got Real", "duplicate step 'sectorGeometry'"):
            self.assertIn(message, log)

    def test_checks_declarations_and_local_symbol(self):
        def change(model):
            model["ports"]["Param"][0] = "UInteger sectorCount = 8U;"
            model["ports"]["Input"][0] = "Integer radius = 0;"
            model["outputs"]["errorCode"] = "localStatus"
            model["nodes"][0]["type"] = "SectorGeometryCalculation"

        self.change_model(change)
        status, log = self.run_tool("check")
        self.assertEqual(status, 1, log)
        for message in ("default for 'sectorCount'", "'radius' expected Real, got Integer",
                        "unknown source 'localStatus'", "nodes.boundaryValidation"):
            self.assertIn(message, log)

    def test_rejects_duplicate_json_keys_and_bad_shapes(self):
        (self.root / MODEL).write_text('{"name": "a", "name": "b"}', encoding="utf-8")
        status, log = self.run_tool("check")
        self.assertEqual(status, 1, log)
        self.assertIn("duplicate JSON key 'name'", log)
        (self.root / MODEL).write_text('{"ports": [], "nodes": false}', encoding="utf-8")
        status, log = self.run_tool("check")
        self.assertEqual(status, 1, log)
        self.assertIn("ports: expected an object", log)

    def test_checks_optional_state_updates_as_typed_assignments(self):
        self.change_model(lambda model: model.update(state_updates={"localOnly": "input.radius"}))
        status, log = self.run_tool("check")
        self.assertEqual(status, 1, log)
        self.assertIn("state_updates: unknown target 'localOnly'", log)

    def test_topology_only_cannot_pass_apa_system_state_effects(self):
        for directory in ("include", "models"):
            for path in (ROOT / "ApaSystem" / directory).glob("*"):
                if path.is_file():
                    dest = self.root / path.relative_to(ROOT)
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(path, dest)
        status, log = self.run_tool("check", profile="apa")
        self.assertEqual(status, 1, log)
        self.assertIn("ordered state effects", log)
        self.assertIn("child resets", log)

    def test_rejects_empty_and_mistyped_behavioral_fixture_values(self):
        path = self.root / SPEC
        spec = json.loads(path.read_text(encoding="utf-8"))
        spec["test_cases"][0]["input"] = {}
        spec["test_cases"][1]["output"] = {"approximateArea": {"invented": 1}}
        path.write_text(json.dumps(spec), encoding="utf-8")
        status, log = self.run_tool("check")
        self.assertEqual(status, 1, log)
        self.assertIn("fixture must assert or set at least one value", log)
        self.assertIn("output.approximateArea: expected a finite Real", log)

    def test_rejects_untyped_follow_up_patch(self):
        path = self.root / SPEC
        spec = json.loads(path.read_text(encoding="utf-8"))
        spec["test_cases"][0]["follow_up"] = [{"input": {"radius": "large"},
                                                "output": {"returnValue": True}}]
        path.write_text(json.dumps(spec), encoding="utf-8")
        status, log = self.run_tool("check")
        self.assertEqual(status, 1, log)
        self.assertIn("follow_up[0].input.radius: expected a finite Real", log)

    def test_spec_preview_write_and_no_overwrite(self):
        path = self.root / SPEC
        path.unlink()
        leaf = self.root / "RectangleAreaAssembly/doc/mbd/RectangleAreaAssembly_spec.json"
        original = leaf.read_bytes()
        status, log = self.run_tool("generate-specs")
        self.assertEqual(status, 0, log)
        self.assertFalse(path.exists())
        status, log = self.run_tool("generate-specs", "--write")
        self.assertEqual(status, 0, log)
        generated = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual(generated["test_cases"], [])
        self.assertEqual(generated["interface"]["param"][0]["default"], 16)
        self.assertEqual(generated["interface"]["input"][0]["unit"], "m")
        self.assertEqual(generated["interface"]["sub_modules"][0]["instance_name"],
                         "boundaryValidation")
        self.assertEqual(leaf.read_bytes(), original)
        status, log = self.run_tool("check")
        self.assertEqual(status, 1, log)
        self.assertIn("no behavioral test cases", log)

    def test_apa_hierarchy_does_not_accept_detached_generation_branch(self):
        # The authoritative Phase 1 tree is independent of the current implementation.
        target = self.root / "ApaPlanning/include/ApaPlanning.hpp"
        target.parent.mkdir(parents=True)
        target.write_text("""struct ApaPlanningTraits {
  struct Input {};
  struct Output {};
  struct Param {};
  struct State {};
  struct Sub { EvaluateCandidates evaluateCandidates; };
};
/**
 * @type block
 * @cn_name Test Planning
 * @version 1.0
 * @tag_level0 Test
 * @tag_level1 Test
 * @tag_level2 Test
 * @tag_level3 Test
 */
""", encoding="utf-8")
        status, log = self.run_tool("check", profile="apa")
        self.assertEqual(status, 1, log)
        self.assertIn("ApaPlanning Sub: missing 11/20 child GenerateCandidates", log)

    def test_checks_native_nested_members_and_array_bounds(self):
        header = self.root / "lib/include/ApaNativePlanningTypes.hpp"
        header.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / header.relative_to(self.root), header)
        header = self.root / MODULE / "include" / (MODULE + ".hpp")
        original = header.read_text(encoding="utf-8")
        header.write_text(original.replace("struct Input {", "struct Input {\n"
                         "    NativeParkingResult result{}; ///< Native result"), encoding="utf-8")

        def change(model):
            model["ports"]["Input"].append("NativeParkingResult result{};")
            model["execution_sequence"][0]["inputs"]["radius"] = "input.result.path.x[0]"
            model["execution_sequence"][0]["inputs"]["circumference"] = "input.result.path.odo[99]"

        self.change_model(change)
        _, log = self.run_tool("check")
        self.assertNotIn("execution_sequence[0]", log)
        self.change_model(lambda model: model["execution_sequence"][0]["inputs"].update(
            circumference="input.result.path.odo[100]"))
        _, log = self.run_tool("check")
        self.assertIn("expected literal array index in [0, 99]", log)

    def test_validates_aggregate_designators_against_native_type(self):
        native = self.root / "lib/include/ApaPlanningDiagnostics.hpp"
        native.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / native.relative_to(self.root), native)
        header = self.root / MODULE / "include" / (MODULE + ".hpp")
        original = header.read_text(encoding="utf-8")
        header.write_text(original.replace("struct Output {", "struct Output {\n"
                         "    ApaPlanningDiagnostics diagnostics{}; ///< Diagnostics"), encoding="utf-8")

        def change(model):
            model["ports"]["Output"].append("ApaPlanningDiagnostics diagnostics{};")
            model["outputs"]["diagnostics"] = (
                "ApaPlanningDiagnostics{.source = PlanningCandidateSource::NativeGeometry, .nativeFault = 0}"
            )

        self.change_model(change)
        _, log = self.run_tool("check")
        self.assertNotIn("outputs.diagnostics", log)
        self.change_model(lambda model: model["outputs"].update(diagnostics=(
            "ApaPlanningDiagnostics{.nativeFault = 0, .source = PlanningCandidateSource::None}"
        )))
        _, log = self.run_tool("check")
        self.assertIn("out-of-order designator 'source'", log)

    def test_refresh_only_selected_spec_and_preserve_cases(self):
        path = self.root / SPEC
        old = json.loads(path.read_text(encoding="utf-8"))
        original = path.read_bytes()
        header = self.root / MODULE / "include" / (MODULE + ".hpp")
        header.write_text(header.read_text(encoding="utf-8").replace("16U;", "20U;"), encoding="utf-8")
        self.assertEqual(self.run_tool("generate-specs", "--write")[0], 0)
        self.assertEqual(path.read_bytes(), original)
        status, log = self.run_tool("generate-specs", "--write", "--refresh", MODULE)
        self.assertEqual(status, 0, log)
        fresh = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual(fresh["interface"]["param"][0]["default"], 20)
        self.assertEqual(fresh["test_cases"], old["test_cases"])

    def test_detects_stale_spec_defaults_and_initializers(self):
        path = self.root / SPEC
        spec = json.loads(path.read_text(encoding="utf-8"))
        spec["interface"]["output"][0]["default"] = True
        spec["interface"]["output"][1]["cpp_initializer"] = "= 1"
        path.write_text(json.dumps(spec), encoding="utf-8")
        status, log = self.run_tool("check")
        self.assertEqual(status, 1, log)
        self.assertIn("default for 'returnValue' differs", log)
        self.assertIn("initializer for 'errorCode' differs", log)


if __name__ == "__main__":
    unittest.main()
