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
STYLE = ROOT / "tests" / "check_apa_code_style.py"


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
        for directory in ("include/mbd", "models"):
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
        self.assertEqual(generated["interface"]["header_path"], "include/ApproximateCircleArea.hpp")
        self.assertIn("level_3", generated["category"])
        self.assertEqual(leaf.read_bytes(), original)
        status, log = self.run_tool("check")
        self.assertEqual(status, 1, log)
        self.assertIn("no behavioral test cases", log)

    def test_apa_hierarchy_does_not_accept_detached_generation_branch(self):
        # The authoritative Phase 1 tree is independent of the current implementation.
        target = self.root / "ApaPlanning/include/mbd/ApaPlanning.hpp"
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
 */
""", encoding="utf-8")
        status, log = self.run_tool("check", profile="apa")
        self.assertEqual(status, 1, log)
        self.assertIn("ApaPlanning Sub: missing 11/20 child GenerateCandidates", log)

    def migrate_qing_fixture_to_apa_layout(self):
        for path in self.root.glob("*/include/*.hpp"):
            if path.stem != path.parent.parent.name:
                continue
            migrated = path.parent / "mbd" / path.name
            migrated.parent.mkdir()
            migrated.write_text("".join(line for line in path.read_text(encoding="utf-8").splitlines(
                keepends=True) if "@tag_level3" not in line), encoding="utf-8")
            path.unlink()

    def test_apa_refresh_updates_paths_and_categories_without_touching_cases(self):
        self.migrate_qing_fixture_to_apa_layout()
        path = self.root / SPEC
        old = json.loads(path.read_text(encoding="utf-8"))
        status, log = self.run_tool("generate-specs", "--write", "--refresh", MODULE, profile="apa")
        self.assertEqual(status, 0, log)
        spec = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual(set(spec["category"]), {"level_0", "level_1", "level_2"})
        self.assertEqual(spec["interface"]["header_path"], "include/mbd/ApproximateCircleArea.hpp")
        self.assertEqual(spec["interface"]["source_path"], "src/mbd/ApproximateCircleArea.cpp")
        child = spec["interface"]["sub_modules"][0]
        self.assertEqual(child["header_path"],
                         "../CircleBoundaryValidation/include/mbd/CircleBoundaryValidation.hpp")
        self.assertEqual(child["source_path"],
                         "../CircleBoundaryValidation/src/mbd/CircleBoundaryValidation.cpp")
        self.assertEqual(spec["test_cases"], old["test_cases"])

    def test_apa_check_rejects_extra_category_and_legacy_interface_paths(self):
        self.migrate_qing_fixture_to_apa_layout()
        status, log = self.run_tool("check", profile="apa")
        self.assertEqual(status, 1, log)
        for message in (".category.level_3", ".interface.header_path",
                        ".interface.source_path", ".interface.sub_modules.boundaryValidation.source_path"):
            self.assertIn(message, log)
        self.assertNotIn("missing @tag_level3", log)

    def test_apa_checks_category_tags_but_does_not_discover_func_as_a_component(self):
        self.migrate_qing_fixture_to_apa_layout()
        header = self.root / MODULE / "include" / "mbd" / (MODULE + ".hpp")
        header.write_text(header.read_text(encoding="utf-8").replace("@tag_level2", "@tag_level3"),
                          encoding="utf-8")
        func = header.parent.parent / "func"
        func.mkdir()
        (func / header.name).write_text("// Not a component contract", encoding="utf-8")
        lib_inc = self.root / "lib" / "include"
        lib_inc.mkdir(parents=True, exist_ok=True)
        (lib_inc / "local_helper.h").write_text("// Auxiliary shared header", encoding="utf-8")
        self.change_model(lambda model: model["includes"].append("local_helper.h"))
        status, log = self.run_tool("check", profile="apa")
        self.assertEqual(status, 1, log)
        self.assertIn("missing @tag_level2", log)
        self.assertIn("unexpected @tag_level3", log)
        self.assertIn("components=4", log)
        self.assertNotIn("unknown local header", log)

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


class CodeStyleTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.component = self.root / "ValidateInput"
        for directory in ("include/mbd", "src/mbd", "include/func", "src/func"):
            (self.component / directory).mkdir(parents=True)
        self.header = self.component / "include/mbd/ValidateInput.hpp"
        self.header.write_text("""/**
 * @cn_name Validate Input
 * @type element
 * @tag_level0 测试库
 * @tag_level1 测试包
 * @tag_level2 测试组
 * @version 1.0
 */
struct Traits {
    struct Input {
        int value{}; ///< Value
    };
};
""", encoding="utf-8")
        self.source = self.component / "src/mbd/ValidateInput.cpp"
        self.source.write_text("""#include "ValidateInput.hpp"
namespace apa {
/**
 * @cn_name Validate Input
 * @type element
 * @tag_level0 测试库
 * @tag_level1 测试包
 * @tag_level2 测试组
 * @version 1.0
 */
void ValidateInput::run(const Input&, Output&) {
    auto local = [] { return 1; };
}
}
""", encoding="utf-8")

    def run_checker(self, *args):
        result = subprocess.run([sys.executable, "-B", str(STYLE), "--root", str(self.root), *args],
                                text=True, capture_output=True, check=False)
        return result.returncode, result.stdout + result.stderr

    def test_rejects_any_files_inside_func_dirs(self):
        (self.component / "src/func/helper.cc").write_text("namespace { void helper() {} }", encoding="utf-8")
        (self.component / "include/func/helper.hpp").write_text("void helper();", encoding="utf-8")
        status, log = self.run_checker("--component", "ValidateInput")
        self.assertEqual(status, 1, log)
        self.assertIn("ValidateInput/src/func/helper.cc: func directory must stay empty", log)
        self.assertIn("ValidateInput/include/func/helper.hpp: func directory must stay empty", log)

    def test_lib_headers_forbid_inline_and_function_bodies(self):
        shared = self.root / "lib/include"
        shared.mkdir(parents=True)
        (shared / "FuncModule.hpp").write_text("inline void ignoredTemplateBase() {}", encoding="utf-8")
        (shared / "PureSupport.hpp").write_text(
            "struct Pair {\n    int first{}; ///< First\n    int second{}; ///< Second\n};\n"
            "int computeSum(int a, int b);\n", encoding="utf-8")
        status, log = self.run_checker("--component", "ValidateInput")
        self.assertEqual(status, 0, log)
        (shared / "BadInline.hpp").write_text(
            "inline int helper(int x) { return x + 1; }\n", encoding="utf-8")
        status, log = self.run_checker("--component", "ValidateInput")
        self.assertEqual(status, 1, log)
        self.assertIn("inline is disallowed in lib/include headers", log)
        self.assertIn("unexpected function body helper in lib/include header", log)

    def test_reports_missing_dir_and_misplaced_files(self):
        (self.component / "src/func").rmdir()
        self.source.rename(self.component / "src/ValidateInput.cpp")
        status, log = self.run_checker("--component", "ValidateInput")
        self.assertEqual(status, 1, log)
        for path in ("ValidateInput/src/func", "ValidateInput/src/ValidateInput.cpp",
                     "ValidateInput/src/mbd/ValidateInput.cpp"):
            self.assertIn(path, log)

    def test_component_run_line_limit_and_tag_sync(self):
        comp_dir = self.root / "ApaPlanning"
        for directory in ("include/mbd", "src/mbd", "include/func", "src/func"):
            (comp_dir / directory).mkdir(parents=True)
        (comp_dir / "include/mbd/ApaPlanning.hpp").write_text("""/**
 * @cn_name Planning
 * @type component
 * @tag_level0 测试库
 * @tag_level1 测试包
 * @tag_level2 测试组
 * @version 1.0
 */
struct ApaPlanningTraits {};
""", encoding="utf-8")
        body = "\n".join(f"    int x{i} = {i};" for i in range(121))
        (comp_dir / "src/mbd/ApaPlanning.cpp").write_text(f"""#include "ApaPlanning.hpp"
namespace apa {{
/**
 * @cn_name Wrong Name
 * @type element
 * @tag_level0 测试库
 * @tag_level1 测试包
 * @tag_level2 测试组
 * @version 1.0
 */
void ApaPlanning::run(const Input&, Output&) {{
{body}
}}
}}
""", encoding="utf-8")
        status, log = self.run_checker("--component", "ApaPlanning")
        self.assertEqual(status, 1, log)
        self.assertIn("@cn_name mismatch", log)
        self.assertIn("expected @type component in source", log)
        self.assertIn("effective lines (limit 120)", log)

    def test_checks_tags_in_comments_not_literals(self):
        self.source.write_text(
            self.source.read_text().replace("    auto local",
                '    auto literal = R"raw(/* @tag_level9 { } */)raw";\n    auto local')
            .replace(" * @tag_level2 测试组", " * @tag_level2 测试组\n * @tag_level3 Obsolete"))
        status, log = self.run_checker("--component", "ValidateInput")
        self.assertEqual(status, 1, log)
        self.assertIn("ValidateInput.cpp:9:", log)
        self.assertIn("@tag_level3", log)
        self.assertNotIn("@tag_level9", log)

    def test_checks_nested_multiline_and_anonymous_struct_fields(self):
        self.header.write_text("""/**
 * @cn_name Validate Input
 * @type element
 * @tag_level0 测试库
 * @tag_level1 测试包
 * @tag_level2 测试组
 * @version 1.0
 */
class Module {
    struct State {
        struct { int good; ///< Documented
        } nested;
        int values[2] = {
            1, 2
        }; /////< not a Doxygen comment
        int wrong; /* ///< not a line comment */
        int empty; ///<
        void member() { int notAField; }
        using Alias = int;
        enum class Mode { Off, On };
    };
};
""", encoding="utf-8")
        status, log = self.run_checker("--component", "ValidateInput")
        self.assertEqual(status, 1, log)
        for line in (12, 15, 16, 17):
            self.assertIn(f"ValidateInput.hpp:{line}:", log)
        self.assertEqual(log.count("expected trailing ///<"), 4, log)

    def test_detects_free_and_member_definitions_but_not_prototypes(self):
        with self.source.open("a") as stream:
            stream.write("""namespace apa {
namespace {
    void prototype();
    int helper(
        int value) noexcept { return value; }
    constexpr auto init = []() { return 1; };
}
auto ValidateInput::reset() -> void {}
}
""")
        status, log = self.run_checker("--component", "ValidateInput")
        self.assertEqual(status, 1, log)
        self.assertIn("unexpected function definition helper", log)
        self.assertIn("unexpected function definition ValidateInput::reset", log)
        self.assertEqual(log.count("unexpected function definition"), 2, log)

    def test_requires_own_run_definition(self):
        self.source.write_text(
            '#include "ValidateInput.hpp"\n'
            '/** @cn_name Validate Input\n * @type element\n * @tag_level0 测试库\n'
            ' * @tag_level1 测试包\n * @tag_level2 测试组\n * @version 1.0\n */\n'
            'void Other::run(const Input&, Output&) {}\n', encoding="utf-8")
        status, log = self.run_checker("--component", "ValidateInput")
        self.assertEqual(status, 1, log)
        self.assertIn("expected exactly one ValidateInput::run definition", log)

    def test_enforces_tag_suffixes_and_clean_component_class(self):
        self.header.write_text("""/**
 * @cn_name Validate Input
 * @type element
 * @tag_level0 自动泊车库
 * @tag_level1 路径规划
 * @tag_level2 候选生成
 * @version 1.0
 */
class ValidateInput : public FuncModule<ValidateInputTraits> {
 public:
  using FuncModule::FuncModule;
  void run(const Input& input, Output& output) override;
  void resetState() override;
 private:
  int extra_ = 0; ///< Disallowed private member
};
""", encoding="utf-8")
        self.source.write_text(
            self.source.read_text()
            .replace("@tag_level0 测试库", "@tag_level0 自动泊车库")
            .replace("@tag_level1 测试包", "@tag_level1 路径规划")
            .replace("@tag_level2 测试组", "@tag_level2 候选生成"),
            encoding="utf-8")
        status, log = self.run_checker("--component", "ValidateInput")
        self.assertEqual(status, 1, log)
        self.assertIn("@tag_level1 ('路径规划') must end with '包'", log)
        self.assertIn("@tag_level2 ('候选生成') must end with '组'", log)
        self.assertIn("disallowed private section in class ValidateInput", log)
        self.assertEqual(log.count("unexpected member in class ValidateInput"), 2, log)

    def test_accepts_evidence_in_relocated_helper_source(self):
        sys.path.insert(0, str(ROOT / "tools"))
        self.addCleanup(sys.path.pop, 0)
        from apa_scan import Project

        helper = self.root / "lib/src/helper.cpp"
        helper.parent.mkdir(parents=True, exist_ok=True)
        helper.write_text("void helper() {}\n", encoding="utf-8")
        project = Project(self.root, "apa")
        project.errors.clear()  # This fixture exercises evidence, not discoverable Traits.
        project.check_case_evidence({"evidence": {"kind": "source_contract",
            "source": "lib/src/helper.cpp:1"}}, "helper case")
        self.assertEqual(project.errors, [])


if __name__ == "__main__":
    unittest.main()
