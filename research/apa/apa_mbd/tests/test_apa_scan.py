import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch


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

    def test_apa_rejects_stale_delivery_metadata(self):
        sys.path.insert(0, str(ROOT / "tools"))
        self.addCleanup(sys.path.pop, 0)
        from apa_scan import Project

        project = Project(ROOT, "apa")
        component = project.components["ApaSystem"]
        path = ROOT / "ApaSystem/doc/mbd/ApaSystem_spec.json"
        spec = json.loads(path.read_text(encoding="utf-8"))
        spec["interface"]["sub_modules"][0].update(type="LeafElement", description="旧名称")
        spec["version"] = "1.0"
        spec["category"]["level_1"] = "旧包"
        project.document = lambda _: spec
        project.check_spec(component, path)
        log = "\n".join(project.errors)
        for key in ("apaDecision.type", "apaDecision.description", ".version", ".category.level_1"):
            self.assertIn(key, log)

    def test_apa_checks_coordinate_reference(self):
        sys.path.insert(0, str(ROOT / "tools"))
        self.addCleanup(sys.path.pop, 0)
        from apa_scan import Project

        project = Project(ROOT, "apa")
        for name in ("ComputeLocalStartPose", "NormalizePlanningFrame"):
            path = ROOT / name / "doc/mbd" / (name + "_spec.json")
            spec = json.loads(path.read_text(encoding="utf-8"))
            start = next(f for f in spec["interface"]["output"] if f["name"] == "localStartX")
            start["description"] = "车位入口局部系起点 X (m)"
            project.check_spec_fields(project.components[name], spec["interface"], "Output", name)
            self.assertIn(name + ".interface.output.localStartX", "\n".join(project.errors))

    def test_apa_rejects_outdated_pdf_even_with_correct_title(self):
        sys.path.insert(0, str(ROOT / "tools"))
        self.addCleanup(sys.path.pop, 0)
        from apa_scan import Project

        project = Project(ROOT, "apa")
        text = ("ApaSystem（执行APA） 1.0 / 2026-11-20 / aide 自动泊车库 / 系统包 / 系统编排组\n"
                "1 apaDecision ApaDecision LeafElement APA决策")
        with patch("apa_scan.subprocess.check_output", return_value=text):
            project.check_design_pdf(project.components["ApaSystem"], ROOT / "ApaSystem.pdf")
        for expected in ("2.0.0", "赵煜坤", "应用模块库/APA包/系统编排组", "apaDecision: expected CompositeComponent"):
            self.assertIn(expected, "\n".join(project.errors))

    def test_qing_model_and_specs_pass(self):
        status, log = self.run_tool("check")
        self.assertEqual(status, 0, log)
        self.assertIn("components=4 models=1 specs=4 errors=0", log)

    def test_apa_decision_step_one_contract(self):
        status, log = self.run_tool("check", profile="apa", root=ROOT)
        self.assertEqual(status, 0, log)
        self.assertIn("components=72 models=25 specs=72 errors=0", log)

        folder = ROOT / "ApaDecision"
        model = json.loads((folder / "models/ApaDecision.json").read_text(encoding="utf-8"))
        self.assertEqual([node["type"] for node in model["nodes"]],
                         ["ValidateDecisionInput", "AdvanceDecisionState", "BuildDecisionOutput"])
        self.assertEqual(model["ports"]["Param"], [])
        self.assertEqual(model["ports"]["State"], [])
        self.assertEqual(set(model["outputs"]), {"allowPlanning", "context", "acceptedPath", "errorCode"})
        for leaf in ("ValidateDecisionInput", "AdvanceDecisionState", "BuildDecisionOutput"):
            spec = json.loads((ROOT / leaf / f"doc/mbd/{leaf}_spec.json").read_text(encoding="utf-8"))
            fields = spec["interface"]["state"]
            if leaf == "AdvanceDecisionState":
                self.assertEqual(len(fields), 18)
                self.assertEqual([k["name"] for k in fields[-3:-1]],
                                 ["consecutiveStallRecoveries", "totalRecoveryCycles"])
                self.assertIn("cachedOutput", {entry["name"] for entry in fields})
            else:
                self.assertEqual(fields, [])

    def test_apa_decision_phase_two_input_validation_contract(self):
        owner = "ValidateDecisionInput"
        model_path = ROOT / owner / f"models/{owner}.json"
        self.assertTrue(model_path.is_file(), "ValidateDecisionInput must have a composite model")
        model = json.loads(model_path.read_text(encoding="utf-8"))
        leaves = (
            "CheckDecisionTimestampAndInput",
            "ConfirmStandstill",
            "ValidateCandidatePlan",
            "CheckGoalPoseReached",
        )
        self.assertEqual([node["type"] for node in model["nodes"]], list(leaves))
        self.assertEqual(len(model["ports"]["Input"]), 4)
        self.assertEqual(set(model["outputs"]), {
            "clockValid", "inputsValid", "stopped",
            "planValid", "pathStartMatches", "atGoal", "planErrorCode",
        })
        self.assertEqual(model["ports"]["Param"], [])
        self.assertEqual(model["ports"]["State"], [])
        expected_defaults = (
            {},
            {"standstillThreshold": 0.2},
            {},
            {"goalDistTolerance": 0.1, "goalYawTolerance": 0.03490658503988659},
        )
        for leaf, defaults in zip(leaves, expected_defaults):
            spec = json.loads((ROOT / leaf / f"doc/mbd/{leaf}_spec.json").read_text(encoding="utf-8"))
            self.assertEqual(spec["expected_hierarchy"], {"parent": owner, "depth": 3})
            self.assertEqual(spec["interface"]["state"], [])
            self.assertEqual({k["name"]: k["default"] for k in spec["interface"]["param"]}, defaults)
            self.assertEqual(spec["category"]["level_2"], "状态机组")

    def test_apa_decision_phase_six_advance_decision_state_contract(self):
        owner = "AdvanceDecisionState"
        leaves = (
            "CheckDecisionReplayAndClock",
            "EvaluatePrimaryTransition",
            "EvaluateRecoveryHandshake",
            "CommitDecisionSnapshot",
        )
        model = json.loads((ROOT / owner / f"models/{owner}.json").read_text(encoding="utf-8"))
        self.assertEqual([node["type"] for node in model["nodes"]], list(leaves))
        self.assertEqual(len(model["ports"]["Input"]), 14)
        self.assertEqual(len(model["ports"]["Param"]), 3)
        self.assertEqual(len(model["ports"]["State"]), 18)
        self.assertEqual(set(model["outputs"]), {"result"})
        self.assertEqual(len(model["state_updates"]), 18)
        self.assertEqual(model["parameter_bindings"], {})
        owner_spec = json.loads((ROOT / owner / f"doc/mbd/{owner}_spec.json").read_text(encoding="utf-8"))
        self.assertEqual(owner_spec["architecture_type"], "CompositeComponent")
        self.assertEqual(owner_spec["expected_hierarchy"], {"parent": "ApaDecision", "depth": 2})
        self.assertEqual(owner_spec["category"]["level_2"], "状态机组")
        self.assertEqual(len(owner_spec["interface"]["param"]), 3)
        self.assertEqual(len(owner_spec["interface"]["state"]), 18)
        self.assertEqual(
            [item["class_name"] for item in owner_spec["interface"]["sub_modules"]],
            list(leaves),
        )
        self.assertEqual(
            [item["type"] for item in owner_spec["interface"]["sub_modules"]],
            ["CompositeComponent", "CompositeComponent", "CompositeComponent", "LeafElement"],
        )
        dec_spec = json.loads((ROOT / "ApaDecision/doc/mbd/ApaDecision_spec.json").read_text(encoding="utf-8"))
        adv_entry = next(
            item for item in dec_spec["interface"]["sub_modules"]
            if item["class_name"] == owner
        )
        self.assertEqual(adv_entry["type"], "CompositeComponent")
        for leaf in leaves:
            spec = json.loads((ROOT / leaf / f"doc/mbd/{leaf}_spec.json").read_text(encoding="utf-8"))
            expected_arch = "Element" if leaf == "CommitDecisionSnapshot" else "CompositeComponent"
            self.assertEqual(spec["architecture_type"], expected_arch)
            self.assertEqual(spec["expected_hierarchy"], {"parent": owner, "depth": 3})
            self.assertEqual(spec["category"]["level_2"], "状态机组")
            self.assertEqual(spec["interface"]["param"], [])
            self.assertEqual(spec["interface"]["state"], [])
            self.assertGreaterEqual(len(spec["test_cases"]), 2)

    def test_apa_step_five_layer_splits_contract(self):
        composites = (
            ("CheckDecisionReplayAndClock", "AdvanceDecisionState", 3, "状态机组",
             ("DetectDecisionReplay", "UpdateDecisionClockBaseline"), 24, {"replayContext"}),
            ("EvaluatePrimaryTransition", "AdvanceDecisionState", 3, "状态机组",
             ("EvaluateStandbyAndPlan", "EvaluateFollowingAndStall"), 11, {"primaryContext"}),
            ("EvaluateRecoveryHandshake", "AdvanceDecisionState", 3, "状态机组",
             ("CheckRecoveryBudget", "ExecuteRecoveryHandshake"), 9, {"recoveryContext"}),
            ("EvaluateSafetyAndStallGuard", "CheckSafetyAndCommit", 4, "跟踪控制组",
             ("EvaluateOnlineSafetyGate", "EvaluateStallGuard"), 7, {"safetyContext"}),
        )
        for owner, parent, depth, group, leaves, in_count, out_keys in composites:
            model = json.loads((ROOT / owner / f"models/{owner}.json").read_text(encoding="utf-8"))
            self.assertEqual([node["type"] for node in model["nodes"]], list(leaves))
            self.assertEqual(len(model["ports"]["Input"]), in_count)
            self.assertEqual(set(model["outputs"]), out_keys)
            self.assertEqual(model["ports"]["Param"], [])
            self.assertEqual(model["ports"]["State"], [])
            self.assertEqual(model["parameter_bindings"], {})
            owner_spec = json.loads((ROOT / owner / f"doc/mbd/{owner}_spec.json").read_text(encoding="utf-8"))
            self.assertEqual(owner_spec["architecture_type"], "CompositeComponent")
            self.assertEqual(owner_spec["expected_hierarchy"], {"parent": parent, "depth": depth})
            self.assertEqual(owner_spec["category"]["level_2"], group)
            self.assertEqual(owner_spec["interface"]["param"], [])
            self.assertEqual(owner_spec["interface"]["state"], [])
            self.assertEqual(
                [item["class_name"] for item in owner_spec["interface"]["sub_modules"]],
                list(leaves),
            )
            self.assertGreaterEqual(len(owner_spec["test_cases"]), 2)
            for leaf in leaves:
                spec = json.loads((ROOT / leaf / f"doc/mbd/{leaf}_spec.json").read_text(encoding="utf-8"))
                self.assertEqual(spec["architecture_type"], "Element")
                self.assertEqual(spec["expected_hierarchy"], {"parent": owner, "depth": depth + 1})
                self.assertEqual(spec["category"]["level_2"], group)
                self.assertEqual(spec["interface"]["param"], [])
                self.assertEqual(spec["interface"]["state"], [])
                self.assertGreaterEqual(len(spec["test_cases"]), 2)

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

    def test_apa_control_step_two_contract(self):
        leaves = ("PrepareControlFrame", "ExecuteSafeTracking", "ArbitrateControlOutput")
        model_path = ROOT / "ApaControl/models/ApaControl.json"
        self.assertTrue(model_path.is_file(), "ApaControl must have a composite model")
        model = json.loads(model_path.read_text(encoding="utf-8"))
        self.assertEqual([node["type"] for node in model["nodes"]], list(leaves))
        self.assertEqual(model["ports"]["Param"], [])
        self.assertEqual(model["ports"]["State"], [])
        self.assertEqual(len(model["ports"]["Input"]), 5)
        self.assertEqual(set(model["outputs"]), {
            "controlCmd", "actuatorCmd", "trackingFinished", "emergencyTriggered", "errorCode",
            "committedProjectionValid", "committedSegmentStartIndex",
            "committedSegmentEndIndex", "committedSegmentProgressM",
        })
        for leaf in leaves:
            path = ROOT / leaf / f"doc/mbd/{leaf}_spec.json"
            spec = json.loads(path.read_text(encoding="utf-8"))
            owns_state = leaf == "ExecuteSafeTracking"
            self.assertEqual(len(spec["interface"]["state"]), 17 if owns_state else 0)
            self.assertEqual(len(spec["interface"]["param"]), 10 if owns_state else 0)
            if owns_state:
                self.assertEqual([k["name"] for k in spec["interface"]["state"][-2:]],
                                 ["segmentStallElapsed", "segmentStallTracking"])
                params = {k["name"]: k["default"] for k in spec["interface"]["param"]}
                for owner in ("CheckGoalPoseReached", "ConfirmStandstill", "AdvanceDecisionState"):
                    other = json.loads((ROOT / owner / f"doc/mbd/{owner}_spec.json").read_text(encoding="utf-8"))
                    for field in other["interface"]["param"]:
                        if field["name"] in ("goalDistTolerance", "goalYawTolerance", "standstillThreshold"):
                            self.assertEqual(params[field["name"]], field["default"])

    def test_apa_control_phase_three_prepare_frame_contract(self):
        owner = "PrepareControlFrame"
        leaves = ("ValidateNativeTelemetry", "ComputeRoadGravityProjection")
        model = json.loads((ROOT / owner / f"models/{owner}.json").read_text(encoding="utf-8"))
        self.assertEqual([node["type"] for node in model["nodes"]], list(leaves))
        self.assertEqual(len(model["ports"]["Input"]), 2)
        self.assertEqual(set(model["outputs"]), {"prepared"})
        self.assertEqual(model["ports"]["Param"], [])
        self.assertEqual(model["ports"]["State"], [])
        self.assertEqual(model["parameter_bindings"], {})
        self.assertEqual(model["execution_sequence"][1]["inputs"], {
            "feedback": "input.feedback",
            "nativePresent": "validateTelemetryOut.nativePresent",
            "telemetryValid": "validateTelemetryOut.telemetryValid",
        })
        owner_spec = json.loads((ROOT / owner / f"doc/mbd/{owner}_spec.json").read_text(encoding="utf-8"))
        self.assertEqual(owner_spec["architecture_type"], "CompositeComponent")
        self.assertEqual(owner_spec["expected_hierarchy"], {"parent": "ApaControl", "depth": 2})
        self.assertEqual(owner_spec["category"]["level_2"], "跟踪控制组")
        self.assertEqual(owner_spec["interface"]["param"], [])
        self.assertEqual(owner_spec["interface"]["state"], [])
        self.assertEqual(
            [item["class_name"] for item in owner_spec["interface"]["sub_modules"]],
            list(leaves),
        )
        ctrl_spec = json.loads((ROOT / "ApaControl/doc/mbd/ApaControl_spec.json").read_text(encoding="utf-8"))
        prepare_entry = next(
            item for item in ctrl_spec["interface"]["sub_modules"]
            if item["class_name"] == owner
        )
        self.assertEqual(prepare_entry["type"], "CompositeComponent")
        for leaf in leaves:
            spec = json.loads((ROOT / leaf / f"doc/mbd/{leaf}_spec.json").read_text(encoding="utf-8"))
            self.assertEqual(spec["architecture_type"], "Element")
            self.assertEqual(spec["expected_hierarchy"], {"parent": owner, "depth": 3})
            self.assertEqual(spec["category"]["level_2"], "跟踪控制组")
            self.assertEqual(spec["interface"]["param"], [])
            self.assertEqual(spec["interface"]["state"], [])
            self.assertGreaterEqual(len(spec["test_cases"]), 2)

    def test_apa_control_phase_five_execute_safe_tracking_contract(self):
        owner = "ExecuteSafeTracking"
        leaves = (
            "CheckControlReplayAndClock",
            "ComputeSegmentTrackingPose",
            "ProposeLongitudinalAndSteer",
            "CheckSafetyAndCommit",
        )
        model = json.loads((ROOT / owner / f"models/{owner}.json").read_text(encoding="utf-8"))
        self.assertEqual([node["type"] for node in model["nodes"]], list(leaves))
        self.assertEqual(len(model["ports"]["Input"]), 6)
        self.assertEqual(len(model["ports"]["Param"]), 10)
        self.assertEqual(len(model["ports"]["State"]), 17)
        self.assertEqual(set(model["outputs"]), {"result"})
        self.assertEqual(len(model["state_updates"]), 17)
        self.assertEqual(model["parameter_bindings"], {})
        owner_spec = json.loads((ROOT / owner / f"doc/mbd/{owner}_spec.json").read_text(encoding="utf-8"))
        self.assertEqual(owner_spec["architecture_type"], "CompositeComponent")
        self.assertEqual(owner_spec["expected_hierarchy"], {"parent": "ApaControl", "depth": 2})
        self.assertEqual(owner_spec["category"]["level_2"], "跟踪控制组")
        self.assertEqual(len(owner_spec["interface"]["param"]), 10)
        self.assertEqual(len(owner_spec["interface"]["state"]), 17)
        self.assertEqual(
            [item["class_name"] for item in owner_spec["interface"]["sub_modules"]],
            list(leaves),
        )
        expected_sub_types = {
            "CheckControlReplayAndClock": "LeafElement",
            "ComputeSegmentTrackingPose": "LeafElement",
            "ProposeLongitudinalAndSteer": "CompositeComponent",
            "CheckSafetyAndCommit": "CompositeComponent",
        }
        for item in owner_spec["interface"]["sub_modules"]:
            self.assertEqual(item["type"], expected_sub_types[item["class_name"]])
        ctrl_spec = json.loads((ROOT / "ApaControl/doc/mbd/ApaControl_spec.json").read_text(encoding="utf-8"))
        est_entry = next(
            item for item in ctrl_spec["interface"]["sub_modules"]
            if item["class_name"] == owner
        )
        self.assertEqual(est_entry["type"], "CompositeComponent")
        for leaf in leaves:
            spec = json.loads((ROOT / leaf / f"doc/mbd/{leaf}_spec.json").read_text(encoding="utf-8"))
            expected_arch = "CompositeComponent" if expected_sub_types[leaf] == "CompositeComponent" else "Element"
            self.assertEqual(spec["architecture_type"], expected_arch)
            self.assertEqual(spec["expected_hierarchy"], {"parent": owner, "depth": 3})
            self.assertEqual(spec["category"]["level_2"], "跟踪控制组")
            self.assertEqual(spec["interface"]["param"], [])
            self.assertEqual(spec["interface"]["state"], [])
            self.assertGreaterEqual(len(spec["test_cases"]), 2)

    def test_apa_control_step_three_moco_refinement_contract(self):
        cases = (
            (
                "ProposeLongitudinalAndSteer",
                ("ComputeLongitudinalCommand", "ComputeLateralSteering"),
                11,
                {"proposalContext"},
            ),
            (
                "CheckSafetyAndCommit",
                ("EvaluateSafetyAndStallGuard", "CommitTrackingCommand"),
                14,
                {
                    "result",
                    "nextCurrentTargetIndex",
                    "nextSegmentStartIndex",
                    "nextLastTimestamp",
                    "nextLateralIntegral",
                    "nextLastSteerOutput",
                    "nextLastThrottleOutput",
                    "nextLastBrakeOutput",
                    "nextClockInitialized",
                    "nextReplayInvalid",
                    "nextLiveSceneSeen",
                    "nextLastLiveSceneVersion",
                    "nextLastTypedNativeFrameId",
                    "nextCachedInput",
                    "nextCachedOutput",
                    "nextNativeLongitudinal",
                    "nextSegmentStallElapsed",
                    "nextSegmentStallTracking",
                },
            ),
        )
        for owner, leaves, in_count, out_keys in cases:
            model = json.loads((ROOT / owner / f"models/{owner}.json").read_text(encoding="utf-8"))
            self.assertEqual([node["type"] for node in model["nodes"]], list(leaves))
            self.assertEqual(len(model["ports"]["Input"]), in_count)
            self.assertEqual(set(model["outputs"]), out_keys)
            self.assertEqual(model["ports"]["Param"], [])
            self.assertEqual(model["ports"]["State"], [])
            self.assertEqual(model["parameter_bindings"], {})
            owner_spec = json.loads((ROOT / owner / f"doc/mbd/{owner}_spec.json").read_text(encoding="utf-8"))
            self.assertEqual(owner_spec["architecture_type"], "CompositeComponent")
            self.assertEqual(owner_spec["expected_hierarchy"], {"parent": "ExecuteSafeTracking", "depth": 3})
            self.assertEqual(owner_spec["category"]["level_2"], "跟踪控制组")
            self.assertEqual(owner_spec["interface"]["param"], [])
            self.assertEqual(owner_spec["interface"]["state"], [])
            self.assertEqual(
                [item["class_name"] for item in owner_spec["interface"]["sub_modules"]],
                list(leaves),
            )
            self.assertGreaterEqual(len(owner_spec["test_cases"]), 2)
            for leaf in leaves:
                spec = json.loads((ROOT / leaf / f"doc/mbd/{leaf}_spec.json").read_text(encoding="utf-8"))
                expected_arch = "CompositeComponent" if leaf == "EvaluateSafetyAndStallGuard" else "Element"
                self.assertEqual(spec["architecture_type"], expected_arch)
                self.assertEqual(spec["expected_hierarchy"], {"parent": owner, "depth": 4})
                self.assertEqual(spec["category"]["level_2"], "跟踪控制组")
                self.assertEqual(spec["interface"]["param"], [])
                self.assertEqual(spec["interface"]["state"], [])
                self.assertGreaterEqual(len(spec["test_cases"]), 2)

    def test_apa_step_three_selectors_are_last_and_stateless(self):
        for owner, tail, leaf, group in (
                ("GenerateCandidates", "selectResult", "SelectCandidateResult", "候选生成组"),
                ("ApaPlanning", "selectOutput", "SelectPlanOutput", "规划总控组")):
            model = json.loads((ROOT / owner / f"models/{owner}.json").read_text(encoding="utf-8"))
            self.assertEqual(model["nodes"][-1], {"name": tail, "type": leaf})
            self.assertEqual(model["execution_sequence"][-1]["node"], tail)
            for port, connection in model["outputs"].items():
                if port != "diagnostics":
                    self.assertEqual(connection, f"{tail}Out.{port}")
            spec = json.loads((ROOT / leaf / f"doc/mbd/{leaf}_spec.json").read_text(encoding="utf-8"))
            self.assertEqual(spec["interface"]["param"], [])
            self.assertEqual(spec["interface"]["state"], [])
            self.assertEqual(spec["category"]["level_2"], group)

    def test_apa_step_four_zero_exec_and_primitive_components_contract(self):
        selectors = (
            ("SelectSceneError", "PreparePlanningScene", 3, "准备组"),
            ("SelectRequestError", "ResolvePlanningRequest", 3, "解析组"),
            ("SelectGeometrySlotKind", "GenerateCandidates", 3, "候选生成组"),
            ("SelectPrerequisiteError", "EvaluateCandidates", 3, "筛选组"),
            ("SelectUpstreamError", "ApaPlanning", 2, "规划总控组"),
        )
        for name, parent, depth, group in selectors:
            spec = json.loads((ROOT / name / f"doc/mbd/{name}_spec.json").read_text(encoding="utf-8"))
            self.assertEqual(spec["architecture_type"], "Element")
            self.assertEqual(spec["expected_hierarchy"], {"parent": parent, "depth": depth})
            self.assertEqual(spec["category"]["level_2"], group)
            self.assertEqual(spec["interface"]["param"], [])
            self.assertEqual(spec["interface"]["state"], [])
            self.assertEqual(spec["interface"]["sub_modules"], [])
            self.assertGreaterEqual(len(spec["test_cases"]), 2)
            parent_model = json.loads((ROOT / parent / f"models/{parent}.json").read_text(encoding="utf-8"))
            self.assertIn(name, [node["type"] for node in parent_model["nodes"]])
        self.assertEqual(
            json.loads((ROOT / "GenerateCandidates/models/GenerateCandidates.json").read_text(encoding="utf-8"))["nodes"][-1]["type"],
            "SelectCandidateResult",
        )
        self.assertEqual(
            json.loads((ROOT / "ApaPlanning/models/ApaPlanning.json").read_text(encoding="utf-8"))["nodes"][-1]["type"],
            "SelectPlanOutput",
        )

        primitives = (
            ("ConfirmStandstill", "ValidateDecisionInput", 3, "状态机组"),
            ("BuildDecisionOutput", "ApaDecision", 2, "状态机组"),
            ("CheckDecisionTimestampAndInput", "ValidateDecisionInput", 3, "状态机组"),
        )
        for name, parent, depth, group in primitives:
            model = json.loads((ROOT / name / f"models/{name}.json").read_text(encoding="utf-8"))
            self.assertEqual(model["nodes"], [])
            self.assertEqual(model["execution_sequence"], [])
            self.assertEqual(model["ports"]["Sub"], [])
            spec = json.loads((ROOT / name / f"doc/mbd/{name}_spec.json").read_text(encoding="utf-8"))
            self.assertEqual(spec["architecture_type"], "CompositeComponent")
            self.assertEqual(spec["expected_hierarchy"], {"parent": parent, "depth": depth})
            self.assertEqual(spec["category"]["level_2"], group)
            self.assertEqual(spec["interface"]["sub_modules"], [])
            parent_spec = json.loads((ROOT / parent / f"doc/mbd/{parent}_spec.json").read_text(encoding="utf-8"))
            entry = next(item for item in parent_spec["interface"]["sub_modules"] if item["class_name"] == name)
            self.assertEqual(entry["type"], "CompositeComponent")

    def test_apa_step_four_recovery_pipeline_contract(self):
        owner = "ClearanceRecoveryPlan"
        folder = ROOT / owner
        model_path = folder / "models/ClearanceRecoveryPlan.json"
        self.assertTrue(model_path.is_file(), "recovery must be an expandable component")
        model = json.loads(model_path.read_text(encoding="utf-8"))
        leaves = ("CheckRecoveryEligibility", "PlanRecoveryTrajectory", "AssembleRecoveryPath")
        self.assertEqual([node["type"] for node in model["nodes"]], list(leaves))
        self.assertEqual(len(model["ports"]["Input"]), 9)
        self.assertEqual(set(model["outputs"]), {"recoveryPrefix", "recoveryReady", "errorCode"})
        self.assertEqual(model["ports"]["Param"], [])
        self.assertEqual(model["ports"]["State"], [])
        expected_defaults = (
            {"maxRecoveryTimeout": 15.0},
            {"prefixLength": 0.8, "recoverySpeed": 0.15, "maxRecoveryTimeout": 15.0},
            {"prefixLength": 0.8, "recoverySpeed": 0.15},
        )
        for leaf, defaults in zip(leaves, expected_defaults):
            spec_file = ROOT / leaf / "doc/mbd" / f"{leaf}_spec.json"
            spec = json.loads(spec_file.read_text(encoding="utf-8"))
            self.assertEqual(spec["interface"]["state"], [])
            self.assertEqual({k["name"]: k["default"] for k in spec["interface"]["param"]}, defaults)
            self.assertEqual(spec["category"]["level_2"], "恢复组")

    def test_apa_planning_phase_four_contract(self):
        cases = (
            ("NormalizePlanningFrame", "ResolvePlanningRequest", 3, "解析组",
             ("ComputeLocalStartPose", "TransformSlotToLocalFrame"), 4,
             {"localStartX", "localStartY", "localStartYaw", "localTargetX",
              "localTargetY", "localTargetYaw", "isTransformValid", "nativeRequest"}),
            ("BuildPlanResult", "ApaPlanning", 2, "结果组",
             ("TransformPathToWorld", "AssemblePlanningDiagnostics"), 5,
             {"finalPath", "resultValid", "diagnostics", "errorCode"}),
        )
        for owner, parent, depth, group, leaves, input_count, expected_outputs in cases:
            model = json.loads((ROOT / owner / f"models/{owner}.json").read_text(encoding="utf-8"))
            self.assertEqual([node["type"] for node in model["nodes"]], list(leaves))
            self.assertEqual(len(model["ports"]["Input"]), input_count)
            self.assertEqual(set(model["outputs"]), expected_outputs)
            self.assertEqual(model["ports"]["Param"], [])
            self.assertEqual(model["ports"]["State"], [])
            owner_spec = json.loads((ROOT / owner / f"doc/mbd/{owner}_spec.json").read_text(encoding="utf-8"))
            self.assertEqual(owner_spec["architecture_type"], "CompositeComponent")
            self.assertEqual(owner_spec["expected_hierarchy"], {"parent": parent, "depth": depth})
            self.assertEqual(owner_spec["category"]["level_2"], group)
            for leaf in leaves:
                spec = json.loads((ROOT / leaf / f"doc/mbd/{leaf}_spec.json").read_text(encoding="utf-8"))
                self.assertEqual(spec["architecture_type"], "Element")
                self.assertEqual(spec["expected_hierarchy"], {"parent": owner, "depth": depth + 1})
                self.assertEqual(spec["interface"]["param"], [])
                self.assertEqual(spec["interface"]["state"], [])
                self.assertEqual(spec["category"]["level_2"], group)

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
        header_dir = self.root / "ApaSystem" / "include" / "mbd"
        model_dir = self.root / "ApaSystem" / "models"
        header_dir.mkdir(parents=True)
        model_dir.mkdir(parents=True)
        (header_dir / "ApaSystem.hpp").write_text("""/**
 * @cn_name Test System
 * @type block
 * @tag_level0 测试库
 * @tag_level1 测试包
 * @tag_level2 测试组
 * @version 1.0
 */
struct ApaSystemTraits {
  struct Input {};
  struct Output {};
  struct Param {};
  struct State {
    Boolean hasFrame = false; ///< Stateful topology guard
  };
  struct Sub {};
};
""", encoding="utf-8")
        (model_dir / "ApaSystem.json").write_text(json.dumps({
            "name": "ApaSystem",
            "includes": [],
            "ports": {"Input": [], "Output": [], "Param": [], "State": ["Boolean hasFrame = false;"], "Sub": []},
            "nodes": [],
            "execution_sequence": [],
            "outputs": {},
            "parameter_bindings": {}
        }), encoding="utf-8")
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
        for rel_path in (
            "lib/include/ApaScalarTypes.hpp",
            "lib/include/ApaSupportTypes.hpp",
            "lib/include/ApaNativePlannerTypes.hpp",
            "lib/include/ApaPlanningDiagnostics.hpp",
            "common/include/ApaTypes.hpp",
            "common/include/ApaNativePlanningTypes.hpp",
        ):
            header = self.root / rel_path
            header.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / rel_path, header)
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
        for rel_path in (
            "lib/include/ApaScalarTypes.hpp",
            "lib/include/ApaSupportTypes.hpp",
            "lib/include/ApaPlanningDiagnostics.hpp",
            "common/include/ApaTypes.hpp",
        ):
            native = self.root / rel_path
            native.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / rel_path, native)
        header = self.root / MODULE / "include" / (MODULE + ".hpp")
        original = header.read_text(encoding="utf-8")
        header.write_text(original.replace("struct Output {", "struct Output {\n"
                         "    ApaPlanningDiagnostics diagnostics{}; ///< Diagnostics"), encoding="utf-8")

        def change(model):
            model["ports"]["Output"].append("ApaPlanningDiagnostics diagnostics{};")
            model["outputs"]["diagnostics"] = (
                "ApaPlanningDiagnostics{.source = 1, .nativeFault = 0}"
            )

        self.change_model(change)
        _, log = self.run_tool("check")
        self.assertNotIn("outputs.diagnostics", log)
        self.change_model(lambda model: model["outputs"].update(diagnostics=(
            "ApaPlanningDiagnostics{.nativeFault = 0, .source = 0}"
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
        self.component = self.root / "InitializeScene"
        for directory in ("include/mbd", "src/mbd", "include/func", "src/func", "doc/mbd"):
            (self.component / directory).mkdir(parents=True)
        (self.component / "doc/mbd/InitializeScene.pdf").write_bytes(b"%PDF-1.4\n%test\n")
        self.header = self.component / "include/mbd/InitializeScene.hpp"
        self.header.write_text("""#pragma once
/**
 * @cn_name Initialize Scene
 * @type element
 * @tag_level0 测试库
 * @tag_level1 测试包
 * @tag_level2 测试组
 * @version 1.0
 */
/** @brief Traits */
struct InitializeSceneTraits {
    /** @brief Input */
    struct Input {
        int value{}; ///< Value
    };
};
/**
 * @cn_name Initialize Scene
 * @type element
 * @tag_level0 测试库
 * @tag_level1 测试包
 * @tag_level2 测试组
 * @version 1.0
 */
void run(const Input&, Output&) override;
""", encoding="utf-8")
        self.source = self.component / "src/mbd/InitializeScene.cpp"
        self.source.write_text("""#include "InitializeScene.hpp"
namespace apa {
/**
 * @cn_name Initialize Scene
 * @type element
 * @tag_level0 测试库
 * @tag_level1 测试包
 * @tag_level2 测试组
 * @version 1.0
 */
void InitializeScene::run(const Input&, Output&) {
    auto local = [] { return 1; };
}
}
""", encoding="utf-8")

    def run_checker(self, *args):
        result = subprocess.run([sys.executable, "-B", str(STYLE), "--root", str(self.root), *args],
                                text=True, capture_output=True, check=False)
        return result.returncode, result.stdout + result.stderr

    def test_constructor_exception_and_single_direct_include(self):
        planning = self.root / "ApaPlanning"
        shutil.copytree(self.component, planning)
        (planning / "include/mbd/InitializeScene.hpp").unlink()
        (planning / "src/mbd/InitializeScene.cpp").unlink()
        (planning / "doc/mbd/InitializeScene.pdf").rename(planning / "doc/mbd/ApaPlanning.pdf")
        header = planning / "include/mbd/ApaPlanning.hpp"
        source = planning / "src/mbd/ApaPlanning.cpp"
        doc = self.header.read_text(encoding="utf-8").split("/** @brief Traits */")[0].replace(
            "#pragma once\n", "").replace("@type element", "@type component")
        inherit = "  using FuncModule::FuncModule;"
        constructor = """\
  ApaPlanning(Param param = Param{}, State state = State{})
      : FuncModule{Sub{Child(ChildTraits::Param{}, ChildTraits::State{})},
                   std::move(param), std::move(state)} {}"""
        header.write_text("#pragma once\nclass ApaPlanning : public FuncModule<ApaPlanningTraits> {\n"
                          " public:\n" + inherit + "\n" + doc +
                          "  void run(const Input&, Output&) override;\n};\n", encoding="utf-8")
        source_code = '#include "ApaPlanning.hpp"\n' + doc + "void ApaPlanning::run(const Input&, Output&) {}\n"
        source.write_text(source_code, encoding="utf-8")
        status, log = self.run_checker("--component", "ApaPlanning")
        self.assertEqual(status, 1, log)
        self.assertIn("CTOR-005", log)

        header.write_text(header.read_text().replace(inherit, constructor), encoding="utf-8")
        status, log = self.run_checker("--component", "ApaPlanning")
        self.assertEqual(status, 0, log)

        source.write_text('#include "Helper.hpp"\n' + source_code, encoding="utf-8")
        status, log = self.run_checker("--component", "ApaPlanning")
        self.assertEqual(status, 1, log)
        self.assertIn("INC-001", log)

    def test_rejects_any_files_inside_func_dirs(self):
        (self.component / "src/func/helper.cc").write_text("namespace { void helper() {} }", encoding="utf-8")
        (self.component / "include/func/helper.hpp").write_text("void helper();", encoding="utf-8")
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 1, log)
        self.assertIn("InitializeScene/src/func/helper.cc: func directory must stay empty", log)
        self.assertIn("InitializeScene/include/func/helper.hpp: func directory must stay empty", log)

    def test_lib_headers_forbid_inline_and_function_bodies(self):
        shared = self.root / "lib/include"
        shared.mkdir(parents=True)
        (shared / "FuncModule.hpp").write_text("#pragma once\ninline void ignoredTemplateBase() {}", encoding="utf-8")
        (shared / "PureSupport.hpp").write_text(
            "#pragma once\n"
            "struct Pair {\n    int first{}; ///< First\n    int second{}; ///< Second\n};\n"
            "int computeSum(int a, int b);\n", encoding="utf-8")
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 0, log)
        (shared / "BadInline.hpp").write_text(
            "#pragma once\ninline int helper(int x) { return x + 1; }\n", encoding="utf-8")
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 1, log)
        self.assertIn("inline is disallowed in lib/include headers", log)
        self.assertIn("unexpected function body helper in lib/include header", log)

    def test_reports_missing_dir_and_misplaced_files(self):
        (self.component / "src/func").rmdir()
        self.source.rename(self.component / "src/InitializeScene.cpp")
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 1, log)
        for path in ("InitializeScene/src/func", "InitializeScene/src/InitializeScene.cpp",
                     "InitializeScene/src/mbd/InitializeScene.cpp"):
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
        self.assertIn("effective lines (limit 100)", log)

    def test_checks_tags_in_comments_not_literals(self):
        self.source.write_text(
            self.source.read_text().replace("    auto local",
                '    auto literal = R"raw(/* @tag_level9 { } */)raw";\n    auto local')
            .replace(" * @tag_level2 测试组", " * @tag_level2 测试组\n * @tag_level3 Obsolete"))
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 1, log)
        self.assertIn("InitializeScene.cpp:9:", log)
        self.assertIn("@tag_level3", log)
        self.assertNotIn("@tag_level9", log)

    def test_body_104_rejects_ternary_only_in_component_run(self):
        planning = self.root / "ApaPlanning"
        shutil.copytree(self.component, planning)
        (planning / "doc/mbd/InitializeScene.pdf").rename(planning / "doc/mbd/ApaPlanning.pdf")
        header = planning / "include/mbd/ApaPlanning.hpp"
        (planning / "include/mbd/InitializeScene.hpp").rename(header)
        header.write_text(
            self.header.read_text().replace("@type element", "@type component")
            .replace("InitializeSceneTraits", "ApaPlanningTraits"),
            encoding="utf-8")
        source = planning / "src/mbd/ApaPlanning.cpp"
        (planning / "src/mbd/InitializeScene.cpp").rename(source)
        code = self.source.read_text().replace("    auto local = [] { return 1; };", """\
    /** @brief 执行条件分支合流 */
    // A comment with a question mark: ready?
    const char label = '?';
    const bool enabled = input.enabled;
    int merged;
    if (enabled) {
        merged = 1;
    } else {
        merged = 0;
    }
    output.code = merged;""")
        component_code = code.replace("InitializeScene", "ApaPlanning").replace(
            "@type element", "@type component")
        source.write_text(component_code, encoding="utf-8")
        status, log = self.run_checker("--component", "ApaPlanning")
        self.assertEqual(status, 0, log)

        ternary = "output.code = input.enabled ? 1 : 0;"
        source.write_text(component_code.replace("output.code = merged;", ternary), encoding="utf-8")
        status, log = self.run_checker("--component", "ApaPlanning")
        self.assertEqual(status, 1, log)
        self.assertEqual(log.count("BODY-104"), 1, log)

        self.source.write_text(code.replace("output.code = merged;", ternary), encoding="utf-8")
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 0, log)

        source.write_text(component_code.replace("output.code = merged;", "return;"), encoding="utf-8")
        status, log = self.run_checker("--component", "ApaPlanning")
        self.assertEqual(status, 1, log)
        self.assertIn("return is disallowed in component run()", log)

        self.source.write_text(code.replace("output.code = merged;", "return;"), encoding="utf-8")
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 0, log)

    def test_array_member_checks_typed_fields_and_locals(self):
        shared = self.root / "lib/include"
        shared.mkdir(parents=True)
        (shared / "VehicleTypes.hpp").write_text(
            "#pragma once\n"
            "struct Feedback {\n"
            "    std::array<char, 65> vehicleProfileId{}; ///< Vehicle profile\n"
            "};\n", encoding="utf-8")
        body = """\
    std::array<int, 4> samples{};
    const auto& measured = input.feedback;
    const auto& profile = measured.vehicleProfileId;
    std::string_view label;
    label.data();
    samples[0] = profile[0];
    // samples.begin();
    const char* ignored = "samples.end();";
"""
        source = self.source.read_text().replace("    auto local = [] { return 1; };", body)
        self.source.write_text(source, encoding="utf-8")
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 0, log)

        invalid = body + "    samples.size();\n    measured.vehicleProfileId.data();\n    profile.at(0);\n"
        self.source.write_text(source.replace(body, invalid), encoding="utf-8")
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 1, log)
        self.assertEqual(log.count("std::array member"), 3, log)
        for member in ("samples.size", "vehicleProfileId.data", "profile.at"):
            self.assertIn(member, log)

    def test_v311_doxygen_sync_run004_and_body010(self):
        orig_header = self.header.read_text(encoding="utf-8")
        orig_source = self.source.read_text(encoding="utf-8")
        # 1. Doxygen mismatch between header and source run()
        self.source.write_text(
            orig_source.replace(" * @cn_name Initialize Scene\n", " * @brief Extra\n * @cn_name Initialize Scene\n"),
            encoding="utf-8")
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 1, log)
        self.assertIn("Doxygen comment differs", log)

        # 2. RUN-004: #define, static_assert, struct in module .cpp
        bad_run004 = orig_source.replace(
            "    auto local = [] { return 1; };",
            "    static_assert(true, \"bad\");\n    struct LocalBad {};"
        ).replace('#include "InitializeScene.hpp"\n', '#include "InitializeScene.hpp"\n#define BAD_MACRO 1\n')
        self.source.write_text(bad_run004, encoding="utf-8")
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 1, log)
        self.assertIn("RUN-004: macro directive", log)
        self.assertIn("RUN-004: 'static_assert'", log)
        self.assertIn("RUN-004: 'struct'", log)

        # 3. BODY-010: output readback on RHS and post-write call
        self.source.write_text(
            orig_source.replace(
                "    auto local = [] { return 1; };",
                "    output.a = 1;\n    output.b = output.a;\n    helper(output.a);"
            ), encoding="utf-8")
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 1, log)
        self.assertIn("BODY-010: output must not be read back on RHS", log)
        self.assertIn("BODY-010: output.a must not be read after being written", log)
        self.header.write_text(orig_header, encoding="utf-8")
        self.source.write_text(orig_source, encoding="utf-8")

    def test_checks_nested_multiline_and_anonymous_struct_fields(self):
        self.header.write_text("""/**
 * @cn_name Initialize Scene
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
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 1, log)
        for line in (12, 15, 16, 17):
            self.assertIn(f"InitializeScene.hpp:{line}:", log)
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
auto InitializeScene::reset() -> void {}
}
""")
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 1, log)
        self.assertIn("unexpected function definition helper", log)
        self.assertIn("unexpected function definition InitializeScene::reset", log)
        self.assertEqual(log.count("unexpected function definition"), 2, log)

    def test_requires_own_run_definition(self):
        self.source.write_text(
            '#include "InitializeScene.hpp"\n'
            '/** @cn_name Initialize Scene\n * @type element\n * @tag_level0 测试库\n'
            ' * @tag_level1 测试包\n * @tag_level2 测试组\n * @version 1.0\n */\n'
            'void Other::run(const Input&, Output&) {}\n', encoding="utf-8")
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 1, log)
        self.assertIn("expected exactly one InitializeScene::run definition", log)

    def test_enforces_tag_suffixes_and_clean_component_class(self):
        self.header.write_text("""/**
 * @cn_name Initialize Scene
 * @type element
 * @tag_level0 自动泊车库
 * @tag_level1 路径规划
 * @tag_level2 候选生成
 * @version 1.0
 */
class InitializeScene : public FuncModule<InitializeSceneTraits> {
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
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 1, log)
        self.assertIn("@tag_level1 ('路径规划') must end with '包'", log)
        self.assertIn("@tag_level2 ('候选生成') must end with '组'", log)
        self.assertIn("disallowed private section in class InitializeScene", log)
        self.assertEqual(log.count("unexpected member in class InitializeScene"), 2, log)

    def test_rejects_non_submodule_calls_in_component_run(self):
        comp_dir = self.root / "ApaPlanning"
        for directory in ("include/mbd", "src/mbd", "include/func", "src/func", "doc/mbd"):
            (comp_dir / directory).mkdir(parents=True)
        (comp_dir / "doc/mbd/ApaPlanning.pdf").write_bytes(b"%PDF-1.4\n%test\n")
        (comp_dir / "include/mbd/ApaPlanning.hpp").write_text("""#pragma once
/**
 * @cn_name Planning
 * @type component
 * @tag_level0 测试库
 * @tag_level1 测试包
 * @tag_level2 测试组
 * @version 1.0
 */
class ApaPlanning : public FuncModule<ApaPlanningTraits> {
 public:
  ApaPlanning(Param param = Param{}, State state = State{})
      : FuncModule{Sub{Child(ChildTraits::Param{}, ChildTraits::State{})},
                   std::move(param), std::move(state)} {}
  void run(const Input& input, Output& output) override;
};
""", encoding="utf-8")
        (comp_dir / "src/mbd/ApaPlanning.cpp").write_text("""#include "ApaPlanning.hpp"
namespace apa {
/**
 * @cn_name Planning
 * @type component
 * @tag_level0 测试库
 * @tag_level1 测试包
 * @tag_level2 测试组
 * @version 1.0
 */
void ApaPlanning::run(const Input&, Output&) {
  /** @brief 调度子模块并禁止非白名单调用 */
  const auto y = std::abs(-1);
  sub_.child.run(child_in, child_out);
  system_detail::cancelPlanningWorker(this);
  const auto x = sub_.child.getSub();
}
}
""", encoding="utf-8")
        status, log = self.run_checker("--component", "ApaPlanning")
        self.assertEqual(status, 1, log)
        self.assertIn("system_detail::cancelPlanningWorker", log)
        self.assertIn("sub_.child.getSub", log)
        self.assertNotIn("sub_.child.run", log)
        self.assertNotIn("std::abs", log)

    def test_v39_checks_pdf_pragma_traits_brief_sub_order_io_locals_and_exprs(self):
        # 1. Missing PDF and macro guard in FuncModule.hpp
        (self.component / "doc/mbd/InitializeScene.pdf").unlink()
        shared = self.root / "lib/include"
        shared.mkdir(parents=True)
        (shared / "FuncModule.hpp").write_text("#ifndef FM_H\n#define FM_H\n#endif\n", encoding="utf-8")
        status, log = self.run_checker("--component", "InitializeScene")
        self.assertEqual(status, 1, log)
        self.assertIn("missing same-name design document PDF", log)
        self.assertIn("lib/include/FuncModule.hpp: missing #pragma once", log)
        self.assertIn("macro include guard is disallowed", log)

        # 2. Composite checks: Sub order, <inst>_in/out, BODY-022 struct local, compound expr, if() expr, @brief
        comp = self.root / "ApaPlanning"
        for directory in ("include/mbd", "src/mbd", "include/func", "src/func", "doc/mbd"):
            (comp / directory).mkdir(parents=True)
        (comp / "doc/mbd/ApaPlanning.pdf").write_bytes(b"%PDF-1.4\n%test\n")
        (comp / "include/mbd/ApaPlanning.hpp").write_text("""#pragma once
/**
 * @cn_name Planning
 * @type component
 * @tag_level0 测试库
 * @tag_level1 测试包
 * @tag_level2 测试组
 * @version 1.0
 */
struct ApaPlanningTraits {
  struct Input {};
  /** @brief Output */
  struct Output {};
  /** @brief Param */
  struct Param {};
  /** @brief State */
  struct State {};
  /** @brief Sub */
  struct Sub {
    ChildA first;
    ChildB second;
  };
};
class ApaPlanning : public FuncModule<ApaPlanningTraits> {
 public:
  ApaPlanning(Param param = Param{}, State state = State{})
      : FuncModule{Sub{ChildA(ChildATraits::Param{}, ChildATraits::State{}),
                       ChildB(ChildBTraits::Param{}, ChildBTraits::State{})},
                   std::move(param), std::move(state)} {}
  void run(const Input& input, Output& output) override;
};
""", encoding="utf-8")
        (comp / "src/mbd/ApaPlanning.cpp").write_text("""#include "ApaPlanning.hpp"
namespace apa {
/**
 * @cn_name Planning
 * @type component
 * @tag_level0 测试库
 * @tag_level1 测试包
 * @tag_level2 测试组
 * @version 1.0
 */
void ApaPlanning::run(const Input& input, Output&) {
  ApaControl localModule{};
  ParkingPathData localPath0;
  const apa::ParkingPathData& referencedPath0 = input.path;
  const auto inferredPath0 = input.path;
  const bool badExpr = input.a && input.b && input.c;
  if (!badExpr) {
    sub_.second.run(secIn, secOut);
    sub_.first.run(first_in, first_out);
  }
}
}
""", encoding="utf-8")
        status, log = self.run_checker("--component", "ApaPlanning")
        self.assertEqual(status, 1, log)
        self.assertIn("CMT-009/010", log)
        self.assertIn("CMT-026/035", log)
        self.assertIn("BODY-022", log)
        self.assertIn("ParkingPathData localPath0", log)
        self.assertIn("apa::ParkingPathData referencedPath0", log)
        self.assertIn("auto inferredPath0", log)
        self.assertIn("BODY-031/033/041", log)
        self.assertIn("BODY-041", log)
        self.assertIn("BODY-025/026", log)
        self.assertIn("execute branch must not access structure members", log)
        self.assertIn("v3.9 Sub order mismatch", log)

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
