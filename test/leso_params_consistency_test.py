"""Static consistency checks for the interceptor node's parameters (no ROS needed).

Two traps cost whole batches of AirSim flights on 2026-11-20/25:

1. `declare_parameter<T>("name", default)` defaults OVERRIDE the `leso::LesoParams`
   struct defaults whenever the profile omits a key: the SFT trigger/brake ran at the
   declared 0.8 / 6.0 instead of the tuned 0.55 / 4.0 in every flight.
2. A key written into a yaml that the node never declares is dropped silently.

  cd test && python3 -m unittest leso_params_consistency_test
"""

import ast
from pathlib import Path
import re
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
NODE_CPP = ROOT / "src" / "interceptor_node_relative_imm_ukf.cpp"
LESO_H = ROOT / "src" / "leso_guidance.h"
YAML = ROOT / "config" / "relative_imm_ukf_params.yaml"
# The AirSim mission script, a sibling of this workspace: the profile its batches fly.
# (One level above the workspace this package is checked out under.)
MISSION_SCRIPT = ((ROOT.parents[2] if len(ROOT.parents) > 2 else ROOT) / "betaflight" / "src"
                  / "test" / "sitl" / "airsim_intercept_mission.py")
LAUNCH = ROOT / "launch" / "launch_relative_imm_ukf.py"
HARNESS_RUNNER = ROOT / "prototype" / "run_scenario.sh"

# type may nest angle brackets (std::vector<double>)
DECLARE = re.compile(r'declare_parameter<((?:[^<>]|<[^<>]*>)*)>\s*\(\s*"([^"]+)"\s*,\s*(.*?)\)\s*;', re.S)
# struct member with a numeric / boolean default: "double name = value;" / "bool name = value;"
MEMBER = re.compile(r'^\s*(?:double|bool|int)\s+(\w+)\s*=\s*([^;]+);', re.M)


def as_number(text):
    text = text.strip().rstrip('f')
    if text in ("true", "false"):
        return float(text == "true")
    try:
        return float(text)
    except ValueError:
        return None


def declared():
    out = {}
    for m in DECLARE.finditer(NODE_CPP.read_text()):
        out[m.group(2)] = (m.group(1), m.group(3).strip())
    return out


def struct_defaults():
    text = LESO_H.read_text()
    body = text[text.index("struct LesoParams {"):]
    body = body[:body.index("\n};")]
    return {m.group(1): m.group(2).strip() for m in MEMBER.finditer(body)}


def flatten(node, prefix=""):
    for key, value in node.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            yield from flatten(value, name + ".")
        else:
            yield name


def leaves(node, prefix=""):
    """{(dotted key: value)} of a nested parameter mapping (flatten() yields the names only)."""
    for key, value in node.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            yield from leaves(value, name + ".")
        else:
            yield name, value


def _walk(node):
    """Depth first, in source order."""
    yield node
    for child in ast.iter_child_nodes(node):
        yield from _walk(child)


def _params_path(node, aliases):
    """`params["a"]["b"]`, `params.setdefault("a", {})["b"]` or - through an alias such as
    `controller = params["controller"]` - `controller["b"]` -> ("a", "b"); None for any other
    assignment target or receiver."""
    keys = []
    while isinstance(node, ast.Subscript):
        if not (isinstance(node.slice, ast.Constant) and isinstance(node.slice.value, str)):
            return None
        keys.append(node.slice.value)
        node = node.value
    created = None
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
            and node.func.attr == "setdefault" and node.args
            and isinstance(node.args[0], ast.Constant) and isinstance(node.args[0].value, str)):
        created, node = node.args[0].value, node.func.value
    if isinstance(node, ast.Name) and node.id == "params":
        prefix = ()
    elif isinstance(node, ast.Name) and node.id in aliases:
        prefix = aliases[node.id]
    else:
        return None
    return prefix + ((created,) if created else ()) + tuple(reversed(keys))


def _constant(node, env):
    if isinstance(node, ast.Constant):
        return node.value
    if isinstance(node, (ast.List, ast.Tuple)):
        return [_constant(item, env) for item in node.elts]
    if isinstance(node, ast.Name):
        return env[node.id]
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Sub):
        return _constant(node.left, env) - _constant(node.right, env)
    raise ValueError("decided at run time")


def mission_profile(source):
    """What airsim_intercept_mission.py's apply_interceptor_profile writes into the node's
    parameters as a constant, read from its source (the module needs the simulator to import):
    every constant `params[...] = ...` - also through params.setdefault(...) and through an
    alias such as `controller = params["controller"]` - in source order, so a later assignment
    wins, as at run time, plus the dictionary it updates `leso` with. What the CLI decides is not
    a constant and is left out. {dotted key: value}."""
    tree = ast.parse(source)
    constants, aliases = {}, {}
    for statement in tree.body:
        if isinstance(statement, ast.Assign) and len(statement.targets) == 1:
            try:
                constants[statement.targets[0].id] = _constant(statement.value, constants)
            except (AttributeError, KeyError, ValueError):
                pass
    function = next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                    and node.name == "apply_interceptor_profile")
    writes = []
    for node in _walk(function):
        if isinstance(node, ast.Assign) and len(node.targets) == 1:
            if isinstance(node.targets[0], ast.Name):          # an alias of a branch of params
                path = _params_path(node.value, aliases)
                if path is not None:
                    aliases[node.targets[0].id] = path
                continue
            path = _params_path(node.targets[0], aliases)
            if path is None:
                continue
            try:
                writes.append((node.lineno, ".".join(path), _constant(node.value, constants)))
            except (KeyError, ValueError):
                pass          # decided by the CLI (v_des, --target-width, the backend, ...)
        elif (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
              and node.func.attr == "update" and node.args and isinstance(node.args[0], ast.Dict)
              and "leso" in ast.unparse(node.func.value)):
            try:
                writes += [(node.lineno, "leso." + key.value, _constant(value, constants))
                           for key, value in zip(node.args[0].keys, node.args[0].values)]
            except (AttributeError, KeyError, ValueError):
                pass          # a value decided at run time: nothing to compare
    profile = {}
    for _, name, value in sorted(writes, key=lambda write: write[0]):
        profile[name] = value
    return profile


def harness_overlay():
    """{key: raw text} of the HOT_PROFILE the ROS-harness runner prepends to extra_params."""
    assignment = re.search(r'^HOT_PROFILE="(.*?)"\n', HARNESS_RUNNER.read_text(), re.M | re.S)
    if assignment is None:
        return None
    return dict(item.split("=", 1) for item in assignment.group(1).replace("\\\n", "").split(","))


class LesoParamsConsistencyTest(unittest.TestCase):
    def test_declared_defaults_equal_struct_defaults(self):
        """Every LesoParams member that is also a declared parameter must share the default:
        a profile that omits the key then gets the struct value either way."""
        decl, defaults = declared(), struct_defaults()
        checked = 0
        for member, value in defaults.items():
            name = f"leso.{member}"
            if name not in decl:
                continue
            want, got = as_number(value), as_number(decl[name][1])
            if want is None or got is None:
                continue
            self.assertAlmostEqual(got, want, places=9,
                                   msg=f"{name}: declared default {got:g} != LesoParams default {want:g}")
            checked += 1
        self.assertGreater(checked, 15, "the parser found too few LesoParams parameters")

    def test_profile_keys_are_declared(self):
        decl = declared()
        doc = yaml.safe_load(YAML.read_text())
        params = doc["interceptor_node_relative_imm_ukf"]["ros__parameters"]
        # Documented consumers outside the node: the ROS2 sim harness reads drag_coeff,
        # bbox_*_std_dev are retained profile entries.
        harness_only = {"physics.drag_coeff", "perception.bbox_pos_std_dev", "perception.bbox_size_std_dev"}
        unknown = sorted(k for k in flatten(params) if k not in decl and k not in harness_only)
        self.assertEqual(unknown, [], f"yaml keys the node never declares (silently ignored): {unknown}")

    def test_every_declared_parameter_is_read(self):
        """A parameter the node declares but never reads back silently runs at its member default:
        leso.el_term_max was declared and ignored until 2026-11-30 (found by an independent audit)."""
        read = set(re.findall(r'get_parameter(?:_or)?\(\s*"([^"]+)"', NODE_CPP.read_text()))
        unread = sorted(name for name in declared() if name not in read)
        self.assertEqual(unread, [], f"declared but never read back: {unread}")

    def test_ground_launch_settings(self):
        """The ground-launch lateral settings (2026-12-04): two observer floors that the stack
        applies only when it is reset for a mission that began with a ground launch, and the
        legacy quarantine law the controller gates the same way. The gate reaches the stack
        through LesoStack::reset's second argument - the landed-state verdict, taken before the
        reset in the node's mission-launch callback - so nothing reset later can drop it."""
        decl = declared()
        node = NODE_CPP.read_text()
        stack = LESO_H.read_text()
        for member in ("ground_launch_att_floor_az", "ground_launch_atten_floor_az"):
            name = f"leso.{member}"
            self.assertIn(name, decl, f"{name} is no longer declared")
            default = as_number(decl[name][1])
            self.assertIsNotNone(default, f"{name}: the declared default must be a number")
            self.assertTrue(0.0 <= default <= 1.0, f"{name}: an attenuation must be in [0, 1]")
            self.assertIn(f'this->get_parameter("{name}")', node)
        self.assertIn("controller.ground_launch_pn", decl)
        self.assertIn("controller_->set_ground_launch_pn(", node)
        self.assertIn("leso.ground_launch_att_floor_az and leso.ground_launch_atten_floor_az must be finite and in [0, 1]",
                      node, "the floors must be validated before they reach the stack")
        # azimuth channel only, and only for a ground launch: both floors sit behind the flag the reset took
        self.assertRegex(stack, r'const double floor_far = ground_launch_ \? floorClamp\(p_\.ground_launch_att_floor_az, 0\.15\) : 0\.15;')
        self.assertRegex(stack, r'const double floor_close = ground_launch_ \? floorClamp\(p_\.ground_launch_atten_floor_az, 0\.4\) : 0\.4;')
        self.assertEqual(len(re.findall(r"p_\.ground_launch_(?:att|atten)_floor_az", stack)), 2,
                         "the floors must be read in exactly those two gated lines")
        self.assertEqual(stack.count("const double att_el = att_stale * att_far;"), 1,
                         "the elevation channel must not see the ground-launch floors")
        self.assertIn("ground_launch_ = ground_launch;", stack)
        # the gate: one reset call, carrying the verdict; the boost is armed on the same verdict
        self.assertEqual(re.findall(r'leso_\.reset\([^;]*\);', node),
                         ["leso_.reset(this->get_clock()->now().seconds(), from_rest);"])
        self.assertRegex(node, r'if \(ground_launch\) \{\s*controller_->begin_ground_launch\(\);')
        self.assertLess(node.index("ground_launch = landed == mavros_msgs::msg::ExtendedState::LANDED_STATE_ON_GROUND"),
                        node.index("leso_.reset("), "the landed-state verdict must be taken before the observer reset")
        self.assertLess(node.index("leso_.reset("), node.index("controller_->begin_ground_launch();"),
                        "the controller's gate must be latched after the observer's reset (reset_dynamic_state above clears it)")

    def test_standing_start(self):
        """controller.standing_start (2026-12-07): a mission triggered in the air from rest (an RC
        takeoff and hover handover) gets the from-rest lateral settings - the observer's two floors
        through the same reset argument, the controller's quarantine law through
        begin_standing_start - and never the boost. Declared, not measured: the node has no
        velocity before the trigger. A ground launch takes precedence over it."""
        decl = declared()
        node = NODE_CPP.read_text()
        header = (ROOT / "src" / "interceptor_node_relative_imm_ukf.h").read_text()
        controller = (ROOT / "src" / "advanced_hybrid_controller.h").read_text()
        self.assertIn("controller.standing_start", decl)
        self.assertEqual(decl["controller.standing_start"][0], "bool")
        self.assertEqual(as_number(decl["controller.standing_start"][1]), 0.0,
                         "off by default: a profile that omits the key keeps the former airborne law")
        self.assertIn('standing_start_ = this->get_parameter("controller.standing_start").as_bool();', node)
        self.assertRegex(header, r"bool\s+standing_start_ = false;")
        # the verdict: never on top of a ground launch
        self.assertEqual(node.count("const bool standing_start = standing_start_ && leso_backend_ && !ground_launch;"), 1,
                         "the verdict needs the leso backend: without it none of the from-rest laws runs")
        self.assertEqual(node.count("const bool from_rest = ground_launch || standing_start;"), 1)
        self.assertIn("launch_boost_armed_ = true;", node.split("if (ground_launch) {", 1)[1].split("} else if (standing_start) {", 1)[0],
                      "the boost is armed by the ground-launch branch alone")
        self.assertRegex(node, r'\} else if \(standing_start\) \{\s*controller_->begin_standing_start\(\);')
        self.assertEqual(node.count("controller_->begin_standing_start();"), 1)
        # ...and arms nothing: the boost's arming and the ground launch's latch each exist once, in
        # the ground-launch branch
        self.assertEqual(node.count("launch_boost_armed_ = true;"), 1)
        self.assertEqual(node.count("controller_->begin_ground_launch();"), 1)
        standing_branch = node.split("} else if (standing_start) {", 1)[1].split("transition_to_state(MissionState::INITIALIZING", 1)[0]
        self.assertEqual(standing_branch.count("launch_boost_armed_ = true;"), 0,
                         "the standing-start branch must not arm the boost")
        self.assertEqual(standing_branch.count("controller_->begin_ground_launch();"), 0,
                         "the standing-start branch must not latch a ground launch")
        ground_branch = node.split("if (ground_launch) {", 1)[1].split("} else if (standing_start) {", 1)[0]
        self.assertEqual(ground_branch.count("launch_boost_armed_ = true;"), 1,
                         "the ground-launch branch alone arms the boost")
        # the controller: the gate without the boost - nothing latches the boost's pending flag
        body = controller[controller.index("void begin_standing_start()"):]
        body = body[:body.index("\n    }")]
        self.assertIn("ground_launch_ = true;", body, "the standing start must latch the from-rest gate")
        self.assertNotIn("launch_pending_ = true", body, "a standing start must not arm the boost")
        self.assertIn("launch_pending_ = false;", body)
        self.assertIn("launch_active_ = false;", body)
        self.assertEqual(controller.count("launch_pending_ = true;"), 1,
                         "only begin_ground_launch arms the boost")

    def test_launch_defaults_equal_profile(self):
        """launch.*: the node's declared defaults are the profile's values - they are what runs when
        a profile omits a key (the bench profile sets only enable)."""
        decl = declared()
        doc = yaml.safe_load(YAML.read_text())
        launch = doc["interceptor_node_relative_imm_ukf"]["ros__parameters"]["launch"]
        for key, value in launch.items():
            name = f"launch.{key}"
            self.assertIn(name, decl, f"{name} is in the profile but not declared")
            text = ("true" if value else "false") if isinstance(value, bool) else str(value)
            want, got = as_number(text), as_number(decl[name][1])
            self.assertIsNotNone(got, f"{name}: the declared default must be a plain number")
            self.assertAlmostEqual(got, want, places=9, msg=f"{name}: declared default {got:g} != profile {want:g}")
        self.assertGreaterEqual(len(launch), 5, "the launch block lost its parameters")
        self.assertEqual(sorted(k for k in decl if k.startswith("launch.")), sorted(f"launch.{k}" for k in launch),
                         "every declared launch.* parameter is in the profile and vice versa")

    def test_leso_defaults_are_consistent_numbers(self):
        """The struct's own invariants (parse the file, so a typo cannot slip through)."""
        d = {k: as_number(v) for k, v in struct_defaults().items()}
        self.assertGreater(d["N"], d["N_low"])
        self.assertGreater(d["N_low"], 2.0)          # PN needs N > 2 to converge
        self.assertGreater(d["N_ldot_hi"], d["N_ldot_lo"])
        self.assertGreater(d["eta_atten_hi"], d["eta_atten_lo"])
        self.assertGreater(d["b0_ff_gate"], 0.0)

    # What the AirSim mission writes that is not a profile value: decided per run (a scripted
    # hover handover) or a diagnostics stream for the recorder.
    MISSION_ONLY = ("controller.standing_start", "leso.debug_topic")

    def test_profile_matches_airsim_mission(self):
        """The real machine and the AirSim simulator fly one set of control parameters
        (2026-12-07): the profile's leso.* and [LESO profile] keys are what the AirSim mission's
        apply_interceptor_profile writes for a leso run. The mission script still writes the same
        values on top of this file, so a simulator flight hides a divergence between the two -
        this is what catches one. The simulator's sensors are the exception: its IMU is bias-free,
        so the mission zeroes imu_bias instead of inheriting the real machine's calibration."""
        if not MISSION_SCRIPT.is_file():
            self.skipTest(f"{MISSION_SCRIPT} not found: the AirSim mission script sits next to "
                          "the workspace")
        mission = mission_profile(MISSION_SCRIPT.read_text())
        for name in self.MISSION_ONLY:
            self.assertIn(name, mission, f"{name}: the mission no longer sets it - drop it from MISSION_ONLY")
        self.assertEqual(mission.get("imu_bias"), [0.0, 0.0, 0.0],
                         "the simulator's IMU is bias-free: the AirSim mission must zero the real "
                         "machine's imu_bias, whatever this file carries")
        self.assertNotIn("controller.v_des", mission, "a CLI-decided value must not be read as a constant")
        params = dict(leaves(yaml.safe_load(YAML.read_text())
                             ["interceptor_node_relative_imm_ukf"]["ros__parameters"]))
        compared = 0
        for name, value in sorted(mission.items()):
            if name in self.MISSION_ONLY or name == "imu_bias":
                continue
            self.assertIn(name, params, f"{name}: the AirSim mission sets it, the profile does not carry it")
            self.assertIs(type(params[name]), type(value), f"{name}: parameter type")
            self.assertEqual(params[name], value,
                             f"{name}: profile {params[name]!r} != AirSim mission {value!r}")
            compared += 1
        self.assertIn("leso.wo", mission)
        self.assertIn("controller.max_yaw_rate", mission)
        self.assertGreaterEqual(compared, 20, f"only {compared} mission values were compared with the profile")
        self.assertGreaterEqual(sum(name.startswith("leso.") for name in mission), 10,
                                "the parser found too little of the mission's leso block")

    def test_simulation_launch_zeroes_the_imu_bias(self):
        """use_simulation:=true - what every ROS-harness entry point passes to the launch file -
        must not subtract the real machine's accelerometer calibration from the harness's
        bias-free IMU: the launch zeroes imu_bias for a simulation launch, and only for one."""
        tree = ast.parse(LAUNCH.read_text())
        function = next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                        and node.name == "_simulation_overrides")
        namespace = {}
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(LAUNCH), "exec"), namespace)
        overrides = namespace["_simulation_overrides"]
        for raw in ("true", "True", "TRUE", "1"):
            self.assertEqual(overrides(raw), {"imu_bias": [0.0, 0.0, 0.0]}, raw)
        for raw in ("False", "false", "0", ""):
            self.assertEqual(overrides(raw), {}, raw)
        setup = next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                     and node.name == "_launch_setup")
        # wired in: from the launch argument, ahead of the fixed overrides and of extra_params
        self.assertIn("_simulation_overrides(LaunchConfiguration('use_simulation').perform(context))",
                      ast.unparse(setup))

    def test_harness_overlay_names_declared_parameters(self):
        """prototype/run_scenario.sh keeps the ROS harness on its former hot profile through a
        hand-written extra_params overlay. A key the node does not declare would be dropped
        silently by the node, so every overlay key must be declared; its leso.* values are the
        node's declared defaults, which is what the harness ran before the profile carried the
        deployed values; and it holds the harness's default arm on imm_ukf (the profile's
        backend is the real machine's choice)."""
        overlay = harness_overlay()
        self.assertIsNotNone(overlay, "HOT_PROFILE is no longer defined in prototype/run_scenario.sh")
        decl = declared()
        self.assertEqual(sorted(key for key in overlay if key not in decl), [],
                         "overlay keys the node never declares (silently ignored)")
        for key, text in overlay.items():
            if not key.startswith("leso."):
                continue
            kind, default = decl[key]
            if kind == "bool":
                self.assertEqual(text, default.strip(), f"{key}: overlay {text} != declared default {default}")
            else:
                self.assertAlmostEqual(float(text), float(default.rstrip("f")), places=9,
                                       msg=f"{key}: overlay {text} != declared default {default}")
        self.assertEqual(overlay.get("guidance.backend"), "imm_ukf")


if __name__ == "__main__":
    unittest.main()
