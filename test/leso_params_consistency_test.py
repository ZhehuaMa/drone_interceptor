"""Static consistency checks for the interceptor node's parameters (no ROS needed).

Two traps cost whole batches of AirSim flights on 2026-11-20/25:

1. `declare_parameter<T>("name", default)` defaults OVERRIDE the `leso::LesoParams`
   struct defaults whenever the profile omits a key: the SFT trigger/brake ran at the
   declared 0.8 / 6.0 instead of the tuned 0.55 / 4.0 in every flight.
2. A key written into a yaml that the node never declares is dropped silently.

  cd test && python3 -m unittest leso_params_consistency_test
"""

import ast
import math
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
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
HARNESS_PROFILE = ROOT / "config" / "harness_params.yaml"
HARNESS_RUNNER = ROOT / "prototype" / "run_scenario_in_container.sh"
HARNESS_SIM = ROOT / "prototype" / "ros2_sim_node.py"
FAKE_BBOX_PUBLISHER = ROOT / "test" / "fake_bbox_publisher.py"
# Profile entries with a consumer outside the node (the ROS harness reads drag_coeff; the two
# bbox ones are retained entries) - not node parameters.
NOT_NODE_PARAMETERS = {"physics.drag_coeff", "perception.bbox_pos_std_dev", "perception.bbox_size_std_dev"}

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


def harness_runner_tokens(scenario, caller=()):
    """Execute the container runner's argument-building block without building or launching."""
    lines = HARNESS_RUNNER.read_text().splitlines()
    start = next(index for index, line in enumerate(lines) if line.startswith('HARNESS_PARAMS='))
    end = next(index for index, line in enumerate(lines) if line == 'node_pid=')
    with tempfile.TemporaryDirectory(prefix="harness_runner_") as directory:
        path = Path(directory) / "arguments.sh"
        block = [line for line in lines[start:end] if not line.startswith('cp ')]
        path.write_text('set -e\nscenario=$1\nshift\n' + "\n".join(block)
                        + '\nprintf "%s\\n" "${launch_arguments[@]}"\n')
        return subprocess.run(["bash", str(path), scenario, *caller], capture_output=True, text=True,
                              check=True, timeout=30).stdout.splitlines()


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
    # Keys whose value in the profile is the REAL machine's and cannot equal the simulator's
    # (2026-12-07, the user's values): the mission must still write the simulator's own value for
    # each, so that the real one never reaches a simulator flight.
    REAL_MACHINE_ONLY = {
        "estimation.w_guess": "the target's effective visual width: the AirSim balloon's there, the real target's here",
        "leso.aim_drop_m": "where the hit point sits below the box centre: 0.20 for the balloon the simulator scores "
                           "at its pawn origin (user, 2026-12-08: 0.1 for the real target)",
    }

    def test_profile_matches_airsim_mission(self):
        """The real machine and the AirSim simulator fly one set of control parameters
        (2026-12-07): the profile's leso.* and [LESO profile] keys are what the AirSim mission's
        apply_interceptor_profile writes for a leso run. The mission script still writes the same
        values on top of this file, so a simulator flight hides a divergence between the two -
        this is what catches one. The exceptions are the simulator's sensors and what depends on
        them: its IMU is bias-free, so the mission zeroes imu_bias instead of inheriting the real
        machine's calibration; and the keys in REAL_MACHINE_ONLY differ by design (they depend on
        the camera or on the target), so there only the mission's writing them is checked."""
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
        for name in self.REAL_MACHINE_ONLY:
            self.assertIn(name, mission, f"{name}: the AirSim mission no longer writes the simulator's value - "
                                         "a simulator flight would take the real machine's from the profile")
        compared = 0
        for name, value in sorted(mission.items()):
            if name in self.MISSION_ONLY or name == "imu_bias":
                continue
            self.assertIn(name, params, f"{name}: the AirSim mission sets it, the profile does not carry it")
            self.assertIs(type(params[name]), type(value), f"{name}: parameter type")
            if name in self.REAL_MACHINE_ONLY:
                continue        # the profile carries the real machine's value here, by design
            self.assertEqual(params[name], value,
                             f"{name}: profile {params[name]!r} != AirSim mission {value!r}")
            compared += 1
        self.assertIn("leso.wo", mission)
        self.assertIn("controller.max_yaw_rate", mission)
        self.assertGreaterEqual(compared, 20, f"only {compared} mission values were compared with the profile")
        self.assertGreaterEqual(sum(name.startswith("leso.") for name in mission), 10,
                                "the parser found too little of the mission's leso block")

    def test_image_speed_cap_is_camera_and_target_independent(self):
        """controller.visual_speed_slope (2026-12-08, at the user's request that the per-pixel
        gain be computed instead of hand-scaled) is the image cap per metre of range
        ((m/s)/m). The node derives the per-pixel gain from the camera it runs on and the
        width prior (image_speed_gain_px: slope x focal x width), so one tuning serves the
        simulator and the real machine. Until then a value calibrated on the simulator camera
        (2000 px*m/s) had been carried to this camera and target by the focal ratio alone
        (2520), which left the cap 1.6x the simulator's against a 0.8 m target."""
        params = dict(leaves(yaml.safe_load(YAML.read_text())
                             ["interceptor_node_relative_imm_ukf"]["ros__parameters"]))
        slope = params["controller.visual_speed_slope"]
        self.assertGreater(slope, 0.0, "the image cap is given as a slope")
        self.assertEqual(params["controller.visual_speed_gain"], 0.0,
                         "ignored while the slope is set: keep it 0, so that nobody tunes a dead value")
        # the slope is the AirSim calibration in physical units: 2000 px*m/s on the simulator
        # camera (1536x960 at 72 deg) for its 1.3 m balloon, bit-exactly as the node derives it
        focal_sim = (1536 / 2.0) / math.tan(math.radians(72.0) / 2.0)
        self.assertEqual(slope * focal_sim * 1.3, 2000.0)
        # ...and the same cap at the same distance on this camera and target
        focal = (params["camera.width_px"] / 2.0) / math.tan(math.radians(params["camera.fov_deg"]) / 2.0)
        self.assertEqual(slope * focal * params["estimation.w_guess"] / (focal * params["estimation.w_guess"]), slope)
        self.assertAlmostEqual(slope * focal * params["estimation.w_guess"], 1552.38, places=1,
                               msg="the gain the node derives for this camera and target")
        if MISSION_SCRIPT.is_file():
            mission = mission_profile(MISSION_SCRIPT.read_text())
            self.assertEqual(mission.get("controller.visual_speed_slope"), slope,
                             "the AirSim mission writes the same slope")
            self.assertNotIn("controller.visual_speed_gain", mission,
                             "a per-pixel gain would be ignored while the slope is set")

    def test_simulation_launch_zeroes_the_imu_bias(self):
        """use_simulation:=true - what every ROS-harness entry point passes to the launch file -
        must not subtract the real machine's accelerometer calibration from the harness's
        bias-free IMU: the launch zeroes imu_bias for a simulation launch, and only for one
        (the flag read with the node's own rule, a YAML boolean)."""
        tree = ast.parse(LAUNCH.read_text())
        function = next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                        and node.name == "_simulation_overrides")
        namespace = {"yaml": yaml}          # the launch file imports yaml for its rule
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(LAUNCH), "exec"), namespace)
        overrides = namespace["_simulation_overrides"]
        zero = {"imu_bias": [0.0, 0.0, 0.0]}
        for raw in ("true", "True", "TRUE", "yes", "on", " true "):
            self.assertEqual(overrides(raw), zero, raw)        # every spelling the node reads as True
        for raw in ("False", "false", "FALSE", "no", "off", "0", ""):
            self.assertEqual(overrides(raw), {}, raw)
        self.assertEqual(overrides("1"), {}, "'1' reaches the node as an int, which it refuses")
        setup = next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                     and node.name == "_launch_setup")
        # wired in, and in order: right after the profile file, ahead of the launch's fixed
        # overrides and of extra_params (which must stay the last word)
        self.assertIn("_simulation_overrides(LaunchConfiguration('use_simulation').perform(context))",
                      ast.unparse(setup))
        node_call = next(node for node in ast.walk(setup) if isinstance(node, ast.Call)
                         and isinstance(node.func, ast.Name) and node.func.id == "Node")
        text = ast.unparse(node_call)
        order = ["LaunchConfiguration('parameters')", "*([simulation] if simulation else [])",
                 "{'use_simulation': LaunchConfiguration('use_simulation')}", "[extra] if extra else []"]
        positions = [text.index(item) for item in order]
        self.assertEqual(positions, sorted(positions), text)

    def test_harness_profile_is_frozen(self):
        """The ROS harness runs on config/harness_params.yaml, a frozen copy of the profile as it
        was before the real machine's values went into config/relative_imm_ukf_params.yaml
        (2026-12-07): a bias-free imu_bias, the simulator camera, and the values its scenarios
        were tuned on. Nothing of the real machine's profile reaches it - neither by following
        that file nor through an edit here."""
        frozen = dict(leaves(yaml.safe_load(HARNESS_PROFILE.read_text())
                             ["interceptor_node_relative_imm_ukf"]["ros__parameters"]))
        decl = declared()
        self.assertEqual(sorted(key for key in frozen if key not in decl and key not in NOT_NODE_PARAMETERS),
                         [], "harness profile keys the node never declares (silently ignored)")
        self.assertEqual(frozen["imu_bias"], [0.0, 0.0, 0.0], "the harness IMU is bias-free")
        self.assertEqual({key: frozen["camera." + key] for key in ("width_px", "height_px", "fov_deg")},
                         {"width_px": 1536, "height_px": 960, "fov_deg": 72.0}, "the simulator camera")
        former = {"guidance.backend": "imm_ukf", "controller.v_des": 20.0, "controller.max_yaw_rate": 0.0,
                  "controller.terminal_speed_los_rate_threshold": 0.15, "controller.visual_speed_gain": 600.0,
                  "controller.visual_speed_floor": 2.6, "estimation.w_guess": 1.0, "leso.yaw_ff_tau": 0.05}
        for name, value in former.items():
            self.assertEqual(frozen.get(name), value, f"{name}: the harness profile was edited")
        self.assertFalse(frozen.get("estimation.freeze_width", False), "the harness profile was edited")
        # the observer's former values are the node's declared defaults (a key the file leaves out
        # runs at them); they are compared through the same parser the node's tests use
        for name, value in frozen.items():
            if not name.startswith("leso.") or name in former:
                continue
            kind, default = decl[name]
            want = default.strip() == "true" if kind == "bool" else float(default.rstrip("f"))
            self.assertEqual(value, want, f"{name}: the harness profile was edited")
        real = dict(leaves(yaml.safe_load(YAML.read_text())
                           ["interceptor_node_relative_imm_ukf"]["ros__parameters"]))
        for name in [*self.REAL_MACHINE_ONLY, "imu_bias", "guidance.backend", "controller.visual_speed_slope",
                     "controller.visual_speed_gain"]:
            # a key the frozen profile leaves out runs at the node's default there
            self.assertNotEqual(frozen.get(name, 0.0), real[name], f"{name}: the real machine's value reached the harness")

    def test_harness_entry_points_run_on_the_harness_profile(self):
        """run_scenario.sh, run_one.sh and sweep_fov.py launch the node on the frozen harness
        profile and the simulator's image model (ros2_sim_node.py) reads the same file; the
        by-hand recipe in that file's docstring does the same and passes use_simulation:=True,
        which is what zeroes imu_bias for the harness's bias-free IMU."""
        runner = HARNESS_RUNNER.read_text()
        self.assertIn('HARNESS_PARAMS="/src/drone_interceptor/config/harness_params.yaml"', runner)
        self.assertIn('--node-params "$node_params"', runner)
        self.assertIn('launch_arguments=(use_simulation:=true)', runner)
        self.assertNotIn("HOT_PROFILE", runner)
        outer = (ROOT / "prototype" / "run_scenario.sh").read_text()
        self.assertIn('bash /src/drone_interceptor/prototype/run_scenario_in_container.sh', outer)
        one = (ROOT / "prototype" / "run_one.sh").read_text()
        self.assertIn('exec bash "$directory/run_scenario.sh" "$@"', one)
        self.assertIn('PARAMS = f"{PKG}/config/harness_params.yaml"',
                      (ROOT / "prototype" / "sweep_fov.py").read_text())
        sim = HARNESS_SIM.read_text()
        self.assertIn("def _node_params_path", sim)
        for candidate in ("'config',\n                     'harness_params.yaml'", "'config/harness_params.yaml'"):
            self.assertIn(candidate, sim, "the image model's default profile must be the harness profile")
        commands, current = [], ""
        for line in sim.split('"""')[1].splitlines():
            if current or "ros2 launch" in line:
                current += " " + line.strip().rstrip("\\").strip()
                if not line.rstrip().endswith("\\"):
                    commands.append(current)
                    current = ""
        self.assertGreaterEqual(len(commands), 2, "the by-hand recipe lost its launch commands")
        for command in commands:
            self.assertIn("use_simulation:=True", command)
            self.assertIn("harness_params.yaml", command)

    @unittest.skipUnless(shutil.which("bash"), "needs bash")
    def test_harness_runner_hands_the_node_one_profile_and_one_extra_params(self):
        """The container runner argument-building lines (nothing is launched):
        the node always gets a parameters file - the harness profile, or the caller's - and at
        most one extra_params token, the scenario's overrides first and the caller's last (ros2
        launch keeps only the last token; _parse_extra_params keeps the last value of a key)."""
        def launch_args(scenario, caller=()):
            tokens = harness_runner_tokens(scenario, caller)
            files = [token for token in tokens if token.startswith("parameters:=")]
            extras = [token for token in tokens if token.startswith("extra_params:=")]
            self.assertEqual(len(files), 1, tokens)
            self.assertLessEqual(len(extras), 1, tokens)
            self.assertIn("use_simulation:=true", tokens)
            rest = sorted(token for token in tokens
                          if not token.startswith(("parameters:=", "extra_params:="))
                          and token not in ("use_simulation:=true", "use_radar:=false"))
            return (files[0][len("parameters:="):],
                    extras[0][len("extra_params:="):] if extras else "", rest)
        profile, extra, rest = launch_args("nominal")
        self.assertTrue(profile.endswith("/src/drone_interceptor/config/harness_params.yaml"), profile)
        self.assertEqual((extra, rest), ("", []))          # simulation and radar defaults checked above
        self.assertEqual(launch_args("radar_far")[2], ["use_radar:=true"])
        self.assertEqual(launch_args("dive")[1], "physics.max_tilt_deg=95.0,physics.max_tilt_terminal_deg=95.0")
        self.assertIn("controller.visual_speed_gain=0.0", launch_args("rig_pitch_sweep")[1])
        profile, extra, rest = launch_args("orbit_5", ["extra_params:=guidance.backend=leso"])
        self.assertEqual((extra, rest), ("guidance.backend=leso", []))
        # a scenario that adds its own token no longer swallows the caller's; the caller's wins
        profile, extra, rest = launch_args(
            "rig_90_sweep", ["extra_params:=guidance.backend=leso,physics.max_tilt_deg=60.0"])
        items = extra.split(",")
        self.assertLess(items.index("physics.max_tilt_deg=95.0"), items.index("physics.max_tilt_deg=60.0"))
        self.assertIn("guidance.backend=leso", items)
        self.assertEqual(launch_args("nominal", ["parameters:=/x/bench_rig_params.yaml"])[:2],
                         ("/x/bench_rig_params.yaml", ""))
        self.assertEqual(launch_args("dive", ["parameters:=/x/bench.yaml", "extra_params:=leso.wo=10.0"]),
                         ("/x/bench.yaml",
                          "physics.max_tilt_deg=95.0,physics.max_tilt_terminal_deg=95.0,leso.wo=10.0", []))
        self.assertEqual(launch_args("radar_far", ["radar_reintercept_enable:=true"])[2],
                         ["radar_reintercept_enable:=true", "use_radar:=true"])

    def test_fake_bbox_publisher_defaults_match_the_profile_camera(self):
        """test/fake_bbox_publisher.py (the no-prop MISSION bench test) places its fake box at
        the centre of a hard-coded image size; the node subtracts the principal point of the
        camera in the profile it runs on. With the two apart the default box is a phantom bearing
        off the boresight (8.2 deg / 5.1 deg when the publisher stayed at 1536x960 and the profile
        had moved on to the real camera)."""
        source = FAKE_BBOX_PUBLISHER.read_text()
        camera = yaml.safe_load(YAML.read_text())["interceptor_node_relative_imm_ukf"]["ros__parameters"]["camera"]
        for option, key in (("--image-width", "width_px"), ("--image-height", "height_px")):
            match = re.search(r'"%s", type=int, default=(\d+)' % re.escape(option), source)
            self.assertIsNotNone(match, f"{option} is no longer declared with an int default")
            self.assertEqual(int(match.group(1)), camera[key],
                             f"{option}: the publisher's default must be the profile's camera.{key}")


if __name__ == "__main__":
    unittest.main()
