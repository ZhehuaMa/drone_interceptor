"""Static consistency checks for the interceptor node's parameters (no ROS needed).

Two traps cost whole batches of AirSim flights on 2026-11-20/25:

1. `declare_parameter<T>("name", default)` defaults OVERRIDE the `leso::LesoParams`
   struct defaults whenever the profile omits a key: the SFT trigger/brake ran at the
   declared 0.8 / 6.0 instead of the tuned 0.55 / 4.0 in every flight.
2. A key written into a yaml that the node never declares is dropped silently.

  cd test && python3 -m unittest leso_params_consistency_test
"""

from pathlib import Path
import re
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
NODE_CPP = ROOT / "src" / "interceptor_node_relative_imm_ukf.cpp"
LESO_H = ROOT / "src" / "leso_guidance.h"
YAML = ROOT / "config" / "relative_imm_ukf_params.yaml"

# Node-selected parameters, the one deliberate exception to rule 1: the declared default is the
# value for a held-attitude ("rail") launch, which the node copies into the LesoParams member only
# when launch.attitude_hold is true; the member's own default is the former schedule's value,
# which runs otherwise. So the two are meant to differ (checked by
# test_rail_floors_are_selected_by_the_node_only): member -> the former value.
RAIL_SELECTED = {"rail_att_floor_az": 0.15, "rail_atten_floor_az": 0.4}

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


class LesoParamsConsistencyTest(unittest.TestCase):
    def test_declared_defaults_equal_struct_defaults(self):
        """Every LesoParams member that is also a declared parameter must share the default:
        a profile that omits the key then gets the struct value either way."""
        decl, defaults = declared(), struct_defaults()
        checked = 0
        for member, value in defaults.items():
            name = f"leso.{member}"
            if name not in decl or member in RAIL_SELECTED:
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

    def test_rail_floors_are_selected_by_the_node_only(self):
        """The two rail floors: former value in the struct, rail value declared, copied under
        launch.attitude_hold only, validated, and applied to the azimuth channel alone."""
        decl, defaults = declared(), struct_defaults()
        node = NODE_CPP.read_text()
        stack = LESO_H.read_text()
        for member, former in RAIL_SELECTED.items():
            name = f"leso.{member}"
            self.assertIn(name, decl, f"{name} is no longer declared")
            self.assertEqual(as_number(defaults[member]), former,
                             f"{name}: the LesoParams default must stay the former schedule's {former:g}")
            default = as_number(decl[name][1])
            self.assertIsNotNone(default, f"{name}: the declared default must be a number")
            self.assertTrue(0.0 <= default <= 1.0, f"{name}: an attenuation must be in [0, 1]")
            self.assertNotEqual(default, former, f"{name}: the rail default is what the change is about")
        # copied into the stack under launch.attitude_hold only (one guarded block, both members)
        guarded = re.search(r'if \(launch_attitude_hold_\) \{\s*'
                           r'p\.rail_att_floor_az = (\w+);\s*'
                           r'p\.rail_atten_floor_az = (\w+);\s*\}', node)
        self.assertIsNotNone(guarded, "the rail floors must be copied into LesoParams inside "
                                      "'if (launch_attitude_hold_) { ... }' and nowhere else")
        for member in RAIL_SELECTED:
            self.assertEqual(len(re.findall(rf'p\.{member}\s*=', node)), 1,
                             f"p.{member} must have exactly one assignment in the node")
            self.assertIn(f'this->get_parameter("leso.{member}")', node)
        self.assertIn("leso.rail_att_floor_az and leso.rail_atten_floor_az must be finite and in [0, 1]", node,
                      "the rail floors must be validated before they reach the stack")
        # azimuth channel only: the elevation channel's attenuation stays att_stale * att_far
        self.assertRegex(stack, r'out\.att = att_eta_az \* att_stale \* std::max\(att_far, railFloor\(p_\.rail_att_floor_az, 0\.15\)\);')
        self.assertRegex(stack, r'std::max\(p_\.atten_floor, railFloor\(p_\.rail_atten_floor_az, 0\.4\)\)')
        self.assertEqual(stack.count("const double att_el = att_stale * att_far;"), 1,
                         "the elevation channel must not see the rail floors")

    def test_leso_defaults_are_consistent_numbers(self):
        """The struct's own invariants (parse the file, so a typo cannot slip through)."""
        d = {k: as_number(v) for k, v in struct_defaults().items()}
        self.assertGreater(d["N"], d["N_low"])
        self.assertGreater(d["N_low"], 2.0)          # PN needs N > 2 to converge
        self.assertGreater(d["N_ldot_hi"], d["N_ldot_lo"])
        self.assertGreater(d["eta_atten_hi"], d["eta_atten_lo"])
        self.assertGreater(d["b0_ff_gate"], 0.0)


if __name__ == "__main__":
    unittest.main()
