"""
Param-reachability guard (regression for the 0043/0044 unreachable-shaping-param defect, 2026-10-10).

``HyundaiFca11AffineGain`` was read by the car layer (via ``CP_SP.fca11AffineGain``) but was not registered in
params_keys.h and nothing wrote the CarParamsSP field: the brake-shaping law could not be enabled on the car. The static
twin (check_param_reachability.py) runs in sync-upstream on the prebuilt tree; this file is the in-tree test, and it adds
the DYNAMIC half Fable asked for: every fork-owned key the code uses must be accepted by the REAL compiled libparams
(``Params().check_key``), not just present in a parse of the header.
"""
import contextlib
import io
import os
import tempfile
import unittest
from pathlib import Path

from openpilot.sunnypilot.fork.tests import check_param_reachability as CPR

REPO = Path(__file__).resolve().parents[4]


def _opendbc_root() -> Path:
  """The opendbc package root actually imported (the patched tree on PYTHONPATH, or the submodule)."""
  import opendbc
  return Path(opendbc.__file__).resolve().parents[1]


def _collect(tree: Path, opendbc_root: Path):
  keys = []
  for scan in CPR.KEY_SCAN:
    root = opendbc_root if scan.startswith("opendbc/") else tree
    base = root / scan
    if not base.is_dir():
      continue
    for p in sorted(base.rglob("*.py")):
      rel = p.relative_to(root).as_posix()
      if any(part in CPR.SKIP_DIRS for part in p.relative_to(root).parts[:-1]) or CPR._is_test_path(rel):
        continue
      k, _, _, _ = CPR.scan_file(rel, str(p))
      keys += k
  return keys


def _run(tree, opendbc=None):
  buf = io.StringIO()
  with contextlib.redirect_stdout(buf):
    rc = CPR.run(str(tree), None if opendbc is None else str(opendbc))
  return rc, buf.getvalue()


_REG = '#pragma once\ninline static std::unordered_map<std::string, ParamKeyAttributes> keys = {\n{reg}};\n'
_STRUCTS = "class CarParamsSP:\n  a: bool = x\n  b: bool = x\n\n@auto\nclass CarStateSP:\n  z: int = x\n"


def _mini_tree(root: Path, reg_keys, iface_body: str, reader_body: str) -> Path:
  (root / "openpilot" / "common").mkdir(parents=True)
  (root / "opendbc" / "car").mkdir(parents=True)
  (root / "opendbc" / "sunnypilot" / "car" / "hyundai").mkdir(parents=True)
  reg = "".join(f'    {{"{k}", {{PERSISTENT, BOOL}}}},\n' for k in reg_keys)
  (root / "openpilot" / "common" / "params_keys.h").write_text(_REG.replace("{reg}", reg), encoding="utf-8")
  (root / "opendbc" / "car" / "structs.py").write_text(_STRUCTS, encoding="utf-8")
  (root / "opendbc" / "sunnypilot" / "car" / "interfaces.py").write_text(iface_body, encoding="utf-8")
  (root / "opendbc" / "sunnypilot" / "car" / "hyundai" / "feature.py").write_text(reader_body, encoding="utf-8")
  return root


_IFACE_OK = 'def setup(CP_SP, params_dict):\n  if params_dict.get("HyundaiFca11X"):\n    CP_SP.a = True\n'
_READER_OK = 'def on(CP_SP):\n  return bool(CP_SP.a)\n'


class TestParamReachability(unittest.TestCase):

  def test_repo_tree_passes(self):
    rc, out = _run(REPO, _opendbc_root())
    self.assertEqual(0, rc, out)
    self.assertIn("HyundaiFca11StandstillClamp", out)  # a car-layer switch is seen AND registered
    for k in ("HyundaiFca11Shaping", "HyundaiFca11AffineGain", "HyundaiFca11DynamicBrakes", "fca11AffineGain", "fca11DynamicBrakes"):
      self.assertNotIn(k, out)                         # 0090: retired - no reader, no writer, no feed
    self.assertNotIn("fca11Shadow", out)               # 0077: the same
    self.assertNotIn("HyundaiFca11Shadow", out)

  def test_fork_keys_accepted_by_the_compiled_libparams(self):
    """DYNAMIC half: the real compiled registry (the libparams_c the Params wrapper loads) accepts every fork key the
    production code uses. Before 0044 HyundaiFca11AffineGain (retired since, 0090) raised UnknownKeyName here."""
    os.environ.setdefault("PARAMS_ROOT", tempfile.mkdtemp(prefix="param-reachability-"))
    from openpilot.common.params import Params
    params = Params()
    keys = sorted({k for k, *_ in _collect(REPO, _opendbc_root()) if k.startswith(CPR.FORK_KEY_PREFIXES)})
    self.assertIn("HyundaiFca11StandstillClamp", keys)
    self.assertIn("HyundaiFca11Brake", keys)
    for k in keys:
      with self.subTest(key=k):
        params.check_key(k)        # raises UnknownKeyName on a key the compiled registry does not know

  def test_key_lint_catches_an_unregistered_fork_key(self):
    with tempfile.TemporaryDirectory() as d:
      t = _mini_tree(Path(d), ["Other"], _IFACE_OK, _READER_OK)
      rc, out = _run(t, t)
      self.assertEqual(1, rc, out)
      self.assertIn("FAIL key-lint: fork key 'HyundaiFca11X'", out)

  def test_writer_lint_catches_a_read_field_without_a_writer(self):
    """Exactly the 0043 defect: a CarParamsSP field read by the controller, never written by setup_interfaces."""
    with tempfile.TemporaryDirectory() as d:
      reader = 'def on(CP_SP):\n  return bool(CP_SP.b)\n'
      t = _mini_tree(Path(d), ["HyundaiFca11X"], _IFACE_OK, reader)
      rc, out = _run(t, t)
      self.assertEqual(1, rc, out)
      self.assertIn("FAIL writer-lint: CarParamsSP.b is READ but has NO WRITER", out)
    with tempfile.TemporaryDirectory() as d:
      reader = 'def on(cp_sp):\n  return bool(getattr(cp_sp, "b", False))\n'      # a getattr read counts too
      t = _mini_tree(Path(d), ["HyundaiFca11X"], _IFACE_OK, reader)
      rc, out = _run(t, t)
      self.assertEqual(1, rc, out)

  def test_env_ban_catches_an_fca11_feature_flag(self):
    with tempfile.TemporaryDirectory() as d:
      reader = 'import os\ndef on(CP_SP):\n  return os.environ.get("FCA11_NEWFLAG", "") == "1" or bool(CP_SP.a)\n'
      t = _mini_tree(Path(d), ["HyundaiFca11X"], _IFACE_OK, reader)
      rc, out = _run(t, t)
      self.assertEqual(1, rc, out)
      self.assertIn("FAIL env-ban", out)
      self.assertIn("FCA11_NEWFLAG", out)

  def test_env_allowlist_is_empty(self):
    """the log / calibration dirs left with their only readers (2026-12-29): reading one again is a finding"""
    with tempfile.TemporaryDirectory() as d:
      reader = 'import os\nD = os.environ.get("FCA11_LOG_DIR", "/data")\ndef on(CP_SP):\n  return bool(CP_SP.a)\n'
      t = _mini_tree(Path(d), ["HyundaiFca11X"], _IFACE_OK, reader)
      rc, out = _run(t, t)
      self.assertEqual(1, rc, out)
      self.assertIn("FAIL env-ban", out)
    self.assertEqual({}, CPR.ENV_ALLOWLIST)

  def test_clean_mini_tree_passes(self):
    with tempfile.TemporaryDirectory() as d:
      t = _mini_tree(Path(d), ["HyundaiFca11X"], _IFACE_OK, _READER_OK)
      rc, out = _run(t, t)
      self.assertEqual(0, rc, out)

  def test_writer_allowlist_is_minimal(self):
    self.assertEqual({}, CPR.WRITER_ALLOWLIST)

  def test_feed_lint_catches_a_key_the_feed_never_provides(self):
    """0039, exactly the route-195 stop-hold defect: opendbc's setup_interfaces READS the key, initialize_params() never
    feeds it, so the branch that sets the CarParamsSP field is unreachable on the car and the writer lint still passes."""
    read = 'def setup(CP_SP, params_dict):\n  if params_dict.get("HyundaiFca11X"):\n    CP_SP.a = True\n'
    feed_without = 'def initialize_params(params):\n  keys = []\n  return [{k: params.get(k) for k in keys}]\n'
    feed_with = ('def initialize_params(params):\n  keys = []\n'
                 '  params_list = [{k: params.get(k) for k in keys}]\n'
                 '  params_list.append({"HyundaiFca11X": params.get("HyundaiFca11X", return_default=True)})\n'
                 '  return params_list\n')
    reg = {"HyundaiFca11X"}
    self.assertEqual(({"HyundaiFca11X"}, ["HyundaiFca11X"]), CPR._feed_gaps(read, feed_without, reg))
    self.assertEqual(({"HyundaiFca11X"}, []), CPR._feed_gaps(read, feed_with, reg))

  def test_repo_tree_feed_lint_runs_and_passes(self):
    """The lint must RUN on the real tree (not skip): a missing superproject initialize_params would print 'skip' and
    this assertion fails, so the guard cannot go quiet by accident."""
    rc, out = _run(REPO, _opendbc_root())
    self.assertIn("ok   feed-lint", out)
    self.assertNotIn("skip feed-lint", out)

  def test_wrapper_lint_catches_a_key_missing_from_its_read_list(self):
    """2026-12-28 incident, exactly: an upstream sync added ``params.get("CompletedTrainingVersionSP")`` to hardwared,
    the key was missing from the fork-only HARDWARED_PARAM_READS tuple, the hunk merged clean and every earlier lint was
    green -- the KeyError killed hardware_thread on its first loop and the car never reported itself started."""
    hw = """HARDWARED_PARAM_READS = ("HasAcceptedTerms", "CompletedTrainingVersion")
def hardware_thread():
  params = ParamsWorker(HARDWARED_PARAM_READS, probes={"big_model": lambda: True})
  ok = params.get("HasAcceptedTerms")
  done = params.get("CompletedTrainingVersionSP")
"""
    with tempfile.TemporaryDirectory() as d:
      t = _mini_tree(Path(d), ["HyundaiFca11X"], _IFACE_OK, _READER_OK)
      hwd = t / "openpilot" / "system" / "hardware"
      hwd.mkdir(parents=True)
      (hwd / "hardwared.py").write_text(hw, encoding="utf-8")
      rc, out = _run(t, t)
      self.assertEqual(1, rc, out)
      self.assertIn("FAIL wrapper-lint", out)
      self.assertIn("CompletedTrainingVersionSP", out)
      self.assertIn("openpilot/system/hardware/hardwared.py", out)

  def test_wrapper_lint_passes_when_the_read_list_covers_the_reads(self):
    hw = """HARDWARED_PARAM_READS = ("HasAcceptedTerms", "CompletedTrainingVersionSP")
def hardware_thread():
  params = ParamsWorker(HARDWARED_PARAM_READS)
  ok = params.get("HasAcceptedTerms")
  done = params.get("CompletedTrainingVersionSP")
"""
    with tempfile.TemporaryDirectory() as d:
      t = _mini_tree(Path(d), ["HyundaiFca11X"], _IFACE_OK, _READER_OK)
      hwd = t / "openpilot" / "system" / "hardware"
      hwd.mkdir(parents=True)
      (hwd / "hardwared.py").write_text(hw, encoding="utf-8")
      rc, out = _run(t, t)
      self.assertEqual(0, rc, out)
      self.assertIn("ok   wrapper-lint: 1 ParamsWorker module(s)", out)

  def test_wrapper_lint_refuses_a_list_it_cannot_resolve(self):
    """The guard must fail CLOSED on a construction whose allow-list it cannot read (computed list, function arg)."""
    hw = """def hardware_thread(keys):
  params = ParamsWorker(get_keys(keys))
  ok = params.get("HasAcceptedTerms")
"""
    with tempfile.TemporaryDirectory() as d:
      t = _mini_tree(Path(d), ["HyundaiFca11X"], _IFACE_OK, _READER_OK)
      hwd = t / "openpilot" / "system" / "hardware"
      hwd.mkdir(parents=True)
      (hwd / "hardwared.py").write_text(hw, encoding="utf-8")
      rc, out = _run(t, t)
      self.assertEqual(1, rc, out)
      self.assertIn("FAIL wrapper-lint", out)
      self.assertIn("cannot verify its ParamsWorker allow-list", out)

  def test_wrapper_lint_cannot_go_blind_on_a_tree_without_the_module(self):
    """Vacuity guard: a tree with zero ParamsWorker modules prints skip, never an ok line; the repo-tree test asserts
    this lint RUNS on the real tree so the guard cannot go quiet by accident."""
    with tempfile.TemporaryDirectory() as d:
      t = _mini_tree(Path(d), ["HyundaiFca11X"], _IFACE_OK, _READER_OK)
      rc, out = _run(t, t)
      self.assertEqual(0, rc, out)
      self.assertIn("skip wrapper-lint: found 0 ParamsWorker module(s)", out)
      self.assertNotIn("ok   wrapper-lint", out)

  def test_repo_tree_wrapper_lint_runs_and_passes(self):
    rc, out = _run(REPO, _opendbc_root())
    self.assertEqual(0, rc, out)
    self.assertNotIn("skip wrapper-lint", out)
    self.assertIn("ok   wrapper-lint: 1 ParamsWorker module(s)", out)
    self.assertIn("openpilot/system/hardware/hardwared.py", out)

  def test_wrapper_lint_catches_a_probe_missing_from_the_probes_dict(self):
    hw = """HARDWARED_PARAM_READS = ("HasAcceptedTerms",)
def hardware_thread():
  params = ParamsWorker(HARDWARED_PARAM_READS, probes={"a": lambda: True})
  x = params.probe("b")
"""
    with tempfile.TemporaryDirectory() as d:
      t = _mini_tree(Path(d), ["HyundaiFca11X"], _IFACE_OK, _READER_OK)
      hwd = t / "openpilot" / "system" / "hardware"
      hwd.mkdir(parents=True)
      (hwd / "hardwared.py").write_text(hw, encoding="utf-8")
      rc, out = _run(t, t)
      self.assertEqual(1, rc, out)
      self.assertIn("FAIL wrapper-lint", out)
      self.assertIn("params.probe('b')", out)

  def test_wrapper_lint_catches_a_borrowed_reader_key(self):
    hw = """HARDWARED_PARAM_READS = ("HasAcceptedTerms",)
def hardware_thread():
  params = ParamsWorker(HARDWARED_PARAM_READS)
  x = params.get("HasAcceptedTerms")
"""
    pm = """class PowerMonitoring:
  def __init__(self, params=None):
    self.params = params
  def should_shutdown(self):
    return self.params.get_bool("NotInHardwaredList")
"""
    with tempfile.TemporaryDirectory() as d:
      t = _mini_tree(Path(d), ["HyundaiFca11X"], _IFACE_OK, _READER_OK)
      hwd = t / "openpilot" / "system" / "hardware"
      hwd.mkdir(parents=True)
      (hwd / "hardwared.py").write_text(hw, encoding="utf-8")
      (hwd / "power_monitoring.py").write_text(pm, encoding="utf-8")
      rc, out = _run(t, t)
      self.assertEqual(1, rc, out)
      self.assertIn("FAIL wrapper-lint borrowed", out)
      self.assertIn("NotInHardwaredList", out)

  def test_cli_exit_codes(self):
    with tempfile.TemporaryDirectory() as d:
      self.assertEqual(2, CPR.main(["--tree", d]))


if __name__ == "__main__":
  unittest.main()
