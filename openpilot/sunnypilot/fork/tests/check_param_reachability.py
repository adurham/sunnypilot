#!/usr/bin/env python3
"""
check_param_reachability.py -- static guard: every fork feature flag the car code READS must be REACHABLE on the car.

Why this exists
---------------
Patch 0041/0043 gated the FCA11 brake-shaping law on ``CP_SP.fca11AffineGain`` (param ``HyundaiFca11AffineGain``), but
(1) the key was never registered in ``openpilot/common/params_keys.h`` -- ``Params().put_bool`` raised UnknownKeyName on
the compiled registry -- and (2) nothing ever ASSIGNED ``CP_SP.fca11AffineGain``; the car code only READ it.  The sim
turned the law on through an env override (``FCA11_AFFINE``), which hid both gaps, and four reviews of the car-layer
Python never looked at the superproject wiring.  Same defect class as the 0041 capnp crash-loop (check_capnp_parity.py)
and the 0018 HyundaiFca11Brake plumbing fix.  Fixed by patch 0044; this check makes the class mechanical (Fable Ruling 2
(4)).  It runs in sync-upstream next to the capnp parity guard, on the prebuilt tree, before anything is committed.

What it checks (production code only -- ``tests/`` dirs and ``test_*.py`` are skipped)
--------------------------------------------------------------------------------------
(a) KEY LINT.  Every param key read or written with a string literal (or a same-function / module-level string
    constant) through ``params_dict[...]`` / ``params_dict.get(...)``, ``<params>.get*/put*/remove/check_key(...)`` on a
    params-like receiver (source text contains "params", or a name bound to ``Params(...)`` in the same function), or a
    UI ``param="..."`` keyword, under opendbc/sunnypilot, openpilot/sunnypilot and openpilot/selfdrive/ui/sunnypilot.
    FORK-OWNED keys (prefixes in FORK_KEY_PREFIXES) MUST be registered in params_keys.h.  Other keys: report-only.
    (The pytest twin, test_param_reachability.py, additionally asserts each fork key is accepted by the REAL compiled
    libparams via check_key.)
(b) WRITER LINT.  Every ``CarParamsSP`` dataclass field (opendbc/car/structs.py) that production code READS
    (``<CP_SP-like>.<field>`` in a load context, or ``getattr(<CP_SP-like>, "<field>")``) must have >= 1 WRITER: an
    assignment / augmented assignment to ``<CP_SP-like or ret>.<field>`` or a ``CarParamsSP(<field>=...)`` kwarg in a
    writer file (opendbc/sunnypilot/car/**/interfaces.py, opendbc/car/**/interface.py, openpilot/sunnypilot/selfdrive/
    car/**).  Intentionally default-only fields go in WRITER_ALLOWLIST with a reason.
(c) ENV-OVERRIDE BAN.  No ``os.environ`` / ``os.getenv`` read of an ``FCA11_*`` name in production code, except the
    operational directories in ENV_ALLOWLIST and the named refusal guard in ENV_GUARD_ALLOWLIST.
(e) WRAPPER-REGISTRY LINT.  A module that reads params through ``ParamsWorker(<allow-list>)`` (hardwared does, via
    ``HARDWARED_PARAM_READS``) raises ``KeyError: param <K> not registered with ParamsWorker`` on the FIRST read of a
    key missing from that fork-owned list.  An upstream sync that adds ``params.get("<K>")`` inside such a module
    merges cleanly (the list is fork-only text, no conflict) and the daemon dies on its first loop with no crash log:
    2026-12-28, ``CompletedTrainingVersionSP`` killed ``hardware_thread``, ``deviceState`` went silent and the car sat
    on the main screen with ``IsOffroad=1`` for a whole drive.  Every string-literal key read through a ``ParamsWorker``
    variable must be in the read list passed to its constructor (literal, or a module-level tuple/list constant).

Usage
-----
    python check_param_reachability.py --tree <repo-or-prebuilt-tree-root> [--opendbc <dir containing opendbc/>]
--opendbc defaults to <tree>/opendbc_repo, then <tree> (a flattened prebuilt tree keeps opendbc under opendbc_repo/).
Exit 0 = OK, 1 = violation(s) (listed), 2 = usage/IO error.  Stdlib only -- runs in CI, on the Mac, and on the device.
"""
from __future__ import annotations

import argparse
import ast
import os
import re
import sys

# Keys whose names start with one of these are FORK-OWNED: they must be in params_keys.h. Extensible.
FORK_KEY_PREFIXES = ("HyundaiFca11", "HyundaiGasInterceptor", "DriveModePersonality",
                     "HyundaiLongitudinalMode",  # 0046: the master selector; not under any Hyundai* prefix used here
                     "HyundaiFca11Shaping",      # 0046: named explicitly even though HyundaiFca11 covers it
                     "StopApproachCommit",   # 17c lane C: a whole key, not a prefix; without this the compiled-libparams guard
                                             #          never checks it and a stale libparams_c.so would silently disable the feature
                     "MinGapBrakeFloor",     # 2026-11-19: low-speed minimum-gap brake floor (fork/min_gap_floor.py) - a whole
                                             #          key outside every prefix; a stale libparams_c.so must fail this guard
                     "AdaptiveFollowDistance",  # same class of miss (a fork key outside every Hyundai* prefix), covered now
                     "ConfidenceMeter",      # 3X confidence dot (2026-11-20): a whole key outside every prefix. The UI
                                             #          builds Settings > Display at startup and reads it there, so a
                                             #          stale libparams_c.so raises UnknownKeyName and the UI cannot start;
                                             #          naming it puts it under the compiled-libparams guard
                     "HyundaiPedalDeliveryLaw",  # 17c delivery: inside Hyundai*, but named so a prefix edit cannot drop it
                     "HyundaiGasRiseLag",  # 0042-Z rise-lag: named for the same reason (a fork key that must stay registered)
                     "HyundaiPedalHoldFit")  # 0047 hold-fit: same reason (inside the pedal family, but named so a prefix edit cannot drop it)

# CarParamsSP fields that are read but intentionally never written by the fork's wiring. Keep minimal; reason each.
WRITER_ALLOWLIST: dict[str, str] = {}

# FCA11_* env names that are OPERATIONAL DIRECTORIES (where to write logs / read the cal plan), not feature flags.
ENV_ALLOWLIST = {
  "FCA11_LOG_DIR": "operational dir: the per-episode logger output dir ('0' disables I/O in tests); not a behaviour flag",
  "FCA11_CAL_DIR": ("operational dir: the cal-plan dir ('0' disables the sequencer in tests); the cal mode itself is " +
                    "file-gated under the HyundaiFca11Brake kill switch; not a behaviour flag"),
  "FCA11_VALIDITY_CSV": ("operational input path of the OFFLINE cal-runner CLI (fork/fca11_cal_runner.py --status): where " +
                         "the rep-validity analysis CSV lives; not in the actuation path, not a behaviour flag"),
}
# (file suffix, function) -> {env name: reason}: a read whose ONLY purpose is to REFUSE a removed override.
ENV_GUARD_ALLOWLIST = {
  ("opendbc/sunnypilot/car/hyundai/fca11_long.py", "_refuse_affine_env"): {
    "FCA11_AFFINE": "refusal guard (0044): raises RuntimeError when the removed override is set; never enables anything",
  },
}

PARAM_METHODS = {"get", "get_bool", "put", "put_bool", "put_nonblocking", "put_bool_nonblocking", "remove", "check_key",
                 "get_default_value", "get_type"}
CP_SP_RE = re.compile(r"(?i)\bcp_?sp\b|carparamssp")
SKIP_DIRS = {"tests", "test", "__pycache__", ".git", "node_modules"}

KEY_SCAN = ("opendbc/sunnypilot", "openpilot/sunnypilot", "openpilot/selfdrive/ui/sunnypilot")
READ_SCAN = ("opendbc/sunnypilot", "opendbc/car", "openpilot/sunnypilot", "openpilot/selfdrive")
WRITER_GLOBS = (re.compile(r"^opendbc/sunnypilot/car/(.+/)?interfaces\.py$"),
                re.compile(r"^opendbc/car/(.+/)?interface\.py$"),
                re.compile(r"^openpilot/sunnypilot/selfdrive/car/.+\.py$"))


def _is_cp_sp(node) -> bool:
  """a CarParamsSP-like expression: a name/attribute whose LAST component is CP_SP / cp_sp / *CarParamsSP*."""
  last = _src(node).split(".")[-1]
  return bool(CP_SP_RE.fullmatch(last) or re.fullmatch(r"(?i)\w*carparamssp\w*", last))


def registry_keys(text: str) -> set[str]:
  return set(re.findall(r'^\s*\{"([A-Za-z0-9_]+)",\s*\{', text, re.M))


def dataclass_fields(text: str, cls: str):
  m = re.search(rf"(?ms)^class {re.escape(cls)}:\n(.*?)(?=^@|^class |\Z)", text)
  if not m:
    return None
  return set(re.findall(r"(?m)^  ([A-Za-z_][A-Za-z0-9_]*):", m.group(1)))


def _src(node) -> str:
  try:
    return ast.unparse(node)
  except Exception:
    return ""


def _is_test_path(rel: str) -> bool:
  parts = rel.split("/")
  return any(p in SKIP_DIRS for p in parts[:-1]) or parts[-1].startswith("test_") or parts[-1] == "conftest.py"


def _str_assigns(body) -> dict[str, str]:
  """name -> string constant, for simple `NAME = "literal"` assignments inside a function body."""
  out = {}
  for n in ast.walk(ast.Module(body=body, type_ignores=[])):
    if isinstance(n, ast.Assign) and isinstance(n.value, ast.Constant) and isinstance(n.value.value, str):
      for t in n.targets:
        if isinstance(t, ast.Name):
          out[t.id] = n.value.value
  return out


def _params_names(body) -> set[str]:
  """names bound to `Params(...)` inside a function body (so `p = Params(); p.get_bool("K")` is seen)."""
  out = set()
  for n in ast.walk(ast.Module(body=body, type_ignores=[])):
    if isinstance(n, ast.Assign) and isinstance(n.value, ast.Call) and _src(n.value.func).split(".")[-1] == "Params":
      for t in n.targets:
        if isinstance(t, ast.Name):
          out.add(t.id)
  return out


def _func_of(tree):
  """map id(node) -> innermost enclosing FunctionDef (or None)."""
  owner = {}

  def walk(node, fn):
    for ch in ast.iter_child_nodes(node):
      f = ch if isinstance(ch, (ast.FunctionDef, ast.AsyncFunctionDef)) else fn
      owner[id(ch)] = f
      walk(ch, f)
  walk(tree, None)
  return owner


def _module_consts(tree) -> dict[str, str]:
  out = {}
  for n in tree.body:
    if isinstance(n, ast.Assign) and isinstance(n.value, ast.Constant) and isinstance(n.value.value, str):
      for t in n.targets:
        if isinstance(t, ast.Name):
          out[t.id] = n.value.value
  return out


def _resolve(node, local: dict[str, str], module: dict[str, str]):
  if isinstance(node, ast.Constant) and isinstance(node.value, str):
    return node.value
  if isinstance(node, ast.Name):
    return local.get(node.id, module.get(node.id))
  return None


def scan_file(rel: str, path: str):
  """-> (key_uses[(key, rel, line, how)], cp_reads[(field, rel, line)], cp_writes[(field, rel, line)],
          env_reads[(name, rel, line, func)])"""
  with open(path, encoding="utf-8") as fh:
    text = fh.read()
  try:
    tree = ast.parse(text, filename=path)
  except SyntaxError as e:
    raise SystemExit(f"ERROR: cannot parse {rel}: {e}") from e
  owner = _func_of(tree)
  module = _module_consts(tree)
  fn_cache: dict[int, tuple[dict[str, str], set[str]]] = {}

  def scope(node):
    fn = owner.get(id(node))
    if fn is None:
      return {}, set()
    if id(fn) not in fn_cache:
      fn_cache[id(fn)] = (_str_assigns(fn.body), _params_names(fn.body))
    return fn_cache[id(fn)]

  keys, reads, writes, envs = [], [], [], []
  for n in ast.walk(tree):
    # ---- (a) key uses ----
    if isinstance(n, ast.Subscript) and isinstance(n.value, ast.Name) and n.value.id == "params_dict":
      local, _ = scope(n)
      k = _resolve(n.slice, local, module)
      if k:
        keys.append((k, rel, n.lineno, "params_dict[...]"))
    if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute):
      local, pnames = scope(n)
      recv = n.func.value
      recv_src = _src(recv)
      if recv_src == "params_dict" and n.func.attr == "get" and n.args:
        k = _resolve(n.args[0], local, module)
        if k:
          keys.append((k, rel, n.lineno, "params_dict.get"))
      elif n.func.attr in PARAM_METHODS and n.args and (
          ("params" in recv_src.lower() and recv_src != "params_dict") or
          (isinstance(recv, ast.Name) and recv.id in pnames) or
          (isinstance(recv, ast.Call) and _src(recv.func).split(".")[-1] == "Params")):
        k = _resolve(n.args[0], local, module)
        if k:
          keys.append((k, rel, n.lineno, f"{recv_src}.{n.func.attr}"))
    if isinstance(n, ast.Call):
      for kw in n.keywords:
        if kw.arg == "param":
          local, _ = scope(n)
          k = _resolve(kw.value, local, module)
          if k:
            keys.append((k, rel, n.lineno, "param="))
    # ---- (b) CarParamsSP reads / writes ----
    if isinstance(n, ast.Attribute) and _is_cp_sp(n.value) and isinstance(n.ctx, ast.Load):
      reads.append((n.attr, rel, n.lineno))
    if isinstance(n, ast.Call) and _src(n.func) == "getattr" and len(n.args) >= 2 and CP_SP_RE.search(_src(n.args[0])):
      local, _ = scope(n)
      f = _resolve(n.args[1], local, module)
      if f:
        reads.append((f, rel, n.lineno))
    targets = []
    if isinstance(n, ast.Assign):
      targets = n.targets
    elif isinstance(n, (ast.AugAssign, ast.AnnAssign)):
      targets = [n.target]
    for t in targets:
      # the field is the attribute directly on the CP_SP-like base; nested sub-struct writes
      # (CP_SP.neuralNetworkLateralControl.model.path = ...) count as writes of the top-level field.
      while isinstance(t, ast.Attribute) and isinstance(t.value, ast.Attribute) and not _is_cp_sp(t.value):
        t = t.value
      if isinstance(t, ast.Attribute) and (_is_cp_sp(t.value) or _src(t.value) == "ret"):
        writes.append((t.attr, rel, n.lineno))
    if isinstance(n, ast.Call) and _src(n.func).split(".")[-1] == "CarParamsSP":
      for kw in n.keywords:
        if kw.arg:
          writes.append((kw.arg, rel, n.lineno))
    # ---- (c) env reads ----
    name = None
    if isinstance(n, ast.Call):
      fs = _src(n.func)
      if fs in ("os.environ.get", "os.getenv", "environ.get", "getenv", "os.environ.pop", "os.environ.setdefault") and n.args:
        local, _ = scope(n)
        name = _resolve(n.args[0], local, module)
    elif isinstance(n, ast.Subscript) and _src(n.value) in ("os.environ", "environ"):
      local, _ = scope(n)
      name = _resolve(n.slice, local, module)
    elif isinstance(n, ast.Compare) and len(n.comparators) == 1 and _src(n.comparators[0]) in ("os.environ", "environ") \
        and isinstance(n.ops[0], (ast.In, ast.NotIn)):
      local, _ = scope(n)
      name = _resolve(n.left, local, module)
    if name and name.startswith("FCA11_"):
      fn = owner.get(id(n))
      envs.append((name, rel, n.lineno, fn.name if fn is not None else "<module>"))
  return keys, reads, writes, envs


def run(tree: str, opendbc: str | None = None, verbose: bool = False) -> int:
  tree = os.path.abspath(tree)
  reg_path = os.path.join(tree, "openpilot", "common", "params_keys.h")
  if not os.path.isfile(reg_path):
    print(f"ERROR: missing {reg_path}")
    return 2
  if opendbc is None:
    opendbc = next((c for c in (os.path.join(tree, "opendbc_repo"), tree) if os.path.isfile(os.path.join(c, "opendbc", "car", "structs.py"))), None)
  if opendbc is None or not os.path.isfile(os.path.join(opendbc, "opendbc", "car", "structs.py")):
    print(f"ERROR: no opendbc/car/structs.py under {opendbc or tree} (pass --opendbc)")
    return 2
  opendbc = os.path.abspath(opendbc)
  with open(reg_path, encoding="utf-8") as fh:
    registry = registry_keys(fh.read())
  with open(os.path.join(opendbc, "opendbc", "car", "structs.py"), encoding="utf-8") as fh:
    sp_fields = dataclass_fields(fh.read(), "CarParamsSP")
  if not registry or not sp_fields:
    print(f"ERROR: could not parse the registry ({len(registry)} keys) or CarParamsSP ({sp_fields})")
    return 2

  files = []
  for scan in (KEY_SCAN, READ_SCAN):
    for s in scan:
      root = opendbc if s.startswith("opendbc/") else tree
      base = os.path.join(root, s)
      if not os.path.isdir(base):
        continue
      for d, dirs, fs in os.walk(base):
        dirs[:] = sorted(x for x in dirs if x not in SKIP_DIRS)
        for f in sorted(fs):
          if f.endswith(".py"):
            ap = os.path.join(d, f)
            rel = os.path.relpath(ap, root).replace(os.sep, "/")
            if not _is_test_path(rel):
              files.append((rel, ap))
  files = sorted(set(files))

  keys, reads, writes, envs = [], [], [], []
  for rel, ap in files:
    k, r, w, e = scan_file(rel, ap)
    if any(rel.startswith(s + "/") for s in KEY_SCAN):
      keys += k
      envs += e
    if any(rel.startswith(s + "/") for s in READ_SCAN):
      reads += r
    if any(g.match(rel) for g in WRITER_GLOBS):
      writes += w
  rc = 0

  # (a) key lint
  fork_keys = sorted({k for k, *_ in keys if k.startswith(FORK_KEY_PREFIXES)})
  missing = sorted({k for k in fork_keys if k not in registry})
  other_unknown = sorted({k for k, *_ in keys if not k.startswith(FORK_KEY_PREFIXES) and k not in registry})
  for k in missing:
    rc = 1
    where = ", ".join(f"{r}:{ln} ({how})" for kk, r, ln, how in keys if kk == k)
    print(f"FAIL key-lint: fork key {k!r} is used but NOT registered in openpilot/common/params_keys.h -- {where}")
  print(f"{'ok  ' if not missing else 'FAIL'} key-lint: {len(fork_keys)} fork-owned key(s) used, {len(missing)} unregistered: {fork_keys}")
  if other_unknown:
    print(f"info key-lint (report-only, non-fork): {len(other_unknown)} key literal(s) not in params_keys.h: {other_unknown}")

  # (b) writer lint
  read_fields = sorted({f for f, *_ in reads if f in sp_fields})
  written = {f for f, *_ in writes}
  unwritten = [f for f in read_fields if f not in written and f not in WRITER_ALLOWLIST]
  for f in unwritten:
    rc = 1
    where = ", ".join(f"{r}:{ln}" for ff, r, ln in reads if ff == f)
    print(f"FAIL writer-lint: CarParamsSP.{f} is READ but has NO WRITER in setup_interfaces / brand interfaces -- read at {where}")
  tag = "ok  " if not unwritten else "FAIL"
  print(f"{tag} writer-lint: {len(read_fields)} CarParamsSP field(s) read {read_fields}; unwritten (not allowlisted): {unwritten}")
  if verbose:
    for f in read_fields:
      print(f"     {f}: writers {sorted({f'{r}:{ln}' for ff, r, ln in writes if ff == f})}")

  # (c) env-override ban
  bad = []
  for name, rel, ln, fn in envs:
    if name in ENV_ALLOWLIST:
      continue
    guard = next((v for (suffix, gfn), v in ENV_GUARD_ALLOWLIST.items() if rel.endswith(suffix) and gfn == fn), {})
    if name in guard:
      continue
    bad.append((name, rel, ln, fn))
  for name, rel, ln, fn in bad:
    rc = 1
    print(f"FAIL env-ban: production code reads FCA11 feature-flag env {name!r} at {rel}:{ln} (in {fn}) -- " +
          "feature flags must come from a registered param via setup_interfaces, never os.environ")
  allowed = sorted({n for n, *_ in envs if n in ENV_ALLOWLIST})
  guarded = sorted({e[0] for e in envs if e not in bad and e[0] not in ENV_ALLOWLIST})
  tag = "ok  " if not bad else "FAIL"
  print(f"{tag} env-ban: {len(envs)} FCA11_* env read(s), {len(bad)} banned; allowlisted: {allowed} + guards {guarded}")

  # (d) FEED LINT (0039). The writer lint above asks whether a CarParamsSP field is ASSIGNED somewhere; it cannot see that
  # the branch assigning it is gated on a param key that card.py never puts in the list feeding setup_interfaces. That is
  # exactly how the stop-hold clutch lane shipped dead: opendbc read HyundaiFca11StopHoldClutch, initialize_params() never
  # fed it, params_dict.get() was None, the field stayed False and the pair was sent on 0 of 399 hold frames on route 195
  # while every logged input was satisfied. So: every param key opendbc's setup_interfaces READS out of params_dict must be
  # one of the keys the runtime FEEDS into it.
  rc = _feed_lint(rc, tree, opendbc, registry)

  # (e) wrapper-registry lint
  rc = _wrapper_lint(rc, tree)
  print(f"scanned {len(files)} production file(s); registry {len(registry)} keys; CarParamsSP {len(sp_fields)} fields")
  return rc


WRAPPER_READ_ATTRS = ("get", "get_bool")


def _str_seq(node) -> set[str] | None:
  """A tuple/list/set of string constants, or None if the node is anything else."""
  if not isinstance(node, (ast.Tuple, ast.List, ast.Set)):
    return None
  out: set[str] = set()
  for el in node.elts:
    if not (isinstance(el, ast.Constant) and isinstance(el.value, str)):
      return None
    out.add(el.value)
  return out


def wrapper_registry_gaps(rel: str, path: str):
  """(read_list, read_keys, probe_list, probe_keys, unresolved) for the ParamsWorker constructions in one file, or None.

  read_list: union of the allow-lists passed to ParamsWorker(...); read_keys: every string-literal key read through a
  variable bound to such a construction (``<var>.get("<K>")`` / ``<var>.get_bool("<K>")``); probe_list: keys of the
  ``probes={...}`` dict literal; probe_keys: literal names passed to ``<var>.probe("<K>")``; unresolved: one message per
  construction whose allow-list (or probe dict) is not a literal or module-level constant (the guard cannot verify it).
  """
  try:
    with open(path, "rb") as fh:
      data = fh.read()
  except OSError as e:
    return set(), set(), set(), set(), [f"cannot read: {e}"]
  if b"ParamsWorker" not in data:
    return None
  try:
    src = data.decode("utf-8")
  except UnicodeDecodeError as e:
    return set(), set(), set(), set(), [f"cannot decode as utf-8: {e}"]
  try:
    tree = ast.parse(src)
  except SyntaxError as e:
    return set(), set(), set(), set(), [f"parse error: {e}"]

  consts: dict[str, set[str]] = {}
  for node in tree.body:
    if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
      seq = _str_seq(node.value)
      if seq is not None:
        consts[node.targets[0].id] = seq

  read_list: set[str] = set()
  probe_list: set[str] = set()
  vars_: set[str] = set()
  unresolved: list[str] = []
  calls = []
  for node in ast.walk(tree):
    if isinstance(node, ast.Call):
      fn = node.func
      name = fn.id if isinstance(fn, ast.Name) else (fn.attr if isinstance(fn, ast.Attribute) else None)
      if name == "ParamsWorker":
        calls.append(node)
  if not calls:
    return None
  # variable names bound to a ParamsWorker(...) call
  for node in ast.walk(tree):
    if isinstance(node, (ast.Assign, ast.AnnAssign)):
      val = node.value
      if isinstance(val, ast.Call) and id(val) in {id(c) for c in calls}:
        targets = node.targets if isinstance(node, ast.Assign) else [node.target]
        for t in targets:
          if isinstance(t, ast.Name):
            vars_.add(t.id)
  for call in calls:
    probes = next((kw.value for kw in call.keywords if kw.arg == "probes"), None)
    if probes is not None:
      if isinstance(probes, ast.Dict) and all(isinstance(k, ast.Constant) and isinstance(k.value, str) for k in probes.keys):
        probe_list |= {k.value for k in probes.keys}
      else:
        unresolved.append(f"line {call.lineno}: probes= is not a dict literal with string keys")
    spec = call.args[0] if call.args else next((kw.value for kw in call.keywords if kw.arg == "read_keys"), None)
    if spec is None:
      unresolved.append(f"line {call.lineno}: ParamsWorker(...) has no read_keys argument")
      continue
    seq = _str_seq(spec)
    if seq is None and isinstance(spec, ast.Name):
      seq = consts.get(spec.id)
    if seq is None:
      unresolved.append(f"line {call.lineno}: read list {ast.unparse(spec)} is not a literal/module-constant string sequence")
      continue
    read_list |= seq

  read_keys: set[str] = set()
  for node in ast.walk(tree):
    if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Attribute):
      continue
    if node.func.attr not in WRAPPER_READ_ATTRS or not isinstance(node.func.value, ast.Name):
      continue
    if node.func.value.id not in vars_:
      continue
    if node.args and isinstance(node.args[0], ast.Constant) and isinstance(node.args[0].value, str):
      read_keys.add(node.args[0].value)

  probe_keys: set[str] = set()
  for node in ast.walk(tree):
    if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Attribute):
      continue
    if node.func.attr != "probe" or not isinstance(node.func.value, ast.Name):
      continue
    if node.func.value.id not in vars_:
      continue
    if node.args and isinstance(node.args[0], ast.Constant) and isinstance(node.args[0].value, str):
      probe_keys.add(node.args[0].value)
  return read_list, read_keys, probe_list, probe_keys, unresolved


# review 2026-12-28 (task-1 finding 1): files that BORROW hardwared's ParamsWorker (hardwared passes it in) - their
# literal .get/get_bool reads must also be covered by a wrapper's read list, or the guard is blind to them.
BORROWED_WORKER_READERS = (
  "openpilot/system/hardware/power_monitoring.py",
  "openpilot/sunnypilot/selfdrive/selfdrived/stall_hardening.py",
)


def borrowed_worker_reads(rel: str, path: str):
  """(string-literal keys read via a params-like receiver (params / self.params / self._params), errors) for one file."""
  try:
    with open(path, "rb") as fh:
      data = fh.read()
  except OSError as e:
    return set(), [f"cannot read: {e}"]
  if b"params" not in data:
    return set(), []
  try:
    tree = ast.parse(data.decode("utf-8"))
  except (UnicodeDecodeError, SyntaxError) as e:
    return set(), [f"cannot parse: {e}"]

  def receiver_is_params(node) -> bool:
    if isinstance(node, ast.Name):
      return node.id in ("params", "_params")
    return isinstance(node, ast.Attribute) and node.attr in ("params", "_params")

  keys: set[str] = set()
  for node in ast.walk(tree):
    if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Attribute):
      continue
    if node.func.attr not in WRAPPER_READ_ATTRS or not receiver_is_params(node.func.value):
      continue
    if node.args and isinstance(node.args[0], ast.Constant) and isinstance(node.args[0].value, str):
      keys.add(node.args[0].value)
  return keys, []


def _wrapper_lint(rc: int, tree: str) -> int:
  """(e) WRAPPER-REGISTRY LINT: every literal param key read through a ParamsWorker must be in its allow-list."""
  root = os.path.join(tree, "openpilot")
  if not os.path.isdir(root):
    print(f"ERROR wrapper-lint: missing {root}")
    return 2
  bad = False
  modules: list[str] = []
  n_reads = 0
  read_list_all: set[str] = set()
  for d, dirs, fs in os.walk(root):
    dirs[:] = sorted(x for x in dirs if x not in SKIP_DIRS)
    for f in sorted(fs):
      if not f.endswith(".py"):
        continue
      ap = os.path.join(d, f)
      rel = os.path.relpath(ap, tree).replace(os.sep, "/")
      if _is_test_path(rel):
        continue
      res = wrapper_registry_gaps(rel, ap)
      if res is None:
        continue
      read_list, read_keys, probe_list, probe_keys, unresolved = res
      modules.append(rel)
      n_reads += len(read_keys)
      read_list_all |= read_list
      for msg in unresolved:
        bad = True
        rc = 1
        print(f"FAIL wrapper-lint: {rel}: {msg} -- cannot verify its ParamsWorker allow-list")
      for k in sorted(read_keys - read_list):
        bad = True
        rc = 1
        print(f"FAIL wrapper-lint: {rel} reads param {k!r} via ParamsWorker but it is not in its read_keys list")
        print(f"     KeyError 'param {k} not registered with ParamsWorker' kills the daemon on its FIRST loop")
      for k in sorted(probe_keys - probe_list):
        bad = True
        rc = 1
        print(f"FAIL wrapper-lint: {rel} calls params.probe({k!r}) but probes= has no such key")
        print("     KeyError in ParamsWorker.probe kills the daemon on the frame it reads the probe")
  if not modules:
    # A minimal fixture tree has no ParamsWorker module. Say so - never print an ok line; the repo-tree test asserts
    # this lint RUNS on the real tree, so the guard cannot go quiet by accident.
    print("skip wrapper-lint: found 0 ParamsWorker module(s) under openpilot/")
    return rc
  if n_reads == 0:
    print("FAIL wrapper-lint: found 0 literal param reads through a ParamsWorker -- the scanner cannot see the reads")
    return 1
  n_borrowed = 0
  for rel in BORROWED_WORKER_READERS:
    ap = os.path.join(tree, rel)
    if not os.path.isfile(ap):
      continue
    keys, errs = borrowed_worker_reads(rel, ap)
    n_borrowed += len(keys)
    for msg in errs:
      bad = True
      rc = 1
      print(f"FAIL wrapper-lint borrowed: {rel}: {msg}")
    for k in sorted(keys - read_list_all):
      bad = True
      rc = 1
      head = f"FAIL wrapper-lint borrowed: {rel} reads param {k!r} through the borrowed ParamsWorker but no wrapper read "
      print(head + "list covers it -- add it to HARDWARED_PARAM_READS")
  tag = "ok  " if not bad else "FAIL"
  print(f"{tag} wrapper-lint: {len(modules)} ParamsWorker module(s) {modules}, {n_reads} literal read key(s), {n_borrowed} borrowed-read key(s)")
  return rc


PARAM_READ_RE = re.compile(r'params_dict\.get\(\s*"([A-Za-z0-9_]+)"')
PARAM_FEED_RE = re.compile(r'params_list\.append\(\{\s*"([A-Za-z0-9_]+)"')
PARAM_KEYLIST_RE = re.compile(r'^\s*"([A-Za-z0-9_]+)",\s*$', re.MULTILINE)


def _feed_lint(rc: int, tree: str, opendbc: str, registry: set[str]) -> int:
  """(d) FEED LINT: `initialize_params()` (the ONLY feed for opendbc setup_interfaces) must put every key that
  setup_interfaces reads out of params_dict into the list. A key that is read but not fed makes its branch unreachable on
  the car, silently (default-Off), for the whole ignition - the 0034-0039 stop-hold defect and the 0044 shaping defect."""
  feed_path = os.path.join(tree, "openpilot", "sunnypilot", "selfdrive", "car", "interfaces.py")
  read_path = os.path.join(opendbc, "opendbc", "sunnypilot", "car", "interfaces.py")
  if not os.path.isfile(read_path):
    print(f"ERROR feed-lint: missing {read_path}")
    return 2
  if not os.path.isfile(feed_path):
    # A minimal fixture tree (the guard's own unit tests) has no superproject initialize_params. Say so - never silently
    # pass, and never fail a tree that this check does not apply to. The repo-tree test asserts this lint RUNS.
    print(f"skip feed-lint: no initialize_params at {feed_path}")
    return rc

  with open(read_path, encoding="utf-8") as fh:
    read_src = fh.read()
  with open(feed_path, encoding="utf-8") as fh:
    feed_src = fh.read()

  read, missing = _feed_gaps(read_src, feed_src, registry)
  for k in missing:
    lines = [i + 1 for i, ln in enumerate(read_src.splitlines()) if f'params_dict.get("{k}")' in ln]
    print(f"FAIL feed-lint: opendbc setup_interfaces READS params key {k!r} from params_dict at "
          f"opendbc/sunnypilot/car/interfaces.py:{lines}, but initialize_params() never feeds it -- its branch is "
          f"unreachable on the car (default OFF for the whole ignition)")
  tag = "ok  " if not missing else "FAIL"
  print(f"{tag} feed-lint: {len(read)} param key(s) read out of params_dict; not fed by initialize_params(): {missing}")
  return 1 if missing else rc


def _feed_gaps(read_src: str, feed_src: str, registry: set[str]) -> tuple[set[str], list[str]]:
  """The pure half of the feed lint: (keys read out of params_dict, those not fed into it). Fed = a
  `params_list.append({"KEY": ...})` literal or a `"KEY",` entry of the base `keys.extend([...])` list."""
  read = {k for k in PARAM_READ_RE.findall(read_src) if k in registry}
  fed = set(PARAM_FEED_RE.findall(feed_src)) | {k for k in PARAM_KEYLIST_RE.findall(feed_src) if k in registry}
  return read, sorted(read - fed)


def main(argv=None):
  ap = argparse.ArgumentParser(description="fork param reachability guard (key lint, CarParamsSP writer lint, FCA11 env ban)")
  ap.add_argument("--tree", required=True, help="repo or prebuilt-tree root (has openpilot/common/params_keys.h)")
  ap.add_argument("--opendbc", default=None, help="dir containing opendbc/ (default: <tree>/opendbc_repo, then <tree>)")
  ap.add_argument("-v", "--verbose", action="store_true")
  args = ap.parse_args(argv)
  return run(args.tree, args.opendbc, args.verbose)


if __name__ == "__main__":
  sys.exit(main())
