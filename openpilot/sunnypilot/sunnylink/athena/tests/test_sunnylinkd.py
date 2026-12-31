"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import base64
import gzip
import json
import re
from pathlib import Path

from openpilot.sunnypilot import fork
from openpilot.sunnypilot.sunnylink.athena import sunnylinkd
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase

# upstream's own setting, on sunnylink's Hyundai page / no effect on how the car drives
NOT_FORK_DRIVING_KEYS = {"HyundaiLongitudinalTuning", "JetlinkChargePhone", "JetlinkProgress"}


def registered_keys() -> set[str]:
  return {k.decode() for k in Params().all_keys()}


def fork_driving_keys() -> set[str]:
  """Every key of the fork's Hyundai and Jetlink families, and the switch of every fork module (`PARAM = "..."`)."""
  switches = {key for path in Path(fork.__path__[0]).glob("*.py") for key in re.findall(r'^PARAM = "(\w+)"', path.read_text(), re.M)}
  return switches | ({k for k in registered_keys() if k.startswith(("Hyundai", "Jetlink"))} - NOT_FORK_DRIVING_KEYS)


class TestSunnylinkdMethods(OpenpilotTestCase):
  def setup_method(self):
    self.saved_params = []

    self.original_save = sunnylinkd.save_param_from_base64_encoded_string

    def mock_save_param(key, value, compression=False):
      self.saved_params.append((key, value, compression))

    sunnylinkd.save_param_from_base64_encoded_string = mock_save_param  # ty: ignore[invalid-assignment]

  def teardown_method(self):
    sunnylinkd.save_param_from_base64_encoded_string = self.original_save  # ty: ignore[invalid-assignment]

  def test_saveParams_blocked(self):
    blocked_params = {
      "GithubUsername": "attacker",
      "GithubSshKeys": "ssh-rsa attacker_key",
    }

    sunnylinkd.saveParams(blocked_params)

    assert len(self.saved_params) == 0

  def test_saveParams_allowed(self):
    allowed_params = {
      "SpeedLimitOffset": "5",
      "MyCustomParam": "123"
    }

    sunnylinkd.saveParams(allowed_params)

    # verify content
    assert len(self.saved_params) == 2
    keys_saved = [p[0] for p in self.saved_params]
    assert "SpeedLimitOffset" in keys_saved
    assert "MyCustomParam" in keys_saved

  def test_saveParams_mixed(self):
    mixed_params = {
      "GithubUsername": "attacker",
      "SpeedLimitOffset": "10"
    }

    sunnylinkd.saveParams(mixed_params)

    # should save allowed one
    assert len(self.saved_params) == 1
    assert self.saved_params[0][0] == "SpeedLimitOffset"
    assert self.saved_params[0][1] == "10"

  def test_saveParams_refuses_manager_exit_params(self):
    """fork: these three make the manager exit at once, even onroad, so a remote write must never reach them."""
    sunnylinkd.saveParams({"DoReboot": "MQ==", "DoShutdown": "MQ==", "DoUninstall": "MQ==", "SpeedLimitOffset": "5"})

    assert [p[0] for p in self.saved_params] == ["SpeedLimitOffset"]

  def test_saveParams_refuses_offroad_mode_and_upload_queue(self):
    """fork (review M6): the first ends the drive at any speed, the second makes athenad upload any file the device can read."""
    sunnylinkd.saveParams({"OffroadMode": "MQ==", "AthenadUploadQueue": "W10=", "SpeedLimitOffset": "5"})

    assert [p[0] for p in self.saved_params] == ["SpeedLimitOffset"]

  def test_saveParams_refuses_every_fork_driving_key(self):
    """fork (review M6): the list is collected, so a new driving switch fails here until it is in BLOCKED_PARAMS."""
    keys = fork_driving_keys()
    assert {"HyundaiLongitudinalMode", "NoCloseOnLead", "DriveModePersonality", "JetlinkLink"} <= keys  # the collection works

    sunnylinkd.saveParams(dict.fromkeys(keys, "MQ=="))

    assert [p[0] for p in self.saved_params] == []

  def test_saveParams_refuses_the_phone_as_big_model(self):
    """fork (G40): JetlinkLink follows the Big Model pick, so what blocks the one blocks the other, in every slot a pick can come from
    (manager's start copies the other two into the big one). The web page's own writes there, an empty slot for Default, still land."""
    phone = {"ref": "jetlink-phone", "runner": "jetlink", "minimumSelectorVersion": 21}
    impala = {**phone, "ref": "ac0f90ebba3987bd7cfb64c6d902b14d69a14dfe"}  # row 232: since then it names the model as well as the place
    slots = [k for k in registered_keys() if k.startswith("ModelManager_ActiveBundle")]
    assert len(slots) == 3

    def sent(bundle, compression):
      raw = json.dumps(bundle).encode()
      return base64.b64encode(gzip.compress(raw) if compression else raw).decode()

    for compression in (False, True):
      for bundle in (phone, {**phone, "ref": "jetlink-computer"}, {**phone, "ref": ["not a ref"]}, impala,
                     {**impala, "overrides": [{"key": "target", "value": "jetlink-phone"}]}):
        sunnylinkd.saveParams({**dict.fromkeys(slots, sent(bundle, compression)), "SpeedLimitOffset": "5"}, compression)
        assert [p[0] for p in self.saved_params] == ["SpeedLimitOffset"], bundle
        self.saved_params.clear()
      for bundle in ({}, {"ref": "ADM", "runner": "tinygrad"}, {**impala, "runner": "tinygrad"}):
        sunnylinkd.saveParams(dict.fromkeys(slots, sent(bundle, compression)), compression)
        assert sorted(p[0] for p in self.saved_params) == sorted(slots), bundle
        self.saved_params.clear()

  def test_blocked_params_are_registered(self):
    """fork: a name that is not a key (a typo, or a key params_keys.h has dropped) protects nothing."""
    assert sunnylinkd.BLOCKED_PARAMS <= registered_keys()

  def test_toggleLogUpload_survives_session_process(self):
    sunnylinkd.DISALLOW_LOG_UPLOAD.clear()
    session = sunnylinkd.fork(sunnylinkd.toggleLogUpload, False)
    session.join()
    assert sunnylinkd.DISALLOW_LOG_UPLOAD.is_set()
    sunnylinkd.DISALLOW_LOG_UPLOAD.clear()
