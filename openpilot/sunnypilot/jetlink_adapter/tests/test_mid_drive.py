"""The brake-hold mid-drive rejoin (FORK.md row 227) is replaced by the seamless
handoff (row 228). Keep a guard that the old stopgap hook does not come back."""

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot import jetlink_adapter


class TestStopgapRemoved(OpenpilotTestCase):
  def test_no_mid_drive_window_hook(self):
    cls = jetlink_adapter._adapter_class()
    self.assertFalse(any("mid_drive_window" in c.__dict__ for c in cls.__mro__))
