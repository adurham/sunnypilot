"""Who may be the phone (FORK.md row 148, review J6): the two listeners a phone's cable has, jetlinkd's and a borrower's (modeld,
a provisioning run), take a dial only from the cable's own network. Linux answers for the cable's address on every interface,
so until 2026-12-29 any machine on the car's Wi-Fi with a route to it was taken for the phone, and over the gadget's cable its
model would have driven. Real sockets: loopback's /8 stands in for two networks, 127.0.0.0/24 the cable's.
"""
import socket
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

from jetlink.comma import gadget, lending
from jetlink.transport.tcp import CABLE_ADDRESS

PHONE, WIFI = '127.0.0.2', '127.0.1.2'


class TestTheCablesListeners(unittest.TestCase):
  def setUp(self):
    with socket.socket() as s:   # a free port for the comma's end
      s.bind(('127.0.0.1', 0))
      self.address = s.getsockname()
    self.log = mock.MagicMock()
    for target, name, value in ((gadget, 'CABLE_ADDR', self.address), (gadget, 'log', self.log),
                                (lending, 'SOCKET', Path(tempfile.mkdtemp()) / 'lend.sock'), (lending, '_refused_said_at', float('-inf'))):
      p = mock.patch.object(target, name, value)
      p.start()
      self.addCleanup(p.stop)

  def dial(self, from_address: str) -> socket.socket:
    s = socket.create_connection(self.address, timeout=2, source_address=(from_address, 0))
    self.addCleanup(s.close)
    return s

  def assert_hung_up(self, dial: socket.socket):
    self.assertEqual(dial.recv(1), b'', 'the dial was left open')

  def refusals(self) -> list:
    return [c.args for c in self.log.warning.call_args_list if 'refused a dial' in c.args[0]]

  def test_jetlinkd_takes_the_phone_and_nobody_else(self):
    ear = lending.CableListener()
    self.addCleanup(ear.close)
    self.assertTrue(ear.open())
    wifi = self.dial(WIFI)
    self.assertIsNone(ear.poll(), 'a machine on the Wi-Fi was taken for the phone')
    self.assertFalse(ear.held)
    self.assert_hung_up(wifi)
    self.dial(PHONE)
    self.assertEqual(ear.poll(), PHONE)
    # and one that dials after the phone does not take its place, though the newest dial wins
    wifi = self.dial(WIFI)
    self.assertIsNone(ear.poll())
    self.assertEqual((ear.held, ear.peer), (True, PHONE))
    self.assert_hung_up(wifi)
    self.assertEqual([args[1] for args in self.refusals()], [WIFI], 'said more than once a minute, or not at all')

  def test_a_borrower_takes_the_phone_and_nobody_else(self):
    ours, theirs = socket.socketpair()
    self.addCleanup(theirs.close)
    loan = lending.Loan(ours, bytearray(), '', '')
    loan.cable = True
    self.addCleanup(loan.close)
    with self.assertRaises(TimeoutError):
      loan.accept(0.05)   # binds the listener
    self.dial(WIFI)
    started = time.monotonic()
    with self.assertRaises(TimeoutError):
      loan.accept(0.3)
    self.assertGreaterEqual(time.monotonic() - started, 0.25, 'the Wi-Fi ended the wait for the phone')
    self.dial(PHONE)
    self.dial(WIFI)
    conn = loan.accept(2.0)
    self.addCleanup(conn.close)
    self.assertEqual(conn.getpeername()[0], PHONE)

  def test_the_network_is_the_one_the_root_script_makes(self):
    # over_the_cable compares a /24: the address and prefix the comma's end of the cable is given
    script = (Path(lending.__file__).parent / 'jetlink-root.sh').read_text()
    self.assertIn(f'COMMA_ADDR={CABLE_ADDRESS}\nCOMMA_PREFIX=24\n', script)


if __name__ == '__main__':
  unittest.main()
