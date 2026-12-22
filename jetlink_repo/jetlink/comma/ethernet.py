"""
Copyright (c) 2026-, Zeph Leggett.
This file is part of jetlink and is licensed under the MIT License.
See the LICENSE file in the root directory for more details.

The same phone link, carried by a USB Ethernet adapter instead of the gadget's
CDC-NCM function.

An iPhone gives an app no USB access, so the iOS link was always a network:
the comma presents an NCM function, DHCP hands the phone 192.168.60.x, and the
phone dials CABLE_ADDRESS. This module is that link with the NCM function
replaced by two USB Ethernet adapters and a cable between them: the comma
hosts one on its USB-C port (the same port it is the device on for a Jetson),
the adapter's netdev gets CABLE_ADDRESS/24, and the phone's own adapter puts it
on the wire. Nothing above the netdev changes: the same address, the same port,
the same protocol, so the owner's cable listener and every borrower work as
they do over the gadget.

The adapter is found by what it is, not by name. AGNOS names netdevs by probe
order, the modem has one, and a debug gadget can take usb0: what makes a netdev
ours is that it hangs off the USB-C port's controller and its driver is a USB
Ethernet one. The kernel has them all built in (CONFIG_USB_RTL8152,
CONFIG_USB_NET_AX88179_178A, CONFIG_USB_NET_CDCETHER, CONFIG_USB_NET_CDC_NCM),
and its r8152 is Realtek's v2.14.0, which covers the RTL8156 the 2.5G adapters
use.

The standard library only: the owner imports this module. The paths are read
at each call, so a test that points NET or SNMP elsewhere moves every default.
"""
from __future__ import annotations

import os
from pathlib import Path
from typing import NamedTuple

from jetlink.transport.tcp import softnet_dropped

# The USB-C port's controller (dwc3, ssusb@a600000). A netdev whose device
# path runs through it is on this port; the modem and Wi-Fi are not.
USB_ROOT = 'a600000.ssusb'
# Driver names of the USB Ethernet chips the kernel carries. r8152 is the
# RTL8152/8153/8156 family, ax88179_178a the ASIX 1G ones, and the CDC ones
# the class-standard adapters.
DRIVERS = frozenset({'r8152', 'ax88179_178a', 'asix', 'cdc_ncm', 'cdc_ether'})
CDC = frozenset({'cdc_ncm', 'cdc_ether'})
# The Realtek chips r8152 drives. An RTL8156 enumerates in a CDC-NCM
# configuration first, where cdc_ncm binds, a MAC appears and a netdev
# registers, and r8152 then switches the device to its vendor configuration.
# A lost race leaves cdc_ncm or cdc_ether on it for good: a netdev that works,
# without r8152's offloads and link handling. Such an adapter is not ready
# (find), and the owner waits for r8152 rather than build the cable on it.
# Another maker's adapter on a CDC driver is a class-standard one, and taken.
REALTEK = '0bda'
R8152_PIDS = frozenset({'8152', '8153', '8156', '8157'})
NET = Path('/sys/class/net')
# The kernel's IP counters, every interface: Ip: ReasmFails and ReasmTimeout.
# A frame sent as datagrams is ~38 fragments a datagram, and one fragment lost
# fails the whole datagram there.
SNMP = Path('/proc/net/snmp')
# and its receive backlog drops, every CPU (tcp.softnet_dropped)
SOFTNET = Path('/proc/net/softnet_stat')


class Adapter(NamedTuple):
  """A USB Ethernet adapter's netdev on the USB-C port, as find() saw it."""
  dev: str                # the netdev, eth0 or usb1
  driver: str             # the driver bound to its USB interface
  usb: str | None         # its 'vid:pid'
  ifindex: int | None     # the netdev's index: one made again (the adapter re-enumerated) has a new one
  why: str | None = None  # why it may not carry the cable yet (held_back); None when it may

  @property
  def ready(self) -> bool:
    return self.why is None


def _net(sys_net: Path | None) -> Path:
  return NET if sys_net is None else sys_net


def _read(path: Path) -> str:
  try:
    return path.read_text().strip()
  except OSError:
    return ''


def _int(path: Path) -> int | None:
  try:
    return int(_read(path))
  except ValueError:
    return None


def _driver(dev: Path) -> str:
  """The driver bound to a netdev's USB interface; '' for anything else."""
  link = dev / 'device' / 'driver'
  try:
    if not link.is_symlink():
      return ''
    return link.resolve().name
  except OSError:
    return ''


def _on_the_port(dev: Path, usb_root: str) -> bool:
  """Does the netdev hang off the USB-C port's controller? A virtual netdev
  (lo, the gadget's own) has no device link at all."""
  try:
    target = (dev / 'device').resolve()
  except OSError:
    return False
  return usb_root in target.parts


def held_back(driver_name: str, usb: str | None) -> str | None:
  """Why an adapter on the port may not carry the cable yet, or None: a
  Realtek chip r8152 drives, bound to a CDC driver (REALTEK's bind race)."""
  vid, _, pid = (usb or '').partition(':')
  if driver_name in CDC and vid == REALTEK and pid in R8152_PIDS:
    return f"Realtek {usb} is bound to {driver_name}, not r8152 (the bind race at its configuration switch)"
  return None


def find(sys_net: Path | None = None, usb_root: str = USB_ROOT) -> Adapter | None:
  """The USB Ethernet adapter on the USB-C port, ready or not, or None. A
  ready one comes first; one held back only when there is no other, so the
  owner can say why it waits.

  Cheap enough for the owner's step: one listdir of /sys/class/net, a handful
  of entries, and a resolve per entry that has a device link. Never raises.
  """
  sys_net = _net(sys_net)
  try:
    names = sorted(os.listdir(sys_net))
  except OSError:
    return None
  waiting = None
  for name in names:
    dev = sys_net / name
    if not _on_the_port(dev, usb_root):
      continue
    name_of = _driver(dev)
    if name_of not in DRIVERS:
      continue
    usb = usb_ids(name, sys_net)
    found = Adapter(name, name_of, usb, _int(dev / 'ifindex'), held_back(name_of, usb))
    if found.ready:
      return found
    waiting = waiting or found
  return waiting


def adapter(sys_net: Path | None = None, usb_root: str = USB_ROOT) -> str | None:
  """The netdev of a ready USB Ethernet adapter on the USB-C port, or None (find)."""
  found = find(sys_net, usb_root)
  return found.dev if found is not None and found.ready else None


def driver(name: str | None, sys_net: Path | None = None) -> str:
  """The driver behind `name`, for the log and the status record; '' without one."""
  return '' if not name else _driver(_net(sys_net) / name)


def link_up(name: str | None, sys_net: Path | None = None) -> bool:
  """Is the adapter's wire linked? The carrier is the physical cable: it reads
  1 with both adapters plugged in and the phone asleep, 0 with the cable out."""
  if not name:
    return False
  dev = _net(sys_net) / name
  state = _read(dev / 'operstate')
  return state != 'down' and _read(dev / 'carrier') == '1'


def speed(name: str | None, sys_net: Path | None = None) -> str | None:
  """The negotiated line rate, e.g. '2500' Mb/s, or None where it does not
  read: a 2.5G adapter linked at 1G reads 1000, and on a USB 2 port it would
  still carry frames well inside the budget (a 393 KB frame in ~11 ms)."""
  if not name:
    return None
  value = _read(_net(sys_net) / name / 'speed')
  return value if value.isdigit() and int(value) > 0 else None


def usb_ids(name: str | None, sys_net: Path | None = None) -> str | None:
  """'vid:pid' of the adapter behind `name`, for the log; None without one."""
  if not name:
    return None
  interface = _net(sys_net) / name / 'device'
  vid, pid = _read(interface / '..' / 'idVendor'), _read(interface / '..' / 'idProduct')
  return f'{vid}:{pid}' if vid and pid else None


def hello_link(name: str | None, sys_net: Path | None = None) -> dict:
  """What the comma's hello says of a phone's cable this adapter carries,
  beside its kind (Transport.link_info): medium 'eth', and the negotiated
  rate in Mb/s and the driver as they read now. Keys an older server ignores:
  the kind stays 'cable' for it, and no USB speed is said, the device
  controller being idle."""
  info: dict = {'medium': 'eth'}
  mbps = speed(name, sys_net)
  if mbps:
    info['eth_mbps'] = int(mbps)
  name_of = driver(name, sys_net)
  if name_of:
    info['eth_driver'] = name_of
  return info


def reassembly(snmp: Path | None = None) -> tuple[int, int] | None:
  """The kernel's IP reassembly failures and timeouts so far, every
  interface (SNMP), or None where they do not read."""
  try:
    rows = [line.split() for line in (SNMP if snmp is None else snmp).read_text().splitlines()
            if line.startswith('Ip:')]
    values = dict(zip(rows[0][1:], rows[1][1:], strict=False))
    return int(values['ReasmFails']), int(values['ReasmTimeout'])
  except (OSError, IndexError, KeyError, ValueError):
    return None


def _losses(was_up: bool, changes: int) -> int:
  """The carrier losses among `changes` transitions, each the other way from
  the one before, from a carrier that was up (`was_up`) or down."""
  return (changes + 1) // 2 if was_up else changes // 2


def _since(now: int | None, then: int | None) -> int | None:
  """A count's rise since `then`; None when either does not read (or a
  softnet read's -1)."""
  if now is None or then is None or now < 0 or then < 0:
    return None
  return now - then


class Counters:
  """The adapter's link as the owner samples it, once a second while the
  cable is on it, into its status record (Owner.status_record 'eth'), which
  modeld's runtime writer puts in the drive's log. Counts are from when this
  was made; the rest is as it reads now. sysfs and /proc only; never raises.

  carrier_flaps counts carrier losses from the netdev's own carrier_changes,
  so a flap the owner's half-second step never saw is still one. A netdev
  made again (Adapter.ifindex) starts its own count: the re-enumeration is
  the owner's to count. reasm_fails, reasm_timeouts and softnet_drops are the
  kernel's for every interface, from when this was made; rx_missed and
  rx_dropped the adapter's own, from when its netdev was made.
  """

  def __init__(self, sys_net: Path | None = None, snmp: Path | None = None, softnet: Path | None = None):
    self.sys_net = sys_net
    self.snmp = snmp
    self.softnet = softnet
    self._reasm_at = reassembly(snmp)
    self._softnet_at = self._softnet()
    self.carrier_flaps = 0
    # ((netdev, ifindex), carrier_changes, carrier up) at the last sample
    self._carrier: tuple[tuple[str, int | None], int | None, bool] | None = None
    self.role: str | None = None
    self.role_changes = 0

  def _softnet(self) -> int:
    return softnet_dropped(str(SOFTNET if self.softnet is None else self.softnet))

  def sample(self, found: Adapter | None, role: str | None = None) -> dict:
    """One reading of `found`, the adapter this step (None while it is gone),
    and of the USB-C port's USB PD `role`, 'source/dfp' say (None where it
    does not read)."""
    net = _net(self.sys_net)
    dev = found.dev if found is not None else None
    path = net / dev if dev else None
    up = link_up(dev, net)
    usb = path / 'device' / '..' if path is not None else None
    if found is not None and path is not None:
      changes = _int(path / 'carrier_changes')
      last, ident = self._carrier, (found.dev, found.ifindex)
      if last is not None and last[0] == ident and changes is not None and last[1] is not None and changes >= last[1]:
        self.carrier_flaps += _losses(last[2], changes - last[1])
      self._carrier = (ident, changes, up)
    if role is not None:
      if self.role is not None and role != self.role:
        self.role_changes += 1
      self.role = role
    reasm, softnet = reassembly(self.snmp), self._softnet()
    then = self._reasm_at or (None, None)
    now = reasm or (None, None)
    rate = speed(dev, net)
    return {
      'dev': dev,
      'driver': found.driver if found is not None else None,
      'usb': found.usb if found is not None else None,
      'speed': int(rate) if rate else None,
      'carrier': up,
      'carrier_flaps': self.carrier_flaps,
      'pd_role': role,
      'role_changes': self.role_changes,
      'reasm_fails': _since(now[0], then[0]),
      'reasm_timeouts': _since(now[1], then[1]),
      'softnet_drops': _since(softnet, self._softnet_at),
      'rx_missed': _int(path / 'statistics' / 'rx_missed_errors') if path is not None else None,
      'rx_dropped': _int(path / 'statistics' / 'rx_dropped') if path is not None else None,
      # the bus the adapter enumerated at, in Mb/s: 5000 is USB 3, 480 USB 2
      'usb_speed': _int(usb / 'speed') if usb is not None else None,
      # 'on' once eth up has turned the adapter's USB autosuspend off; 'auto' lets the USB core suspend it
      'usb_power': (_read(usb / 'power' / 'control') or None) if usb is not None else None,
    }
