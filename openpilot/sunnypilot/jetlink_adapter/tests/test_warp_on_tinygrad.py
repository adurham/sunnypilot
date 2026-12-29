"""Where the vendored jetlink reaches into tinygrad and into the modelds' own state, against the tinygrad and the modelds this
tree has (FORK.md row 148).

Neither had a test here, and a sync moved both: tinygrad's KGSL allocation went from QCOMDevice to its iface, so
warp.make_coherent raised at every modeld start from 2026-12-21 on and the large model never loaded; and both modelds began
to trade two state buffers every frame, so the reset at a hand-back cleared the wrong one half the time. So the calls here
are the real ones: tinygrad's own KGSLIface, QCOMAllocator, Buffer and TinyJit, and each modeld's own run(). Faked: the
kernel (two KGSL ioctls and their mmap) and the driving model's graph.
"""
import ctypes
import mmap
import pickle
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np
from tinygrad import Context, Tensor, TinyJit, dtypes
from tinygrad.device import Buffer, BufferStorage, Device, MMIOInterface
from tinygrad.runtime import ops_qcom
from tinygrad.runtime.support.system import FileIOInterface

from jetlink.openpilot import warp
from jetlink.openpilot.stock import Stock

IOCOHERENT, WRITEBACK = 1 << 31, 3 << 26   # msm_kgsl.h: KGSL_MEMFLAGS_IOCOHERENT, KGSL_CACHEMODE_WRITEBACK << _SHIFT
PC = 'CPU:LLVM'                            # what modeld runs on off a comma (selfdrive/modeld/helpers.load_oob)


class Kgsl:
  """The kernel under tinygrad's KGSLIface: what its ioctls ask for, and memory behind each allocation. `keeps_back`: flags
  the driver does not grant, which it says in the allocation's record."""

  def __init__(self, test: unittest.TestCase, keeps_back: int = 0):
    self.asked, self.freed, self.keeps_back = [], [], keeps_back
    iface = object.__new__(ops_qcom.KGSLIface)
    iface.fd = SimpleNamespace(mmap=lambda start, size, prot, flags, offset:
                               FileIOInterface.anon_mmap(0, size, prot, mmap.MAP_PRIVATE | mmap.MAP_ANONYMOUS, 0))
    self.device = SimpleNamespace(device='QCOM', iface=iface, synchronize=lambda: None)
    self.device.allocator = ops_qcom.QCOMAllocator(self.device)
    real = type(Device).__getitem__
    for p in (mock.patch.object(ops_qcom.kgsl, 'IOCTL_KGSL_GPUOBJ_ALLOC', self.alloc),
              mock.patch.object(ops_qcom.kgsl, 'IOCTL_KGSL_GPUOBJ_FREE', self.free),
              mock.patch.object(type(Device), '__getitem__',
                                lambda devices, name: self.device if str(name).split(':')[0] == 'QCOM' else real(devices, name))):
      p.start()
      test.addCleanup(p.stop)

  def alloc(self, fd, *, size, flags, mmapsize):
    self.asked.append(flags)
    return SimpleNamespace(id=len(self.asked), flags=flags & ~self.keeps_back, mmapsize=mmapsize)

  def free(self, fd, *, id):  # noqa: A002 (the ioctl's own name)
    self.freed.append(id)


class TestCoherentMemory(unittest.TestCase):
  """warp.make_coherent on tinygrad's real QCOM runtime: the warp's output moves to memory the CPU reads through its cache."""

  def test_it_moves_the_output_to_memory_asked_for_as_coherent_and_write_back(self):
    kernel = Kgsl(self)
    out = Buffer('QCOM', 8192).allocate()
    before = out._buf
    self.assertEqual(kernel.asked[-1] & (IOCOHERENT | WRITEBACK), 0, "control: tinygrad's own allocations ask for neither")
    warp.make_coherent(out)
    self.assertEqual(kernel.asked[-1] & (IOCOHERENT | WRITEBACK), IOCOHERENT | WRITEBACK)
    self.assertNotEqual(out._buf, before)
    # the memory the GPU is given is the memory Warp.output hands the link
    view = out.as_memoryview(allow_zero_copy=True)
    ctypes.memset(out._buf, 0x5a, out.nbytes)
    self.assertEqual(bytes(view), b'\x5a' * 8192)

  def test_a_kernel_that_keeps_a_flag_back_is_refused_and_the_buffer_stays(self):
    for flag in (IOCOHERENT, WRITEBACK):
      with self.subTest(flag=hex(flag)):
        kernel = Kgsl(self, keeps_back=flag)
        out = Buffer('QCOM', 8192).allocate()
        before = out._buf
        with self.assertRaisesRegex(RuntimeError, 'kept back IO-coherent memory'):
          warp.make_coherent(out)
        self.assertEqual(kernel.freed, [2], 'the refused memory was not given back')
        self.assertEqual(out._buf, before)

  def test_a_piece_of_another_buffer_is_refused(self):
    Kgsl(self)
    piece = Buffer('QCOM', 8192).allocate().view(4096, 4096).ensure_allocated()
    with self.assertRaisesRegex(RuntimeError, 'view of another buffer'):
      warp.make_coherent(piece)


class TestTheWarpWritesTheMovedMemory(unittest.TestCase):
  """The whole of warp.Warp over a pickled TinyJit, on the CPU: the output is moved before the JIT's first call, as on the
  comma, and every replayed frame lands in the memory it was moved to and follows that frame's own inputs."""

  H, W = 32, 64
  FRAME = 6 * 32 * 64

  def setUp(self):
    self.enterContext(Context(DEV=PC))

  def pickled(self):
    @TinyJit
    def run(input_frame, M_inv):
      pixels = input_frame.reshape(2, 6, self.H, self.W)
      return (pixels + M_inv.sum(axis=(1, 2)).reshape(2, 1, 1, 1).cast(dtypes.uint8)).cast(dtypes.uint8).contiguous().realize()

    specs = {'input_frame': ((2, self.FRAME), np.uint8, 'CPU'), 'M_inv': ((2, 3, 3), np.float32, 'CPU')}
    for _ in range(3):
      run(**{name: Tensor(np.zeros(shape, dtype), device=device).realize() for name, (shape, dtype, device) in specs.items()})
    return pickle.loads(pickle.dumps({'run': run, 'input_specs': specs}))   # our own bytes, as modeld's warp is pickled

  def test_every_frame_lands_where_the_output_was_moved(self):
    made = self.pickled()
    out = made['run'].captured.ret.uop.base.buffer
    memory = bytearray(out.nbytes)
    at = ctypes.addressof(ctypes.c_char.from_buffer(memory))
    moved = BufferStorage(at, memoryview(memory), MMIOInterface(at, out.nbytes))
    with mock.patch.object(warp, 'coherent_memory', return_value=moved) as asked:
      warp.make_coherent(out)
    asked.assert_called_once_with(out.device, out.nbytes)
    w = warp.Warp(made, self.FRAME)
    rng = np.random.default_rng(0)
    for n in range(20):
      frames = [rng.integers(0, 200, self.FRAME, np.uint8) for _ in range(2)]
      tfms = [np.zeros((3, 3), np.float32) for _ in range(2)]
      tfms[0][0, 0], tfms[1][0, 0] = n % 7, n % 5
      w.start(frames[0].ctypes.data, frames[1].ctypes.data, *tfms)
      w.wait()
      want = np.concatenate([frames[0] + np.uint8(n % 7), frames[1] + np.uint8(n % 5)])
      np.testing.assert_array_equal(np.frombuffer(w.output, np.uint8), want, f'frame {n}')
      np.testing.assert_array_equal(np.frombuffer(memory, np.uint8), want, f'frame {n}: not in the memory it was moved to')


def state(value: float = 0.0) -> Tensor:
  return Tensor(np.full((4, 8), value, np.float32), device='CPU').realize()


def count(output_buffers, state_feat_q, **_):
  """The driving model's graph, as far as its history goes: the next state is the last one and this frame."""
  output_buffers['next_state_feat_q'].assign(state_feat_q + 1).realize()


def v2_small():
  """modeld_v2's ModelState over its own NativeTinygradAdapter (what the car's small model runs on), and one frame of it."""
  from openpilot.sunnypilot.modeld_v2.model_adapters import NativeTinygradAdapter
  a = object.__new__(NativeTinygradAdapter)
  a.is_native, a.state_pairs = True, {'state_feat_q': 'next_state_feat_q'}
  a.input_queues, a.outputs = {'state_feat_q': state()}, {'next_state_feat_q': state(), 'outputs': state()}
  a.packed_input, a.host, a.frame_inputs = np.ones(16, np.uint8), None, {}
  a.run_model = lambda host, output_buffers, **queues: count(output_buffers, **queues)
  return SimpleNamespace(adapter=a, prev_desire=np.ones(8, np.float32)), a, a.run


def stock_small():
  """Stock modeld's ModelState, and one frame of its own run()."""
  from openpilot.selfdrive.modeld.modeld import ModelState
  m = object.__new__(ModelState)
  m.state_pairs, m.vision_input_names, m.chestnut = {'state_feat_q': 'next_state_feat_q'}, (), False
  m.input_queues, m.outputs = {'state_feat_q': state()}, {'next_state_feat_q': state(), 'outputs': state()}
  m.packed_input, m.prev_desire = np.ones(16, np.uint8), np.ones(8, np.float32)
  m.npy = {'tfm': np.zeros((2, 3, 3)), 'desire': np.zeros(8), 'traffic_convention': np.zeros(2), 'action_t': np.zeros(2)}
  m.warp_inputs, m.output_slices = {}, {}
  m.copy_inputs, m.run_warp, m.copy_outputs = (lambda: None), (lambda: None), (lambda: state())
  m.run_model, m.parser = count, SimpleNamespace(parse_outputs=lambda outputs: {})
  inputs = {'desire_pulse': np.zeros(8, np.float32), 'traffic_convention': np.zeros(2), 'action_t': np.zeros(2)}
  return m, m, lambda: m.run({}, {}, inputs)


class TestTheHandBackStartsFromNothing(unittest.TestCase):
  """The reset the joining model captures once, before the drive, and runs at a hand-back: whatever number of frames the small
  model ran in between, the next one it runs reads an empty history."""

  def setUp(self):
    self.enterContext(Context(DEV=PC))

  def test_after_any_number_of_frames_in_either_modeld(self):
    for name, make, prepare in (('modeld_v2', v2_small, warp.prepare_reset),
                                ('stock modeld', stock_small, lambda small: Stock().small_reset(small))):
      small, keeper, frame = make()
      reset = prepare(small)
      def history(keeper=keeper):
        return float(keeper.input_queues['state_feat_q'].numpy()[0, 0])
      for frames in (1, 2, 3, 4, 7):
        with self.subTest(modeld=name, frames=frames):
          for _ in range(frames):
            frame()
          self.assertEqual(history(), frames, 'control: the small model did build a history')
          keeper.packed_input[:], small.prev_desire[:] = 1, 1
          reset()
          self.assertEqual(history(), 0, 'the hand-back kept the history from before the large model drove')
          self.assertFalse(keeper.packed_input.any() or small.prev_desire.any())
          frame()
          self.assertEqual(history(), 1, 'the first frame after the hand-back read something else')
          reset()


if __name__ == '__main__':
  unittest.main()
