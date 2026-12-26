"""NumPy implementation from commaai/openpilot 464075a674 vision/sidenet.py, without the QCOM workers."""
import numpy as np
from ..context.indexes import SIDE_LOOKS
from .side import WIDE_SIZE
from ..heads import edge, v4
from ..heads.edge import Conv, SIZE, _silu

CONVS = ((0, 2, 2), (2, 2, 1), (4, 2, 1), (6, 1, 1))   # number in side_new.enc.net, stride, padding
PICTURES = (len(SIDE_LOOKS), 2, SIZE, SIZE)
WIDE_PICTURES = (len(SIDE_LOOKS), SIZE, WIDE_SIZE)
PAIR = (2, 2, SIZE, SIZE)   # the strips of the frame and of the one .5 s before, for the small encoder: behind the wide pictures in one row of bytes
GRID, CELLS, CELL_OUT, WIDTH = 10, 100, 28, 64
WIDE_COLUMNS = 38
LOOKS = CELLS // 2   # the slot's cells: the mean of 2 x 2, both sides. Also the small encoder's tokens


def scale(pictures, raw):
  """uint8 [times, 2 sides, 80, 80] -> float32 [2 sides, times, 80, 80], the left side mirrored (raw: heads/edge.py scale)"""
  x = edge.scale(pictures, raw)
  return np.ascontiguousarray(np.stack((x[:, 0, :, ::-1], x[:, 1])))


def side_weights(p):
  """the net's entries of the head's weights file, without the leading seed axis"""
  return {k[len('side_new.'):]: v[0] for k, v in p.items() if k.startswith('side_new.')}


def cabin_weights(p):
  """the same of the net on the driver camera's windows. Its cells come without the number of a history slot: the head adds it, and it differs"""
  w = {k[len('side_cabin.'):]: v[0] for k, v in p.items() if k.startswith('side_cabin.')}
  if w:
    del w['older']
    w['slot'] = np.zeros_like(w['slot'])
    if 'side_new.raw' in p:
      w['raw'] = p['side_new.raw'][0]
  return w


def has_net():
  """the head's weights file has the net"""
  return 'side_new.root.weight' in v4.weights()


def has_cabin():
  """the head's weights file has the net on the driver camera's windows"""
  return 'side_cabin.root.weight' in v4.weights()


def is_wide(w):
  """one picture, not two sides"""
  return w['read.where'].shape[1] > CELLS


def width(w):
  """of the net's one picture, in pixels"""
  return w['read.where'].shape[1] // GRID * 8


def looks(w):
  """the look cells of the newest slot"""
  return w['read.where'].shape[1] // 4 if is_wide(w) else LOOKS


def shape(w):
  """of the pictures that the process gets for one frame"""
  return (int(np.prod(WIDE_PICTURES) + np.prod(PAIR)),) if is_wide(w) else PICTURES


def together(wide, pair):
  """the wide pictures and the strips of one frame as one row of bytes (shape)"""
  return np.concatenate((wide.ravel(), pair.ravel()))


def apart(pictures):
  size = int(np.prod(WIDE_PICTURES))
  return pictures[:size].reshape(WIDE_PICTURES), pictures[size:].reshape(PAIR)


def answer_size(w):
  return w['root.weight'].shape[0] + looks(w) * CELL_OUT


def side_numbers(w):
  """what each conv adds per side and channel: 4 x float32 [2 sides, channels, 1, 1], None = weights that do not know the side"""
  return [w[f'enc.token.{i}'] for i in range(len(CONVS))] if 'enc.token.0' in w else None


class SideNet:
  """pictures uint8 [3 times, 2 sides, 80, 80] (wide: [3 times, 80, 304]) -> float32 [root term, then the look cells]. With
  enqueue / free / collect it takes the place of SideProcess where no process runs"""
  encodes = False   # the runner makes the tokens itself

  def __init__(self, w):
    self.w, self.wide = w, is_wide(w)
    self.pictures, size = (1, SIZE, width(w)) if self.wide else (2, SIZE, SIZE), (SIZE, width(w)) if self.wide else SIZE
    self.convs = []
    for n, stride, pad in CONVS:
      self.convs.append(Conv(w[f'enc.net.{n}.weight'], w[f'enc.net.{n}.bias'], stride, pad, size))
      size = self.convs[-1].out_size
    self.side, self.last = side_numbers(w), None

  def conv(self, i):
    """[2 sides (wide: 1), places, channels], in the conv's own buffer"""
    out = self.convs[i]().reshape(self.pictures[0], -1, self.convs[i].out.shape[1])
    if self.side is not None:
      out += self.side[i][:, None, :, 0, 0]
    return out

  def norm(self, name, x):
    y = x - x.mean(-1, keepdims=True)
    return y / np.sqrt((y * y).mean(-1, keepdims=True) + 1e-5) * self.w[name + '.weight'] + self.w[name + '.bias']

  def linear(self, name, x):
    return x @ self.w[name + '.weight'].T + self.w[name + '.bias']

  def __call__(self, pictures):
    x = edge.scale(pictures, 'raw' in self.w)[None] if self.wide else scale(pictures, 'raw' in self.w)
    self.convs[0].inside[...] = x.transpose(0, 2, 3, 1)
    for i, after in enumerate(self.convs[1:]):
      x = self.conv(i)
      after.inside[...] = _silu(x, self.convs[i].scratch.reshape(x.shape)).reshape(after.inside.shape)
    x = self.conv(-1)
    cells = _silu(x, self.convs[-1].scratch.reshape(x.shape))
    x = self.linear('read.inp.1', self.norm('read.inp.0', cells)) + self.w['read.where']
    x = _silu(x, np.empty_like(x))
    a = self.linear('read.score', x)
    a = np.exp(a - a.max(1, keepdims=True))
    a /= a.sum(1, keepdims=True)
    seen = a.transpose(0, 2, 1) @ x
    if self.wide:   # twice the scores, and a peak of the left and of the right half
      y = np.concatenate((seen.reshape(-1), x.reshape(GRID, 2, -1, WIDTH).max((0, 2)).reshape(-1)))
    else:
      y = np.concatenate((seen.reshape(2, -1), x.max(1)), 1).reshape(-1)
    y = self.linear('read.out.1', self.norm('read.out.0', y))
    root = _silu(y, np.empty_like(y)) @ self.w['root.weight'].T
    small = cells.reshape(len(cells), GRID // 2, 2, -1, 2, WIDTH).mean((2, 4)).reshape(-1, WIDTH)
    return np.concatenate((root, (self.linear('cell', small) + self.w['slot'][0]).ravel())).astype(np.float32)

  def free(self):
    return True

  def enqueue(self, pictures, frame_id):
    self.last = int(frame_id), self(pictures), None

  def collect(self, timeout=0.):
    last, self.last = self.last, None
    return last

  def close(self):
    pass
