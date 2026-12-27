#!/usr/bin/env python3
"""Packs the weights this crate embeds into data/weights.bin.

usage: pack_weights.py PARALLAX_DIR NOO_CONSTANTS_DIR OUT
PARALLAX_DIR: carrot-wip openpilot/selfdrive/modeld/parallax/rev425 (heads/parallax_v4.npz, heads/parallax_v2.npz).
NOO_CONSTANTS_DIR: turn_consts.npz and curb_consts.npz, read out of carrot's turn.plan and curb.plan.

Layout: b"PXW1", u32 count, then per tensor: u16 name length, name, u8 rank, u32 dims, f32 values, little endian.
"""
import hashlib, json, struct, sys
from pathlib import Path
import numpy as np

heads, noo, out = Path(sys.argv[1]) / 'heads', Path(sys.argv[2]), Path(sys.argv[3])
payload = (heads / 'parallax_v4.npz').read_bytes()
assert hashlib.sha256(payload).hexdigest() == json.loads((heads / 'parallax_v4.json').read_text())['sha256']
tensors = {}
for key, value in np.load(heads / 'parallax_v4.npz').items():
    if key == 'ctx.motion_mask':
        assert not value.any()  # this head reads no motion
        continue
    if key.startswith(('side_', 'nav.')):
        continue  # Carrot gives this head no side, cabin or map view
    tensors[key] = value[0] if value.ndim > 1 and value.shape[0] == 1 and not key.startswith('ctx.') else value
tensors |= {k: v for k, v in np.load(heads / 'parallax_v2.npz').items() if k.startswith('occ.')}
turn, curb = np.load(noo / 'turn_consts.npz'), np.load(noo / 'curb_consts.npz')
tensors['noo.shape'] = turn['noo|c85']
tensors |= {'noo.curb.' + k: curb[k] for k in ('w1', 'b1', 'w2', 'shape')}
with open(out, 'wb') as f:
    f.write(b'PXW1' + struct.pack('<I', len(tensors)))
    for key, value in tensors.items():
        value = np.ascontiguousarray(value, np.float32)
        assert np.isfinite(value).all(), key
        f.write(struct.pack('<H', len(key)) + key.encode() + struct.pack('<B', value.ndim) + struct.pack(f'<{value.ndim}I', *value.shape) + value.tobytes())
print(len(tensors), 'tensors', out.stat().st_size, 'bytes')
