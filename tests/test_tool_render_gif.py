"""tools/render_gif.py: the GIF encoder decodes back exactly, the font covers
every label, and only design seeds may be replayed. No episode is run here."""
from __future__ import annotations

import struct
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import render_gif as rg  # noqa: E402


def lzw_decode(data: bytes, min_size: int = 4) -> bytes:
    """A plain GIF LZW decoder, written independently of the encoder."""
    clear, eoi = 1 << min_size, (1 << min_size) + 1
    pos, size = 0, min_size + 1
    out, prev = bytearray(), None
    table: list[bytes] = []

    def reset():
        nonlocal table, size
        table = [bytes([i]) for i in range(clear)] + [b"", b""]
        size = min_size + 1

    reset()
    bits = int.from_bytes(data, "little")
    total = len(data) * 8
    while pos + size <= total:
        code = (bits >> pos) & ((1 << size) - 1)
        pos += size
        if code == clear:
            reset()
            prev = None
            continue
        if code == eoi:
            break
        if prev is None:
            entry = table[code]
        elif code < len(table):
            entry = table[code]
            table.append(prev + entry[:1])
        else:
            entry = prev + prev[:1]
            table.append(entry)
        out += entry
        prev = entry
        if len(table) == (1 << size) and size < 12:
            size += 1
    return bytes(out)


@pytest.mark.parametrize("n", [1, 2, 17, 5000, 70000])
def test_lzw_round_trip(n):
    rng = np.random.default_rng(n)
    # Long runs and noise both, so the table fills and is cleared.
    data = np.where(rng.random(n) < 0.7, 3, rng.integers(0, 16, n)).astype(np.uint8).tobytes()
    assert lzw_decode(rg.lzw(data)) == data


def test_gif_structure(tmp_path):
    frames = [np.full((7, 9), i % 16, dtype=np.uint8) for i in range(3)]
    path = tmp_path / "t.gif"
    rg.write_gif(path, frames, delay_cs=20, hold_cs=300)
    raw = path.read_bytes()
    assert raw[:6] == b"GIF89a" and raw[-1:] == b"\x3B"
    w, h = struct.unpack("<HH", raw[6:10])
    assert (w, h) == (9, 7)
    # Walk the blocks and decode each frame back.
    pos, decoded = 13 + 16 * 3, []
    while raw[pos] != 0x3B:
        if raw[pos] == 0x21:                     # extension: skip its sub-blocks
            pos += 2
            while raw[pos]:
                pos += raw[pos] + 1
            pos += 1
        else:
            assert raw[pos] == 0x2C
            pos += 10
            min_size = raw[pos]
            pos += 1
            data = bytearray()
            while raw[pos]:
                data += raw[pos + 1:pos + 1 + raw[pos]]
                pos += raw[pos] + 1
            pos += 1
            decoded.append(np.frombuffer(lzw_decode(bytes(data), min_size), np.uint8).reshape(h, w))
    assert len(decoded) == 3
    for a, b in zip(decoded, frames):
        assert np.array_equal(a, b)


def test_font_covers_every_label():
    assert all(len(g) == 35 and set(g) <= {"0", "1"} for g in rg.FONT.values())
    labels = list(rg.NAMES.values()) + ["T 12.3 S   PLAN AGE 4.5 S", "OFF ROAD - AT FAULT",
                                       "MERGED", "COLLISION", "STOPPED", "TIMEOUT"]
    for s in labels:
        assert set(s.upper()) <= set(rg.FONT)


def test_replay_refuses_non_design_seeds():
    with pytest.raises(ValueError):
        rg.replay(1000, "C", "reactive")
