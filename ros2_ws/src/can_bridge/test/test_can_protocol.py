"""can_protocol の単体テスト（仕様書 §10.3 の例）。"""

import pytest

from can_bridge.can_protocol import pack_wheel_cmd, to_raw


def test_spec_example_bytes():
    # 前に 0.5 m/s（r = 0.05 m）：[−7.07, +7.07, −7.07, +7.07] rad/s
    # candump の表示：100 [8] 3D FD C3 02 3D FD C3 02
    data, clipped = pack_wheel_cmd([-7.07, 7.07, -7.07, 7.07], 100)
    assert data == bytes.fromhex('3DFDC3023DFDC302')
    assert ' '.join(f'{b:02X}' for b in data) == '3D FD C3 02 3D FD C3 02'
    assert not clipped


def test_spec_example_exact_value():
    # 0.5 / 0.05 · sin45° = 7.0710678... でも同じバイト列になる
    w = 7.0710678
    data, _ = pack_wheel_cmd([-w, w, -w, w], 100)
    assert data == bytes.fromhex('3DFDC3023DFDC302')


def test_spec_example_float32():
    # /wheel_cmd は float32 なので、float32 に丸まった値でも同じになること
    import struct
    w = struct.unpack('<f', struct.pack('<f', 7.0710678))[0]
    data, _ = pack_wheel_cmd([-w, w, -w, w], 100)
    assert data == bytes.fromhex('3DFDC3023DFDC302')


def test_raw_integers():
    raw, _ = to_raw([-7.07, 7.07, -7.07, 7.07], 100)
    assert raw == [-707, 707, -707, 707]


def test_order_and_little_endian():
    # FL=1, FR=2, RL=3, RR=4（0.01 rad/s 単位）
    data, _ = pack_wheel_cmd([0.01, 0.02, 0.03, 0.04], 100)
    assert data == bytes([1, 0, 2, 0, 3, 0, 4, 0])


def test_rounding_half_away_from_zero():
    raw, _ = to_raw([0.005, -0.005, 0.0149, -0.0151], 100)
    assert raw == [1, -1, 1, -2]


def test_clip_to_int16():
    data, clipped = pack_wheel_cmd([400.0, -400.0, 327.67, -327.68], 100)
    assert clipped
    assert data == bytes.fromhex('FF7F0080FF7F0080')


def test_wrong_length():
    with pytest.raises(ValueError):
        pack_wheel_cmd([0.0, 0.0, 0.0], 100)
