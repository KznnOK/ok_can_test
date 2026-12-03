"""速度指令フレーム（ID 0x100）の中身を作る。ROS に依存しない（仕様書 §10.2）。

中身：int16 × 4（[FL, FR, RL, RR]）、リトルエンディアン、1 = 0.01 rad/s（scale = 100）。
"""

import math
import struct

INT16_MIN = -32768
INT16_MAX = 32767


def round_half_away(x):
    """四捨五入（0.5 は 0 から遠い方へ）。Python の round() は偶数丸めなので使わない。"""
    return int(math.copysign(math.floor(abs(x) + 0.5), x))


def to_raw(values, scale):
    """rad/s の並びを int16 の整数に変換する。

    int16 に入らない値は端（−32768 / 32767）に切り詰める。
    戻り値: (整数のリスト, 切り詰めが起きたか)
    """
    raw = []
    clipped = False
    for v in values:
        n = round_half_away(v * scale)
        if n > INT16_MAX:
            n = INT16_MAX
            clipped = True
        elif n < INT16_MIN:
            n = INT16_MIN
            clipped = True
        raw.append(n)
    return raw, clipped


def pack_wheel_cmd(values, scale=100):
    """[FL, FR, RL, RR] の rad/s を 8 バイトに詰める。

    戻り値: (8 バイトの bytes, 切り詰めが起きたか)
    """
    if len(values) != 4:
        raise ValueError(f'車輪は 4 つのはずが {len(values)} 個')
    raw, clipped = to_raw(values, scale)
    return struct.pack('<4h', *raw), clipped
