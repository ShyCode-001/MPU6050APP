#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""HI04S2 串口验收脚本（HI83 协议，与 HI04S2_live 上位机同一解析规则）。

用法: python3 tools/serial_check.py /dev/ttyUSB0 [秒数默认10]

验收项:
  1. 帧同步与 CRC 校验通过率（错误帧计数）
  2. 实际帧率（目标 500 Hz，以实测为准）
  3. HI83 data_bitmap（六轴期望含 ACC_B|GYR_B，可含 QUAT|SYSTEM_TIME）
  4. 静止重力模长 |acc| 均值: ~9.8 => 单位 m/s²；~1.0 => 单位 g（协议需改）
  5. 静止角速度均值: ~0 rad/s（deg/s→rad/s 换算正确性）
  6. system_time_us 步进 dt: 均值/最小/最大（500Hz 期望 ~2000µs，无回退）
  7. 静止姿态参考: az 符号（+9.8 => z 向上，与 MPU6050 固件坐标系一致）
"""
import sys
import time


def crc16_hipnuc(data, crc=0):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


BMAP = {0: 'ACC_B', 1: 'GYR_B', 2: 'MAG_B', 3: 'RPY', 4: 'QUAT', 5: 'SYS_TIME',
        6: 'UTC', 7: 'AIR_PRESSURE', 8: 'TEMP'}

FIELD_SIZE = {0: 12, 1: 12, 2: 12, 3: 12, 4: 16, 5: 8, 6: 8, 7: 4, 8: 4}


def parse_hi83(payload):
    if payload[0] != 0x83 or len(payload) < 8:
        return None
    bitmap = int.from_bytes(payload[4:8], 'little')
    ofs, fields = 8, {}
    for bit in range(32):
        if bitmap & (1 << bit):
            size = FIELD_SIZE.get(bit)
            if size is None or ofs + size > len(payload):
                return None
            fields[bit] = payload[ofs:ofs + size]
            ofs += size
    if ofs != len(payload):
        return None
    return fields


def main():
    import serial
    port, dur = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
    s = serial.Serial(port, 921600, timeout=0.5)
    buf = bytearray()
    stats = dict(frames=0, crc_bad=0, resync=0)
    acc_sq = gyr_abs = 0.0
    dts = []
    last_ts = None
    bitmaps = set()
    t0 = time.time()
    while time.time() - t0 < dur:
        buf += s.read(4096)
        pos = 0
        while True:
            i = buf.find(b'\x5a\xa5', pos)
            if i < 0 or i + 6 > len(buf):
                break
            if i > pos:
                stats['resync'] += 1
            plen = buf[i + 2] | (buf[i + 3] << 8)
            if plen == 0 or plen > 506:
                pos = i + 1
                continue
            if i + 6 + plen > len(buf):
                break
            frame = buf[i:i + 6 + plen]
            crc = crc16_hipnuc(frame[:4])
            crc = crc16_hipnuc(frame[6:], crc)
            if crc != (buf[i + 4] | (buf[i + 5] << 8)):
                stats['crc_bad'] += 1
                pos = i + 1
                continue
            fields = parse_hi83(frame[6:])
            if fields is None:
                pos = i + 1
                continue
            pos = i + 6 + plen
            stats['frames'] += 1
            bitmaps.add(fields.get(5, None) and tuple(sorted(fields)))
            if 0 in fields:  # ACC_B: 3 x f32
                import struct
                ax, ay, az = struct.unpack('<3f', fields[0])
                acc_sq += ax * ax + ay * ay + az * az
            if 1 in fields:  # GYR_B
                import struct
                gx, gy, gz = struct.unpack('<3f', fields[1])
                gyr_abs += abs(gx) + abs(gy) + abs(gz)
            if 5 in fields:
                ts = int.from_bytes(fields[5], 'little')
                if last_ts is not None and ts > last_ts:
                    dts.append(ts - last_ts)
                last_ts = ts
        buf = buf[pos:] if pos else buf[-512:]
    dt = time.time() - t0
    n = stats['frames']
    print(f'端口 {port}  采样时长 {dt:.1f}s')
    print(f'帧数 {n}  帧率 {n / dt:.1f} Hz  CRC错 {stats["crc_bad"]}  重同步垃圾段 {stats["resync"]}')
    print(f'bitmap 组合: {[tuple(sorted(f)) for f in bitmaps][:4]}')
    print('字段位:', {k: v for f in bitmaps for k in f} if bitmaps else {},
          '->', [BMAP.get(b, f'bit{b}') for f in bitmaps for b in f])
    if n:
        import struct
        if 0 in fields:
            ax, ay, az = struct.unpack('<3f', fields[0])
            print(f'|acc| 均值 {(acc_sq / n) ** 0.5:.3f}  (期望静止 ~9.8 => m/s²; ~1.0 => g)')
            print(f'末帧 acc = [{ax:.3f} {ay:.3f} {az:.3f}]  az>0 表示 z 向上（与原算法一致）')
        if 1 in fields:
            gx, gy, gz = struct.unpack('<3f', fields[1])
            print(f'末帧 gyr(原始) = [{gx:.3f} {gy:.3f} {gz:.3f}] deg/s -> rad/s 需 ×0.0174533')
            print(f'静止 |gyr| 累计均值 {gyr_abs / n / 3:.3f} (原始 deg/s，静止应 ~0)')
        if dts:
            dts.sort()
            print(f'时间戳 dt: 均值 {sum(dts) / len(dts):.0f}µs  中位 {dts[len(dts) // 2]}µs  '
                  f'min {dts[0]}µs  max {dts[-1]}µs  (500Hz 期望 ~2000µs)')
        else:
            print('时间戳 dt: 无（bitmap 可能未含 SYSTEM_TIME 位）')


if __name__ == '__main__':
    main()
