# -*- coding: utf-8 -*-
"""
Rigol Waveform.csv → WS2812 解码校验（CH1=输入 / CH2=输出）

用法:
  python User/tool/argb_wave_check.py [Waveform.csv]
  默认读桌面 TEMP\\Waveform.csv

输出:
  - 每帧灯数/比特数、帧长、0/1 码数量
  - CH1↔CH2 bit/灯不一致、错位扫描、偏长帧、持续高电平
  - 报告写到 CSV 同目录 argb_wave_check_report.txt

已知固件坑（2026-11）：
  OC 预装载若关闭，CC-DMA 会在 PWM 周期中途改 CCR，
  表现为长度差不多但 1 码数量骤减、彩虹乱闪。必须保持预装载开启。
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

# ---- 可调参数 ----
VTH = 2.5                 # 逻辑门限 (V)；自动失败时改用 40% 峰值
T0H_MAX_NS = 500.0        # 高电平 < 此值判 bit0
RESET_MIN_NS = 40_000.0   # 低电平 ≥ 此值判帧复位
BIT_PERIOD_NS = 1250.0    # 标称位宽
COMPARE_LEDS = 100        # 对比前 N 灯（0=全部）
MAX_FRAMES_PRINT = 12
DEFAULT_CSV = Path(r"C:\Users\SC\Desktop\TEMP\Waveform.csv")


def load_rigol_csv(path: Path):
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        f.readline()
        h2 = f.readline().strip().split(",")
    t0 = float(h2[3])
    dt = float(h2[4])
    data = np.loadtxt(path, delimiter=",", skiprows=2, usecols=(1, 2), dtype=np.float32)
    return t0, dt, data[:, 0], data[:, 1]


def to_logic(v: np.ndarray, thr: float) -> np.ndarray:
    return (v >= thr).astype(np.uint8)


def find_pulses(logic: np.ndarray, dt_s: float):
    """返回 list[(rise_idx, high_ns, low_ns)]"""
    dt_ns = float(dt_s) * 1e9
    d = np.diff(logic.astype(np.int8))
    rises = np.where(d == 1)[0] + 1
    falls = np.where(d == -1)[0] + 1
    pulses = []
    fi = 0
    for i, r in enumerate(rises):
        while fi < len(falls) and falls[fi] <= r:
            fi += 1
        if fi >= len(falls):
            break
        f = int(falls[fi])
        high_ns = (f - int(r)) * dt_ns
        if i + 1 < len(rises):
            low_ns = (int(rises[i + 1]) - f) * dt_ns
        else:
            low_ns = (len(logic) - f) * dt_ns
        pulses.append((int(r), float(high_ns), float(low_ns)))
        fi += 1
    return pulses


def pulses_to_frames(pulses):
    """按复位切帧，每帧: dict(bits, start_idx, end_idx, duration_ns)"""
    frames = []
    bits = []
    start_idx = None
    end_idx = None
    for idx, high_ns, low_ns in pulses:
        if high_ns < 50:
            continue
        if start_idx is None:
            start_idx = idx
        bits.append(0 if high_ns < T0H_MAX_NS else 1)
        end_idx = idx
        if low_ns >= RESET_MIN_NS:
            if bits:
                frames.append(
                    {
                        "bits": bits,
                        "start_idx": start_idx,
                        "end_idx": end_idx,
                        "nbit": len(bits),
                    }
                )
            bits = []
            start_idx = None
            end_idx = None
    if bits:
        frames.append(
            {
                "bits": bits,
                "start_idx": start_idx,
                "end_idx": end_idx,
                "nbit": len(bits),
            }
        )
    return frames


def bits_to_bytes(bits):
    out = []
    for i in range(0, len(bits) - 7, 8):
        b = 0
        for k in range(8):
            b = (b << 1) | bits[i + k]
        out.append(b)
    return out, len(bits) % 8


def bits_to_leds_grb(bits):
    by, rem = bits_to_bytes(bits)
    leds = []
    for i in range(0, len(by) - 2, 3):
        g, r, b = by[i], by[i + 1], by[i + 2]
        leds.append((r, g, b))
    return leds, rem, len(by) % 3


def mismatch_bits(a, b, n=None):
    if n is None:
        n = min(len(a), len(b))
    else:
        n = min(n, len(a), len(b))
    if n <= 0:
        return 0, n, []
    bad = [i for i in range(n) if a[i] != b[i]]
    return len(bad), n, bad


def best_bit_shift(a, b, max_shift=24, window=512):
    """扫描 bit 错位，返回 (best_shift, mismatch, compared)"""
    best = (0, window, window)
    for sh in range(-max_shift, max_shift + 1):
        if sh >= 0:
            aa, bb = a[sh:], b
        else:
            aa, bb = a, b[-sh:]
        m = min(len(aa), len(bb), window)
        if m < 64:
            continue
        bad = sum(1 for i in range(m) if aa[i] != bb[i])
        if bad < best[1]:
            best = (sh, bad, m)
    return best


def rainbow_score(leds, max_n=32):
    """粗测是否像色相递变彩虹：相邻灯色差是否较规律。返回 0~1。"""
    n = min(len(leds), max_n)
    if n < 4:
        return 0.0
    # 用简单 R-G 差当伪色相
    h = np.array([float(r) - float(g) for r, g, b in leds[:n]])
    dh = np.diff(h)
    if len(dh) < 2:
        return 0.0
    # 递变方向一致比例
    signs = np.sign(dh)
    signs = signs[signs != 0]
    if len(signs) < 2:
        return 0.0
    same = np.mean(signs == signs[0])
    return float(same)


def find_stuck_high(logic: np.ndarray, dt_s: float, min_us=200.0):
    """找持续高电平段（疑似错误结束/冻高），返回 [(start_idx, dur_us)]"""
    dt_us = float(dt_s) * 1e6
    d = np.diff(logic.astype(np.int8))
    rises = np.where(d == 1)[0] + 1
    falls = np.where(d == -1)[0] + 1
    out = []
    fi = 0
    for r in rises:
        while fi < len(falls) and falls[fi] <= r:
            fi += 1
        if fi >= len(falls):
            dur = (len(logic) - int(r)) * dt_us
            if dur >= min_us:
                out.append((int(r), dur))
            break
        f = int(falls[fi])
        dur = (f - int(r)) * dt_us
        # 正常 WS2812 bit 高 < 1us；这里找异常长高
        if dur >= min_us:
            out.append((int(r), dur))
        fi += 1
    return out


def summarize_channel(name, frames, dt_s, t0):
    lines = []
    lines.append(f"\n======== {name} ========")
    lines.append(f"帧数: {len(frames)}")
    for i, fr in enumerate(frames[:MAX_FRAMES_PRINT]):
        leds, rem_bit, rem_byte = bits_to_leds_grb(fr["bits"])
        t_start = (t0 + fr["start_idx"] * dt_s) * 1e6
        dur_us = (fr["end_idx"] - fr["start_idx"]) * dt_s * 1e6 + BIT_PERIOD_NS / 1000.0
        expect_us = fr["nbit"] * BIT_PERIOD_NS / 1000.0
        lines.append(
            f"  帧{i}: bits={fr['nbit']} leds≈{len(leds)} "
            f"余bit={rem_bit} 余B={rem_byte} "
            f"t0={t_start:.1f}us 跨度≈{dur_us:.1f}us (期望≈{expect_us:.1f}us)"
        )
        if leds:
            head = " ".join(f"({r:02X},{g:02X},{b:02X})" for r, g, b in leds[:5])
            lines.append(f"       前5灯 RGB: {head}")
            lines.append(f"       彩虹倾向={rainbow_score(leds):.2f}")
    if len(frames) > MAX_FRAMES_PRINT:
        lines.append(f"  ... 另有 {len(frames) - MAX_FRAMES_PRINT} 帧省略")
    return lines, frames


def align_and_compare(f1, f2, dt_s, t0):
    lines = []
    lines.append("\n======== CH1 vs CH2 逐帧对比 ========")
    n = min(len(f1), len(f2))
    if n == 0:
        lines.append("无帧可对比")
        return lines

    longer = []
    for i in range(n):
        a, b = f1[i], f2[i]
        ta = (t0 + a["start_idx"] * dt_s) * 1e6
        tb = (t0 + b["start_idx"] * dt_s) * 1e6
        bit_bad, bit_n, bad_idx = mismatch_bits(a["bits"], b["bits"])
        la, _, _ = bits_to_leds_grb(a["bits"])
        lb, _, _ = bits_to_leds_grb(b["bits"])
        nled = min(len(la), len(lb))
        if COMPARE_LEDS > 0:
            nled = min(nled, COMPARE_LEDS)
        led_bad = sum(1 for k in range(nled) if la[k] != lb[k])
        sh, sh_bad, sh_n = best_bit_shift(a["bits"], b["bits"])

        dbit = b["nbit"] - a["nbit"]
        flag = []
        if abs(dbit) >= 24:
            flag.append(f"长度差{dbit:+d}bit")
            if dbit > 0:
                longer.append(i)
        if bit_n and bit_bad / bit_n > 0.01:
            flag.append(f"bit错{bit_bad}/{bit_n}")
        if nled and led_bad:
            flag.append(f"灯错{led_bad}/{nled}")
        if sh != 0 and sh_bad < bit_bad:
            flag.append(f"疑似错位shift={sh:+d}(错{sh_bad}/{sh_n})")

        mark = " | ".join(flag) if flag else "OK"
        lines.append(
            f"  帧{i}: CH1={a['nbit']}b/{len(la)}L  CH2={b['nbit']}b/{len(lb)}L  "
            f"Δt开={tb - ta:.1f}us  {mark}"
        )
        if bad_idx and i < 3:
            lines.append(f"       首错 bit@{bad_idx[0]}")

    if len(f1) != len(f2):
        lines.append(f"  帧数不等: CH1={len(f1)} CH2={len(f2)}")
    if longer:
        lines.append(f"  输出偏长帧: {longer}")
    else:
        lines.append("  未发现输出明显偏长（|Δbits|≥24）")
    return lines


def main():
    csv_path = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_CSV
    out_path = csv_path.with_name("argb_wave_check_report.txt")

    report = []
    report.append(f"文件: {csv_path}")
    report.append(f"大小: {csv_path.stat().st_size} bytes")

    print("读取 CSV ...")
    t0, dt, ch1, ch2 = load_rigol_csv(csv_path)
    n = len(ch1)
    report.append(f"点数={n}  dt={dt * 1e9:.3f}ns  时长={n * dt * 1e3:.3f}ms  t0={t0}s")
    report.append(f"CH1 V: min={ch1.min():.3f} max={ch1.max():.3f} mean={ch1.mean():.3f}")
    report.append(f"CH2 V: min={ch2.min():.3f} max={ch2.max():.3f} mean={ch2.mean():.3f}")

    thr = VTH
    if (ch1 >= thr).sum() == 0 and (ch2 >= thr).sum() == 0:
        vmax = max(float(ch1.max()), float(ch2.max()))
        thr = max(0.8, 0.4 * vmax)
        report.append(f"原门限无跳变，改用 thr={thr:.2f}V")
    else:
        report.append(f"门限 thr={thr}V")

    l1 = to_logic(ch1, thr)
    l2 = to_logic(ch2, thr)
    report.append(f"高电平占比 CH1={l1.mean() * 100:.3f}% CH2={l2.mean() * 100:.3f}%")

    stuck2 = find_stuck_high(l2, dt, min_us=200.0)
    report.append(f"CH2 持续高≥200us 段数: {len(stuck2)}")
    for idx, dur in stuck2[:8]:
        report.append(f"  @t={(t0 + idx * dt) * 1e6:.1f}us  dur={dur:.1f}us")

    print("抽脉冲 / 切帧 ...")
    p1 = find_pulses(l1, dt)
    p2 = find_pulses(l2, dt)
    f1 = pulses_to_frames(p1)
    f2 = pulses_to_frames(p2)

    # 位宽统计
    def pulse_stats(name, pulses):
        if not pulses:
            return [f"{name}: 无脉冲"]
        highs = np.array([p[1] for p in pulses])
        periods = np.array([p[1] + p[2] for p in pulses if p[2] < RESET_MIN_NS])
        z = highs[highs < T0H_MAX_NS]
        o = highs[highs >= T0H_MAX_NS]
        lines = [
            f"{name} 脉冲={len(pulses)}  "
            f"high ns med={np.median(highs):.0f}  "
            f"0码={len(z)}(avg {z.mean():.0f}ns) 1码={len(o)}(avg {o.mean():.0f}ns)"
            if len(z) and len(o)
            else f"{name} 脉冲={len(pulses)}"
        ]
        if len(periods):
            lines.append(
                f"  位周期 med={np.median(periods):.0f}ns "
                f"(标称 {BIT_PERIOD_NS:.0f}ns)"
            )
        return lines

    report.extend(pulse_stats("CH1", p1))
    report.extend(pulse_stats("CH2", p2))

    # 0/1 码数量差：预装载关闭时典型症状是 CH2 的 1 码远少于 CH1
    def count01(pulses):
        highs = np.array([p[1] for p in pulses]) if pulses else np.array([])
        if len(highs) == 0:
            return 0, 0
        return int((highs < T0H_MAX_NS).sum()), int((highs >= T0H_MAX_NS).sum())

    z1, o1 = count01(p1)
    z2, o2 = count01(p2)
    report.append(f"0/1码对比 CH1=({z1}/{o1}) CH2=({z2}/{o2})  Δ1码={o2 - o1:+d}")
    if o1 > 0 and o2 < o1 * 0.6:
        report.append(
            "  !! CH2 的 1 码明显偏少，高度怀疑 TIM OC 预装载被关闭导致 CC-DMA 搅乱位宽"
        )

    lines1, f1 = summarize_channel("CH1 输入", f1, dt, t0)
    lines2, f2 = summarize_channel("CH2 输出", f2, dt, t0)
    report.extend(lines1)
    report.extend(lines2)
    report.extend(align_and_compare(f1, f2, dt, t0))

    text = "\n".join(report) + "\n"
    out_path.write_text(text, encoding="utf-8")
    print(text)
    print(f"报告已写: {out_path}")


if __name__ == "__main__":
    main()
