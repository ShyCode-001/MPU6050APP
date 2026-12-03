"""Rectangle geometry metrics from the 15D_ALL_LIVE causal replay output.

Corners are detected as stationary runs (SHOE) with duration >= 0.15 s after
initialization; each corner is the mean position over its stationary run.
The visited order is time order: A (start), B, C, D, ... A_end (last run).
All numbers are honest outputs of the algorithm — no smoothing or correction.
"""
import sys
import numpy as np
import pandas as pd

MIN_RUN_S = 0.15


def corners_of(path):
    d = pd.read_csv(path)
    t = d.time_s.values
    st = d.stationary.values.astype(bool)
    m = d.initialized.astype(bool).values
    p = d[["px", "py", "pz"]].values
    runs = []
    i = 0
    while i < len(t):
        if st[i] and m[i]:
            j = i
            while j + 1 < len(t) and st[j + 1] and m[j]:
                j += 1
            if t[j] - t[i] >= MIN_RUN_S:
                runs.append(slice(i, j + 1))
            i = j + 1
        else:
            i += 1
    c = [p[r].mean(axis=0) for r in runs]
    return c, d


def main(path):
    c, d = corners_of(path)
    print("detected corners (stationary runs >= %.2f s): %d" % (MIN_RUN_S, len(c)))
    for k, x in enumerate(c):
        print("  %s: [%.4f, %.4f, %.4f] m" % ("ABCDEF"[k] if k < 6 else "?", *x))
    if len(c) < 5:
        print("not enough stationary corners for rectangle evaluation")
        return 1
    A, B, C, D = c[0], c[1], c[2], c[3]
    A_end = c[-1]
    xy = lambda x: x[:2]
    AB = np.linalg.norm(xy(B) - xy(A)) * 100
    BC = np.linalg.norm(xy(C) - xy(B)) * 100
    CD = np.linalg.norm(xy(D) - xy(C)) * 100
    DA = np.linalg.norm(xy(A_end) - xy(D)) * 100
    closing = np.linalg.norm(xy(A_end) - xy(A)) * 100
    ang = lambda u, v: np.degrees(np.arccos(np.clip(np.dot(u, v) / (np.linalg.norm(u) * np.linalg.norm(v)), -1, 1)))
    interior_B = ang(xy(A) - xy(B), xy(C) - xy(B))
    interior_C = ang(xy(B) - xy(C), xy(D) - xy(C))
    side_mae = np.mean(np.abs(np.array([AB, BC, CD]) - np.array([30.48, 21.0, 33.0])))
    angle_mae = np.mean(np.abs([interior_B - 90, interior_C - 90]))
    dp = np.linalg.norm(np.diff(d[["px", "py", "pz"]].values, axis=0), axis=1)
    z = d.pz.values
    print()
    print("边长:  AB=%.2f cm  BC=%.2f cm  CD=%.2f cm  DA(闭合)=%.2f cm" % (AB, BC, CD, DA))
    print("边长 MAE(对 30.48/21.0/33.0): %.2f cm" % side_mae)
    print("转角: B=%.1f°  C=%.1f°  MAE(对90°)=%.1f°" % (interior_B, interior_C, angle_mae))
    print("XY 闭合误差 (A_end vs A): %.2f cm" % closing)
    print("Z 峰峰值: %.2f cm" % ((z.max() - z.min()) * 100))
    print("最大单帧位置跳变: %.2f cm" % (dp.max() * 100))
    print("末帧 p = [%.8f, %.8f, %.8f] m" % tuple(d.iloc[-1][["px", "py", "pz"]].values))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "reference/cpp_replay.csv"))
