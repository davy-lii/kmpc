#!/usr/bin/env python3
"""P0 T0–T5 复算：CSV 判定树 + bag 250 Hz 到达间隔 / 4 ms Δq / 反馈新鲜度。"""
from __future__ import annotations

import json
import math
import re
import sqlite3
import struct
from collections import defaultdict
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path("/home/nvidia/workspaces/kmpc")
CSV_DIR = ROOT / "logs/jitter"
BAG_DIR = ROOT / "bags"
OUT = Path(__file__).resolve().parent / "p0_T0T5_analysis.json"

JOINTS = [
    "Chassis_Y_Joint1",
    "Chassis_Y_Joint2",
    "Chassis_Y_Joint3",
    "Chassis_Z_Joint4",
    "RightArm_Z_Joint1",
    "RightArm_Z_Joint2",
    "RightArm_Z_Joint3",
    "RightArm_Z_Joint4",
    "RightArm_Z_Joint5",
    "RightArm_Z_Joint6",
    "RightArm_Z_Joint7",
    "LeftArm_Z_Joint1",
    "LeftArm_Z_Joint2",
    "LeftArm_Z_Joint3",
    "LeftArm_Z_Joint4",
    "LeftArm_Z_Joint5",
    "LeftArm_Z_Joint6",
    "LeftArm_Z_Joint7",
]
SHORT = [
    "J1", "J2", "J3", "J4",
    "R1", "R2", "R3", "R4", "R5", "R6", "R7",
    "L1", "L2", "L3", "L4", "L5", "L6", "L7",
]
R2, L1, L2, L7, J3, R3, R6 = 5, 11, 12, 17, 2, 6, 9
RAD2DEG = 180.0 / math.pi
FOCUS = [R2, L1, L2, L7, J3, R3, R6, 0, 4, 10]

TRIALS = {
    "T0": dict(dq_scale=0.10, accel_s=0.50, mode="stream", v_deg=6.303),
    "T1": dict(dq_scale=0.05, accel_s=0.25, mode="stream", v_deg=3.151),
    "T2": dict(dq_scale=0.05, accel_s=0.50, mode="stream", v_deg=3.151),
    "T3": dict(dq_scale=0.10, accel_s=0.50, mode="motion", v_deg=6.303),
    "T4": dict(dq_scale=0.10, accel_s=0.50, mode="stream", v_deg=6.303),
    "T5": dict(dq_scale=0.10, accel_s=0.50, mode="stream", v_deg=6.303),
}

_RE_NBRK = re.compile(r"\bnbrk=(\d+)")
_RE_HELD = re.compile(r"\bheld=(True|False)")
_RE_SFIX = re.compile(r"\bsfix=(\d+)")


def align(off: int, a: int) -> int:
    return (off + (a - 1)) & ~(a - 1)


class Cdr:
    def __init__(self, data: bytes) -> None:
        self.b = data
        self.o = 4

    def al(self, a: int) -> None:
        self.o = align(self.o, a)

    def i32(self) -> int:
        self.al(4)
        v = struct.unpack_from("<i", self.b, self.o)[0]
        self.o += 4
        return v

    def u32(self) -> int:
        self.al(4)
        v = struct.unpack_from("<I", self.b, self.o)[0]
        self.o += 4
        return v

    def f32(self) -> float:
        self.al(4)
        v = struct.unpack_from("<f", self.b, self.o)[0]
        self.o += 4
        return v

    def s(self) -> str:
        n = self.u32()
        raw = self.b[self.o : self.o + n]
        self.o += n
        if n and raw[-1:] == b"\x00":
            raw = raw[:-1]
        return raw.decode("utf-8", "replace")

    def sa(self) -> list[str]:
        return [self.s() for _ in range(self.u32())]

    def f32a(self) -> list[float]:
        n = self.u32()
        self.al(4)
        vs = struct.unpack_from("<" + "f" * n, self.b, self.o)
        self.o += 4 * n
        return list(vs)

    def f64a(self) -> list[float]:
        n = self.u32()
        self.al(8)
        vs = struct.unpack_from("<" + "d" * n, self.b, self.o)
        self.o += 8 * n
        return list(vs)

    def header(self) -> tuple[float, str]:
        return self.i32() + self.u32() * 1e-9, self.s()


def parse_js_pos(data: bytes) -> tuple[float, list[str], np.ndarray]:
    r = Cdr(data)
    st, _ = r.header()
    names = r.sa()
    pos = np.asarray(r.f64a(), dtype=np.float64)
    return st, names, pos


def parse_stream(data: bytes) -> tuple[float, int, np.ndarray]:
    r = Cdr(data)
    st, _ = r.header()
    rid = r.i32()
    return st, rid, np.asarray(r.f32a(), dtype=np.float64)


def parse_motion(data: bytes) -> tuple[float, int, np.ndarray, float]:
    r = Cdr(data)
    st, _ = r.header()
    rid = r.i32()
    j = np.asarray(r.f32a(), dtype=np.float64)
    _acc, _dec, spd = r.f32(), r.f32(), r.f32()
    return st, rid, j, spd


def dt_stats(ms: np.ndarray) -> dict:
    if ms.size == 0:
        return {}
    return dict(
        n=int(ms.size),
        mean=float(ms.mean()),
        med=float(np.median(ms)),
        std=float(ms.std()),
        p05=float(np.percentile(ms, 5)),
        p95=float(np.percentile(ms, 95)),
        p99=float(np.percentile(ms, 99)),
        min=float(ms.min()),
        max=float(ms.max()),
        frac_out_0p5=float(np.mean(np.abs(ms - 4.0) > 0.5)),
        frac_out_1p0=float(np.mean(np.abs(ms - 4.0) > 1.0)),
        n_gt_8ms=int(np.sum(ms > 8.0)),
    )


def meas_hold_stats(meas: np.ndarray, t: np.ndarray, stamp: np.ndarray) -> dict:
    """meas 保持结构：相邻行完全相同的比例、换新值间隔、stamp 是否随行更新。"""
    if meas.shape[0] < 3:
        return {}
    same = np.all(np.isclose(meas[1:], meas[:-1], rtol=0, atol=0), axis=1)
    # 焦点轴同时冻结
    focus = meas[:, FOCUS]
    same_focus = np.all(np.isclose(focus[1:], focus[:-1], rtol=0, atol=0), axis=1)
    chg = np.where(~same_focus)[0]
    gaps = []
    if chg.size >= 2:
        gaps = (t[chg[1:]] - t[chg[:-1]]).tolist()
    stamp_ok = np.isfinite(stamp)
    stamp_same = np.zeros(max(len(stamp) - 1, 0), dtype=bool)
    if stamp_ok.sum() > 2:
        stamp_same = np.isclose(stamp[1:], stamp[:-1], rtol=0, atol=1e-9) & stamp_ok[1:] & stamp_ok[:-1]
    nuniq = [int(len(np.unique(np.round(meas[:, i], 10)))) for i in FOCUS]
    return dict(
        n=int(meas.shape[0]),
        frac_all_hold=float(same.mean()),
        frac_focus_hold=float(same_focus.mean()),
        n_unique_focus=dict(zip([SHORT[i] for i in FOCUS], nuniq)),
        change_gap_s=dict(
            med=float(np.median(gaps)) if gaps else None,
            p10=float(np.percentile(gaps, 10)) if gaps else None,
            p90=float(np.percentile(gaps, 90)) if gaps else None,
        ),
        frac_stamp_repeat=float(stamp_same.mean()) if stamp_same.size else None,
        stamp_updates_when_meas_held=float(
            np.mean((~stamp_same) & same_focus[: len(stamp_same)])
        )
        if stamp_same.size
        else None,
    )


def cmd_reverse_stats(cmd: np.ndarray, t: np.ndarray, eps_deg: float = 0.002) -> dict:
    """输出命令反向：同轴 Δq 连续反号（不含 QP dq）。"""
    out = {}
    dc = np.diff(cmd, axis=0) * RAD2DEG
    for i, name in enumerate(SHORT):
        d = dc[:, i]
        sig = np.sign(d)
        big = np.abs(d) >= eps_deg
        rev = 0
        travel = 0.0
        for k in range(1, len(d)):
            if big[k] and big[k - 1] and sig[k] * sig[k - 1] < 0:
                rev += 1
                travel += abs(d[k])
        nz = np.where(np.abs(d) >= 1e-6)[0]
        last_nz = float(d[nz[-1]]) if nz.size else 0.0
        last_t = float(t[nz[-1] + 1]) if nz.size else None
        out[name] = dict(
            n_rev=int(rev),
            rev_travel_deg=float(travel),
            last_nz_step_deg=last_nz,
            last_nz_t=last_t,
        )
    return out


def longest_const_run(step: np.ndarray, rel: float = 1e-9) -> tuple[int, float]:
    """最长等步长 streak 及其步长。"""
    if step.size < 2:
        return 0, float("nan")
    best_n, best_v, cur_n, cur_v = 1, step[0], 1, step[0]
    for x in step[1:]:
        if abs(x - cur_v) <= max(rel, rel * abs(cur_v)):
            cur_n += 1
        else:
            if cur_n > best_n:
                best_n, best_v = cur_n, cur_v
            cur_n, cur_v = 1, x
    if cur_n > best_n:
        best_n, best_v = cur_n, cur_v
    return int(best_n), float(best_v)


def motion_segments(df: pd.DataFrame, cmd: np.ndarray, t: np.ndarray) -> list[dict]:
    enable = df["enable"].fillna(0).to_numpy() > 0.5
    finite = np.isfinite(cmd).all(axis=1)
    dc = np.zeros(len(df))
    dc[1:] = np.nanmax(np.abs(np.diff(cmd, axis=0)), axis=1)
    moving = enable & finite & (dc * RAD2DEG > 0.001)
    # 填补短暂停顿 < 0.15 s
    segs = []
    i = 0
    n = len(moving)
    while i < n:
        if not moving[i]:
            i += 1
            continue
        j = i
        while j < n:
            if moving[j]:
                j += 1
                continue
            k = j
            while k < n and (not moving[k]) and (t[k] - t[j] < 0.15):
                k += 1
            if k < n and moving[k] and (t[k] - t[j] < 0.15):
                j = k
                continue
            break
        if t[min(j, n - 1)] - t[i] >= 0.35:
            segs.append((i, min(j, n)))
        i = max(j, i + 1)
    out = []
    for a, b in segs:
        sl = slice(a, b)
        r2 = cmd[sl, R2] * RAD2DEG
        out.append(
            dict(
                i0=int(a),
                i1=int(b),
                t0=float(t[a]),
                t1=float(t[b - 1]),
                dur=float(t[b - 1] - t[a]),
                r2_start=float(r2[0]),
                r2_end=float(r2[-1]),
                r2_span=float(r2[-1] - r2[0]),
                epoch0=float(df["cmd_stamp_s"].iloc[a]) if np.isfinite(df["cmd_stamp_s"].iloc[a]) else None,
                epoch1=float(df["cmd_stamp_s"].iloc[b - 1]) if np.isfinite(df["cmd_stamp_s"].iloc[b - 1]) else None,
            )
        )
    return out


def aligned_err(
    meas: np.ndarray, cmd: np.ndarray, js_s: np.ndarray, cmd_s: np.ndarray
) -> dict:
    """用 header stamp 把 cmd 插到 meas 时刻。"""
    raw = np.nanmax(np.abs((meas - cmd) * RAD2DEG), axis=1)
    msk = np.isfinite(js_s) & np.isfinite(cmd_s) & np.isfinite(cmd).all(axis=1)
    if msk.sum() < 20:
        return dict(raw_peak=float(np.nanmax(raw)), aligned_peak=None, n=int(msk.sum()))
    t_c = cmd_s[msk]
    order = np.argsort(t_c)
    t_c = t_c[order]
    cmd_o = cmd[msk][order]
    # 去重 stamp
    _, uniq = np.unique(t_c, return_index=True)
    t_c = t_c[uniq]
    cmd_o = cmd_o[uniq]
    t_m = js_s[msk]
    if t_c.size < 5:
        return dict(raw_peak=float(np.nanmax(raw)), aligned_peak=None, n=int(msk.sum()))
    aligned = np.empty_like(cmd[msk])
    for j in range(cmd.shape[1]):
        aligned[:, j] = np.interp(t_m, t_c, cmd_o[:, j])
    al = np.nanmax(np.abs((meas[msk] - aligned) * RAD2DEG), axis=1)
    lag_ms = (js_s[msk] - cmd_s[msk]) * 1e3
    return dict(
        raw_peak=float(np.nanmax(raw)),
        aligned_peak=float(np.nanmax(al)),
        aligned_med=float(np.nanmedian(al)),
        n=int(msk.sum()),
        stamp_lag_ms=dict(
            med=float(np.nanmedian(lag_ms)),
            p05=float(np.nanpercentile(lag_ms, 5)),
            p95=float(np.nanpercentile(lag_ms, 95)),
        ),
    )


def analyze_csv(tag: str) -> dict:
    path = CSV_DIR / f"p0_{tag}" / "jitter.csv"
    df = pd.read_csv(path)
    t = df["t_s"].to_numpy()
    cmd = df[[f"{j}_cmd" for j in JOINTS]].to_numpy()
    meas = df[[f"{j}_meas" for j in JOINTS]].to_numpy()
    status = df["status"].fillna("").astype(str)
    nbrk = status.map(lambda s: int(m.group(1)) if (m := _RE_NBRK.search(s)) else -1).to_numpy()
    held = status.map(lambda s: m.group(1) == "True" if (m := _RE_HELD.search(s)) else False).to_numpy()
    sfix = status.map(lambda s: int(m.group(1)) if (m := _RE_SFIX.search(s)) else -1).to_numpy()
    js_s = df["js_stamp_s"].to_numpy()
    cmd_s = df["cmd_stamp_s"].to_numpy()
    err = df["err_inf_deg"].to_numpy()
    flips = int(df["dq_sign_flips_cum"].iloc[-1])

    segs = motion_segments(df, cmd, t)
    meta = TRIALS[tag]
    a_bar = (meta["dq_scale"] * 1.10) / meta["accel_s"]  # rad/s²

    seg_out = []
    for k, seg in enumerate(segs):
        sl = slice(seg["i0"], seg["i1"])
        step = np.diff(cmd[sl, R2]) * RAD2DEG
        n_eq, v_eq = longest_const_run(step, rel=1e-12)
        # 巡航窗：取等步长最长段对应的原索引
        cruise_step = v_eq if n_eq >= 8 else (float(np.median(step[np.abs(step) > 0.01])) if np.any(np.abs(step) > 0.01) else float("nan"))
        # 二阶差分反号（50 Hz 代理）
        a2 = np.diff(step)
        a2flip = float(np.mean(a2[1:] * a2[:-1] < 0)) if a2.size > 2 else None
        rev = cmd_reverse_stats(cmd[sl], t[sl])
        # 终端切断：各轴最后非零步 vs ā
        cutoff = {}
        for i, name in enumerate(SHORT):
            d = np.diff(cmd[sl, i]) * RAD2DEG
            nz = np.where(np.abs(d) >= 1e-5)[0]
            if nz.size == 0:
                continue
            last = float(d[nz[-1]])
            a_eq = abs(last) * math.pi / 180.0 / (0.02 ** 2)
            cutoff[name] = dict(
                last_nz_deg=last,
                a_eq_over_abar=float(a_eq / a_bar) if a_bar > 0 else None,
            )
        # 中段 1 s：nbrk 与仍在动的轴
        mid0 = seg["t0"] + 0.35 * seg["dur"]
        mid1 = seg["t0"] + 0.65 * seg["dur"]
        mid = (t >= mid0) & (t <= mid1)
        mid &= np.arange(len(t)) >= seg["i0"]
        mid &= np.arange(len(t)) < seg["i1"]
        still = {}
        if mid.any():
            for i, name in enumerate(SHORT):
                c = cmd[mid, i] * RAD2DEG
                still[name] = dict(
                    p2p=float(np.nanmax(c) - np.nanmin(c)),
                    med_step=float(np.nanmedian(np.abs(np.diff(c)))) if c.size > 2 else 0.0,
                )
        hold_after = (t >= seg["t1"]) & (t <= seg["t1"] + 1.5) & held
        hold_err = float(np.nanmax(err[hold_after])) if hold_after.any() else None
        # 对齐误差（本段）
        al = aligned_err(meas[sl], cmd[sl], js_s[sl], cmd_s[sl])
        hold_meas = meas_hold_stats(meas[sl], t[sl], js_s[sl])
        seg_out.append(
            dict(
                **seg,
                err_inf_peak=float(np.nanmax(err[sl])),
                aligned=al,
                r2_step=dict(
                    med=float(np.median(step)) if step.size else None,
                    longest_eq_n=n_eq,
                    longest_eq_deg=v_eq,
                    cruise_nom_20ms=float(meta["v_deg"] * 0.02),
                    a2flip_frac=a2flip,
                ),
                nbrk=dict(
                    min=int(nbrk[sl].min()) if (nbrk[sl] >= 0).any() else None,
                    med=float(np.median(nbrk[sl][nbrk[sl] >= 0])) if (nbrk[sl] >= 0).any() else None,
                    max=int(nbrk[sl].max()) if (nbrk[sl] >= 0).any() else None,
                ),
                sfix_max=int(sfix[sl].max()) if (sfix[sl] >= 0).any() else None,
                held_end=bool(held[seg["i1"] - 1] if seg["i1"] <= len(held) else False),
                hold_err_1p5s=hold_err,
                reverse={n: rev[n] for n in ["R2", "L1", "L2", "L7", "J1", "J3", "R3"] if n in rev},
                cutoff_focus={n: cutoff[n] for n in cutoff if n in {"R2", "L1", "L2", "L7", "J1", "R3", "R6"}},
                mid_still={n: v for n, v in still.items() if v["p2p"] > 0.01},
                meas_hold=hold_meas,
            )
        )

    # 全局保持（走路段并起来）
    en = df["enable"].fillna(0).to_numpy() > 0.5
    fin = np.isfinite(cmd[:, R2])
    glob_hold = meas_hold_stats(meas[en & fin], t[en & fin], js_s[en & fin]) if (en & fin).any() else {}
    glob_al = aligned_err(meas[en & fin], cmd[en & fin], js_s[en & fin], cmd_s[en & fin]) if (en & fin).any() else {}

    return dict(
        tag=tag,
        rows=int(len(df)),
        t_span=float(t[-1] - t[0]),
        flips_cum=flips,
        err_inf_global_peak=float(np.nanmax(err)),
        n_segments=len(seg_out),
        segments=seg_out,
        enable_meas_hold=glob_hold,
        enable_aligned_err=glob_al,
        a_bar=a_bar,
        **meta,
    )


def topic_map(con: sqlite3.Connection) -> dict[str, int]:
    return {n: i for i, n in con.execute("select id, name from topics")}


def analyze_bag(tag: str, csv_info: dict) -> dict:
    db = BAG_DIR / f"p0_{tag}" / f"p0_{tag}_0.db3"
    con = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
    tm = topic_map(con)
    meta = json.loads(Path(BAG_DIR / f"p0_{tag}" / "metadata.yaml").read_text().split("message_count:")[0] or "{}") if False else {}
    # counts
    counts = {n: con.execute("select count(*) from messages where topic_id=?", (i,)).fetchone()[0] for n, i in tm.items()}
    t0 = con.execute("select min(timestamp) from messages").fetchone()[0]
    t1 = con.execute("select max(timestamp) from messages").fetchone()[0]
    dur = (t1 - t0) / 1e9 if t0 and t1 else None
    rates = {n: (c / dur if dur else None) for n, c in counts.items()}

    out: dict = dict(counts=counts, duration_s=dur, rates_hz=rates)

    # --- stream_cmd timing per robot_id ---
    if tm.get("/xoip/robot/joint_stream_cmd") and counts.get("/xoip/robot/joint_stream_cmd", 0) > 10:
        rows = con.execute(
            "select timestamp, data from messages where topic_id=?",
            (tm["/xoip/robot/joint_stream_cmd"],),
        )
        by: dict[int, list] = defaultdict(list)
        for ts, data in rows:
            st, rid, j = parse_stream(data)
            by[rid].append((ts * 1e-9, st, j))
        per = {}
        for rid, seq in by.items():
            recv = np.diff([x[0] for x in seq]) * 1e3
            hdr = np.diff([x[1] for x in seq]) * 1e3
            per[str(rid)] = dict(
                n=len(seq),
                nj=int(len(seq[0][2])),
                recv_ms=dt_stats(recv),
                hdr_ms=dt_stats(hdr),
            )
        out["stream"] = per

        # 4 ms Δq on robot 1 joint 1 (R2), only inside CSV motion epochs
        seq = by.get(1, [])
        if seq and csv_info.get("segments"):
            t_recv = np.array([x[0] for x in seq])
            q_r2 = np.array([float(x[2][1]) for x in seq])  # already deg
            cruise_dq = []
            for seg in csv_info["segments"]:
                e0, e1 = seg.get("epoch0"), seg.get("epoch1")
                if not e0 or not e1:
                    continue
                m = (t_recv >= e0) & (t_recv <= e1)
                if m.sum() < 20:
                    continue
                dq = np.diff(q_r2[m])
                # 取 |dq| 最大的连续等分平台
                n_eq, v_eq = longest_const_run(dq, rel=1e-5)
                a2 = np.diff(dq)
                cruise_dq.append(
                    dict(
                        n=int(m.sum()),
                        dq_med=float(np.median(dq)),
                        dq_abs_med=float(np.median(np.abs(dq))),
                        longest_eq_n=n_eq,
                        longest_eq_deg=v_eq,
                        nom_4ms=float(TRIALS[tag]["v_deg"] * 0.004),
                        a2flip_frac=float(np.mean(a2[1:] * a2[:-1] < 0)) if a2.size > 2 else None,
                        dq_std=float(dq.std()),
                    )
                )
            out["stream_r2_4ms"] = cruise_dq

    # --- motion_cmd (T3) ---
    if tm.get("/xoip/robot/joint_motion_cmd") and counts.get("/xoip/robot/joint_motion_cmd", 0) > 10:
        rows = con.execute(
            "select timestamp, data from messages where topic_id=?",
            (tm["/xoip/robot/joint_motion_cmd"],),
        )
        by = defaultdict(list)
        for ts, data in rows:
            st, rid, j, spd = parse_motion(data)
            by[rid].append((ts * 1e-9, st, j, spd))
        per = {}
        for rid, seq in by.items():
            recv = np.diff([x[0] for x in seq]) * 1e3
            per[str(rid)] = dict(
                n=len(seq),
                recv_ms=dict(
                    med=float(np.median(recv)),
                    std=float(recv.std()),
                    p05=float(np.percentile(recv, 5)),
                    p95=float(np.percentile(recv, 95)),
                    max=float(recv.max()),
                ),
                speed_med=float(np.median([x[3] for x in seq])),
            )
        out["motion"] = per

    # --- debug/q 4 ms (stream) or 20 ms (motion) ---
    if tm.get("/kmpc/debug/q") and counts.get("/kmpc/debug/q", 0) > 10:
        rows = list(
            con.execute(
                "select timestamp, data from messages where topic_id=?",
                (tm["/kmpc/debug/q"],),
            )
        )
        t_recv, q_r2, hdr = [], [], []
        names0 = None
        r2_idx = 5
        for ts, data in rows:
            st, names, pos = parse_js_pos(data)
            if names0 is None:
                names0 = names
                if "RightArm_Z_Joint2" in names:
                    r2_idx = names.index("RightArm_Z_Joint2")
            t_recv.append(ts * 1e-9)
            hdr.append(st)
            q_r2.append(float(pos[r2_idx]) * RAD2DEG)
        t_recv = np.array(t_recv)
        q_r2 = np.array(q_r2)
        recv_ms = np.diff(t_recv) * 1e3
        out["debug_q"] = dict(
            n=len(q_r2),
            recv_ms=dt_stats(recv_ms) if np.median(recv_ms) < 10 else dict(
                med=float(np.median(recv_ms)),
                std=float(recv_ms.std()),
                p05=float(np.percentile(recv_ms, 5)),
                p95=float(np.percentile(recv_ms, 95)),
                max=float(recv_ms.max()),
            ),
        )
        if csv_info.get("segments"):
            segs = []
            for seg in csv_info["segments"]:
                e0, e1 = seg.get("epoch0"), seg.get("epoch1")
                if not e0 or not e1:
                    continue
                m = (t_recv >= e0) & (t_recv <= e1)
                if m.sum() < 10:
                    continue
                dq = np.diff(q_r2[m])
                n_eq, v_eq = longest_const_run(dq, rel=1e-12)
                a2 = np.diff(dq)
                segs.append(
                    dict(
                        n=int(m.sum()),
                        dq_med=float(np.median(dq)),
                        longest_eq_n=n_eq,
                        longest_eq_deg=v_eq,
                        a2flip_frac=float(np.mean(a2[1:] * a2[:-1] < 0)) if a2.size > 2 else None,
                        dt_med_ms=float(np.median(np.diff(t_recv[m]) * 1e3)),
                    )
                )
            out["debug_q_r2"] = segs

    # --- joint_states freshness ---
    if tm.get("/joint_states") and counts.get("/joint_states", 0) > 10:
        rows = con.execute(
            "select timestamp, data from messages where topic_id=?",
            (tm["/joint_states"],),
        )
        t_recv, hdr, r2, l1, l7 = [], [], [], [], []
        idx = {}
        for ts, data in rows:
            st, names, pos = parse_js_pos(data)
            if not idx:
                for key in ("RightArm_Z_Joint2", "LeftArm_Z_Joint1", "LeftArm_Z_Joint7", "Chassis_Y_Joint3"):
                    if key in names:
                        idx[key] = names.index(key)
            t_recv.append(ts * 1e-9)
            hdr.append(st)
            r2.append(float(pos[idx["RightArm_Z_Joint2"]]) * RAD2DEG)
            l1.append(float(pos[idx["LeftArm_Z_Joint1"]]) * RAD2DEG)
            l7.append(float(pos[idx["LeftArm_Z_Joint7"]]) * RAD2DEG)
        t_recv = np.array(t_recv)
        hdr = np.array(hdr)
        r2 = np.array(r2)
        recv_ms = np.diff(t_recv) * 1e3
        hdr_ms = np.diff(hdr) * 1e3
        # distinct: 相邻完全相同
        same = (np.diff(r2) == 0) & (np.diff(np.array(l1)) == 0) & (np.diff(np.array(l7)) == 0)
        chg = np.where(np.diff(r2) != 0)[0]
        gaps = (t_recv[chg[1:]] - t_recv[chg[:-1]]) if chg.size >= 2 else np.array([])
        nuniq_r2 = len(np.unique(np.round(r2, 6)))
        out["joint_states"] = dict(
            n=int(len(r2)),
            recv_hz=float(len(r2) / dur) if dur else None,
            recv_ms=dict(med=float(np.median(recv_ms)), std=float(recv_ms.std()), max=float(recv_ms.max())),
            hdr_ms=dict(med=float(np.median(hdr_ms)), std=float(hdr_ms.std()), max=float(hdr_ms.max())),
            frac_r2l1l7_hold=float(same.mean()),
            n_unique_r2=int(nuniq_r2),
            r2_change_gap_s=dict(
                med=float(np.median(gaps)) if gaps.size else None,
                p10=float(np.percentile(gaps, 10)) if gaps.size else None,
                p90=float(np.percentile(gaps, 90)) if gaps.size else None,
            ),
            hdr_equals_recv=float(np.median(np.abs((t_recv - hdr) * 1e3))),
        )
        # 走路窗内
        if csv_info.get("segments"):
            win = []
            for seg in csv_info["segments"]:
                e0, e1 = seg.get("epoch0"), seg.get("epoch1")
                if not e0 or not e1:
                    continue
                m = (t_recv >= e0) & (t_recv <= e1)
                if m.sum() < 10:
                    continue
                rr = r2[m]
                same_w = np.mean(np.diff(rr) == 0)
                ch = np.where(np.diff(rr) != 0)[0]
                tw = t_recv[m]
                gp = (tw[ch[1:]] - tw[ch[:-1]]) if ch.size >= 2 else np.array([])
                win.append(
                    dict(
                        n=int(m.sum()),
                        n_unique=int(len(np.unique(np.round(rr, 6)))),
                        frac_hold=float(same_w),
                        gap_med_s=float(np.median(gp)) if gp.size else None,
                    )
                )
            out["joint_states_motion"] = win
    con.close()
    return out


def main() -> None:
    report = {}
    for tag in ["T0", "T1", "T2", "T3", "T4", "T5"]:
        print(f"=== CSV {tag} ===", flush=True)
        csv_info = analyze_csv(tag)
        print(f"  segs={csv_info['n_segments']} flips={csv_info['flips_cum']} err_peak={csv_info['err_inf_global_peak']:.4f}")
        for i, s in enumerate(csv_info["segments"]):
            print(
                f"  seg{i} t={s['t0']:.2f}-{s['t1']:.2f} dur={s['dur']:.2f} "
                f"R2 {s['r2_start']:.2f}->{s['r2_end']:.2f} err={s['err_inf_peak']:.3f} "
                f"eq={s['r2_step']['longest_eq_n']}x {s['r2_step']['longest_eq_deg']:.6f}° "
                f"al={s['aligned'].get('aligned_peak')}"
            )
        print(f"=== BAG {tag} ===", flush=True)
        bag_info = analyze_bag(tag, csv_info)
        print("  rates", {k: round(v, 2) if v else v for k, v in bag_info.get("rates_hz", {}).items()})
        if "stream" in bag_info:
            r = bag_info["stream"].get("1", {})
            print("  stream rid1 recv", r.get("recv_ms"))
        if "joint_states" in bag_info:
            print("  js", bag_info["joint_states"])
        report[tag] = dict(csv=csv_info, bag=bag_info)

    # T0 vs 旧基线
    base = CSV_DIR / "20260910T070606Z" / "jitter.csv"
    if base.exists():
        df = pd.read_csv(base)
        report["baseline_20260910T070606Z"] = dict(
            rows=int(len(df)),
            err_peak=float(df["err_inf_deg"].max()),
            flips=int(df["dq_sign_flips_cum"].iloc[-1]),
        )
        print("baseline", report["baseline_20260910T070606Z"])

    OUT.write_text(json.dumps(report, indent=2, ensure_ascii=False, default=str))
    print("wrote", OUT)


if __name__ == "__main__":
    main()
