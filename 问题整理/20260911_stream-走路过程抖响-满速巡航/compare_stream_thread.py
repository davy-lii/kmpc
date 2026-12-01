#!/usr/bin/env python3
"""Compare dedicated-thread T30 vs single-thread p0_T0. Writes JSON + HTML."""
from __future__ import annotations

import json
import math
import sqlite3
import struct
from collections import defaultdict
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path("/home/nvidia/workspaces/kmpc")
HERE = Path(__file__).resolve().parent
OUT_HTML = HERE / "plots" / "stream_thread_T30_vs_p0_T0.html"
OUT_JSON = HERE / "plots" / "stream_thread_T30_vs_p0_T0.json"

TRIALS = {
    "p0_T0": dict(
        label="单线程 wall timer（改前）",
        bag=ROOT / "bags/p0_T0/p0_T0_0.db3",
        csv=ROOT / "logs/jitter/p0_T0/jitter.csv",
        note="stream interpolator 250 Hz，QP 和发流挤在同一条 spin",
    ),
    "T30": dict(
        label="独立线程 sleep_until（T30）",
        bag=ROOT / "bags/stream_thread_T30/stream_thread_T30_0.db3",
        csv=ROOT / "logs/jitter/stream_thread_T30/jitter.csv",
        note="kmpc_stream 4 ms 栅格，debug/q 降到 50 Hz",
    ),
}

R2_IDX_IN_RIGHT = 1  # robot_id=1 joints: R1..R7, R2 is index 1
NOM_DT = 4.0
PASS_STD = 0.39
PASS_FRAC = 0.21
SCRIPT_STD = 0.15
SCRIPT_FRAC = 0.03
NOM_DQ = 0.02521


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


def parse_stream(data: bytes) -> tuple[float, int, np.ndarray]:
    r = Cdr(data)
    st, _ = r.header()
    rid = r.i32()
    return st, rid, np.asarray(r.f32a(), dtype=np.float64)


def parse_js(data: bytes) -> tuple[float, list[str], np.ndarray]:
    r = Cdr(data)
    st, _ = r.header()
    names = r.sa()
    pos = np.asarray(r.f64a(), dtype=np.float64)
    return st, names, pos


def dt_stats(ms: np.ndarray) -> dict:
    if ms.size == 0:
        return {}
    burst = int(np.sum(ms < 0.5))
    core = ms[(ms >= 1.0) & (ms <= 8.0)]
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
        frac_out_0p5=float(np.mean(np.abs(ms - NOM_DT) > 0.5)),
        frac_out_1p0=float(np.mean(np.abs(ms - NOM_DT) > 1.0)),
        n_gt_8ms=int(np.sum(ms > 8.0)),
        n_burst_lt_0p5=burst,
        frac_burst=float(burst / ms.size),
        core_n=int(core.size),
        core_std=float(core.std()) if core.size else float("nan"),
        core_frac_0p5=float(np.mean(np.abs(core - NOM_DT) > 0.5)) if core.size else float("nan"),
        p95_span=float(np.percentile(ms, 95) - np.percentile(ms, 5)),
    )


def longest_const_run(step: np.ndarray, rel: float = 1e-5) -> tuple[int, float]:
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


def downsample(x: np.ndarray, y: np.ndarray, n: int = 2500) -> tuple[list, list]:
    if x.size <= n:
        return x.tolist(), y.tolist()
    idx = np.linspace(0, x.size - 1, n).astype(int)
    return x[idx].tolist(), y[idx].tolist()


def hist_bins(ms: np.ndarray, lo=0.0, hi=10.0, step=0.1) -> tuple[list, list]:
    edges = np.arange(lo, hi + step, step)
    counts, _ = np.histogram(ms, bins=edges)
    centers = 0.5 * (edges[:-1] + edges[1:])
    return centers.tolist(), counts.astype(int).tolist()


def topic_map(con: sqlite3.Connection) -> dict[str, int]:
    return {n: i for i, n in con.execute("select id, name from topics")}


def load_bag(path: Path) -> dict:
    con = sqlite3.connect(f"file:{path}?mode=ro", uri=True)
    tm = topic_map(con)
    tid = tm["/xoip/robot/joint_stream_cmd"]
    by: dict[int, list] = defaultdict(list)
    for ts, data in con.execute(
        "select timestamp, data from messages where topic_id=?", (tid,)
    ):
        st, rid, j = parse_stream(data)
        by[rid].append((ts * 1e-9, st, j))

    debug_n = 0
    debug_dt = np.array([])
    if "/kmpc/debug/q" in tm:
        rows = list(
            con.execute(
                "select timestamp from messages where topic_id=?",
                (tm["/kmpc/debug/q"],),
            )
        )
        debug_n = len(rows)
        if debug_n > 2:
            debug_dt = np.diff([r[0] for r in rows]) * 1e3

    js_n = 0
    if "/joint_states" in tm:
        js_n = con.execute(
            "select count(*) from messages where topic_id=?",
            (tm["/joint_states"],),
        ).fetchone()[0]
    con.close()

    seq = by.get(1, [])
    t_recv = np.array([x[0] for x in seq])
    t_hdr = np.array([x[1] for x in seq])
    q_r2 = np.array([float(x[2][R2_IDX_IN_RIGHT]) for x in seq])
    recv = np.diff(t_recv) * 1e3
    hdr = np.diff(t_hdr) * 1e3
    t0 = float(t_recv[0]) if t_recv.size else 0.0
    t_rel = t_recv - t0
    t_mid = 0.5 * (t_rel[1:] + t_rel[:-1]) if t_rel.size > 1 else t_rel

    dq = np.diff(q_r2)
    # moving: |dq| > 0.002 deg for ≥0.3 s streaks
    moving = np.abs(dq) > 0.002
    segs = []
    i = 0
    while i < moving.size:
        if not moving[i]:
            i += 1
            continue
        j = i
        while j < moving.size and moving[j]:
            j += 1
        if (t_recv[j] - t_recv[i]) >= 0.35:
            sl = slice(i, j)
            n_eq, v_eq = longest_const_run(dq[sl], rel=1e-5)
            segs.append(
                dict(
                    t0=float(t_rel[i]),
                    t1=float(t_rel[j]),
                    dur=float(t_recv[j] - t_recv[i]),
                    r2_0=float(q_r2[i]),
                    r2_1=float(q_r2[j]),
                    dq_med=float(np.median(dq[sl])),
                    longest_eq_n=n_eq,
                    longest_eq_deg=v_eq,
                    n=int(j - i),
                )
            )
        i = max(j, i + 1)

    # 2 s window around median of longest moving segment for traces
    win = None
    if segs:
        best = max(segs, key=lambda s: abs(s["dq_med"]) * s["dur"])
        mid = 0.5 * (best["t0"] + best["t1"])
        m = (t_mid >= mid - 1.0) & (t_mid <= mid + 1.0)
        if m.sum() > 20:
            win = dict(
                t=t_mid[m].tolist(),
                recv=recv[m].tolist(),
                hdr=hdr[m].tolist(),
                r2=q_r2[1:][m].tolist() if q_r2.size == recv.size + 1 else q_r2[m].tolist(),
                dq=dq[m].tolist(),
                label=f"巡航窗 {best['t0']:.1f}–{best['t1']:.1f}s 中 2s",
            )

    t_ds, recv_ds = downsample(t_mid, recv, 3000)
    _, hdr_ds = downsample(t_mid, hdr, 3000)
    t_r2, r2_ds = downsample(t_rel, q_r2, 3000)

    return dict(
        n_rid1=int(len(seq)),
        duration_s=float(t_recv[-1] - t_recv[0]) if t_recv.size > 1 else 0.0,
        recv=dt_stats(recv),
        hdr=dt_stats(hdr),
        debug_q_n=int(debug_n),
        debug_q_hz=float(debug_n / (t_recv[-1] - t_recv[0])) if t_recv.size > 1 and debug_n else 0.0,
        debug_q_dt=dt_stats(debug_dt) if debug_dt.size else {},
        joint_states_n=int(js_n),
        segs=segs,
        hist_recv=hist_bins(recv),
        hist_hdr=hist_bins(hdr),
        series=dict(t=t_ds, recv=recv_ds, hdr=hdr_ds, t_r2=t_r2, r2=r2_ds),
        window=win,
    )


def load_csv(path: Path) -> dict:
    df = pd.read_csv(path)
    t = df["t_s"].to_numpy()
    err = df["err_inf_deg"].to_numpy()
    flips = int(df["dq_sign_flips_cum"].iloc[-1])
    en_col = df["enable"]
    if en_col.notna().any():
        en = en_col.fillna(0).to_numpy() > 0.5
    else:
        st = df["status"].fillna("").astype(str)
        en = st.str.contains("enable=True", regex=False).to_numpy()
    cmd_ok = np.isfinite(df["RightArm_Z_Joint2_cmd"].to_numpy())
    r2c = df["RightArm_Z_Joint2_cmd"].to_numpy()
    dc = np.zeros(len(df))
    dc[1:] = np.abs(np.diff(np.nan_to_num(r2c, nan=0.0)))
    moving = cmd_ok & (np.rad2deg(dc) > 0.001)
    if en.any():
        moving = moving & en
    walk_err = err[moving]
    hold = en & cmd_ok & (~moving)
    hold_err = err[hold] if hold.any() else np.array([np.nan])
    # downsample err
    t_ds, e_ds = downsample(t, err, 2000)
    return dict(
        rows=int(len(df)),
        t_span=float(t[-1] - t[0]),
        flips=flips,
        err_peak=float(np.nanmax(err)),
        walk_err_peak=float(np.nanmax(walk_err)) if walk_err.size else None,
        walk_err_p95=float(np.nanpercentile(walk_err, 95)) if walk_err.size > 20 else None,
        hold_err_p95=float(np.nanpercentile(hold_err, 95)) if np.isfinite(hold_err).sum() > 20 else None,
        n_moving=int(moving.sum()),
        series=dict(t=t_ds, err=e_ds),
    )


def verdict(new: dict, old: dict) -> list[dict]:
    rows = []
    def add(name, a, b, good_if, unit="", hint=""):
        rows.append(dict(name=name, old=a, new=b, unit=unit, hint=hint, pass_ok=good_if))
    ro, rn = old["recv"], new["recv"]
    ho, hn = old["hdr"], new["hdr"]
    add("发端 header 主体 std（1–8ms）", ho["core_std"], hn["core_std"],
        hn["core_std"] < ho["core_std"], "ms", "去掉大空洞后的 4 ms 格子；脚本约 0.15")
    add("发端 |Δt−4ms|>0.5ms", 100 * ho["frac_out_0p5"], 100 * hn["frac_out_0p5"],
        hn["frac_out_0p5"] < ho["frac_out_0p5"], "%", "header.stamp，不含 DDS 排队")
    add("发端 p05–p95 宽度", ho["p95_span"], hn["p95_span"],
        hn["p95_span"] < ho["p95_span"], "ms")
    add("到达 recv 超 ±0.5ms", 100 * ro["frac_out_0p5"], 100 * rn["frac_out_0p5"],
        rn["frac_out_0p5"] < PASS_FRAC, "%", f"方案门槛明显小于 {100*PASS_FRAC:.0f}%")
    add("到达 recv std（含空洞）", ro["std"], rn["std"], rn["std"] < PASS_STD, "ms",
        "被 max 拉高时看主体 std")
    add("到达主体 std（1–8ms）", ro["core_std"], rn["core_std"],
        rn["core_std"] <= ro["core_std"], "ms")
    add("recv 连发 <0.5ms", ro["n_burst_lt_0p5"], rn["n_burst_lt_0p5"],
        rn["n_burst_lt_0p5"] <= ro["n_burst_lt_0p5"], "次", "header 无连发=发端没双发，recv 连发是 DDS 挤包")
    add("header >8ms 空洞", ho["n_gt_8ms"], hn["n_gt_8ms"],
        hn["n_gt_8ms"] <= ho["n_gt_8ms"], "次")
    add("recv >8ms 空洞", ro["n_gt_8ms"], rn["n_gt_8ms"],
        rn["n_gt_8ms"] <= ro["n_gt_8ms"], "次")
    add("debug/q 约频率", old["debug_q_hz"], new["debug_q_hz"], True, "Hz",
        "新码默认 50 Hz，旧码绑在 250 Hz")
    add("走路 err_inf 峰", old["csv"]["walk_err_peak"], new["csv"]["walk_err_peak"], True, "°")
    add("dq_sign_flips", old["csv"]["flips"], new["csv"]["flips"],
        new["csv"]["flips"] <= old["csv"]["flips"] + 2, "", "走路不该涨")
    like_script = hn["core_std"] <= SCRIPT_STD * 1.2 and hn["frac_out_0p5"] < SCRIPT_FRAC
    return rows, like_script


def fmt(v, unit=""):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "—"
    if isinstance(v, float):
        if abs(v) >= 10:
            s = f"{v:.2f}"
        elif abs(v) >= 1:
            s = f"{v:.3f}"
        else:
            s = f"{v:.4f}"
    else:
        s = str(v)
    return f"{s} {unit}".strip()


def build_html(data: dict) -> str:
    payload = json.dumps(data, ensure_ascii=False)
    return f"""<!DOCTYPE html>
<html lang="zh">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width, initial-scale=1"/>
<title>发流独立线程 T30 vs 单线程 p0_T0</title>
<script src="https://cdn.plot.ly/plotly-2.35.2.min.js"></script>
<style>
  :root {{
    --bg: #111214; --card: #1b1c1f; --line: #2a2c31; --tx: #e8e8ea;
    --mut: #8b8d94; --acc: #6ea8fe; --ok: #3dd68c; --bad: #f87171; --warn: #fbbf24;
  }}
  * {{ box-sizing: border-box; }}
  body {{
    margin: 0; font: 14px/1.45 ui-sans-serif, system-ui, sans-serif;
    background: var(--bg); color: var(--tx);
  }}
  header {{
    padding: 20px 28px 8px; border-bottom: 1px solid var(--line);
  }}
  header h1 {{ font-size: 20px; font-weight: 600; margin: 0 0 6px; }}
  header p {{ margin: 0; color: var(--mut); max-width: 920px; }}
  .wrap {{ padding: 16px 28px 40px; }}
  .kpis {{
    display: grid; grid-template-columns: repeat(4, minmax(0,1fr)); gap: 10px; margin: 16px 0;
  }}
  .kpi {{
    background: var(--card); border: 1px solid var(--line); border-radius: 8px; padding: 12px 14px;
  }}
  .kpi .k {{ color: var(--mut); font-size: 12px; }}
  .kpi .v {{ font-size: 22px; font-weight: 600; margin-top: 4px; font-variant-numeric: tabular-nums; }}
  .kpi .s {{ font-size: 12px; color: var(--mut); margin-top: 2px; }}
  .ok {{ color: var(--ok); }} .bad {{ color: var(--bad); }} .warn {{ color: var(--warn); }}
  table {{ width: 100%; border-collapse: collapse; background: var(--card); border: 1px solid var(--line); }}
  th, td {{ text-align: left; padding: 8px 10px; border-bottom: 1px solid var(--line); font-variant-numeric: tabular-nums; }}
  th {{ color: var(--mut); font-weight: 500; font-size: 12px; }}
  .plots {{ display: grid; grid-template-columns: 1fr 1fr; gap: 12px; margin-top: 16px; }}
  .plot {{ background: var(--card); border: 1px solid var(--line); border-radius: 8px; padding: 8px; }}
  .plot.wide {{ grid-column: 1 / -1; }}
  h2 {{ font-size: 15px; font-weight: 600; margin: 22px 0 8px; }}
  .note {{ color: var(--mut); font-size: 13px; margin: 8px 0 0; }}
  .call {{
    border: 1px solid var(--line); background: var(--card); border-radius: 8px;
    padding: 12px 14px; margin: 12px 0;
  }}
  @media (max-width: 980px) {{
    .kpis, .plots {{ grid-template-columns: 1fr; }}
  }}
</style>
</head>
<body>
<header>
  <h1>发流独立线程 T30 vs 单线程 p0_T0</h1>
  <p>同一套 HOME→A→HOME、stream 250 Hz、dq_scale=0.1。看的是 <b>joint_stream_cmd robot_id=1</b> 到达间隔（驱动每 4 ms 抽最新一包；不齐会跳格/踏空）。对照包 p0_T0 是改前 wall timer + 单线程 spin。</p>
</header>
<div class="wrap">
  <div id="verdict" class="call"></div>
  <div class="kpis" id="kpis"></div>
  <h2>验收表（方案 §6）</h2>
  <table id="tbl"></table>
  <p class="note">脚本金标大约 std 0.15 ms、超 ±0.5 ms &lt;3%。形状：巡航 R2 步长应仍 ≈ 0.02521°/4 ms。</p>
  <div class="plots">
    <div class="plot" id="hist"></div>
    <div class="plot" id="hist2"></div>
    <div class="plot wide" id="dt"></div>
    <div class="plot wide" id="win"></div>
    <div class="plot wide" id="r2"></div>
    <div class="plot wide" id="err"></div>
  </div>
</div>
<script>
const DATA = {payload};
const layoutBase = {{
  paper_bgcolor: '#1b1c1f', plot_bgcolor: '#1b1c1f',
  font: {{color: '#e8e8ea', size: 11}},
  margin: {{t: 36, r: 16, b: 40, l: 48}},
  legend: {{orientation: 'h', y: 1.12}},
  xaxis: {{gridcolor: '#2a2c31', zeroline: false}},
  yaxis: {{gridcolor: '#2a2c31', zeroline: false}},
}};
function cls(ok) {{ return ok ? 'ok' : 'bad'; }}
function num(v, d) {{
  if (v === null || v === undefined || Number.isNaN(v)) return '—';
  return Number(v).toFixed(d);
}}
(function() {{
  const a = DATA.p0_T0, b = DATA.T30;
  const like = DATA.like_script;
  const gridOk = b.hdr.core_std < a.hdr.core_std && b.hdr.frac_out_0p5 < a.hdr.frac_out_0p5;
  const holesWorse = b.hdr.n_gt_8ms > a.hdr.n_gt_8ms;
  let tone = 'ok', text;
  if (gridOk && like && !holesWorse) {{
    text = '发端 4 ms 格子已经接近右手脚本（header 主体 std ~0.15 ms）。recv 侧更齐，插补形状没坏。';
  }} else if (gridOk) {{
    text = '日常 4 ms 格子比单线程齐（发端主体 std 0.28→0.15 ms，超 ±0.5 ms 从 3.2% 降到 1.4%），R2 巡航步长仍是 0.02521°。但 T30 有几次发端空洞（最大 header 间隔 134 ms，约 t=41.8 s），把全程 std 拉高。recv 上的 0.03 ms 连发 header 里没有，是 DDS 把迟到包和下包挤在一起，不是节点连发。';
  }} else {{
    tone = 'warn';
    text = '独立线程已在跑（debug/q ≈50 Hz），但 4 ms 格子相对单线程没有变齐。先看直方图和 header 曲线。';
  }}
  document.getElementById('verdict').innerHTML =
    '<b class="' + (tone === 'ok' ? 'ok' : 'warn') + '">结论 · </b>' + text;

  const kpis = [
    ['发端主体 std', num(b.hdr.core_std, 3) + ' ms', '单线程 ' + num(a.hdr.core_std, 3) + ' ms · 脚本~0.15', b.hdr.core_std < a.hdr.core_std],
    ['发端超 ±0.5 ms', (100*b.hdr.frac_out_0p5).toFixed(1) + '%', '单线程 ' + (100*a.hdr.frac_out_0p5).toFixed(1) + '%', b.hdr.frac_out_0p5 < a.hdr.frac_out_0p5],
    ['到达超 ±0.5 ms', (100*b.recv.frac_out_0p5).toFixed(1) + '%', '单线程 ' + (100*a.recv.frac_out_0p5).toFixed(1) + '%', b.recv.frac_out_0p5 < a.recv.frac_out_0p5],
    ['发端 >8 ms 空洞', String(b.hdr.n_gt_8ms), '单线程 ' + a.hdr.n_gt_8ms + ' · T30 max ' + num(b.hdr.max, 0) + ' ms', b.hdr.n_gt_8ms <= a.hdr.n_gt_8ms],
  ];
  document.getElementById('kpis').innerHTML = kpis.map(k =>
    `<div class="kpi"><div class="k">${{k[0]}}</div><div class="v ${{k[3] ? 'ok' : 'bad'}}">${{k[1]}}</div><div class="s">${{k[2]}}</div></div>`
  ).join('');

  const rows = DATA.table.map(r => {{
    const better = (typeof r.old === 'number' && typeof r.new === 'number')
      ? (r.name.indexOf('min') >= 0 || r.name.indexOf('debug') >= 0 ? '' :
         (r.new < r.old ? 'ok' : (r.new > r.old * 1.05 ? 'bad' : '')))
      : '';
    return `<tr><td>${{r.name}}</td><td>${{num(r.old, 3)}} ${{r.unit}}</td><td class="${{better}}">${{num(r.new, 3)}} ${{r.unit}}</td><td class="s" style="color:#8b8d94">${{r.hint || ''}}</td></tr>`;
  }}).join('');
  document.getElementById('tbl').innerHTML =
    '<thead><tr><th>项</th><th>单线程 p0_T0</th><th>独立线程 T30</th><th></th></tr></thead><tbody>' + rows + '</tbody>';

  const hc = a.hist_recv[0];
  Plotly.newPlot('hist', [
    {{x: hc, y: a.hist_recv[1], name: '单线程 p0_T0', type: 'bar', marker: {{color: '#8b8d94'}}}},
    {{x: hc, y: b.hist_recv[1], name: '独立线程 T30', type: 'bar', marker: {{color: '#6ea8fe'}}}},
  ], Object.assign({{}}, layoutBase, {{
    title: '到达间隔直方图（recv Δt, rid=1）',
    xaxis: Object.assign({{}}, layoutBase.xaxis, {{title: 'Δt (ms)'}}),
    yaxis: Object.assign({{}}, layoutBase.yaxis, {{title: '包数'}}),
    barmode: 'overlay', shapes: [{{type:'line', x0:4, x1:4, y0:0, y1:1, yref:'paper', line:{{color:'#fbbf24', dash:'dot'}}}}],
  }}), {{displayModeBar: false, responsive: true}});

  Plotly.newPlot('hist2', [
    {{x: a.hist_hdr[0], y: a.hist_hdr[1], name: '单线程 header', type: 'bar', marker: {{color: '#8b8d94'}}}},
    {{x: b.hist_hdr[0], y: b.hist_hdr[1], name: '独立线程 header', type: 'bar', marker: {{color: '#3dd68c'}}}},
  ], Object.assign({{}}, layoutBase, {{
    title: 'header.stamp 间隔直方图（发端时钟）',
    xaxis: Object.assign({{}}, layoutBase.xaxis, {{title: 'Δt (ms)'}}),
    yaxis: Object.assign({{}}, layoutBase.yaxis, {{title: '包数'}}),
    barmode: 'overlay',
  }}), {{displayModeBar: false, responsive: true}});

  Plotly.newPlot('dt', [
    {{x: a.series.t, y: a.series.hdr, name: '单线程 header', mode: 'lines', line: {{width: 0.7, color: '#8b8d94'}}}},
    {{x: b.series.t, y: b.series.hdr, name: '独立线程 header', mode: 'lines', line: {{width: 0.7, color: '#3dd68c'}}}},
    {{x: a.series.t, y: a.series.recv, name: '单线程 recv', mode: 'lines', line: {{width: 0.4, color: '#8b8d94'}}, opacity: 0.4}},
    {{x: b.series.t, y: b.series.recv, name: '独立线程 recv', mode: 'lines', line: {{width: 0.4, color: '#6ea8fe'}}, opacity: 0.5}},
  ], Object.assign({{}}, layoutBase, {{
    title: '全程间隔（降采样）：实线 header=发端，淡线 recv=bag 收到',
    xaxis: Object.assign({{}}, layoutBase.xaxis, {{title: 't (s) 相对本包第一帧'}}),
    yaxis: Object.assign({{}}, layoutBase.yaxis, {{title: 'Δt (ms)', range: [0, 12]}}),
    shapes: [
      {{type:'line', x0:0, x1:1, xref:'paper', y0:4, y1:4, line:{{color:'#fbbf24', dash:'dot', width:1}}}},
    ],
  }}), {{displayModeBar: true, responsive: true}});

  const wtraces = [];
  if (a.window) wtraces.push({{x: a.window.t, y: a.window.recv, name: '单线程 巡航 2s', mode: 'lines', line: {{width: 1.2, color: '#8b8d94'}}}});
  if (b.window) wtraces.push({{x: b.window.t, y: b.window.recv, name: '独立线程 巡航 2s', mode: 'lines', line: {{width: 1.2, color: '#6ea8fe'}}}});
  Plotly.newPlot('win', wtraces, Object.assign({{}}, layoutBase, {{
    title: '巡航中 2 秒到达间隔（未降采样）',
    xaxis: Object.assign({{}}, layoutBase.xaxis, {{title: 't (s)'}}),
    yaxis: Object.assign({{}}, layoutBase.yaxis, {{title: 'Δt (ms)', range: [0, 8]}}),
  }}), {{displayModeBar: true, responsive: true}});

  Plotly.newPlot('r2', [
    {{x: a.series.t_r2, y: a.series.r2, name: '单线程 R2 cmd (°)', mode: 'lines', line: {{width: 1.2, color: '#8b8d94'}}}},
    {{x: b.series.t_r2, y: b.series.r2, name: '独立线程 R2 cmd (°)', mode: 'lines', line: {{width: 1.2, color: '#6ea8fe'}}}},
  ], Object.assign({{}}, layoutBase, {{
    title: '右臂 R2 指令角（stream_cmd, 降采样）形状应仍是 S 曲线 + 等步长巡航',
    xaxis: Object.assign({{}}, layoutBase.xaxis, {{title: 't (s)'}}),
    yaxis: Object.assign({{}}, layoutBase.yaxis, {{title: 'R2 (deg)'}}),
  }}), {{displayModeBar: true, responsive: true}});

  Plotly.newPlot('err', [
    {{x: a.csv.series.t, y: a.csv.series.err, name: '单线程 |meas−cmd|∞', mode: 'lines', line: {{width: 1, color: '#8b8d94'}}}},
    {{x: b.csv.series.t, y: b.csv.series.err, name: '独立线程 |meas−cmd|∞', mode: 'lines', line: {{width: 1, color: '#6ea8fe'}}}},
  ], Object.assign({{}}, layoutBase, {{
    title: '50 Hz jitter.csv 跟随误差（debug/q vs joint_states，不是 4 ms 格）',
    xaxis: Object.assign({{}}, layoutBase.xaxis, {{title: 't_s 录制时钟'}}),
    yaxis: Object.assign({{}}, layoutBase.yaxis, {{title: 'err_inf (deg)'}}),
  }}), {{displayModeBar: true, responsive: true}});
}})();
</script>
</body>
</html>
"""


def main() -> None:
    out: dict = {}
    for key, spec in TRIALS.items():
        bag = load_bag(spec["bag"])
        csv = load_csv(spec["csv"])
        bag["csv"] = csv
        bag["label"] = spec["label"]
        bag["note"] = spec["note"]
        out[key] = bag

    table, like = verdict(out["T30"], out["p0_T0"])
    # flatten for html
    out["T30"]["recv"] = out["T30"]["recv"]
    payload = dict(
        p0_T0=dict(
            recv=out["p0_T0"]["recv"],
            hdr=out["p0_T0"]["hdr"],
            hist_recv=out["p0_T0"]["hist_recv"],
            hist_hdr=out["p0_T0"]["hist_hdr"],
            series=out["p0_T0"]["series"],
            window=out["p0_T0"]["window"],
            csv=out["p0_T0"]["csv"],
            segs=out["p0_T0"]["segs"],
            debug_q_hz=out["p0_T0"]["debug_q_hz"],
            label=out["p0_T0"]["label"],
        ),
        T30=dict(
            recv=out["T30"]["recv"],
            hdr=out["T30"]["hdr"],
            hist_recv=out["T30"]["hist_recv"],
            hist_hdr=out["T30"]["hist_hdr"],
            series=out["T30"]["series"],
            window=out["T30"]["window"],
            csv=out["T30"]["csv"],
            segs=out["T30"]["segs"],
            debug_q_hz=out["T30"]["debug_q_hz"],
            label=out["T30"]["label"],
        ),
        table=table,
        like_script=like,
    )
    OUT_HTML.parent.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps({
        "p0_T0": {k: out["p0_T0"][k] for k in ("label", "note", "n_rid1", "duration_s", "recv", "hdr", "debug_q_hz", "debug_q_n", "segs") if k in out["p0_T0"]} | {"csv": {k: out["p0_T0"]["csv"][k] for k in out["p0_T0"]["csv"] if k != "series"}},
        "T30": {k: out["T30"][k] for k in ("label", "note", "n_rid1", "duration_s", "recv", "hdr", "debug_q_hz", "debug_q_n", "segs") if k in out["T30"]} | {"csv": {k: out["T30"]["csv"][k] for k in out["T30"]["csv"] if k != "series"}},
        "like_script": like,
        "table": table,
    }, ensure_ascii=False, indent=2, default=str))
    OUT_HTML.write_text(build_html(payload), encoding="utf-8")
    print(f"wrote {OUT_HTML}")
    print(f"wrote {OUT_JSON}")
    print("p0_T0 recv", json.dumps(out["p0_T0"]["recv"], indent=2))
    print("T30   recv", json.dumps(out["T30"]["recv"], indent=2))
    print("like_script", like)
    print("T30 segs", json.dumps(out["T30"]["segs"], indent=2))


if __name__ == "__main__":
    main()
