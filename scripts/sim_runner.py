#!/usr/bin/env python3
"""
sim_runner.py — 调用 Icarus Verilog 运行 stamp_capture 仿真，并独立生成
预期波形与 DUT 实测波形逐点对照。

设计为只使用 Python 标准库，可在容器内以 `python3 -I` 运行。
"""
import argparse
import csv
import os
import shutil
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
RTL = os.path.join(ROOT, "rtl", "stamp_capture.v")
TB = os.path.join(ROOT, "sim", "tb_stamp_capture.v")

PRE_LEN = 256
SEG_LEN = 512


def find_tool(name, env_hint=None):
    """定位 iverilog/vvp，支持环境变量提示与 PATH。"""
    if env_hint and os.path.isdir(env_hint):
        cand = os.path.join(env_hint, name)
        if os.path.isfile(cand) and os.access(cand, os.X_OK):
            return cand
    found = shutil.which(name)
    if found:
        return found
    # 常见本地解包路径（无 root 安装场景）
    for base in ("/home/node/local/usr/bin", "/usr/bin", "/usr/local/bin"):
        cand = os.path.join(base, name)
        if os.path.isfile(cand) and os.access(cand, os.X_OK):
            return cand
    return None


def expected_beats(t0, gap, stop, n_seg=2):
    """独立推导预期握手序列：返回 [(seg, idx, value, sof, eof), ...]。

    样本夹具第 c 拍写入值 c。段 k 触发拍 = t0 + k*gap，
    段内第 i 点值 = (触发拍 - 256 + i) & 0xFFFF，i=0..511。
    """
    out = []
    for k in range(n_seg):
        trig = t0 + k * gap
        for i in range(SEG_LEN):
            value = (trig - PRE_LEN + i) & 0xFFFF
            out.append((k, i, value, i == 0, i == SEG_LEN - 1))
    return out


def run_sim(t0, gap, stop, early=False, rst_test=False, workdir=None,
            ivl_base=None):
    """编译并运行仿真，返回 (summary dict, beats list, trace path)。"""
    iverilog = find_tool("iverilog")
    vvp = find_tool("vvp")
    if not iverilog or not vvp:
        raise RuntimeError("未找到 iverilog/vvp，请先安装 Icarus Verilog")

    workdir = workdir or tempfile.mkdtemp(prefix="stamp_sim_")
    sim_bin = os.path.join(workdir, "sim")
    log_csv = os.path.join(workdir, "trace.csv")
    beat_csv = os.path.join(workdir, "beats.csv")

    cmd = [iverilog, "-g2001", "-Wall", "-o", sim_bin, RTL, TB]
    if ivl_base and os.path.isdir(ivl_base):
        cmd[1:1] = ["-B", ivl_base]
    subprocess.run(cmd, check=True, capture_output=True, text=True)

    # 在 workdir 内以相对文件名运行，规避某些文件系统的绝对路径解析竞态
    args = [vvp, os.path.basename(sim_bin),
            "+T0=%d" % t0, "+GAP=%d" % gap, "+STOP=%d" % stop,
            "+EARLY=%d" % (1 if early else 0),
            "+RSTTEST=%d" % (1 if rst_test else 0),
            "+LOG=trace.csv", "+BEATS=beats.csv"]
    proc = subprocess.run(args, check=False, capture_output=True, text=True,
                          cwd=workdir)
    console = proc.stdout + proc.stderr

    # 某些 overlay/沙箱文件系统对子进程新建文件有短暂可见性延迟，轮询等待
    for _ in range(50):
        if os.path.isfile(beat_csv):
            break
        time.sleep(0.02)

    beats = []
    if os.path.isfile(beat_csv):
        with open(beat_csv, newline="") as f:
            for row in csv.DictReader(f):
                beats.append({
                    "cycle": int(row["cycle"]),
                    "data": int(row["data"]),
                    "sof": int(row["sof"]),
                    "eof": int(row["eof"]),
                    "station": int(row["station"]),
                    "segment": int(row["segment"]),
                    "index": int(row["index"]),
                })

    passed = "RESULT: PASS" in console
    summary = {
        "passed": passed,
        "console": console.strip().splitlines(),
        "n_beats": len(beats),
        "workdir": workdir,
        "trace_csv": log_csv,
        "beat_csv": beat_csv,
    }
    return summary, beats, log_csv


def cross_check(t0, gap, stop, beats):
    """用纯 Python 预期序列与 DUT 实测 beats 逐点对照，返回差异列表。"""
    if stop is not None and stop >= 0 and len(beats) == 2 * SEG_LEN:
        expected = expected_beats(t0, gap, stop)
    else:
        expected = expected_beats(t0, gap, stop if stop is not None else 0)

    mismatches = []
    for i, (seg, idx, val, sof, eof) in enumerate(expected):
        if i >= len(beats):
            mismatches.append({"index": i, "reason": "missing beat"})
            continue
        b = beats[i]
        if (b["data"] != val or b["sof"] != int(sof) or
                b["eof"] != int(eof) or b["station"] != seg):
            mismatches.append({
                "index": i, "segment": seg, "seg_index": idx,
                "expected": {"data": val, "sof": int(sof),
                             "eof": int(eof), "station": seg},
                "actual": {"data": b["data"], "sof": b["sof"],
                           "eof": b["eof"], "station": b["station"]},
            })
    if len(beats) > len(expected):
        mismatches.append({"index": len(expected), "reason": "extra beat"})
    return mismatches


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--t0", type=int, default=512)
    ap.add_argument("--gap", type=int, default=1)
    ap.add_argument("--stop", type=int, default=1024)
    ap.add_argument("--early", action="store_true")
    ap.add_argument("--rst-test", action="store_true")
    ap.add_argument("--ivl-base", default=os.environ.get("IVL_BASE"))
    args = ap.parse_args()

    summary, beats, _ = run_sim(
        args.t0, args.gap, args.stop, args.early, args.rst_test,
        ivl_base=args.ivl_base)
    for line in summary["console"]:
        print(line)

    if not args.rst_test:
        mm = cross_check(args.t0, args.gap, args.stop, beats)
        print("CROSS-CHECK: %d mismatch(es) over %d beats" %
              (len(mm), len(beats)))
        if mm[:5]:
            for m in mm[:5]:
                print("  ", m)
        sys.exit(0 if (summary["passed"] and not mm) else 1)
    sys.exit(0 if summary["passed"] else 1)


if __name__ == "__main__":
    main()
