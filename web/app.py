#!/usr/bin/env python3
"""
web/app.py — 双工位冲压采集器的零依赖网页（仅 Python 标准库）。

功能：
  - 表单调节触发拍 T0、相邻拍间隔 GAP、读端停收区间 STOP、armed 前触发、复位测试；
  - 后端调用 Icarus Verilog 运行 sim/tb_stamp_capture.v；
  - 用纯 Python 独立推导预期波形，与 DUT 实测逐点对照；
  - 页面展示自检结论、读段耗时（1040 拍预算）、波形（数据/握手/sof/eof）。

启动： python3 -I web/app.py  [--port 8000]
"""
import argparse
import csv
import html
import json
import os
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "scripts"))
import sim_runner as sr  # noqa: E402

IVL_BASE = os.environ.get("IVL_BASE")
PRE_LEN = 256
SEG_LEN = 512
LIMIT_CYCLES = 1040

INDEX_HTML = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>双工位冲压采集器 · 仿真与波形对照</title>
<style>
 body{font-family:system-ui,"Segoe UI",sans-serif;margin:0;background:#0f1420;color:#e6ebf5}
 header{padding:18px 28px;background:#161d2e;border-bottom:1px solid #2a3550}
 h1{font-size:18px;margin:0 0 4px}.sub{color:#8fa0bd;font-size:13px}
 main{padding:24px 28px;display:grid;grid-template-columns:320px 1fr;gap:24px}
 .card{background:#161d2e;border:1px solid #2a3550;border-radius:10px;padding:18px}
 label{display:block;font-size:13px;color:#aebbd6;margin:10px 0 4px}
 input[type=number]{width:100%;box-sizing:border-box;padding:8px;border-radius:6px;
   border:1px solid #34405e;background:#0f1420;color:#e6ebf5}
 .row{display:flex;gap:10px}.row>div{flex:1}
 .check{display:flex;align-items:center;gap:8px;margin-top:14px;font-size:13px}
 button{margin-top:18px;width:100%;padding:11px;border:0;border-radius:8px;
   background:#3b82f6;color:#fff;font-size:14px;cursor:pointer}
 button:hover{background:#2f6fd6}
 .pill{display:inline-block;padding:3px 10px;border-radius:999px;font-size:12px;font-weight:600}
 .pass{background:#14532d;color:#bbf7d0}.fail{background:#7f1d1d;color:#fecaca}
 .metrics{display:flex;gap:12px;flex-wrap:wrap;margin:14px 0}
 .metric{background:#0f1420;border:1px solid #2a3550;border-radius:8px;padding:10px 14px;min-width:120px}
 .metric .k{font-size:11px;color:#8fa0bd}.metric .v{font-size:18px;font-weight:600;margin-top:2px}
 table{border-collapse:collapse;width:100%;font-size:12px;margin-top:8px}
 th,td{border:1px solid #2a3550;padding:4px 8px;text-align:right}
 th{background:#0f1420;color:#aebbd6}
 canvas{width:100%;height:220px;background:#0b1020;border:1px solid #2a3550;border-radius:8px;margin-top:10px}
 .legend{font-size:12px;color:#8fa0bd;margin-top:6px}
 .err{color:#fca5a5;font-size:13px;white-space:pre-wrap}
 code{background:#0f1420;padding:1px 5px;border-radius:4px}
</style>
</head>
<body>
<header>
 <h1>双工位冲压台 · 相邻触发采集器</h1>
 <div class="sub">单时钟可综合 Verilog · 每段 256 前 + 256 后 · Icarus 仿真 + 预期波形对照 · 10kHz 时钟</div>
</header>
<main>
 <section class="card">
  <form method="post" action="/run">
   <div class="row">
    <div><label>工位0 触发拍 T0</label><input type="number" name="t0" value="__T0__" min="256"></div>
    <div><label>触发间隔 GAP（拍）</label><input type="number" name="gap" value="__GAP__" min="0"></div>
   </div>
   <label>读端停收拍数 STOP（0=不停收）</label><input type="number" name="stop" value="__STOP__" min="0">
   <div class="check"><input type="checkbox" name="early" value="1" __EARLY__> armed 前注入触发（应被忽略）</div>
   <div class="check"><input type="checkbox" name="rst" value="1" __RST__> 停收中途复位测试</div>
   <button type="submit">运行 Icarus 仿真并对照</button>
  </form>
  <div class="legend" style="margin-top:16px">
   规格：复位后攒满 256 点才接收触发；段按触发顺序握手；停收时保持
   valid/数据/段界；恢复后须在 <code>1040</code> 拍内读完两段。
  </div>
 </section>
 <section class="card">__RESULT__</section>
</main>
</body>
</html>"""


def esc(x):
    return html.escape(str(x), quote=True)


def render_form(t0=512, gap=1, stop=1024, early=False, rst=False, result=""):
    page = INDEX_HTML
    page = page.replace("__T0__", str(t0)).replace("__GAP__", str(gap))
    page = page.replace("__STOP__", str(stop))
    page = page.replace("__EARLY__", "checked" if early else "")
    page = page.replace("__RST__", "checked" if rst else "")
    page = page.replace("__RESULT__", result)
    return page.encode("utf-8")


def read_trace(path, limit=4000):
    rows = []
    if not os.path.isfile(path):
        return rows
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            rows.append(r)
    return rows[:limit]


def build_result(params):
    t0 = int(params.get("t0", 512))
    gap = int(params.get("gap", 1))
    stop = int(params.get("stop", 1024))
    early = params.get("early") == "1"
    rst = params.get("rst") == "1"

    try:
        summary, beats, trace_csv = sr.run_sim(
            t0, gap, stop, early=early, rst_test=rst, ivl_base=IVL_BASE)
    except Exception as e:  # 工具缺失等
        return '<div class="err">仿真启动失败：%s</div>' % esc(e)

    console = "\n".join(summary["console"])
    if rst:
        mismatches = []  # 复位场景的期望由 testbench 自检覆盖
    else:
        mismatches = sr.cross_check(t0, gap, stop, beats)
    cross_ok = (not mismatches) and (not rst)
    tb_pass = summary["passed"]
    overall = tb_pass and (rst or cross_ok)

    # 从控制台解析读段耗时
    readout = None
    for line in summary["console"]:
        if line.startswith("readout_cycles_after_resume="):
            try:
                readout = int(line.split("=")[1].split()[0])
            except (IndexError, ValueError):
                pass
    within_budget = (stop == 0) or (readout is not None and readout <= LIMIT_CYCLES)

    badge = ('<span class="pill pass">PASS</span>' if overall
             else '<span class="pill fail">FAIL</span>')
    parts = ['<div style="display:flex;align-items:center;gap:12px">'
             '<h2 style="margin:0;font-size:16px">仿真结果</h2>%s</div>' % badge]

    parts.append('<div class="metrics">')
    metrics = [
        ("握手拍数", "%d / 1024" % summary["n_beats"]),
        ("Python 对照差异", "0" if cross_ok or rst else str(len(mismatches))),
        ("恢复后读段(拍)", "—" if readout is None else str(readout)),
        ("1040 拍预算", "满足" if within_budget else "超限"),
        ("Testbench 自检", "PASS" if tb_pass else "FAIL"),
    ]
    for k, v in metrics:
        parts.append('<div class="metric"><div class="k">%s</div>'
                     '<div class="v">%s</div></div>' % (esc(k), esc(v)))
    parts.append("</div>")

    if mismatches:
        parts.append('<div class="err">前若干差异：%s</div>' %
                     esc(json.dumps(mismatches[:5], ensure_ascii=False)))

    # 波形数据（截取有握手活动的区间）
    trace = read_trace(trace_csv)
    chart_payload = [{
        "cycle": int(r["cycle"]), "data": int(r["data"]),
        "valid": int(r["valid"]), "ready": int(r["ready"]),
        "sof": int(r["sof"]), "eof": int(r["eof"]),
    } for r in trace]
    parts.append('<div class="legend">数据/握手波形（蓝=样本值，绿=valid，橙=ready，红=sof，紫=eof）</div>')
    parts.append('<canvas id="wave"></canvas>')
    parts.append('<script>const RAW=%s;</script>' %
                 esc(json.dumps(chart_payload)[:60000]))
    parts.append("""
<script>
const c=document.getElementById('wave'),x=c.getContext('2d');
function draw(){
 c.width=c.clientWidth; c.height=220;
 const W=c.width,H=c.height,n=RAW.length; if(!n)return;
 const vals=RAW.map(r=>r.data); const vmax=Math.max(1,...vals);
 x.strokeStyle='#3b82f6'; x.beginPath();
 RAW.forEach((r,i)=>{const px=i/(n-1)*W, py=H-10-(r.data/vmax)*(H-30);
   i?x.lineTo(px,py):x.moveTo(px,py);}); x.stroke();
 const mark=(key,color)=>{x.fillStyle=color; RAW.forEach((r,i)=>{
   if(r[key]){const px=i/(n-1)*W; x.fillRect(px-1,6,2,H-16);}});};
 mark('sof','#ef4444'); mark('eof','#a855f7');
 x.fillStyle='#22c55e'; RAW.forEach((r,i)=>{if(r.valid){const px=i/(n-1)*W;x.fillRect(px,2,1,3);}});
 x.fillStyle='#f59e0b'; RAW.forEach((r,i)=>{if(r.ready){const px=i/(n-1)*W;x.fillRect(px,H-5,1,3);}});
}
draw(); addEventListener('resize',draw);
</script>""")

    # 前 12 个握手拍明细表
    parts.append('<div class="legend" style="margin-top:16px">前 12 个握手拍</div><table><tr>'
                 '<th>cycle</th><th>data</th><th>sof</th><th>eof</th><th>station</th>'
                 '<th>segment</th><th>index</th></tr>')
    for b in beats[:12]:
        parts.append("<tr><td>%d</td><td>%d</td><td>%d</td><td>%d</td><td>%d</td>"
                     "<td>%d</td><td>%d</td></tr>" %
                     (b["cycle"], b["data"], b["sof"], b["eof"],
                      b["station"], b["segment"], b["index"]))
    parts.append("</table>")
    parts.append('<pre class="err" style="color:#8fa0bd;margin-top:14px">%s</pre>'
                 % esc(console))
    return "".join(parts)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, body, code=200, ctype="text/html; charset=utf-8"):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self._send(render_form())
        else:
            self._send(b"not found", 404, "text/plain")

    def do_POST(self):
        if self.path != "/run":
            self._send(b"not found", 404, "text/plain")
            return
        length = int(self.headers.get("Content-Length", 0))
        raw = self.rfile.read(length).decode("utf-8")
        qs = parse_qs(raw)
        # 复选框未勾选时浏览器不发送该字段，这里显式归一化为 0
        params = {k: v[0] for k, v in qs.items()}
        params.setdefault("t0", 512)
        params.setdefault("gap", 1)
        params.setdefault("stop", 1024)
        params["early"] = "1" if qs.get("early", ["0"])[0] == "1" else "0"
        params["rst"] = "1" if qs.get("rst", ["0"])[0] == "1" else "0"
        try:
            result = build_result(params)
            body = render_form(
                int(params.get("t0", 512)), int(params.get("gap", 1)),
                int(params.get("stop", 1024)),
                params["early"] == "1", params["rst"] == "1", result)
            self._send(body)
        except Exception as e:
            self._send(render_form(result='<div class="err">%s</div>' %
                                   esc(repr(e))), 500)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--host", default="0.0.0.0")
    args = ap.parse_args()
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    print("serving on http://%s:%d" % (args.host, args.port), flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
