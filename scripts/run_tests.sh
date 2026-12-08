#!/usr/bin/env bash
# =============================================================================
# run_tests.sh — 一键编译、全场景仿真、Python 对照、Yosys 综合与锁存器检查
# 用法： ./scripts/run_tests.sh
# 依赖： iverilog, vvp, yosys, python3（容器内已齐备）
# =============================================================================
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

# iverilog 内部模块目录（标准安装留空；本地解包安装可用环境变量覆盖）
IVL_BASE="${IVL_BASE:-}"
IVL_BFLAG=()
if [ -n "$IVL_BASE" ] && [ -d "$IVL_BASE" ]; then IVL_BFLAG=(-B "$IVL_BASE"); fi

OUT="$ROOT/sim/out"
mkdir -p "$OUT"
PASS=0; FAIL=0

run_case() {  # name  plusargs...
  local name="$1"; shift
  echo "------------------------------------------------------------------"
  echo "▶ 场景：$name"
  if vvp "$OUT/sim" "$@" "+LOG=$OUT/trace_$name.csv" "+BEATS=$OUT/beats_$name.csv" \
        | tee "$OUT/console_$name.txt" | grep -E "RESULT|SUMMARY|beats=|data_errors|hold_viol|readout"; then
    if grep -q "RESULT: PASS" "$OUT/console_$name.txt"; then
      echo "  -> $name PASS"; PASS=$((PASS+1))
    else
      echo "  -> $name FAIL"; FAIL=$((FAIL+1))
    fi
  else
    echo "  -> $name 运行异常"; FAIL=$((FAIL+1))
  fi
}

echo "== 编译 RTL + Testbench =="
iverilog "${IVL_BFLAG[@]}" -g2001 -Wall -o "$OUT/sim" \
  rtl/stamp_capture.v sim/tb_stamp_capture.v
echo "编译完成（零错误）"

# 关键场景
run_case "default"   "+T0=512" "+GAP=1"  "+STOP=1024"
run_case "no_stop"   "+T0=512" "+GAP=1"  "+STOP=0"
run_case "early"     "+T0=512" "+GAP=1"  "+STOP=1024" "+EARLY=1"
run_case "same_cycle" "+T0=512" "+GAP=0" "+STOP=1024"
run_case "gap_wide"  "+T0=512" "+GAP=5"  "+STOP=1024"
# 触发交接边界：工位1 触发拍 = 512+GAP；段0 描述符退役（deq）在 2046 拍
# GAP=1534 时 trig1 与 deq 同拍（旧实现丢段场景），1533/1535 为前后相邻拍
run_case "handoff"     "+T0=512" "+GAP=1534" "+STOP=1024"
run_case "handoff_m1"  "+T0=512" "+GAP=1533" "+STOP=1024"
run_case "handoff_p1"  "+T0=512" "+GAP=1535" "+STOP=1024"
run_case "reset"     "+T0=512" "+GAP=1"  "+STOP=1024" "+RSTTEST=1"

echo "------------------------------------------------------------------"
echo "▶ Python 独立预期波形对照（默认场景）"
python3 -I "$ROOT/scripts/sim_runner.py" --t0 512 --gap 1 --stop 1024 \
  ${IVL_BASE:+--ivl-base "$IVL_BASE"} | tee "$OUT/crosscheck.txt" | grep -E "CROSS-CHECK|RESULT"

echo "------------------------------------------------------------------"
echo "▶ Python 独立预期波形对照（触发交接场景 T0=512 GAP=1534 STOP=1024）"
python3 -I "$ROOT/scripts/sim_runner.py" --t0 512 --gap 1534 --stop 1024 \
  ${IVL_BASE:+--ivl-base "$IVL_BASE"} | tee "$OUT/crosscheck_handoff.txt" | grep -E "CROSS-CHECK|RESULT"

echo "------------------------------------------------------------------"
echo "▶ Yosys 综合 + 锁存器检查"
yosys -s "$ROOT/synth/synth.ys" > "$OUT/yosys.log" 2>&1 && echo "Yosys 综合成功"
grep -q "SYNTH OK" "$OUT/yosys.log" && echo "锁存器断言通过（0 latch）" || { echo "Yosys 检查失败"; FAIL=$((FAIL+1)); }
grep -c "No latch inferred" "$OUT/yosys.log" | sed 's/^/  No latch inferred 次数：/'

echo "=================================================================="
echo "仿真场景通过 $PASS 个，失败 $FAIL 个"
[ "$FAIL" -eq 0 ] && echo "全部自测通过" || { echo "存在失败用例"; exit 1; }
