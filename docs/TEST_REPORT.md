# 自测报告（TEST_REPORT）

测试日期：2026-12-08
工具：Icarus Verilog 11.0、Yosys 0.23、Python 3.11（标准库）
时钟：10 kHz（testbench 半周期 50 us），样本夹具每拍递增，第 `c` 拍值为 `c & 0xFFFF`。

## 1. 仿真场景实测

| 场景 | 参数 | 握手拍 | 数据错误 | 反压违例 | 恢复后读段 | 预算 1040 | 结论 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 默认（相邻触发+1024 停收） | T0=512 GAP=1 STOP=1024 | 1024 | 0 | 0 | 1024 | 满足 | PASS |
| 无停收 | T0=512 GAP=1 STOP=0 | 1024 | 0 | 0 | 1026* | 满足 | PASS |
| armed 前触发应忽略 | EARLY=1 | 1024 | 0 | 0 | 1024 | 满足 | PASS |
| 同拍双触发 | GAP=0 | 1024 | 0 | 0 | 1024 | 满足 | PASS |
| 宽触发间隔 | GAP=5 | 1024 | 0 | 0 | 1024 | 满足 | PASS |
| 停收中途复位 | RSTTEST=1 | 1024（复位后） | 0 | 0 | — | — | PASS |

`*` 无停收场景的 1026 是从首触发拍起算的端到端周期（含流水线填充 2 拍）；
有停收场景的 1024 是从 ready 恢复拍到最后一拍的纯读段周期，两者均 ≤1040。

补充压力：GAP=5、STOP=2500（远超规格的 1024）在 RAM_DEPTH=4096 下仍 PASS，
验证环形缓冲容量余量；STOP 超过 `RAM_DEPTH − 待读点数` 才会因回绕覆盖出错，
属物理容量边界而非逻辑缺陷（见 README 第 7 节）。

## 2. 关键功能核对

- **256 点门槛**：复位后 `fill_cnt` 未到 256 时 `armed=0`，EARLY 场景在第 100
  拍注入触发，`pend_seg` 不增加，证明触发被正确忽略。
- **段内容**：每段 512 点，段内第 i 点实测值 = `(触发拍 − 256 + i) & 0xFFFF`，
  与 testbench 自检和纯 Python 对照器（`scripts/sim_runner.py`）双重一致，
  Python 对照输出 `CROSS-CHECK: 0 mismatch(es) over 1024 beats`。
- **段界与工位**：每段仅段首拍 `sof=1`、段尾拍 `eof=1`；工位 0 段
  `station=0`、工位 1 段 `station=1`，按触发顺序送出。
- **反压保持**：停收 1024 拍期间逐拍比对 `valid/data/sof/eof`，
  `hold_violations=0`，输出全程恒定。
- **复位清空**：RSTTEST 在停收中途拉低复位 3 拍，复位生效拍
  `pend_seg=0、m_valid=0、armed=0`；复位后重新攒满 256 点再触发，
  两段 1024 点数据/段界全部正确。
- **读段时限**：恢复连续接收后 1024 拍读完两段（1024 × 100 us = 102.4 ms），
  满足 104 ms / 1040 拍要求，余量 16 拍。

## 3. 综合与锁存器（Yosys）

`yosys -s synth/synth.ys`（通用 `-noabc` 流程）：

- `CHECK`：两次均 `Found and reported 0 problems`；
- 锁存器：`PROC_DLATCH` 对 4 个组合输出均报告 `No latch inferred`，
  `select -assert-count 0 t:$adl / t:$dlatch` 断言通过，脚本退出码 0；
- 触发器：环形 RAM 4096×16 = 65536 位映射为 65536 个 `$_DFFE_PP_`，
  另有 127 个控制/状态触发器（`$_SDFFE_*`/`$_SDFF_*`），无任何 latch；
- 无目标工艺时 RAM 展开为带使能触发器；指定真实 FPGA 工艺
  （`synth_ice40`/`synth_xilinx` 等）时该同步写、异步读模式推断为块 RAM。

## 4. 网页

`web/app.py` 仅用 Python 标准库，经本地工具链实测：

- `GET /` 返回参数表单（T0/GAP/STOP/armed 前触发/复位）；
- `POST /run` 调 Icarus 仿真、跑 Python 预期对照、回显 PASS/FAIL 徽章、
  五项指标（握手拍数、对照差异、读段周期、1040 预算、testbench 自检）、
  canvas 波形（数据/valid/ready/sof/eof）与握手表明细；
- 默认、同拍双触发无停收、armed 前触发、中途复位各表单均返回 PASS。

## 5. 未完成项 / 限制

1. 本机无 Docker 守护进程，未实际执行 `docker compose up`；Dockerfile 与
   compose 文件按 Debian bookworm 官方 `iverilog/yosys/python3` 包编写，
   网页与仿真逻辑已在等价的本地工具链上完整验证。
2. Yosys 通用流程未做具体 FPGA 工艺映射（环境缺外部 `berkeley-abc`，
   故用 `-noabc`）；锁存器结论不受影响，上板前需补目标工艺脚本。
3. 环形缓冲有容量上限：停收拍数 + 待读点数不得超过 RAM_DEPTH，规格内
   （1024+1024 ≪ 4096）充分安全。
