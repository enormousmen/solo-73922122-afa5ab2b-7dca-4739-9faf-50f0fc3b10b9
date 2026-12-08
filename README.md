# 双工位冲压台相邻触发采集器

单时钟、同步复位、可综合的 Verilog 采集器，配套 Icarus Verilog 自检仿真、
纯 Python 预期波形对照、Yosys 综合/锁存器检查，以及零依赖 Python 网页
（Docker Compose 一键启动）。

## 1. 需求与设计对应

| 需求 | 实现 |
| --- | --- |
| 单时钟，每拍采一个 16 位样本 | `sample_i` 在每个 `clk` 上升沿写入环形 RAM |
| 复位后攒满 256 点才接收本轮触发 | `fill_cnt` 计数，`armed_o = (fill_cnt==256)`；未 armed 的触发被忽略 |
| 两个工位各允许触发一次，可相邻拍/同拍 | `arm0/arm1` 锁定本轮工位；同拍双触发同时入队，工位 0 为队首（先交付工位 0） |
| 每段 = 触发前 256 点 + 触发拍起 256 点 | 描述符记录段首地址 `wr_ptr-256`，段长 `SEG_LEN=512` |
| 按触发顺序握手送出，带段界标志 | 双槽位+队首指针描述符 FIFO，每点输出 `m_sof_o`（段首）/`m_eof_o`（段尾）/`m_station_o`（工位） |
| 触发交接不丢段 | 入队写槽、队首退役（`hd` 翻转）、remain 递减作用于不同槽位；deq 与入队同拍时新描述符直接成为新队首并无缝重定向读指针 |
| 两次触发被接受后 `pend_seg_o=2`，读完归零 | 独立 `pend` 计数：接受触发 +1，段 eof 拍完成握手 −1 |
| 读端停收时保持有效信号、样本、段界 | 两级 valid/ready skid；`m_ready_i=0` 时反压逐级上传，寻址 FSM 冻结，输出寄存器保持 |
| 复位清空半段和待读数据 | 同步复位清空描述符 FIFO、`pend`、FSM、预取/输出寄存器、计数 |
| 104 ms（1040 拍 @10 kHz）内读完两段 | 实测恢复后 1024 拍读完（零气泡），≤1040 |

## 2. 目录结构

```
rtl/stamp_capture.v        可综合 RTL（单一模块，参数化）
sim/tb_stamp_capture.v     10kHz 时钟 + 递增样本夹具 + 自检查 testbench
synth/synth.ys             Yosys 综合与锁存器断言脚本
synth/stamp_capture_synth.v  综合后网表（运行 Yosys 生成）
scripts/sim_runner.py      调 Icarus 仿真 + 纯 Python 预期波形逐点对照
scripts/run_tests.sh       一键编译/全场景/对照/综合自测
web/app.py                 零依赖网页（标准库 http.server），调参跑仿真画波形
Dockerfile / docker-compose.yml  容器化（iverilog + yosys + python3）
docs/                      设计说明与自测报告
```

## 3. 快速开始

### Docker Compose（推荐）

```bash
docker compose up --build
# 浏览器打开 http://localhost:8000
# 调节 T0（工位0 触发拍）、GAP（相邻拍间隔）、STOP（停收拍数）、
# armed 前触发、中途复位复选框，点击“运行 Icarus 仿真并对照”
```

### 本地工具链

```bash
# Debian/Ubuntu
sudo apt-get install iverilog yosys python3

# 一键全量自测
./scripts/run_tests.sh

# 单独跑某场景（plusarg 调参）
iverilog -g2001 -Wall -o sim/out/sim rtl/stamp_capture.v sim/tb_stamp_capture.v
vvp sim/out/sim +T0=512 +GAP=1 +STOP=1024 +VCD=sim/out/wave.vcd \
                +LOG=sim/out/trace.csv +BEATS=sim/out/beats.csv

# Python 独立对照（不依赖 testbench 自检，单独推导预期值）
python3 -I scripts/sim_runner.py --t0 512 --gap 1 --stop 1024

# Yosys 综合并确认无锁存器
yosys -s synth/synth.ys
```

## 4. Testbench plusarg 参数

| 参数 | 含义 | 默认 |
| --- | --- | --- |
| `+T0=<n>` | 工位 0 触发拍 | 512 |
| `+GAP=<n>` | 工位 1 相对工位 0 的拍数（0=同拍，1=相邻拍） | 1 |
| `+STOP=<n>` | 读端从首次触发拍起停收拍数（0=不停收） | 1024 |
| `+EARLY=1` | 第 100 拍（armed 前）注入触发，应被忽略 | 0 |
| `+RSTTEST=1` | 停收中途复位，校验清空并重新采集 | 0 |
| `+VCD/+LOG/+BEATS=<path>` | 波形 VCD / 逐拍 CSV / 握手拍 CSV | — |

递增样本夹具：复位后第 `c` 拍写入样本值 `c & 0xFFFF`，因此每段期望值可
独立推导为 `(触发拍 - 256 + 段内序号) & 0xFFFF`，testbench 与 Python
对照器都据此校验。

## 5. 微结构与握手

读数据通路为「环形 RAM + 两级 valid/ready skid」：

```
描述符 FIFO（双槽位+队首指针） →  寻址 FSM(S_IDLE/S_RUN) 产生 rd_ptr
                              →  异步读 RAM  →  级1 预取 pf_*  →  级2 输出 o_*（握手口）
```

- 描述符 `{段首地址(12b), 剩余长度(10b), 工位(1b)}`，最多缓存 2 段；
- FIFO 用 `qmem0/qmem1` 双槽位加队首指针 `hd` 实现：入队写空槽、队首退役只
  翻转 `hd`、队首 remain 递减只写队首槽——三类写互不冲突，因此「新触发入队」
  与「队首段最后一点退役」同拍发生时两者都生效：新描述符成为新队首，
  读指针同拍重定向到新段段首，段间零气泡；
- 级1 仅在级2 能接收（`o_ready = m_ready_i 且级2空闲/握手腾出`）时 push，
  因此读端停收会逐级反压：级2 保持 → 级1 填满 → 寻址 FSM 冻结，
  `valid/data/sof/eof/station` 全部保持不变；
- 段首由 `remain==512` 置 `sof`，段尾由 `remain==1` 置 `eof`；段尾同拍把
  读指针重定向到下一段段首，段间零气泡，恢复后 1024 拍读完两段；
- `pend_seg_o` 由独立计数器 `pend` 驱动：接受触发 +1（两次都接受后报 2），
  段 eof 拍在输出口完成握手 −1（读完后归零）。

### 触发交接缺陷的修复记录

旧实现用 `q0/q1` 移位队列，且入队逻辑与读 FSM 在同一个 always 块内分别写
`q0/q1`。当「新触发被接受」与「队首段最后一点预取（deq）」同拍时，FSM 的
清队列/移位赋值覆盖了入队赋值，新段描述符被静默丢弃：工位 1 已触发、
`pend_seg` 卡在 1，读端只收到工位 0 的 512 点。用 T0=512、GAP=1534、
STOP=1024 可稳定复现（trig1 与 deq 同拍在 2046 拍）。修复后该场景
（`run_tests.sh` 的 `handoff` 用例，另含 deq 前后相邻拍的 `handoff_m1/p1`）
1024 拍数据/段界/工位零差异，`pend_seg` 按 2→1→0 变化。

## 6. 复位语义

同步复位 `rst_n=0` 清空：写/读指针、`fill_cnt`、描述符 FIFO（`qmem0/qmem1`、
`hd`、`q_used`）、待交付计数 `pend`、`arm0/arm1`、寻址 FSM、级1/级2 全部
寄存器与有效位。

环形 RAM 是无复位存储原语（块 RAM 通常无整体复位），其复位前残留内容会在
复位释放后被新样本按地址顺序整体覆盖；任何合法读路径都从复位后新建的描述符
段首地址开始读，不会读出复位前数据。`RSTTEST` 场景对此做了专门验证。

## 7. 容量约束（重要）

环形 RAM 深度 `RAM_DEPTH=4096`（12 位地址）。待读数据必须在写指针回绕覆盖前
读出。规格给定的「停收 1024 拍 + 两段待读 1024 点」在该深度下有充足余量，
实测停收 2500 拍仍正确。若需要更长停收，按
`RAM_DEPTH ≥ 待读点数 + 停收拍数 + 触发间隔余量` 调大参数即可（须为 2 的幂，
并同步 `localparam AW`）。

## 8. 综合与锁存器

`yosys -s synth/synth.ys` 使用通用 `-noabc` 流程（不依赖外部 ABC 二进制）：

- `PROC_DLATCH` 对每个 always 输出报告 `No latch inferred`；
- `select -assert-count 0 t:$adl / t:$dlatch` 断言零锁存器，失败则非零退出；
- `CHECK` 报告 `0 problems`；
- 无指定目标工艺时 RAM 映射为带使能 DFF 阵列；在真实 FPGA 流程
  （如 `synth_ice40`/`synth_xilinx`）中该同步写、异步读模式会被推断为块 RAM。

## 9. 自测结论

详见 `docs/TEST_REPORT.md`。所有关键场景（默认相邻触发+1024 停收、无停收、
armed 前触发、同拍双触发、宽间隔、触发交接 GAP=1533/1534/1535、中途复位）
均通过，1024 个握手拍数据/sof/eof/工位零差异，反压保持零违例，
`pend_seg` 两次接受后报 2、读完归零，恢复后 1024 拍读完（预算 1040）。
