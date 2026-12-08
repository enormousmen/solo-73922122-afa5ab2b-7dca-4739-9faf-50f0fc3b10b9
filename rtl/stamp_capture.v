// =============================================================================
// stamp_capture.v
// 双工位冲压台相邻触发采集器（单时钟、同步复位、可综合 Verilog-2001）
//
// 功能：
//   - 每时钟拍写入一个 16 位样本到环形缓冲（深度 RAM_DEPTH，2 的幂）。
//   - 复位后须先攒满 PRE_LEN(256) 个样本（armed），之后才接受本轮触发。
//   - 每轮两个工位各允许触发一次（trig0_i/trig1_i），允许相邻拍各触发一次；
//     同一拍两个触发同时到达时，按 trig0 -> trig1 顺序同时入队。
//   - 每段 = 触发前 PRE_LEN(256) 点 + 从触发拍起 POST_LEN(256) 点，共 512 点。
//   - 段按触发顺序经 valid/ready 握手送出，段首/段尾各拍分别置位 sof/eof。
//   - 读端停收（m_ready_i=0）时保持 valid、样本与 sof/eof 不变（反压）。
//   - 同步复位清空全部半段、描述符队列、读 FSM 与输出寄存器；环形 RAM
//     为无复位存储原语，其残留内容随后被新样本顺序覆盖，任何合法路径都不
//     会读出复位前数据（见 README.md「复位语义」）。
//
// 读通路（单读指针 + 两级 skid）：
//   描述符队列 q0/q1 记录每段 {起始地址, 剩余长度, 工位}。
//   寻址 FSM（S_IDLE/S_RUN）在级1 可装载且下一点已写入时，把 rd_ptr 指向的
//   样本经异步 RAM 读入级1（pf_*），并在同拍推进 rd_ptr、递减 remain；
//   级2（o_*）按 valid/ready 从级1 取数并直接驱动握手口。
//   段首由 remain==SEG_LEN 识别（sof），段尾由 remain==1 识别（eof），
//   段尾同拍把 rd_ptr 重定向到下一段段首，段间零气泡。
//   读端停收 -> 级2 不取 -> 级1 填满 -> 寻址 FSM 冻结，全部输出保持。
//
// 无意外锁存器：所有时序逻辑在每拍给所有寄存器赋确定值；组合逻辑全分支。
// =============================================================================
`timescale 1ns/1ps

module stamp_capture #(
    parameter DATA_W    = 16,
    parameter PRE_LEN   = 256,
    parameter POST_LEN  = 256,
    parameter SEG_LEN   = PRE_LEN + POST_LEN,
    parameter RAM_DEPTH = 4096            // 环形样本缓冲，须为 2 的幂
) (
    input  wire              clk,
    input  wire              rst_n,

    input  wire [DATA_W-1:0] sample_i,
    input  wire              trig0_i,
    input  wire              trig1_i,

    output reg               m_valid_o,
    input  wire              m_ready_i,
    output reg  [DATA_W-1:0] m_data_o,
    output reg               m_sof_o,
    output reg               m_eof_o,
    output wire [1:0]        m_station_o,

    output wire              armed_o,
    output wire [1:0]        pend_seg_o
);

    localparam AW = 12; // $clog2(RAM_DEPTH)，RAM_DEPTH=4096
    localparam S_IDLE = 1'b0, S_RUN = 1'b1;

    // -------------------------------------------------------------------------
    // 环形样本 RAM：同步写、异步读
    // -------------------------------------------------------------------------
    reg [DATA_W-1:0] ram [0:RAM_DEPTH-1];
    reg [AW-1:0]     wr_ptr;
    reg [AW-1:0]     rd_ptr;
    wire [DATA_W-1:0] rd_data = ram[rd_ptr];

    reg [9:0]  fill_cnt;
    wire       armed = (fill_cnt == PRE_LEN[9:0]);

    // -------------------------------------------------------------------------
    // 段描述符队列：{起始地址(AW=12), 剩余长度(10), 工位(1)}
    // -------------------------------------------------------------------------
    localparam Q_W = AW + 10 + 1;
    reg [Q_W-1:0] q0, q1;
    reg           q0_v, q1_v;
    reg [1:0]     q_used;
    reg           arm0, arm1;

    // 寻址 FSM
    reg             r_state;
    // 级1：预取寄存器
    reg             pf_v;
    reg [DATA_W-1:0] pf_data;
    reg             pf_sof, pf_eof;
    reg [1:0]       pf_station;
    // 级2：输出寄存器
    reg             o_v;
    reg [DATA_W-1:0] o_data;
    reg             o_sof, o_eof;
    reg [1:0]       o_station;

    // 队首解包
    wire [AW-1:0] head_addr    = q0[AW+10:11];
    wire [9:0]    head_remain  = q0[10:1];
    wire          head_station = q0[0];
    wire [AW-1:0] q1_addr      = q1[AW+10:11];

    // rd_ptr 当前指向的点是否已写入（追上写指针即不可读）
    wire cur_avail = q0_v && (rd_ptr != wr_ptr);
    wire q1_avail  = q1_v && (q1_addr != wr_ptr);

    // -------------------------------------------------------------------------
    // 经典两级 valid/ready skid：
    //   级2(o_*) 面向读端，级1(pf_*) 面向 RAM 寻址 FSM。
    //   o_ready：级2 能否再收一个。仅当读端本拍可接收(m_ready)且级2 空闲或
    //            本拍握手腾出时才为真——读端停收时级2 不从级1 拉数，反压逐级
    //            上传，级1 填满后 pf_push=0，寻址 FSM 冻结、所有输出保持。
    // -------------------------------------------------------------------------
    wire o_ack     = o_v && m_ready_i;
    wire o_ready   = m_ready_i && (!o_v || o_ack);
    wire pf_ack    = pf_v && o_ready;       // 级1 内容本拍进入级2
    wire pf_ready  = !pf_v || pf_ack;
    wire pf_push   = (r_state == S_RUN) && pf_ready && cur_avail;

    // -------------------------------------------------------------------------
    // RAM 写
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        ram[wr_ptr] <= sample_i;
    end

    // -------------------------------------------------------------------------
    // 主时序逻辑
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            wr_ptr    <= {AW{1'b0}};
            fill_cnt  <= 10'd0;
            q0        <= {Q_W{1'b0}};
            q1        <= {Q_W{1'b0}};
            q0_v      <= 1'b0;
            q1_v      <= 1'b0;
            q_used    <= 2'd0;
            arm0      <= 1'b1;
            arm1      <= 1'b1;
            r_state   <= S_IDLE;
            rd_ptr    <= {AW{1'b0}};
            pf_v      <= 1'b0;
            pf_data   <= {DATA_W{1'b0}};
            pf_sof    <= 1'b0;
            pf_eof    <= 1'b0;
            pf_station<= 2'd0;
            o_v       <= 1'b0;
            o_data    <= {DATA_W{1'b0}};
            o_sof     <= 1'b0;
            o_eof     <= 1'b0;
            o_station <= 2'd0;
        end else begin
            // -- 写侧 -------------------------------------------------------
            wr_ptr <= wr_ptr + 1'b1;
            if (fill_cnt < PRE_LEN[9:0])
                fill_cnt <= fill_cnt + 10'd1;

            // -- 触发入队 ---------------------------------------------------
            begin : enq_block
                reg fire0, fire1;
                reg [AW-1:0] seg_start;
                reg [Q_W-1:0] desc0, desc1;
                reg enq_cnt, deq;

                fire0 = armed && arm0 && trig0_i && (q_used < 2'd2);
                fire1 = armed && arm1 && trig1_i && (q_used < 2'd2);
                seg_start = wr_ptr - PRE_LEN[AW-1:0];
                desc0 = {seg_start, SEG_LEN[9:0], 1'b0};
                desc1 = {seg_start, SEG_LEN[9:0], 1'b1};
                enq_cnt = fire0 + fire1;
                // 队首段最后一点装入级1 -> 描述符本拍出队
                deq = pf_push && q0_v && (head_remain == 10'd1);

                if (fire0) arm0 <= 1'b0;
                if (fire1) arm1 <= 1'b0;

                if (fire0 && fire1) begin
                    q0 <= desc0; q0_v <= 1'b1;
                    q1 <= desc1; q1_v <= 1'b1;
                end else if (fire0 || fire1) begin
                    if (!q0_v || deq) begin
                        q0 <= fire0 ? desc0 : desc1;
                        q0_v <= 1'b1;
                    end else begin
                        q1 <= fire0 ? desc0 : desc1;
                        q1_v <= 1'b1;
                    end
                end

                q_used <= q_used + {1'b0, enq_cnt} - (deq ? 2'd1 : 2'd0);
            end

            // -- 寻址 FSM + 读指针 ------------------------------------------
            case (r_state)
                S_IDLE: begin
                    if (cur_avail) begin
                        rd_ptr  <= head_addr;   // 定向队首段段首
                        r_state <= S_RUN;
                    end
                end

                S_RUN: begin
                    if (pf_push) begin
                        if (head_remain == 10'd1) begin
                            // eof 点：描述符出队
                            if (q1_v && q1_avail) begin
                                // 无缝衔接下段：读指针定向下段段首，留在 RUN
                                q0   <= q1;
                                q0_v <= 1'b1;
                                q1   <= {Q_W{1'b0}};
                                q1_v <= 1'b0;
                                rd_ptr <= q1_addr;
                            end else begin
                                q0      <= {Q_W{1'b0}};
                                q0_v    <= 1'b0;
                                rd_ptr  <= rd_ptr + 1'b1;
                                r_state <= S_IDLE;
                            end
                        end else begin
                            q0[10:1] <= head_remain - 10'd1;
                            rd_ptr   <= rd_ptr + 1'b1;
                        end
                    end
                    // pf_push=0（级1 满且读端停收）：冻结
                end

                default: r_state <= S_IDLE;
            endcase

            // -- 级1：push 时装新点；被级2 取走且无新点时腾空 --------------
            if (pf_push) begin
                pf_v       <= 1'b1;
                pf_data    <= rd_data;
                pf_sof     <= (head_remain == SEG_LEN[9:0]);
                pf_eof     <= (head_remain == 10'd1);
                pf_station <= {1'b0, head_station};
            end else if (pf_ack) begin
                pf_v <= 1'b0;
            end

            // -- 级1 -> 级2：级2 准备好且级1 有效时搬运 ---------------------
            if (pf_ack) begin
                o_v       <= 1'b1;
                o_data    <= pf_data;
                o_sof     <= pf_sof;
                o_eof     <= pf_eof;
                o_station <= pf_station;
            end else if (o_ack) begin
                o_v <= 1'b0;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 输出
    // -------------------------------------------------------------------------
    always @(*) begin
        m_valid_o = o_v;
        m_data_o  = o_data;
        m_sof_o   = o_sof;
        m_eof_o   = o_eof;
    end

    assign m_station_o = o_station;
    assign armed_o     = armed;
    assign pend_seg_o  = q_used;

endmodule
