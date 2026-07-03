`timescale 1ns/1ps
`default_nettype none

// -----------------------------------------------------------------------------
// 81 阶可配置 FIR 滤波器
// -----------------------------------------------------------------------------
// 本模块是 FIR 加速器的运算核心。这里刻意不直接绑定 AXI/APB 总线，
// 方便先进行独立功能验证，后续再在外层封装总线寄存器接口。
//
// 数据格式：
//   - sample_data：16 bit 有符号输入样本
//   - cfg_data   ：16 bit 有符号滤波器系数
//   - out_acc    ：40 bit 有符号全精度累加结果
//   - out_data   ：算术右移并饱和后的 16 bit 有符号输出结果
//
// 微结构：
//   - 80 级输入延迟线保存历史样本。
//   - 81 个有符号乘法器并行计算所有 tap 的乘积。
//   - 7 级寄存器加法树把 81 个乘积规约为 1 个总和。
//   - sample_ready 固定为高电平，因此每个时钟周期都能接收 1 个样本。
//
// 延迟：
//   某个 sample_valid 对应的输出会在 7 个时钟周期后通过 out_valid 标记有效。
//
// 说明：
//   当前版本采用全并行结构，优先保证吞吐率。后续优化版可以利用 FIR
//   对称系数特性，把 81 个乘法器优化为 41 个乘法器。
// -----------------------------------------------------------------------------
module fir_81tap #(
    parameter integer TAP_NUM    = 81,
    parameter integer DATA_WIDTH = 16,
    parameter integer COEF_WIDTH = 16,
    parameter integer ACC_WIDTH  = 40
) (
    // 全局时钟和低有效复位。
    input  wire                         clk,
    input  wire                         rst_n,

    // 系数配置端口。cfg_addr 选择 tap 0..80。
    input  wire                         cfg_we,
    input  wire [6:0]                   cfg_addr,
    input  wire signed [COEF_WIDTH-1:0] cfg_data,

    // 输出缩放配置。out_data = saturate(out_acc >>> cfg_shift)。
    input  wire                         cfg_shift_we,
    input  wire [5:0]                   cfg_shift,

    // 流式样本输入。本核心内部不需要反压，因此 sample_ready 固定为高。
    input  wire                         sample_valid,
    output wire                         sample_ready,
    input  wire signed [DATA_WIDTH-1:0] sample_data,

    // 流式输出。out_acc 用于验证和高精度软件比对；
    // out_data 是最终 16 bit 滤波输出样本。
    output reg                          out_valid,
    output reg signed [DATA_WIDTH-1:0]  out_data,
    output reg signed [ACC_WIDTH-1:0]   out_acc
);

    integer i;

    // 运行时可编程的系数寄存器组。
    reg signed [COEF_WIDTH-1:0] coef [0:TAP_NUM-1];

    // 延迟线保存 x[n-1]..x[n-80]，当前 x[n] 来自 sample_data。
    reg signed [DATA_WIDTH-1:0] delay_line [0:TAP_NUM-2];

    // 16 bit 饱和输出之前使用的算术右移位数。
    reg [5:0] shift_reg;

    // 流水线第 0 级：81 个有符号乘法结果。
    reg signed [ACC_WIDTH-1:0] mult_pipe [0:TAP_NUM-1];

    // 流水线第 1..6 级：寄存器加法树的部分和。
    reg signed [ACC_WIDTH-1:0] sum_l1 [0:40];
    reg signed [ACC_WIDTH-1:0] sum_l2 [0:20];
    reg signed [ACC_WIDTH-1:0] sum_l3 [0:10];
    reg signed [ACC_WIDTH-1:0] sum_l4 [0:5];
    reg signed [ACC_WIDTH-1:0] sum_l5 [0:2];
    reg signed [ACC_WIDTH-1:0] sum_l6 [0:1];

    // valid 流水线用于跟踪数据穿过乘法级和六级加法树。
    reg [6:0] valid_pipe;

    assign sample_ready = 1'b1;

    // 将全精度累加结果转换为 16 bit 有符号输出。
    // 处理方式为：先算术右移，再饱和裁剪，不做回绕截断。
    function signed [DATA_WIDTH-1:0] sat_shift_16;
        input signed [ACC_WIDTH-1:0] value;
        input [5:0] shift;
        reg signed [ACC_WIDTH-1:0] shifted;
        begin
            shifted = value >>> shift;
            if (shifted > 40'sd32767)
                sat_shift_16 = 16'sd32767;
            else if (shifted < -40'sd32768)
                sat_shift_16 = -16'sd32768;
            else
                sat_shift_16 = shifted[DATA_WIDTH-1:0];
        end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // 复位全部状态，保证仿真和 FPGA 上电行为确定。
            for (i = 0; i < TAP_NUM; i = i + 1) begin
                coef[i] <= {COEF_WIDTH{1'b0}};
                mult_pipe[i] <= {ACC_WIDTH{1'b0}};
            end

            for (i = 0; i < TAP_NUM-1; i = i + 1)
                delay_line[i] <= {DATA_WIDTH{1'b0}};

            for (i = 0; i < 41; i = i + 1)
                sum_l1[i] <= {ACC_WIDTH{1'b0}};
            for (i = 0; i < 21; i = i + 1)
                sum_l2[i] <= {ACC_WIDTH{1'b0}};
            for (i = 0; i < 11; i = i + 1)
                sum_l3[i] <= {ACC_WIDTH{1'b0}};
            for (i = 0; i < 6; i = i + 1)
                sum_l4[i] <= {ACC_WIDTH{1'b0}};
            for (i = 0; i < 3; i = i + 1)
                sum_l5[i] <= {ACC_WIDTH{1'b0}};
            for (i = 0; i < 2; i = i + 1)
                sum_l6[i] <= {ACC_WIDTH{1'b0}};

            shift_reg  <= 6'd0;
            valid_pipe <= 7'd0;
            out_valid  <= 1'b0;
            out_data   <= {DATA_WIDTH{1'b0}};
            out_acc    <= {ACC_WIDTH{1'b0}};
        end else begin
            // 软件可在滤波开始前写入系数。硬件允许运行中改写系数，
            // 但软件应避免在连续数据流处理中修改正在使用的 tap。
            if (cfg_we && (cfg_addr < TAP_NUM[6:0]))
                coef[cfg_addr] <= cfg_data;

            if (cfg_shift_we)
                shift_reg <= cfg_shift;

            // valid 信号随数据一起穿过寄存器数据通路。
            valid_pipe[0] <= sample_valid && sample_ready;
            for (i = 1; i < 7; i = i + 1)
                valid_pipe[i] <= valid_pipe[i-1];

            // 移入最新样本，并计算所有 tap 的乘积。
            // tap 映射关系：
            //   coef[0]  * x[n]
            //   coef[1]  * x[n-1]
            //   ...
            //   coef[80] * x[n-80]
            if (sample_valid && sample_ready) begin
                delay_line[0] <= sample_data;
                for (i = 1; i < TAP_NUM-1; i = i + 1)
                    delay_line[i] <= delay_line[i-1];

                mult_pipe[0] <= $signed(sample_data) * $signed(coef[0]);
                for (i = 1; i < TAP_NUM; i = i + 1)
                    mult_pipe[i] <= $signed(delay_line[i-1]) * $signed(coef[i]);
            end else begin
                for (i = 0; i < TAP_NUM; i = i + 1)
                    mult_pipe[i] <= {ACC_WIDTH{1'b0}};
            end

            // 寄存器加法树。由于乘积数量为奇数，每一级会把多出来的一项
            // 直接传到下一级，直到最后两个部分和相加。
            for (i = 0; i < 40; i = i + 1)
                sum_l1[i] <= mult_pipe[i*2] + mult_pipe[i*2+1];
            sum_l1[40] <= mult_pipe[80];

            for (i = 0; i < 20; i = i + 1)
                sum_l2[i] <= sum_l1[i*2] + sum_l1[i*2+1];
            sum_l2[20] <= sum_l1[40];

            for (i = 0; i < 10; i = i + 1)
                sum_l3[i] <= sum_l2[i*2] + sum_l2[i*2+1];
            sum_l3[10] <= sum_l2[20];

            for (i = 0; i < 5; i = i + 1)
                sum_l4[i] <= sum_l3[i*2] + sum_l3[i*2+1];
            sum_l4[5] <= sum_l3[10];

            sum_l5[0] <= sum_l4[0] + sum_l4[1];
            sum_l5[1] <= sum_l4[2] + sum_l4[3];
            sum_l5[2] <= sum_l4[4] + sum_l4[5];

            sum_l6[0] <= sum_l5[0] + sum_l5[1];
            sum_l6[1] <= sum_l5[2];

            // 最终级：输出全精度累加结果，同时给出缩放后的 16 bit 样本。
            out_acc   <= sum_l6[0] + sum_l6[1];
            out_data  <= sat_shift_16(sum_l6[0] + sum_l6[1], shift_reg);
            out_valid <= valid_pipe[6];
        end
    end

endmodule

`default_nettype wire
