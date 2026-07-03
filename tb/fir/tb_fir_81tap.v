`timescale 1ns/1ps
`default_nettype none

`include "fir_meta.vh"

// -----------------------------------------------------------------------------
// fir_81tap 自检 testbench
// -----------------------------------------------------------------------------
// 测试流程：
//   1. 读取 Python 生成的系数、输入样本和黄金参考结果。
//   2. 复位待测模块，并配置输出右移量。
//   3. 通过配置端口写入全部 81 个系数。
//   4. 每个时钟周期送入 1 个输入样本。
//   5. 每次 out_valid 有效时同时比对：
//        - out_acc  与全精度累加黄金结果
//        - out_data 与右移饱和后的 16 bit 黄金结果
//
// 本 testbench 为全自动自检。任意不匹配都会增加 error_count，并在测试
// 结束时判定仿真失败。
// -----------------------------------------------------------------------------
module tb_fir_81tap;

    localparam integer DATA_WIDTH = 16;
    localparam integer COEF_WIDTH = 16;
    localparam integer ACC_WIDTH  = 40;
    localparam integer CLK_PERIOD = 20;

    reg clk;
    reg rst_n;

    reg cfg_we;
    reg [6:0] cfg_addr;
    reg signed [COEF_WIDTH-1:0] cfg_data;
    reg cfg_shift_we;
    reg [5:0] cfg_shift;

    reg sample_valid;
    wire sample_ready;
    reg signed [DATA_WIDTH-1:0] sample_data;

    wire out_valid;
    wire signed [DATA_WIDTH-1:0] out_data;
    wire signed [ACC_WIDTH-1:0] out_acc;

    reg signed [COEF_WIDTH-1:0] coeff_mem [0:`FIR_TAP_NUM-1];
    reg signed [DATA_WIDTH-1:0] sample_mem [0:`FIR_SAMPLE_NUM-1];
    reg signed [ACC_WIDTH-1:0] expected_acc_mem [0:`FIR_SAMPLE_NUM-1];
    reg signed [DATA_WIDTH-1:0] expected_out_mem [0:`FIR_SAMPLE_NUM-1];

    integer i;
    integer out_count;
    integer error_count;

    // 待测模块。
    fir_81tap dut (
        .clk          (clk),
        .rst_n        (rst_n),
        .cfg_we       (cfg_we),
        .cfg_addr     (cfg_addr),
        .cfg_data     (cfg_data),
        .cfg_shift_we (cfg_shift_we),
        .cfg_shift    (cfg_shift),
        .sample_valid (sample_valid),
        .sample_ready (sample_ready),
        .sample_data  (sample_data),
        .out_valid    (out_valid),
        .out_data     (out_data),
        .out_acc      (out_acc)
    );

    // 50 MHz 时钟，对应赛题中的目标主频。
    initial begin
        clk = 1'b0;
        forever #(CLK_PERIOD/2) clk = ~clk;
    end

    initial begin
        // 保存 GTKWave 波形。路径相对于项目根目录，因为 run_fir.ps1
        // 会从项目根目录启动仿真器。
        $dumpfile("build/fir/tb_fir_81tap.vcd");
        $dumpvars(0, tb_fir_81tap);

        // 这些 memory 文件由 Python 在 iverilog 编译前生成。
        $readmemh("build/fir/fir_coeffs.mem", coeff_mem);
        $readmemh("build/fir/fir_samples.mem", sample_mem);
        $readmemh("build/fir/fir_expected_acc.mem", expected_acc_mem);
        $readmemh("build/fir/fir_expected_out.mem", expected_out_mem);

        // 初始化激励信号，避免仿真中出现不必要的 X 传播。
        rst_n = 1'b0;
        cfg_we = 1'b0;
        cfg_addr = 7'd0;
        cfg_data = {COEF_WIDTH{1'b0}};
        cfg_shift_we = 1'b0;
        cfg_shift = 6'd0;
        sample_valid = 1'b0;
        sample_data = {DATA_WIDTH{1'b0}};
        out_count = 0;
        error_count = 0;

        repeat (8) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // 配置定点输出缩放位数。
        @(posedge clk);
        cfg_shift_we <= 1'b1;
        cfg_shift <= `FIR_SHIFT;
        @(posedge clk);
        cfg_shift_we <= 1'b0;

        // 写入全部 81 个系数，每个周期写 1 个。
        for (i = 0; i < `FIR_TAP_NUM; i = i + 1) begin
            @(posedge clk);
            cfg_we <= 1'b1;
            cfg_addr <= i[6:0];
            cfg_data <= coeff_mem[i];
        end
        @(posedge clk);
        cfg_we <= 1'b0;
        cfg_addr <= 7'd0;
        cfg_data <= {COEF_WIDTH{1'b0}};

        repeat (4) @(posedge clk);

        // 连续流式输入模式：待测模块每周期接收 1 个新样本。
        for (i = 0; i < `FIR_SAMPLE_NUM; i = i + 1) begin
            @(posedge clk);
            sample_valid <= 1'b1;
            sample_data <= sample_mem[i];
        end

        @(posedge clk);
        sample_valid <= 1'b0;
        sample_data <= {DATA_WIDTH{1'b0}};

        // 等待流水线为每个输入样本都产生对应输出。
        wait (out_count == `FIR_SAMPLE_NUM);
        repeat (4) @(posedge clk);

        if (error_count == 0) begin
            $display("FIR_81TAP 测试通过：已检查 %0d 个样本", out_count);
            $finish;
        end else begin
            $display("FIR_81TAP 测试失败：%0d 个错误 / %0d 个样本", error_count, out_count);
            $fatal;
        end
    end

    // 记分板。out_valid 已经包含 FIR 流水线延迟，因此 out_count 可以直接
    // 索引当前输出对应的黄金参考结果。
    always @(posedge clk) begin
        if (rst_n && out_valid) begin
            if (out_count >= `FIR_SAMPLE_NUM) begin
                $display("错误：在 %0t 时刻出现多余输出", $time);
                error_count = error_count + 1;
            end else begin
                if (out_acc !== expected_acc_mem[out_count]) begin
                    $display("累加结果错误[%0d]：实际 %0d，期望 %0d",
                             out_count, out_acc, expected_acc_mem[out_count]);
                    error_count = error_count + 1;
                end

                if (out_data !== expected_out_mem[out_count]) begin
                    $display("输出结果错误[%0d]：实际 %0d，期望 %0d",
                             out_count, out_data, expected_out_mem[out_count]);
                    error_count = error_count + 1;
                end
            end

            out_count = out_count + 1;
        end
    end

endmodule

`default_nettype wire
