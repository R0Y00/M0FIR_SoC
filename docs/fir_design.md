# 81 阶 FIR 滤波器设计说明

## 设计目标

本模块实现一个 81 tap 可配置系数 FIR 数字滤波器，面向后续 SoC 集成和 AXI 封装使用。

- 输入数据宽度：16 bit，有符号数
- 系数宽度：16 bit，有符号数
- 累加宽度：40 bit，有符号数
- 系数数量：81
- 吞吐率：1 sample/cycle
- 输出：40 bit 完整累加结果，以及移位饱和后的 16 bit 结果

## 文件位置

| 文件 | 说明 |
| --- | --- |
| `rtl/fir/fir_81tap.v` | FIR RTL 主模块 |
| `tb/fir/tb_fir_81tap.v` | FIR 自检 testbench |
| `scripts/python/gen_fir_vectors.py` | 生成系数、输入样本和黄金参考结果 |
| `scripts/sim/run_fir.ps1` | Windows PowerShell 仿真脚本 |
| `build/fir/` | 仿真生成文件、VCD 波形和中间文件 |

## 微结构

FIR 核采用全并行乘法加流水线加法树结构：

1. 输入样本进入 80 级延迟线。
2. 当前样本与历史样本同时和 81 个可配置系数相乘。
3. 81 个乘积进入 7 级寄存器加法树。
4. 输出完整 40 bit 累加结果 `out_acc`。
5. 累加结果经过可配置算术右移和 16 bit 饱和，生成 `out_data`。

该结构在系数不变、输入连续有效时，每个时钟周期可以接受 1 个新样本，并在流水线填满后每个周期输出 1 个结果。

## 接口摘要

### 系数配置接口

| 信号 | 方向 | 说明 |
| --- | --- | --- |
| `cfg_we` | input | 系数写使能 |
| `cfg_addr[6:0]` | input | 系数地址，合法范围 0 到 80 |
| `cfg_data[15:0]` | input | 写入的有符号系数 |
| `cfg_shift_we` | input | 输出缩放右移量写使能 |
| `cfg_shift[5:0]` | input | 输出算术右移位数 |

### 数据流接口

| 信号 | 方向 | 说明 |
| --- | --- | --- |
| `sample_valid` | input | 输入样本有效 |
| `sample_ready` | output | 模块可接收样本，当前固定为 1 |
| `sample_data[15:0]` | input | 输入样本 |
| `out_valid` | output | 输出结果有效 |
| `out_acc[39:0]` | output | 完整累加结果 |
| `out_data[15:0]` | output | 右移并饱和后的 16 bit 输出 |

## 运行仿真

在项目根目录执行：

```powershell
powershell -ExecutionPolicy Bypass -File .\scripts\sim\run_fir.ps1
```

脚本会先加载：

```powershell
.\oss-cad-suite\environment.ps1
```

并检查 `iverilog`、`vvp`、`python3` 是否来自当前工程内的 `oss-cad-suite`。如果发现工具路径在工程外，脚本会直接停止。

## 当前验证结果

当前 testbench 使用 Python 生成 160 个输入样本和 81 个对称测试系数，并逐拍比对 RTL 输出。

已通过检查：

- 81 个系数配置写入
- 连续输入样本处理
- 40 bit 完整累加结果比对
- 16 bit 移位饱和输出比对
- VCD 波形生成
- Yosys 前端读入与基础综合检查

通过信息：

```text
FIR_81TAP TEST PASSED: 160 samples checked
```

## 后续集成计划

下一阶段可以在该 FIR 核外层增加 AXI 寄存器接口：

- 系数寄存器区：81 个 16 bit 系数
- 控制寄存器：启动、清空、输出右移量
- 状态寄存器：busy、done、overflow、输出有效
- 数据寄存器或流接口：输入样本、输出样本

后续 DMA 集成时，可以让 DMA 将输入样本写入 FIR 数据入口，并从 FIR 输出侧搬运结果到 SRAM。
