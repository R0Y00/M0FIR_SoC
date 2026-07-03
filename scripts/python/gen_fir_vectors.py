#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from pathlib import Path
import random

# 项目根目录位于 scripts/python 上两级。
ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = ROOT / "build" / "fir"

# 这些参数需要和 fir_81tap.v、tb_fir_81tap.v 保持一致。
TAP_NUM = 81
SAMPLE_NUM = 160
DATA_WIDTH = 16
COEF_WIDTH = 16
ACC_WIDTH = 40
SHIFT = 8


def to_twos(value: int, width: int) -> int:
    """返回 $readmemh 使用的无符号二进制补码表示。"""
    mask = (1 << width) - 1
    return value & mask


def sat16(value: int) -> int:
    """把 Python 整数饱和到 16 bit 有符号输出范围。"""
    if value > 32767:
        return 32767
    if value < -32768:
        return -32768
    return value


def arith_shift(value: int, shift: int) -> int:
    """Python 对有符号整数的右移是算术右移。"""
    return value >> shift


def write_hex(path: Path, values, width: int) -> None:
    """按 Verilog $readmemh 格式写入定宽十六进制数据，每行一个数。"""
    digits = (width + 3) // 4
    with path.open("w", encoding="ascii") as fp:
        for value in values:
            fp.write(f"{to_twos(value, width):0{digits}X}\n")


def main() -> None:
    random.seed(20260703)
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    # 测试向量使用对称系数，因为实际线性相位 FIR 常满足
    # h[k] == h[N-1-k]。当前 RTL 仍支持任意系数，后续可再加入
    # 对称系数优化。
    half = [random.randint(-32, 32) for _ in range(40)]
    coeffs = half + [64] + list(reversed(half))

    # 输入样本幅度取中等范围，既能覆盖正数、负数和符号扩展，
    # 又能避免输出大量饱和。
    samples = [random.randint(-512, 511) for _ in range(SAMPLE_NUM)]

    history = [0] * TAP_NUM
    expected_acc = []
    expected_out = []

    for sample in samples:
        # history[0] 表示 x[n]，history[80] 表示 x[n-80]。
        history = [sample] + history[:-1]
        acc = sum(history[i] * coeffs[i] for i in range(TAP_NUM))
        expected_acc.append(acc)
        expected_out.append(sat16(arith_shift(acc, SHIFT)))

    write_hex(OUT_DIR / "fir_coeffs.mem", coeffs, COEF_WIDTH)
    write_hex(OUT_DIR / "fir_samples.mem", samples, DATA_WIDTH)
    write_hex(OUT_DIR / "fir_expected_acc.mem", expected_acc, ACC_WIDTH)
    write_hex(OUT_DIR / "fir_expected_out.mem", expected_out, DATA_WIDTH)

    # Verilog testbench 使用的 include 文件。
    with (OUT_DIR / "fir_meta.vh").open("w", encoding="ascii") as fp:
        fp.write(f"`define FIR_TAP_NUM {TAP_NUM}\n")
        fp.write(f"`define FIR_SAMPLE_NUM {SAMPLE_NUM}\n")
        fp.write(f"`define FIR_SHIFT {SHIFT}\n")

    print(f"已生成 FIR 测试向量：{OUT_DIR}")
    print(f"tap_num={TAP_NUM} sample_num={SAMPLE_NUM} shift={SHIFT}")


if __name__ == "__main__":
    main()
