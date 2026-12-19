#!/usr/bin/env python3
"""对比 parity_dump 的输出与 PARITY_EXPECTED.txt（容差 1e-6）。

用法：
    python3 tools/compare_parity.py tools/PARITY_EXPECTED.txt /tmp/parity_actual.txt

退出码 0 = 完全一致（数学移植无误）；非 0 会逐条列出差异。
"""

from __future__ import annotations

import sys


def parse(path: str):
    rows = []
    with open(path, encoding="utf-8") as handle:
        for lineno, line in enumerate(handle, start=1):
            stripped = line.strip()
            if not stripped or stripped.startswith("#"):
                continue
            if "\t" not in line:
                # 兼容空格分隔的旧格式：取最后一个 "  " 之后的部分
                parts = stripped.split()
                name = parts[0]
                values = parts[1:]
            else:
                name, _, rest = line.partition("\t")
                values = rest.split()
            nums = []
            for token in values:
                try:
                    nums.append(float(token))
                except ValueError:
                    pass
            rows.append((name.strip(), nums, lineno))
    return rows


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    expected = parse(sys.argv[1])
    actual = parse(sys.argv[2])

    print(f"期望 {len(expected)} 条，实际 {len(actual)} 条（容差 1e-6）")
    failures = 0
    for idx in range(min(len(expected), len(actual))):
        exp_name, exp_vals, _ = expected[idx]
        act_name, act_vals, _ = actual[idx]
        if exp_name != act_name:
            print(f"[FAIL] 第 {idx + 1} 行名称不一致: 期望 '{exp_name}'，实际 '{act_name}'")
            failures += 1
            continue
        if len(exp_vals) != len(act_vals):
            print(f"[FAIL] {exp_name}: 数值个数不同（期望 {len(exp_vals)}，实际 {len(act_vals)}）")
            failures += 1
            continue
        diffs = [abs(a - b) for a, b in zip(exp_vals, act_vals)]
        worst = max(diffs) if diffs else 0.0
        if worst <= 1e-6:
            print(f"[PASS] {exp_name:36s} 最大偏差 {worst:.2e}")
        else:
            print(f"[FAIL] {exp_name:36s} 最大偏差 {worst:.2e}")
            print(f"       期望: {' '.join(f'{v:.9f}' for v in exp_vals)}")
            print(f"       实际: {' '.join(f'{v:.9f}' for v in act_vals)}")
            failures += 1

    if len(expected) != len(actual):
        print(f"[FAIL] 条数不一致：期望 {len(expected)}，实际 {len(actual)}")
        failures += 1

    print()
    if failures == 0:
        print("✅ 数学与已验证的 Python 实现完全一致（坐标系/弹道/转角解算）")
        return 0
    print(f"❌ {failures} 项不一致 —— 先别上仿真，按 TUTORIAL_CPP.md 第 4.4 节排查")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
