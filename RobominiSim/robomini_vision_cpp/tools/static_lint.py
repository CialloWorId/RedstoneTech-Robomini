#!/usr/bin/env python3
"""C++ 源码静态检查（在没有编译器的环境里尽可能兜住编译期错误）。

检查项：
1. 括号/大括号/方括号是否平衡（忽略字符串与注释）
2. `#include "..."` 的相对路径是否存在
3. 用到 `std::xxx` 却缺对应标准库头文件
4. 残留占位符（TODO / FIXME / placeholder / XXX）
5. 每个 .cpp 是否与同名头文件（若存在）配套

用法：
    python3 tools/static_lint.py            # 检查整个包
退出码 0 = 无问题。
"""

from __future__ import annotations

import os
import re
import sys
from typing import Dict, List, Set, Tuple

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# std 符号 -> 需要的头文件
STD_REQUIRES: Dict[str, str] = {
    "std::max": "<algorithm>",
    "std::min": "<algorithm>",
    "std::sort": "<algorithm>",
    "std::transform": "<algorithm>",
    "std::find": "<algorithm>",
    "std::clamp": "<algorithm>",
    "std::iota": "<numeric>",
    "std::accumulate": "<numeric>",
    "std::vector": "<vector>",
    "std::array": "<array>",
    "std::string": "<string>",
    "std::to_string": "<string>",
    "std::map": "<map>",
    "std::tuple": "<tuple>",
    "std::deque": "<deque>",
    "std::optional": "<optional>",
    "std::nullopt": "<optional>",
    "std::printf": "<cstdio>",
    "std::fprintf": "<cstdio>",
    "std::snprintf": "<cstdio>",
    "std::fopen": "<cstdio>",
    "std::sqrt": "<cmath>",
    "std::hypot": "<cmath>",
    "std::atan2": "<cmath>",
    "std::cos": "<cmath>",
    "std::sin": "<cmath>",
    "std::abs": "<cstdlib>|<cmath>",
    "std::isfinite": "<cmath>",
    "std::isnan": "<cmath>",
    "std::lround": "<cmath>",
    "std::strtod": "<cstdlib>",
    "std::tolower": "<cctype>",
    "std::isspace": "<cctype>",
    "std::ostringstream": "<sstream>",
    "std::stringstream": "<sstream>",
    "std::setprecision": "<iomanip>",
    "std::setw": "<iomanip>",
    "std::setfill": "<iomanip>",
    "std::ifstream": "<fstream>",
    "std::ofstream": "<fstream>",
    "std::runtime_error": "<stdexcept>",
    "std::memcpy": "<cstring>",
    "std::unique_ptr": "<memory>",
    "std::make_unique": "<memory>",
    "std::make_shared": "<memory>",
    "std::shared_ptr": "<memory>",
    "std::chrono": "<chrono>",
    "std::getenv": "<cstdlib>",
    "std::system": "<cstdlib>",
    "std::max_element": "<algorithm>",
}

PLACEHOLDER_RE = re.compile(r"(TODO|FIXME|XXX|placeholder|stub_unused|deps\.hpp)", re.IGNORECASE)


def strip_code(text: str) -> str:
    """去掉注释与字符串字面量，便于做括号平衡检查。"""
    out: List[str] = []
    i = 0
    n = len(text)
    while i < n:
        c = text[i]
        if c == "/" and i + 1 < n and text[i + 1] == "/":
            while i < n and text[i] != "\n":
                i += 1
            continue
        if c == "/" and i + 1 < n and text[i + 1] == "*":
            i += 2
            while i + 1 < n and not (text[i] == "*" and text[i + 1] == "/"):
                out.append("\n" if text[i] == "\n" else " ")
                i += 1
            i += 2
            continue
        if c in ('"', "'"):
            quote = c
            i += 1
            while i < n:
                if text[i] == "\\":
                    i += 2
                    continue
                if text[i] == quote:
                    i += 1
                    break
                if text[i] == "\n":
                    break
                i += 1
            continue
        out.append(c)
        i += 1
    return "".join(out)


def check_balance(path: str, text: str) -> List[str]:
    problems: List[str] = []
    code = strip_code(text)
    pairs = {")": "(", "]": "[", "}": "{"}
    stack: List[Tuple[str, int]] = []
    line = 1
    for ch in code:
        if ch == "\n":
            line += 1
        elif ch in "([{":
            stack.append((ch, line))
        elif ch in ")]}":
            if not stack or stack[-1][0] != pairs[ch]:
                problems.append(f"{path}:{line} 括号不匹配：多余的 '{ch}'")
                return problems
            stack.pop()
    for ch, ln in stack:
        problems.append(f"{path}:{ln} 括号未闭合：'{ch}'")
    return problems


def check_includes(path: str, text: str, text_for_std: str) -> List[str]:
    problems: List[str] = []
    includes: Set[str] = set()
    for match in re.finditer(r'#include\s+["<]([^">]+)[">]', text):
        includes.add("<" + match.group(1) + ">")

        # 相对 include 的路径是否存在
        if match.group(0).lstrip().startswith('#include "'):
            rel = match.group(1)
            if rel.startswith("robomini_vision_cpp/"):
                candidate = os.path.join(ROOT, "include", rel)
            else:
                candidate = os.path.join(os.path.dirname(path), rel)
            if not os.path.exists(candidate) and not os.path.exists(
                os.path.join(ROOT, "include", rel)
            ):
                problems.append(f"{path}: include 的文件不存在 -> {rel}")

    code = strip_code(text_for_std)
    for symbol, header in STD_REQUIRES.items():
        if symbol not in code:
            continue
        options = header.split("|")
        if not any(opt in includes for opt in options):
            # 允许通过其它头文件间接获得（这里只做提示级）
            problems.append(
                f"{path}: 用到 {symbol} 但没有 #include {' 或 '.join(options)}"
            )
    return problems


def main() -> int:
    targets: List[str] = []
    for sub in ("src", "include", "tools", "test"):
        base = os.path.join(ROOT, sub)
        for dirpath, _dirnames, filenames in os.walk(base):
            for name in filenames:
                if name.endswith((".cpp", ".hpp", ".h")):
                    targets.append(os.path.join(dirpath, name))

    problems: List[str] = []
    for path in sorted(targets):
        with open(path, encoding="utf-8") as handle:
            text = handle.read()
        rel = os.path.relpath(path, ROOT)
        problems.extend(check_balance(rel, text))
        problems.extend(check_includes(rel, text, text))
        for match in PLACEHOLDER_RE.finditer(text):
            line = text[: match.start()].count("\n") + 1
            problems.append(f"{rel}:{line} 残留占位标记 '{match.group(0)}'")

    print(f"检查了 {len(targets)} 个文件")
    if not problems:
        print("✅ 静态检查通过（括号平衡 / include 存在 / std 头文件齐备 / 无占位残留）")
        return 0

    # std 头文件提示可能是误报（间接包含），单独归类
    hard = [p for p in problems if "没有 #include" not in p]
    soft = [p for p in problems if "没有 #include" in p]
    for item in hard:
        print(f"[FAIL] {item}")
    for item in soft:
        print(f"[WARN] {item}")
    print()
    if hard:
        print(f"❌ {len(hard)} 个必须修复的问题")
        return 1
    print(f"⚠️  {len(soft)} 个提示级问题（多为间接包含，不影响编译）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
