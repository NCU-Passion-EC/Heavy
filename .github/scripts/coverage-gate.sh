#!/usr/bin/env bash
# =============================================================================
#  coverage-gate.sh — 覆盖率门禁：只卡「相对 main 不回退」，不追 100%
# =============================================================================
#  输入：
#     BASELINE_FILE   main 分支的基线覆盖率文件（tests/coverage-baseline.txt），
#                    内容是单个百分数（如 59.2），由覆盖率达到新高度时人工更新。
#     CURRENT_FILE    本次构建的覆盖率文件（coverage/line-rate.txt）
#  输出：
#     exit 0          覆盖率没有相对 main 回退（或当前 ≥ 基线 - 允许抖动）
#     exit 1          回退超过允许抖动，CI 判失败
#
#  允许抖动 TOLERANCE：0.5（百分点）。覆盖率是近似量，且不同 lcov 版本、
#  编译优化、新增无关文件都会带来 ±0.x 的噪声；设 0.5 避免无意义抖动误报。
#  真正要防的是「删测试 / 加一堆没测的新代码」导致的明显回退。
# =============================================================================
set -euo pipefail

BASELINE_FILE="${BASELINE_FILE:-tests/coverage-baseline.txt}"
CURRENT_FILE="${CURRENT_FILE:-tests/coverage/line-rate.txt}"
TOLERANCE="${TOLERANCE:-0.5}"

if [[ ! -f "$BASELINE_FILE" ]]; then
  echo "::warning::没有基线文件 $BASELINE_FILE，跳过门禁（首次运行请先落地基线）"
  exit 0
fi
if [[ ! -f "$CURRENT_FILE" ]]; then
  echo "::error::没有当前覆盖率文件 $CURRENT_FILE（先跑 make coverage）"
  exit 1
fi

BASELINE="$(grep -oE '[0-9]+\.?[0-9]*' "$BASELINE_FILE" | head -1)"
CURRENT="$(grep -oE '[0-9]+\.?[0-9]*' "$CURRENT_FILE" | head -1)"

if [[ -z "$BASELINE" || -z "$CURRENT" ]]; then
  echo "::error::覆盖率文件格式不对（应为单个数字）"
  exit 1
fi

echo "覆盖率：当前 ${CURRENT}%　基线(main) ${BASELINE}%　允许抖动 ${TOLERANCE}%"

# 用 awk 做浮点比较（bash 只支持整数）
BACKSLIDE="$(awk -v c="$CURRENT" -v b="$BASELINE" -v t="$TOLERANCE" \
  'BEGIN { print (c < b - t) ? "1" : "0" }')"

if [[ "$BACKSLIDE" == "1" ]]; then
  echo "::error::覆盖率相对 main 回退了 ${BASELINE}% -> ${CURRENT}%（超过 ${TOLERANCE}% 抖动）"
  echo "         要么补测试，要么说明为何删除/新增代码导致覆盖率下降。"
  exit 1
fi

echo "OK：覆盖率没有相对 main 回退。"
