#!/usr/bin/env bash
# =============================================================================
#  detect-changes.sh — CI 改动检测：这次该编译哪几块板、要不要跑 SIL
# =============================================================================
#  输入（环境变量）：
#    EVENT       触发事件名（push / pull_request / workflow_dispatch / schedule）
#    BASE_SHA    比较基准提交。push 取 github.event.before，
#                pull_request 取 github.event.pull_request.base.sha
#    GITHUB_OUTPUT  由 Actions 注入；本地调试时可留空，结果打到标准输出
#
#  输出（写入 $GITHUB_OUTPUT）：
#    matrix   始终包含四块板，每块带 build=true/false：
#             build=false 时 job 空转报 success，但 context 仍然上报。
#             Ruleset 把这些 job 列为必需检查；空 matrix 会让 job 变成 skipped，
#             check context 不出现，PR 会永远卡在 Expected。
#    firmware true / false，是否至少有一块板要编（摘要用；job 内按 matrix.build 判断）
#    sil      true / false，是否跑主机侧测试
#    hil      true / false，是否跑 HIL 离线自测（hil/** 有改动才跑）
#    summary  一行人话，贴到 job 摘要里方便查「为什么这块板没编」
#
#  判定规则：
#    · 手动触发 / 定时触发 / 拿不到可靠基准提交 → 全量编译 + 跑 SIL + 跑 HIL 离线
#      基准不可靠包括：事件不是 push/PR、before 是全 0（新分支）、
#      基准提交已被强推掉（rebase 之后 sha 不复存在）
#    · libs/**（rm-common 子仓指针）、.github/**、.gitmodules 改动 → 全量
#      子仓一改，四块板的链接结果都可能变，逐块判断没有意义
#    · 单板 <Board>/** 改动 → 只编这块板
#    · tests/** 或 SIL 覆盖的四块板的改动 → 跑 SIL
#      （tests/Makefile 直接把 Gimbal / Manipulator / Custom-Controller / Chassis
#        的 APP 源码和 BSP 头文件编进主机测试，所以这些改动必须过 SIL）
#    · hil/** 改动 → 跑 HIL 离线自测（HIL 框架是纯 Python，改它不进 SIL 链路）
# =============================================================================
set -euo pipefail

EVENT="${EVENT:-push}"
BASE_SHA="${BASE_SHA:-}"
ZERO_SHA="0000000000000000000000000000000000000000"

# 板子清单：目录名:MCU 型号。加板子只改这里。
BOARDS=(
  "Chassis:STM32F427IIH6"
  "Gimbal:STM32F407VGT6"
  "Manipulator:STM32H723ZGT6"
  "Custom-Controller:STM32F427IIH6"
)

# tests/Makefile 里真正被编译、被断言的板子。四块板全都在列。
SIL_BOARDS=("Gimbal" "Manipulator" "Custom-Controller" "Chassis")

# ---------------------------------------------------------------- 取改动清单
changed=""
full_reason=""

if [[ "$EVENT" == "workflow_dispatch" || "$EVENT" == "schedule" ]]; then
  full_reason="手动/定时触发"
elif [[ "$EVENT" != "push" && "$EVENT" != "pull_request" ]]; then
  full_reason="未知事件 $EVENT"
elif [[ -z "$BASE_SHA" || "$BASE_SHA" == "$ZERO_SHA" ]]; then
  full_reason="没有可用的基准提交"
elif ! git cat-file -e "${BASE_SHA}^{commit}" 2>/dev/null; then
  full_reason="基准提交 $BASE_SHA 不在历史里（强推？）"
else
  changed="$(git diff --name-only "$BASE_SHA" HEAD --)"
fi

# ------------------------------------------------------------ 逐条规则判定
has() { grep -qE "$1" <<<"$changed"; }

build_all=false
sil=false
hil=false
picked=""

if [[ -n "$full_reason" ]]; then
  build_all=true
  sil=true
  hil=true
elif has '^(libs/|\.github/|\.gitmodules$)'; then
  build_all=true
  sil=true
  hil=true
  full_reason="公共部分改动（libs / .github / .gitmodules）"
else
  for entry in "${BOARDS[@]}"; do
    name="${entry%%:*}"
    if has "^${name}/"; then
      picked+=" ${name}"
    fi
  done

  if has '^tests/'; then
    sil=true
  fi
  for name in "${SIL_BOARDS[@]}"; do
    if has "^${name}/"; then
      sil=true
    fi
  done

  if has '^hil/'; then
    hil=true
  fi
fi

if [[ "$build_all" == "true" ]]; then
  picked=""
  for entry in "${BOARDS[@]}"; do
    picked+=" ${entry%%:*}"
  done
  picked="${picked# }"
fi

# ------------------------------------------------------------ 拼 matrix JSON
# 四块板始终进入 matrix。真正的按需编译下移到 job 内：build=false 的板子
# 只跑一个 no-op 步骤并报 success，让 Ruleset 的必需检查有确定结果。
matrix='{"include":['
sep=""
for entry in "${BOARDS[@]}"; do
  name="${entry%%:*}"
  mcu="${entry##*:}"
  if [[ " ${picked} " == *" ${name} "* ]]; then build_json=true; else build_json=false; fi
  matrix+="${sep}{\"project\":\"${name}\",\"mcu\":\"${mcu}\",\"build\":${build_json}}"
  sep=","
done
matrix+=']}'

# ------------------------------------------------------------------ 输出
if [[ "$sil" == "true" ]]; then sil_text="跑"; else sil_text="跳过"; fi
if [[ "$hil" == "true" ]]; then hil_text="跑"; else hil_text="跳过"; fi
if [[ -n "$picked" ]]; then firmware_text="true"; else firmware_text="false"; fi

if [[ "$build_all" == "true" ]]; then
  summary="全量编译（${full_reason}）；SIL ${sil_text}；HIL 离线 ${hil_text}"
elif [[ -z "$picked" ]]; then
  summary="没有固件需要编译（改动不落在任何板子目录下）；SIL ${sil_text}；HIL 离线 ${hil_text}"
else
  summary="按需编译：${picked# }；SIL ${sil_text}；HIL 离线 ${hil_text}"
fi

emit() {
  if [[ -n "${GITHUB_OUTPUT:-}" ]]; then
    printf '%s=%s\n' "$1" "$2" >>"$GITHUB_OUTPUT"
  else
    printf '%-8s %s\n' "$1" "$2"
  fi
}

echo "--- 改动检测 ---"
echo "事件：$EVENT  基准：${BASE_SHA:-（无）}"
if [[ -n "$changed" ]]; then
  echo "改动文件："
  sed 's/^/  /' <<<"$changed"
fi
echo "结论：$summary"

emit matrix "$matrix"
emit firmware "$firmware_text"
emit sil "$sil"
emit hil "$hil"
emit summary "$summary"

if [[ -n "${GITHUB_STEP_SUMMARY:-}" ]]; then
  {
    echo "### 改动检测"
    echo ""
    echo "- 事件：\`${EVENT}\`　基准：\`${BASE_SHA:0:8}\`"
    echo "- 结论：${summary}"
  } >>"$GITHUB_STEP_SUMMARY"
fi
