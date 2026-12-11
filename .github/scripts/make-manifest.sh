#!/usr/bin/env bash
# =============================================================================
#  make-manifest.sh — 汇总一次 Release 的可追溯信息为 MANIFEST.json
# =============================================================================
#  由 release.yml 的 release job 调用，前置条件是：
#    · 已在仓库根目录 checkout（含子模块）
#    · 四板产物已通过 actions/download-artifact 下到 ./artifacts/
#    · 工具链已安装（用于采集 gcc/cmake/ninja 版本）
#
#  输出 MANIFEST.json 字段：
#    tag             触发本次发布的 tag（无 tag 时用 nightly-<sha8>）
#    repo            主仓 SHA（HEAD）
#    rm-common       子模块 SHA（版本链条的另一端）
#    toolchain       gcc / cmake / ninja 版本
#    built_at        构建时间（UTC ISO8601）
#    firmware        四板 size 报告（text/dec/hex/filename）
#    artifacts       四板产物清单
# =============================================================================
set -euo pipefail

TAG="${GITHUB_REF_NAME:-}"
if [[ -z "$TAG" || "$TAG" != v* ]]; then
  TAG="nightly-${GITHUB_SHA::8}"
fi

REPO_SHA="$(git rev-parse HEAD)"

# 子模块 SHA：必须确认 libs/rm-common 确实是独立的 git 仓库（有 .git）。
# 否则 git -C 会向上找到外层 Heavy 仓的 .git，把主仓 HEAD 误当子模块 SHA。
# 判据：子模块的 --show-toplevel 与外层仓不同（等于 libs/rm-common 自身）。
REPO_TOP="$(git rev-parse --show-toplevel)"
RM_TOP="$(git -C libs/rm-common rev-parse --show-toplevel 2>/dev/null || echo "")"
if [[ -n "$RM_TOP" && "$RM_TOP" != "$REPO_TOP" ]]; then
  RM_SHA="$(git -C libs/rm-common rev-parse HEAD 2>/dev/null || echo "n/a")"
else
  RM_SHA="n/a"
fi

GCC_VER="$(arm-none-eabi-gcc --version 2>/dev/null | head -1 || echo "n/a")"
CMAKE_VER="$(cmake --version 2>/dev/null | head -1 || echo "n/a")"
NINJA_VER="$(ninja --version 2>/dev/null || echo "n/a")"
BUILT_AT="$(date -u +%Y-%m-%dT%H:%M:%SZ)"

# 用 python 生成 JSON 更稳妥（避免手拼转义问题）；无 python 时退回最小 JSON
python3 - "$TAG" "$REPO_SHA" "$RM_SHA" "$GCC_VER" "$CMAKE_VER" "$NINJA_VER" "$BUILT_AT" <<'PY'
import json, sys, glob, os, re

tag, repo_sha, rm_sha, gcc, cmake, ninja, built_at = sys.argv[1:8]

def read_size_report(path):
    """解析 arm-none-eabi-size --format=berkeley 输出为结构化 dict。

    每块板只有一个固件，所以直接返回该板 size 的扁平 dict（不再套一层
    文件名）。数值同时给原始字节（text/data/bss/dec）与可读的 KB 字符串，
    方便人工快速扫一眼，也保留精确值供机器对比。
    """
    if not os.path.exists(path):
        return {}
    # berkeley 格式： "   text    data     bss     dec     hex filename"
    # release job 里以 "./*.elf" 传参，文件名列会带 "./" 前缀，这里剥掉。
    for line in open(path, encoding="utf-8", errors="replace"):
        parts = line.split()
        if len(parts) >= 6 and parts[-1].endswith((".elf", ".bin")):
            try:
                text, data, bss, dec = (int(parts[i]) for i in range(4))
                return {
                    "elf": os.path.basename(parts[-1]),
                    "text": text, "data": data, "bss": bss,
                    "dec": dec, "hex": parts[4],
                    # Flash 占用 = text + data（data 存 Flash、上电复制到 RAM）；
                    # RAM 占用 = data + bss（data 的运行时副本 + 未初始化静态区）。
                    "flash_kb": f"{(text + data) / 1024.0:.1f} KB",
                    "ram_kb": f"{(data + bss) / 1024.0:.1f} KB",
                }
            except ValueError:
                pass
    return {}

firmware = {}
artifacts = []
for size_txt in sorted(glob.glob("artifacts/**/size-report.txt", recursive=True)):
    # board 名从路径里的 firmware-<board>/ 这一层提取，不依赖 size-report.txt
    # 落在第几层目录（upload/download artifact 可能保留或剥离 build/release 前缀）
    m = re.search(r"firmware-([^/]+)/", size_txt)
    board = m.group(1) if m else os.path.basename(os.path.dirname(size_txt))
    firmware[board] = read_size_report(size_txt)

for f in sorted(glob.glob("artifacts/**/*.elf", recursive=True) +
                glob.glob("artifacts/**/*.bin", recursive=True) +
                glob.glob("artifacts/**/*.hex", recursive=True) +
                glob.glob("artifacts/**/*.map", recursive=True)):
    artifacts.append(os.path.relpath(f, "artifacts"))

manifest = {
    "tag": tag,
    "repo": repo_sha,
    "rm-common": rm_sha,
    "toolchain": {"gcc": gcc, "cmake": cmake, "ninja": ninja},
    "built_at": built_at,
    "firmware": firmware,
    "artifacts": artifacts,
}
with open("MANIFEST.json", "w", encoding="utf-8") as fh:
    json.dump(manifest, fh, ensure_ascii=False, indent=2)
    fh.write("\n")

# 额外生成一份人类可读的 Markdown 摘要，给 GitHub Release 的说明用。
# 原始 JSON 作为附件下载即可，说明区用表格更直观，不会被 GitHub 挤成单行。

def extract_changelog(tag):
    """从 CHANGELOG.md 抽取 tag 对应版本的变更段。

    按以下顺序匹配段标题（`## <版本>`）：
      1. 精确 tag（如 v0.1.3）；
      2. 去掉预发布后缀的基础版本（v0.1.3-rc1 -> v0.1.3）。
    抽取该标题之后、下一个 `## ` 标题之前的内容（不含段首标题行）。
    找不到时返回 None，由调用方回退为不输出 changelog 段。
    """
    if not os.path.exists("CHANGELOG.md"):
        return None
    text = open("CHANGELOG.md", encoding="utf-8", errors="replace").read()
    candidates = [tag]
    base = re.sub(r"[-+](rc|alpha|beta|pre|dev).*$", "", tag)
    if base and base != tag:
        candidates.append(base)
    for c in candidates:
        m = re.search(r"^##\s+" + re.escape(c) + r"\s*$", text, re.MULTILINE)
        if not m:
            continue
        start = m.end()
        nxt = re.search(r"^##\s+", text[start:], re.MULTILINE)
        end = start + nxt.start() if nxt else len(text)
        body = text[start:end].strip("\n")
        if body:
            return body
    return None


def notes():
    L = []
    L.append(f"# Heavy {tag}")
    L.append("")
    L.append("## 版本")
    L.append("")
    L.append("| 项 | 值 |")
    L.append("| --- | --- |")
    L.append(f"| 主仓提交 | `{repo_sha[:8]}` |")
    L.append(f"| rm-common | `{rm_sha[:8]}` |")
    L.append(f"| 构建时间 | {built_at} |")
    L.append("")
    changelog = extract_changelog(tag)
    if changelog:
        L.append("## 本版本变更")
        L.append("")
        L.append(changelog)
        L.append("")
    L.append("## 工具链")
    L.append("")
    L.append(f"- gcc: `{gcc}`")
    L.append(f"- cmake: `{cmake}`")
    L.append(f"- ninja: `{ninja}`")
    L.append("")
    L.append("## 固件尺寸")
    L.append("")
    L.append("| 板 | Flash(text+data) | RAM(data+bss) | 固件 |")
    L.append("| --- | --- | --- | --- |")
    for board in sorted(firmware):
        f = firmware[board]
        if not f:
            continue
        L.append(f"| {board} | {f.get('flash_kb','')} | {f.get('ram_kb','')} | `{f.get('elf','')}` |")
    L.append("")
    L.append("## 产物")
    L.append("")
    for a in artifacts:
        L.append(f"- `{a}`")
    L.append("")
    L.append("完整可追溯信息见 `MANIFEST.json` 附件。")
    return "\n".join(L) + "\n"

with open("RELEASE_NOTES.md", "w", encoding="utf-8") as fh:
    fh.write(notes())

print(json.dumps(manifest, ensure_ascii=False, indent=2))
PY
