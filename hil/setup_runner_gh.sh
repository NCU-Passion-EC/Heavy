#!/usr/bin/env bash
# =============================================================================
# 瑞莎 Zero 3W —— GitHub Actions self-hosted runner 一键部署脚本（路线 C 方案 X）
#
# 作用：把 Zero 3W 注册成 GitHub Actions 自托管 runner，push 即自动跑真机 HIL。
#   本脚本在 setup_runner.sh（环境准备）之后运行，二者分工：
#     - setup_runner.sh     : 装依赖 + venv + udev 权限 + can0 配置 + 离线自测
#     - setup_runner_gh.sh  : 下载/安装 actions-runner + 注册 + systemd 开机自启
#
# 用法（在板子上，代码已同步过来后）：
#   chmod +x hil/setup_runner_gh.sh
#   ./hil/setup_runner_gh.sh \
#       --url   https://github.com/<org>/<repo> \
#       --name  zero3w-hil \
#       --token <PAT 或 runner 注册 token>
#
#   不想把 token 写进命令行（避免留在 shell history），可用环境变量：
#       GH_RUNNER_TOKEN=<token> ./hil/setup_runner_gh.sh --url ... --name ...
#
# 说明：
#   - 本脚本针对 Radxa OS（Debian 系 / arm64），Ubuntu/Debian x86_64 亦适用。
#   - 仅负责 runner 侧；真机接线、HIL 用例本身见 Zero3W-HIL部署.md。
#   - --dry-run 只打印将执行的命令，不实际执行。
# =============================================================================
set -euo pipefail

# ---------- 默认值 ----------
DRY_RUN=0
RUNNER_DIR=""                        # 空 = 自动下载到 ./actions-runner；也可指到已解压的目录
RUNNER_NAME="zero3w-hil"
RUNNER_LABELS="self-hosted,linux,hil-runner"   # 架构标签在检测到后自动追加
RUNNER_VERSION=""                    # 空 = 拉最新版
GH_URL=""
GH_TOKEN=""
SKIP_ENV=0                           # 跳过 setup_runner.sh 的环境准备

# ---------- 参数解析 ----------
while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run) DRY_RUN=1; shift ;;
    --url)     GH_URL="$2"; shift 2 ;;
    --name)    RUNNER_NAME="$2"; shift 2 ;;
    --labels)  RUNNER_LABELS="$2"; shift 2 ;;
    --token)   GH_TOKEN="$2"; shift 2 ;;
    --dir)     RUNNER_DIR="$2"; shift 2 ;;
    --runner-dir) RUNNER_DIR="$2"; shift 2 ;;   # 别名：指向已解压的 runner 目录
    --version) RUNNER_VERSION="$2"; shift 2 ;;
    --skip-env) SKIP_ENV=1; shift ;;
    *) echo "未知参数：$1"; exit 2 ;;
  esac
done

# token 优先取环境变量（避免命令行明文）
if [[ -z "$GH_TOKEN" && -n "${GH_RUNNER_TOKEN:-}" ]]; then
  GH_TOKEN="$GH_RUNNER_TOKEN"
fi

run() {
  echo "$ $*"
  [[ $DRY_RUN -eq 1 ]] && return 0
  "$@"
}

# 需要 sudo 的 run（dry-run 时也打印）
run_sudo() {
  echo "$ sudo $*"
  [[ $DRY_RUN -eq 1 ]] && return 0
  sudo "$@"
}

echo "=============================================================="
echo " HIL 自托管 runner 部署 · 目标：GitHub Actions self-hosted"
echo "=============================================================="
echo

# ---------- 参数校验 ----------
if [[ -z "$GH_URL" ]]; then
  echo "错误：必须提供 --url（仓库地址，如 https://github.com/org/repo）" >&2
  exit 2
fi
if [[ -z "$GH_TOKEN" ]]; then
  echo "错误：必须提供 --token 或环境变量 GH_RUNNER_TOKEN" >&2
  echo "  获取方式：仓库 Settings → Actions → Runners → New self-hosted runner" >&2
  exit 2
fi

# ---------- 0. 环境准备（可选跳过） ----------
if [[ $SKIP_ENV -eq 1 ]]; then
  echo "[0] 跳过环境准备（--skip-env）"
else
  echo "[0] 先跑环境准备（setup_runner.sh）"
  SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  if [[ -x "$SCRIPT_DIR/setup_runner.sh" ]]; then
    if [[ $DRY_RUN -eq 1 ]]; then
      echo "  将运行：$SCRIPT_DIR/setup_runner.sh"
    else
      "$SCRIPT_DIR/setup_runner.sh"
    fi
  else
    echo "  警告：找不到 setup_runner.sh，跳过（若已装过依赖可忽略）"
  fi
fi
echo

# ---------- 1. 安装 runner 依赖（libicu 等） ----------
echo "[1] 安装 runner 系统依赖"
run_sudo apt-get update
run_sudo apt-get install -y curl tar libicu-dev

# ---------- 2. 定位/下载 actions-runner ----------
echo
echo "[2] 定位 GitHub Actions runner"

# 未指定目录则用默认相对目录
if [[ -z "$RUNNER_DIR" ]]; then
  RUNNER_DIR="actions-runner"
fi

# 已存在且含 config.sh（已解压）→ 跳过下载
if [[ -x "$RUNNER_DIR/config.sh" ]]; then
  echo "  检测到已解压的 runner：$RUNNER_DIR，跳过下载"
  RUNNER_ARCH="（已有）"
else
  # 下载并解压
  ARCH="$(uname -m)"
  case "$ARCH" in
    aarch64|arm64) RUNNER_ARCH="linux-arm64"; ARCH_TAG="arm64" ;;
    x86_64|amd64)  RUNNER_ARCH="linux-x64";   ARCH_TAG="x64" ;;
    armv7l|armhf)  RUNNER_ARCH="linux-arm";   ARCH_TAG="arm" ;;
    *) echo "错误：不支持的架构 $ARCH（支持 arm64/arm/x64）"; exit 2 ;;
  esac
  echo "  架构：$ARCH -> $RUNNER_ARCH"
  # 架构标签若尚未包含则自动追加（用户 --labels 已写时避免重复）
  if [[ ",$RUNNER_LABELS," != *",$ARCH_TAG,"* ]]; then
    RUNNER_LABELS="$RUNNER_LABELS,$ARCH_TAG"
  fi

  # 取最新版本号（无网络时可用 --version 固定）
  if [[ -z "$RUNNER_VERSION" ]]; then
    RUNNER_VERSION="$(curl -fsSL https://api.github.com/repos/actions/runner/releases/latest \
      | grep -oP '"tag_name":\s*"\K[^"]+')"
  fi
  RUNNER_VERSION="${RUNNER_VERSION#v}"
  echo "  runner 版本：$RUNNER_VERSION"

  TARBALL="actions-runner-${RUNNER_ARCH}-${RUNNER_VERSION}.tar.gz"
  DOWNLOAD_URL="https://github.com/actions/runner/releases/download/v${RUNNER_VERSION}/${TARBALL}"

  if [[ -d "$RUNNER_DIR" ]]; then
    echo "  目录 $RUNNER_DIR 已存在但无 config.sh，跳过下载（如需重装请先删除）"
  else
    run mkdir -p "$RUNNER_DIR"
    run curl -o "/tmp/$TARBALL" -L "$DOWNLOAD_URL"
    run tar xzf "/tmp/$TARBALL" -C "$RUNNER_DIR"
    run rm -f "/tmp/$TARBALL"
  fi
fi

# ---------- 3. 配置（注册）runner ----------
echo
echo "[3] 注册 runner（仓库=$GH_URL，名字=$RUNNER_NAME，标签=$RUNNER_LABELS）"
RUNNER_ABS="$(cd "$RUNNER_DIR" && pwd)"
CONFIG_ARGS=(
  --url "$GH_URL"
  --token "$GH_TOKEN"
  --name "$RUNNER_NAME"
  --labels "$RUNNER_LABELS"
  --unattended
  --replace
)
echo "$ (cd \"$RUNNER_ABS\" && ./config.sh ${CONFIG_ARGS[*]//$GH_TOKEN/***})"
if [[ $DRY_RUN -eq 1 ]]; then
  echo "  （dry-run：跳过注册）"
else
  ( cd "$RUNNER_ABS" && ./config.sh "${CONFIG_ARGS[@]}" )
fi

# ---------- 4. 安装 systemd 服务（开机自启） ----------
echo
echo "[4] 安装 systemd 服务（开机自启）"
# svc.sh 内部用相对路径 ./bin/... 找库，必须在 runner 根目录内执行，
# 否则报 "Must run from runner root or install is corrupt"。
if [[ $DRY_RUN -eq 1 ]]; then
  echo "  将运行：cd $RUNNER_ABS && sudo ./svc.sh install && sudo ./svc.sh start"
else
  ( cd "$RUNNER_ABS" && run_sudo ./svc.sh install )
  ( cd "$RUNNER_ABS" && run_sudo ./svc.sh start )
  echo "  已安装并启动 systemd 服务"
fi

# ---------- 5. 验证 ----------
echo
echo "[5] 验证 runner 状态"
if [[ $DRY_RUN -eq 1 ]]; then
  echo "  将运行：sudo systemctl status actions.runner.*"
else
  run_sudo systemctl --no-pager status "actions.runner.*" --no-pager 2>/dev/null \
    | head -20 || echo "  （无法读取服务状态，请手动确认）"
fi

echo
echo "=============================================================="
echo " 部署完成 ✓"
echo
echo " 验证是否上线：仓库 Settings → Actions → Runners，应看到 $RUNNER_NAME 为 Idle"
echo
echo " 若 runner 未上线，常见排查："
echo "   1. token 过期（runner 注册 token 1 小时内有效，过期需重新生成）"
echo "   2. 架构不匹配（本机 $(uname -m)，runner 需对应 linux-arm64/arm/x64）"
echo "   3. 服务没起来：journalctl -u actions.runner.* -f 看日志"
echo
echo " 手动启停："
echo "   sudo systemctl start/stop actions.runner.*"
echo "=============================================================="
