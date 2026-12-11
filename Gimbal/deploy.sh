#!/usr/bin/env bash
# =============================================================================
#  Gimbal 一键部署脚本
#  流程：本地编译 → rsync/scp 传到小 PC → 远端 J-Link 烧录 → 复位运行
#
#  用法：
#     ./deploy.sh                  编译 + 传输 + 烧录（默认）
#     ./deploy.sh --no-build       跳过编译，直接烧现有 elf
#     ./deploy.sh --source         顺便把完整源码树同步到小 PC
#     ./deploy.sh -d STM32F407IG -s 4000      覆盖芯片型号 / 烧录速度
#     ./deploy.sh -b Release       用 Release 配置编译
#     ./deploy.sh -p <密码>        全自动免密（需装 sshpass，否则首次手动输一次）
#     ./deploy.sh -h               显示本帮助
#
#  首次运行：小 PC 现在是密码登录，脚本会自动帮你装公钥，只需输一次密码，
#  之后永久免密。装完还是不放心可以手动验证：ssh <用户>@<主机>
#
#  换到其它三个工程时：把本文件复制到对应工程根目录，只改下面【配置区】
#  的 PROJECT_NAME / JLINK_DEVICE / BOARD_HINT 三个变量即可，
#  目标机信息（REMOTE_USER / REMOTE_HOST / REMOTE_DIR）改用环境变量传入，其余逻辑完全不用动。
# =============================================================================

# ----------------------------------------------------------------------------
# 【配置区】只改这里
# ----------------------------------------------------------------------------
PROJECT_NAME="Gimbal"                 # CMake 工程名，决定产物 build/<类型>/<名字>.elf
BOARD_HINT="云台板"                    # 仅用于打印提示，告诉你该把 J-Link 接到哪块板

REMOTE_USER="${REMOTE_USER:-}"        # 小 PC 用户名（必需，环境变量 REMOTE_USER 传入）
REMOTE_HOST="${REMOTE_HOST:-}"        # 小 PC IP（必需，环境变量 REMOTE_HOST 传入）
REMOTE_PORT="${REMOTE_PORT:-22}"      # SSH 端口
REMOTE_DIR="${REMOTE_DIR:-mcu_code/Gimbal}"  # 远端目录（相对小 PC 的 $HOME，脚本会自动创建）

JLINK_DEVICE="STM32F407IG"            # J-Link 器件型号，必须和实际芯片一致
JLINK_IF="SWD"
JLINK_SPEED="4000"                    # kHz

BUILD_TYPE="Debug"                    # Debug / Release

# 小 PC 的登录密码。留空是推荐做法：首次运行会提示你输一次，
# 脚本自动把公钥装上去，之后永久免密，密码也不会留在脚本里被 git 提交。
# 如果本机装了 sshpass 且想彻底全自动，可以填上，但注意别把密码写进仓库。
REMOTE_PASSWORD="${REMOTE_PASSWORD:-}"
# ----------------------------------------------------------------------------

set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT" || exit 1

# ---------- 颜色 ----------
if [[ -t 1 ]]; then
    R=$'\033[31m'; G=$'\033[32m'; Y=$'\033[33m'; C=$'\033[36m'; D=$'\033[2m'
    B=$'\033[1m';  N=$'\033[0m'
else
    R=; G=; Y=; C=; D=; B=; N=
fi

say()  { printf '%s\n' "$*"; }
step() { printf '\n%s%s[%s]%s %s%s%s\n' "$B" "$C" "$1" "$N" "$B" "$2" "$N"; }
ok()   { printf '  %s✔%s %s\n' "$G" "$N" "$*"; }
warn() { printf '  %s!%s %s\n' "$Y" "$N" "$*"; }
die()  { printf '\n%s✘ %s%s\n' "$R" "$*" "$N" >&2; exit 1; }

START_TS=$(date +%s)

# ---------- 参数 ----------
NO_BUILD=0
WITH_SOURCE=0
while [[ $# -gt 0 ]]; do
    case "$1" in
        -n|--no-build) NO_BUILD=1 ;;
        --source)      WITH_SOURCE=1 ;;
        -b|--build-type) BUILD_TYPE="${2:?-b 后面要跟 Debug 或 Release}"; shift ;;
        -d|--device)   JLINK_DEVICE="${2:?-d 后面要跟芯片型号}"; shift ;;
        -s|--speed)    JLINK_SPEED="${2:?-s 后面要跟速度 kHz}"; shift ;;
        -p|--password) REMOTE_PASSWORD="${2:?-p 后面要跟小 PC 密码}"; shift ;;
        -h|--help)     sed -n '2,20p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *)             die "未知参数：$1（-h 查看用法）" ;;
    esac
    shift
done

BUILD_DIR="$ROOT/build/$BUILD_TYPE"
ELF="$BUILD_DIR/$PROJECT_NAME.elf"
ELF_REMOTE_REL="$REMOTE_DIR/$PROJECT_NAME.elf"
LOG_DIR="$ROOT/build"
mkdir -p "$LOG_DIR"
BUILD_LOG="$LOG_DIR/.deploy-build.log"
FLASH_LOG="$LOG_DIR/.deploy-flash.log"

SSH_OPTS=(-p "$REMOTE_PORT" -o BatchMode=yes -o ConnectTimeout=8
          -o StrictHostKeyChecking=accept-new -o LogLevel=ERROR)
[[ -n "$REMOTE_HOST" && -n "$REMOTE_USER" ]] || \
    die "缺少目标机配置：请用环境变量传入，例如 REMOTE_HOST=192.168.x.x REMOTE_USER=<用户名> ./deploy.sh"

REMOTE="$REMOTE_USER@$REMOTE_HOST"

# ============================================================================
# SSH 认证：端口探测 → 密码登录则自动装公钥，之后永久免密
# ============================================================================
port_open() {
    timeout 3 bash -c "exec 3<>/dev/tcp/$REMOTE_HOST/$REMOTE_PORT" 2>/dev/null
}
ssh_ok() { ssh "${SSH_OPTS[@]}" "$REMOTE" true >/dev/null 2>&1; }

ensure_auth() {
    if ssh_ok; then
        ok "SSH 已连通（免密）"
        return 0
    fi

    # 端口都不通，是网络/开机问题，跟密码无关
    if ! port_open; then
        say ""
        say "  ${R}连不上小 PC 的 ${REMOTE_PORT} 端口${N}，逐项确认："
        say "    1) 小 PC 是否已开机、是否连上同一个网络（网线 / 车载 Wi-Fi）"
        say "    2) IP 是否还是 ${B}${REMOTE_HOST}${N}（改过就改脚本【配置区】）"
        say "    3) 网段通不通：${B}ping ${REMOTE_HOST}${N}"
        die "部署中止"
    fi

    # 端口通，说明是认证没过
    warn "小 PC 在线，但当前还是密码登录（没配免密）"

    if [[ ! -f "$HOME/.ssh/id_ed25519.pub" && ! -f "$HOME/.ssh/id_rsa.pub" ]]; then
        say "  ${D}本机还没有 SSH 密钥，先生成一个…${N}"
        ssh-keygen -t ed25519 -N "" -f "$HOME/.ssh/id_ed25519" >/dev/null 2>&1 \
            || die "生成 SSH 密钥失败"
        ok "已生成 ~/.ssh/id_ed25519"
    fi

    if [[ -n "$REMOTE_PASSWORD" ]] && command -v sshpass >/dev/null 2>&1; then
        say "  ${D}用 sshpass 自动配置免密…${N}"
        sshpass -p "$REMOTE_PASSWORD" ssh-copy-id -o StrictHostKeyChecking=accept-new \
            -p "$REMOTE_PORT" "$REMOTE" >/dev/null 2>&1 \
            || die "ssh-copy-id 失败：密码不对，或小 PC 关闭了公钥认证"
        ok "免密登录已配置"
    else
        [[ -n "$REMOTE_PASSWORD" ]] && warn "本机没装 sshpass，走交互方式"
        # ssh-copy-id 要从终端读密码，没有终端会一直挂着不动
        if [[ ! -t 0 ]]; then
            say ""
            say "  ${R}当前不是交互式终端${N}，没法输入密码。两种办法："
            say "    a) 在终端里先手动授权一次："
            say "       ${B}ssh-copy-id -p $REMOTE_PORT $REMOTE${N}"
            say "    b) 装上 sshpass 后全自动："
            say "       ${B}sudo apt install sshpass && ./deploy.sh -p <密码>${N}"
            die "首次授权需要在终端里跑"
        fi
        say ""
        say "  ${B}这一次需要输密码，之后就再也不用输了${N}"
        ssh-copy-id -o StrictHostKeyChecking=accept-new -p "$REMOTE_PORT" "$REMOTE" \
            || die "ssh-copy-id 失败，请确认密码"
        ok "免密登录已配置"
    fi

    ssh_ok || die "公钥装上了但仍然登录不上，手动试：ssh $REMOTE"
}

say "${B}════════════════════════════════════════════════════════════${N}"
say "${B}  ${PROJECT_NAME} 一键部署${N}   ${D}→ ${BOARD_HINT} / ${JLINK_DEVICE}${N}"
say "${D}  小 PC: ${REMOTE}:${REMOTE_DIR}   配置: ${BUILD_TYPE}${N}"
say "${B}════════════════════════════════════════════════════════════${N}"

# ============================================================================
# 工具链探测：优先用 STM32CubeIDE 自带的 bundle，其次用系统 PATH 里的
# ============================================================================
setup_toolchain() {
    local bundle="${CUBE_BUNDLE_PATH:-$HOME/.local/share/stm32cube/bundles}"
    [[ -d "$bundle" ]] || return 0

    # 取某个 bundle 下版本号最大的目录里的 bin
    _bin_of() {
        local d
        d=$(ls -d "$bundle/$1"/*/ 2>/dev/null | sort -V | tail -1)
        [[ -n "$d" && -x "$d/bin/$2" ]] && printf '%s' "$d/bin"
    }

    local gcc_bin ninja_bin cmake_bin
    gcc_bin=$(_bin_of gnu-tools-for-stm32 arm-none-eabi-gcc)
    ninja_bin=$(_bin_of ninja ninja)
    cmake_bin=$(_bin_of cmake cmake)

    [[ -n "$gcc_bin"   ]] && export PATH="$gcc_bin:$PATH"
    [[ -n "$ninja_bin" ]] && export PATH="$ninja_bin:$PATH"
    [[ -n "$cmake_bin" ]] && export PATH="$cmake_bin:$PATH"
    export CUBE_BUNDLE_PATH="$bundle"

    CMAKE=$(command -v cmake)
    SIZE_TOOL=$(command -v arm-none-eabi-size || true)
    GCC=$(command -v arm-none-eabi-gcc || true)
}

setup_toolchain

# ============================================================================
# 1. 编译
# ============================================================================
if [[ $NO_BUILD -eq 1 ]]; then
    step "1/4" "编译（已跳过 --no-build）"
    [[ -f "$ELF" ]] || die "没有现成的固件：$ELF，去掉 --no-build 重跑一次"
    warn "直接使用已有固件，编译于 $(date -r "$ELF" '+%m-%d %H:%M:%S')"
else
    step "1/4" "本地编译（$BUILD_TYPE）"
    [[ -n "${CMAKE:-}" ]] || die "找不到 cmake，请确认 STM32CubeIDE 已安装"
    [[ -n "${GCC:-}"  ]] || die "找不到 arm-none-eabi-gcc，请确认工具链已装"

    # 首次构建（build 目录被删过）需要先 configure
    if [[ ! -f "$BUILD_DIR/build.ninja" && ! -f "$BUILD_DIR/Makefile" ]]; then
        say "  ${D}未发现构建目录，先执行 configure…${N}"
        if ! "$CMAKE" --preset "$BUILD_TYPE" >"$BUILD_LOG" 2>&1; then
            tail -20 "$BUILD_LOG"; die "configure 失败，完整日志：$BUILD_LOG"
        fi
    fi

    if ! "$CMAKE" --build "$BUILD_DIR" 2>&1 | tee "$BUILD_LOG" | sed "s/^/  ${D}/;s/\$/${N}/"; then
        say ""
        grep -iE "error|错误" "$BUILD_LOG" | head -15
        die "编译失败，完整日志：$BUILD_LOG"
    fi

    # tee 会吃掉退出码，用 ninja 的日志再确认一次产物
    [[ -f "$ELF" ]] || die "编译似乎通过但没有产物：$ELF"
    ok "构建完成：$(basename "$ELF")"
fi

# 固件体积
if [[ -n "${SIZE_TOOL:-}" && -f "$ELF" ]]; then
    read -r _text _data _bss _dec _hex <<<"$("$SIZE_TOOL" "$ELF" | sed -n '2p')"
    if [[ -n "${_text:-}" && -n "${_bss:-}" ]]; then
        say "  ${D}FLASH $((_text + _data)) B   RAM $((_data + _bss)) B${N}"
    fi
fi

# ============================================================================
# 2. 连通性检查
# ============================================================================
step "2/4" "连接小 PC（$REMOTE）"
ensure_auth

# 远端目录 + rsync 可用性探测
if ! REMOTE_PROBE=$(ssh "${SSH_OPTS[@]}" "$REMOTE" \
    "mkdir -p \"\$HOME/$REMOTE_DIR\" && { command -v rsync >/dev/null && echo HAVE_RSYNC || echo NO_RSYNC; }" 2>&1); then
    die "在远端创建目录失败：${REMOTE_PROBE:-无输出}"
fi
ok "远端目录已就绪：~/$REMOTE_DIR"

# ============================================================================
# 3. 传输
# ============================================================================
step "3/4" "传输固件"

if [[ "$REMOTE_PROBE" == *HAVE_RSYNC* ]] && command -v rsync >/dev/null; then
    if ! rsync -az --partial --inplace -e "ssh ${SSH_OPTS[*]}" \
            "$ELF" "$REMOTE:$REMOTE_DIR/" 2>&1 | sed "s/^/  ${D}/;s/\$/${N}/"; then
        die "rsync 传输失败"
    fi
    ok "rsync 已同步 $(du -h "$ELF" | cut -f1) 固件"
else
    if ! scp -P "$REMOTE_PORT" -o BatchMode=yes -o StrictHostKeyChecking=accept-new \
            "$ELF" "$REMOTE:$REMOTE_DIR/" >/dev/null 2>&1; then
        die "scp 传输失败"
    fi
    ok "scp 已上传 $(du -h "$ELF" | cut -f1) 固件"
fi

# 可选：同步完整源码树（远端能自己重新编译用）
if [[ $WITH_SOURCE -eq 1 ]]; then
    say "  ${D}同步源码树（排除 build/.git）…${N}"
    rsync -az --partial \
          --exclude 'build/' --exclude '.git/' --exclude '*.o' --exclude '*.su' \
          --exclude 'compile_commands.json' \
          -e "ssh ${SSH_OPTS[*]}" \
          "$ROOT/../" "$REMOTE:$REMOTE_DIR/../" 2>&1 | sed "s/^/  ${D}/;s/\$/${N}/"
    ok "源码树已同步到 ~/$(dirname "$REMOTE_DIR")/"
fi

# ============================================================================
# 4. 远端 J-Link 烧录
# ============================================================================
step "4/4" "J-Link 烧录（${JLINK_DEVICE} @ ${JLINK_SPEED}kHz）"
warn "请确认 J-Link 的 SWD 线已插到 ${B}${BOARD_HINT}${N} 这块板子上"

set +e
ssh "${SSH_OPTS[@]}" "$REMOTE" bash -s -- "$ELF_REMOTE_REL" "$JLINK_DEVICE" "$JLINK_IF" "$JLINK_SPEED" <<'REMOTE_SCRIPT' 2>&1 | tee "$FLASH_LOG"
set -u
ELF="$HOME/$1"; DEV="$2"; IFACE="$3"; SPEED="$4"

if [ ! -f "$ELF" ]; then echo "REMOTE_ERR: 固件不存在: $ELF"; exit 11; fi

JLINK="$(command -v JLinkExe 2>/dev/null || true)"
if [ -z "$JLINK" ]; then
    JLINK="$(ls -1 /opt/SEGGER/JLink*/JLinkExe 2>/dev/null | sort -V | tail -1)"
fi
if [ -z "$JLINK" ] || [ ! -x "$JLINK" ]; then
    echo "REMOTE_ERR: 小 PC 上找不到 JLinkExe（装 SEGGER J-Link 或建软链到 /usr/local/bin）"
    exit 12
fi
echo "  使用 J-Link: $JLINK"

CMDF="$(mktemp /tmp/jlink-flash-XXXXXX.jlink)"
trap 'rm -f "$CMDF"' EXIT
{
    echo "halt"
    echo "loadfile $ELF"
    echo "r"
    echo "g"
    echo "q"
} > "$CMDF"

TO=""
command -v timeout >/dev/null 2>&1 && TO="timeout 90"

$TO "$JLINK" -device "$DEV" -if "$IFACE" -speed "$SPEED" \
        -autoconnect 1 -ExitOnError 1 -CommandFile "$CMDF"
exit $?
REMOTE_SCRIPT
FLASH_RC=${PIPESTATUS[0]}

# ---------- 结果 ----------
# JLinkExe 成功时输出里会有若干 "O.K."，失败时 ExitOnError 会让返回码非 0
FLASH_OK=0
if [[ $FLASH_RC -eq 0 ]] && grep -q "O\.K\." "$FLASH_LOG"; then
    FLASH_OK=1
fi

say ""
if [[ $FLASH_OK -eq 1 ]]; then
    grep -E "O\.K\.|Downloading|Reset|Cortex-M" "$FLASH_LOG" | head -6 | sed "s/^/  ${D}/;s/\$/${N}/"
    say ""
    say "${G}${B}✔ 烧录成功${N}  ${D}${PROJECT_NAME} 已烧进 ${BOARD_HINT}，目标已复位运行${N}"
    say "${D}  耗时 $(( $(date +%s) - START_TS ))s${N}"
    exit 0
fi

# 失败：给出可执行的排查清单
if grep -q "REMOTE_ERR" "$FLASH_LOG"; then
    grep "REMOTE_ERR" "$FLASH_LOG" | sed "s/REMOTE_ERR: //" >&2
    say ""
    say "  ${D}小 PC 上装 SEGGER J-Link（官方 deb 包）：${N}"
    say "  ${D}  sudo dpkg -i JLink_Linux_V*_x86_64.deb${N}"
    say "  ${D}或只建个软链：${N}"
    say "  ${D}  sudo ln -s /opt/SEGGER/JLink*/JLinkExe /usr/local/bin/JLinkExe${N}"
else
    say "${R}${B}✘ 烧录失败${N}   返回码 $FLASH_RC，日志：$FLASH_LOG"
    say ""
    say "  ${B}按顺序排查：${N}"
    say "    1) ${B}USB 未识别 / 权限不足${N}   → 小 PC 上执行："
    say "       ${D}lsusb | grep -i segger${N}"
    say "       ${D}sudo cp /opt/SEGGER/JLink*/99-jlink.rules /etc/udev/rules.d/${N}"
    say "       ${D}sudo udevadm control --reload-rules && sudo udevadm trigger${N}"
    say "       然后拔插 J-Link"
    say "    2) ${B}连不上芯片${N}          → 目标板是否上电、SWD 的 GND/3V3/SWDIO/SWCLK 是否插反"
    say "    3) ${B}器件型号不对${N}        → 改脚本【配置区】JLINK_DEVICE（当前 ${JLINK_DEVICE}）"
    say "    4) ${B}芯片被读保护${N}        → 先 unlock（会擦全片）"
fi
exit 1
