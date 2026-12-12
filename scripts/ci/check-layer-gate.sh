#!/usr/bin/env bash
# scripts/ci/check-layer-gate.sh — 依赖方向门禁（.diesel-layer）
#
# 规则来源：foray_docs/repository_structure.md §6.5 与本仓 .diesel-layer。
#   - 层号词表：A=算法 B=行为 C=控制 D=驱动 M=管理 X=部署 L=执行（越低越底层）
#   - 本仓不得 include 任何更高层仓的源码，不得 find_package / FetchContent_Declare /
#     ExternalProject_Add 更高层仓
#   - 装配根 diesel_robots（别名 foray_robots）任何层都不得依赖
#   - layer / depends_on_layers 缺失、层号不在词表内，一律判红
#   - R（装配根）/ META 不是可校验层，声明为自层即配置错误
#
# 用法：
#   scripts/ci/check-layer-gate.sh               # 校验当前仓
#   scripts/ci/check-layer-gate.sh --root DIR    # 校验指定目录树
#   scripts/ci/check-layer-gate.sh --self-test   # 负例自检：注入违规必须返回非零
#
# 退出码：0 = 合规；1 = 发现违规或自检失败；2 = 参数错误。
set -euo pipefail

usage() {
    sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

default_root() {
    local here
    here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
    (cd "$here/../.." && pwd)
}

# layer_rank <层号>：返回 2..8（L 最低、A 最高），无法识别返回 -1。
# 同时接受裸层字母（枚举更高层时用得到）与「字母+数字」（.diesel-layer 里的正式写法）。
layer_rank() {
    case "$1" in
        L|L[0-9]*) echo 2 ;;
        X|X[0-9]*) echo 3 ;;
        M|M[0-9]*) echo 4 ;;
        D|D[0-9]*) echo 5 ;;
        C|C[0-9]*) echo 6 ;;
        B|B[0-9]*) echo 7 ;;
        A|A[0-9]*) echo 8 ;;
        *) echo -1 ;;
    esac
}

# 取 .diesel-layer 里某个键的首行值（去掉注释与首尾空白）
layer_value() {
    local file="$1" key="$2" value
    value="$(sed -n "s/^$key:[[:space:]]*\([^[:space:]#]*\).*/\1/p" "$file")"
    printf '%s' "${value%%$'\n'*}"
}

# check_layer_gate ROOT
# 返回 0 表示合规，非 0 表示存在违规；违规项逐条打印为 ::error::。
check_layer_gate() {
    local root="$1"
    local layer_file="$root/.diesel-layer"
    local fail=0
    local declared rank deps dep dep_rank cls cls_rank
    local higher=() forbidden=() scan=() pat hits

    if [ ! -f "$layer_file" ]; then
        echo "::error::缺少 .diesel-layer（tree.md 要求每个仓声明所属层）" >&2
        return 1
    fi

    declared="$(layer_value "$layer_file" layer)"
    if [ -z "$declared" ]; then
        echo "::error::.diesel-layer 缺少 layer: 行" >&2
        return 1
    fi
    rank="$(layer_rank "$declared")"
    if [ "$rank" -le 0 ]; then
        echo "::error::.diesel-layer 的 layer=$declared 不是可校验的层号" \
            "（只接受 A/B/C/D/M/X/L 系列；R 为装配根、不参与比较）" >&2
        return 1
    fi
    echo "本仓声明层：$declared（rank=$rank）"

    if ! grep -qE '^depends_on_layers:' "$layer_file"; then
        echo "::error::.diesel-layer 缺少 depends_on_layers: 行" >&2
        return 1
    fi
    deps="$(sed -n 's/^depends_on_layers:[[:space:]]*\[\(.*\)\].*/\1/p' "$layer_file")"
    deps="${deps%%$'\n'*}"
    for dep in $(printf '%s' "$deps" | tr ',' ' '); do
        dep_rank="$(layer_rank "$dep")"
        if [ "$dep_rank" -le 0 ]; then
            echo "::error::depends_on_layers 含无法识别的层号：$dep" >&2
            fail=1
        fi
    done

    # 收集比本仓更高层的仓名主干：A 层在前，故从最高层往下枚举到 rank+1。
    # 层前缀自高到低：A B C D M X L
    for cls in A B C D M X L; do
        cls_rank="$(layer_rank "$cls")"
        [ "$cls_rank" -gt "$rank" ] && higher+=("$cls")
    done
    if [ "${#higher[@]}" -eq 0 ]; then
        echo "本仓已是最高可校验层，无需校验更高层依赖"
    fi

    # 依赖的匹配串：各仓名一律 diesel_<名字>，故用层前缀匹配仓名主干。
    for cls in "${higher[@]}"; do
        case "$cls" in
            A) forbidden+=('diesel_alg') ;;
            B) forbidden+=('diesel_behav') ;;
            C) forbidden+=('diesel_control') ;;
            D) forbidden+=('diesel_navig' 'diesel_driver') ;;
            M) forbidden+=('diesel_map' 'diesel_manage') ;;
            X) forbidden+=('diesel_deploy' 'diesel_sim') ;;
            L) forbidden+=('diesel_robots') ;;
        esac
    done
    # 装配根永远不可依赖（含 diesel_robots 及其别名 foray_robots）。
    forbidden+=('diesel_robots' 'foray_robots')

    echo "禁止依赖的仓名主干：${forbidden[*]}"

    # 1) 源码 include：只认自研仓的 include 路径，第三方与系统头不在此列。
    if [ -d "$root/src" ]; then scan+=("$root/src"); fi
    if [ -d "$root/apps" ]; then scan+=("$root/apps"); fi
    if [ "${#scan[@]}" -gt 0 ]; then
        for pat in "${forbidden[@]}"; do
            hits="$(grep -rInE "#[[:space:]]*include[[:space:]]*[<\"]$pat" \
                --include='*.h' --include='*.hpp' --include='*.c' --include='*.cc' \
                --include='*.cpp' "${scan[@]}" 2>/dev/null || true)"
            if [ -n "$hits" ]; then
                while IFS= read -r line; do
                    echo "::error::源码依赖了更高层仓：$line" >&2
                done <<<"$hits"
                fail=1
            fi
        done
    fi

    # 2) CMake 依赖：find_package / FetchContent / ExternalProject 引用他仓。
    if [ -d "$root/src" ]; then scan=("$root/src"); else scan=(); fi
    if [ "${#scan[@]}" -gt 0 ] || [ -f "$root/CMakeLists.txt" ]; then
        for pat in "${forbidden[@]}"; do
            hits="$(grep -rInE \
                "^[^#]*(find_package|FetchContent_Declare|ExternalProject_Add)\([[:space:]]*$pat" \
                --include='CMakeLists.txt' --include='*.cmake' \
                "$root" 2>/dev/null || true)"
            if [ -n "$hits" ]; then
                while IFS= read -r line; do
                    echo "::error::CMake 依赖了更高层仓：$line" >&2
                done <<<"$hits"
                fail=1
            fi
        done
    fi

    if [ "$fail" -ne 0 ]; then
        echo "依赖方向校验失败，规则见 foray_docs/repository_structure.md §6.5" >&2
        return 1
    fi
    echo "依赖方向校验通过：$declared 未依赖任何更高层或装配根"
    return 0
}

# 建一个最小仓：声明 layer/deps，放一个合规源码文件与一个 CMakeLists。
make_repo() {
    local root="$1" layer="$2" deps="$3"
    mkdir -p "$root/src/pkg_alpha/src"
    {
        printf '# CI 自检夹具\n'
        printf 'layer: %s\n' "$layer"
        printf 'depends_on_layers: [%s]\n' "$deps"
    } >"$root/.diesel-layer"
    printf '#include <diesel/platform/time/clock.hpp>\n\nint main() { return 0; }\n' \
        >"$root/src/pkg_alpha/src/a.cpp"
    printf 'cmake_minimum_required(VERSION 3.16)\nproject(pkg_alpha)\n' \
        >"$root/src/pkg_alpha/CMakeLists.txt"
}

self_test_failed=0

# run_case green|red 描述 ROOT
run_case() {
    local expect="$1" desc="$2" root="$3"
    local status=0 out=""
    out="$(check_layer_gate "$root" 2>&1)" || status=$?

    if [ "$expect" = red ] && [ "$status" -eq 0 ]; then
        echo "::error::[self-test] $desc：注入违规后脚本仍返回 0 —— 门禁已失效" >&2
        self_test_failed=1
    elif [ "$expect" = green ] && [ "$status" -ne 0 ]; then
        echo "::error::[self-test] $desc：合规结构被判违规（误红）" >&2
        printf '%s\n' "$out" >&2
        self_test_failed=1
    else
        echo "[self-test] $expect ✔ $desc"
    fi
}

run_self_test() {
    local tmp
    tmp="$(mktemp -d)"
    # shellcheck disable=SC2064  # 展开时机即此处，tmp 之后不再变
    trap "rm -rf '$tmp'" EXIT

    echo "[self-test] 依赖方向门禁负例自检"

    # 基线：L1 依赖 X2，源码只 include 本仓头文件
    make_repo "$tmp/clean" L1 X2
    run_case green "L1 仓的最小合规结构" "$tmp/clean"

    # 反例 1：源码 include 更高层仓
    make_repo "$tmp/inc" L1 X2
    printf '#include <diesel_robots/frame.hpp>\n' >>"$tmp/inc/src/pkg_alpha/src/a.cpp"
    run_case red "源码 include 装配根 diesel_robots" "$tmp/inc"

    # 反例 2：CMake find_package 更高层仓
    make_repo "$tmp/cpkg" L1 X2
    printf 'find_package(diesel_alg_fusion REQUIRED)\n' >>"$tmp/cpkg/src/pkg_alpha/CMakeLists.txt"
    run_case red "find_package 更高层仓 diesel_alg_*" "$tmp/cpkg"

    # 反例 3：CMake FetchContent 更高层仓
    make_repo "$tmp/fetch" L1 X2
    printf 'FetchContent_Declare(diesel_control_core GIT_REPOSITORY x)\n' \
        >>"$tmp/fetch/src/pkg_alpha/CMakeLists.txt"
    run_case red "FetchContent_Declare 更高层仓" "$tmp/fetch"

    # 反例 4：layer 行非法
    make_repo "$tmp/badlayer" Q9 X2
    run_case red "layer=Q9 不在词表内" "$tmp/badlayer"

    # 反例 5：自层声明为装配根
    make_repo "$tmp/rootlayer" R1 X2
    run_case red "layer=R1（装配根不可作为可校验层）" "$tmp/rootlayer"

    # 反例 6：缺 layer 行
    make_repo "$tmp/nolayer" L1 X2
    sed -i '/^layer:/d' "$tmp/nolayer/.diesel-layer"
    run_case red "缺少 layer: 行" "$tmp/nolayer"

    # 反例 7：缺 .diesel-layer
    make_repo "$tmp/nofile" L1 X2
    rm -f "$tmp/nofile/.diesel-layer"
    run_case red "缺少 .diesel-layer" "$tmp/nofile"

    # 反例 8：depends_on_layers 含非法层号
    make_repo "$tmp/baddep" L1 "X2, Q9"
    run_case red "depends_on_layers 含非法层号" "$tmp/baddep"

    # 反例 9：装配根别名同样禁
    make_repo "$tmp/alias" A1 X2
    printf '#include <foray_robots/frame.hpp>\n' >>"$tmp/alias/src/pkg_alpha/src/a.cpp"
    run_case red "源码 include 装配根别名 foray_robots" "$tmp/alias"

    # 正例对照：A 层可以依赖更低层（证明上面的红不是「任何 include 都红」）
    make_repo "$tmp/high" A1 X2
    printf '#include <diesel_navig_path/planner.hpp>\n' >>"$tmp/high/src/pkg_alpha/src/a.cpp"
    run_case green "A 层 include 更低层 diesel_navig_*" "$tmp/high"

    if [ "$self_test_failed" -ne 0 ]; then
        echo "::error::依赖方向门禁自检失败" >&2
        return 1
    fi
    echo "[self-test] 通过：每个注入的违规都被判红"
    return 0
}

main() {
    local root="" mode="check"
    while [ "$#" -gt 0 ]; do
        case "$1" in
            --self-test) mode="self-test"; shift ;;
            --root) root="${2:-}"; shift 2 ;;
            -h|--help) usage; exit 0 ;;
            *) echo "::error::未知参数：$1" >&2; usage >&2; exit 2 ;;
        esac
    done

    if [ "$mode" = self-test ]; then
        run_self_test
        return
    fi

    if [ -z "$root" ]; then
        root="$(default_root)"
    else
        root="$(cd "$root" && pwd)"
    fi
    check_layer_gate "$root"
}

main "$@"
