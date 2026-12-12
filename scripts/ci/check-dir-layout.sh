#!/usr/bin/env bash
# scripts/ci/check-dir-layout.sh — 目录规范门禁
#
# 规则来源：tree.md「布局规则」「命名规则」。
#   1. 仓根不得平铺 ROS 包（根目录的 */package.xml）
#   2. src/<目录>/ 的目录名必须与 package.xml 的 <name> 一致
#   3. 包内不得有 tools/（C++ 可执行小工具进 apps/）
#   4. 除 *_tools / *_bringup 包外，包内必须有 include/ 与 test/
#
# 用法：
#   scripts/ci/check-dir-layout.sh               # 校验当前仓
#   scripts/ci/check-dir-layout.sh --root DIR    # 校验指定目录树
#   scripts/ci/check-dir-layout.sh --self-test   # 负例自检：注入违规必须返回非零
#
# 退出码：0 = 合规；1 = 发现违规或自检失败；2 = 参数错误。
set -euo pipefail

usage() {
    sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

default_root() {
    local here
    here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
    (cd "$here/../.." && pwd)
}

# check_layout ROOT
# 返回 0 表示合规，非 0 表示存在违规；违规项逐条打印为 ::error::。
check_layout() {
    local root="$1"
    local fail=0
    local pkg_entry dir name declared

    if [ ! -d "$root/src" ]; then
        echo "::error::$root 下没有 src/，布局与 tree.md 不符" >&2
        return 1
    fi

    # 1) 仓根不得平铺 ROS 包
    for pkg_entry in "$root"/*/package.xml; do
        [ -e "$pkg_entry" ] || continue
        echo "::error::$(dirname "$pkg_entry") 是包但不在 src/ 下" >&2
        fail=1
    done

    # 2) src/ 下逐包校验。只判定带 package.xml 的目录：colcon 只把这类目录
    #    当包，src/ 下的其它条目本来就不是包，要求它们有 package.xml 会让
    #    作业对合规仓库误红。
    for dir in "$root"/src/*/; do
        [ -d "$dir" ] || continue
        [ -f "$dir/package.xml" ] || continue
        dir="${dir%/}"
        name="${dir##*/}"

        declared="$(sed -n 's:.*<name>[[:space:]]*\([^<]*\)[[:space:]]*</name>.*:\1:p' \
            "$dir/package.xml")"
        declared="${declared%%$'\n'*}"
        if [ "$declared" != "$name" ]; then
            echo "::error::src/$name 的包名「$declared」与目录名「$name」不一致" >&2
            fail=1
        fi

        if [ -d "$dir/tools" ]; then
            echo "::error::src/$name 存在 tools/，C++ 可执行小工具应放 apps/" >&2
            fail=1
        fi

        case "$name" in
            *_tools|*_bringup) ;;
            *)
                [ -d "$dir/include" ] || { echo "::error::src/$name 缺少 include/" >&2; fail=1; }
                [ -d "$dir/test" ] || { echo "::error::src/$name 缺少 test/" >&2; fail=1; }
                ;;
        esac
    done

    if [ "$fail" -ne 0 ]; then
        echo "目录规范校验失败，规则见 tree.md「布局规则」「命名规则」" >&2
        return 1
    fi
    echo "目录规范校验通过"
    return 0
}

# 建一个最小合规包：src/<name>/{package.xml,include,test}
make_pkg() {
    local root="$1" name="$2" with_test="${3:-yes}"
    mkdir -p "$root/src/$name/include"
    [ "$with_test" = yes ] && mkdir -p "$root/src/$name/test"
    printf '<?xml version="1.0"?>\n<package format="3">\n  <name>%s</name>\n</package>\n' \
        "$name" >"$root/src/$name/package.xml"
}

self_test_failed=0

# run_case green|red 描述 ROOT
run_case() {
    local expect="$1" desc="$2" root="$3"
    local status=0 out=""
    out="$(check_layout "$root" 2>&1)" || status=$?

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

    echo "[self-test] 目录规范门禁负例自检"

    # 基线：一个合规包
    make_pkg "$tmp/clean" pkg_alpha
    run_case green "最小合规包" "$tmp/clean"

    # 反例 1：仓根平铺 ROS 包
    make_pkg "$tmp/flat" pkg_alpha
    mkdir -p "$tmp/flat/pkg_root"
    cp "$tmp/flat/src/pkg_alpha/package.xml" "$tmp/flat/pkg_root/package.xml"
    run_case red "仓根平铺 package.xml" "$tmp/flat"

    # 反例 2：包名与目录名不一致
    make_pkg "$tmp/mismatch" pkg_alpha
    sed -i 's:<name>pkg_alpha</name>:<name>pkg_beta</name>:' \
        "$tmp/mismatch/src/pkg_alpha/package.xml"
    run_case red "package.xml <name> 与目录名不一致" "$tmp/mismatch"

    # 反例 3：包内出现 tools/
    make_pkg "$tmp/tools" pkg_alpha
    mkdir -p "$tmp/tools/src/pkg_alpha/tools"
    run_case red "包内存在 tools/" "$tmp/tools"

    # 反例 4：工程包缺 test/
    make_pkg "$tmp/notest" pkg_alpha no
    run_case red "工程包缺少 test/" "$tmp/notest"

    # 反例 5：工程包缺 include/
    make_pkg "$tmp/noinclude" pkg_alpha
    rm -rf "$tmp/noinclude/src/pkg_alpha/include"
    run_case red "工程包缺少 include/" "$tmp/noinclude"

    # 正例对照：*_tools 包豁免 include/test，证明上面的红色不是「一律红」
    make_pkg "$tmp/toolspkg" pkg_alpha_tools no
    rm -rf "$tmp/toolspkg/src/pkg_alpha_tools/include"
    run_case green "*_tools 包豁免 include/ 与 test/" "$tmp/toolspkg"

    # 正例对照：src/ 下不带 package.xml 的目录不算包
    make_pkg "$tmp/scratch" pkg_alpha
    mkdir -p "$tmp/scratch/src/scratch_dir"
    run_case green "src/ 下无 package.xml 的目录不算包" "$tmp/scratch"

    if [ "$self_test_failed" -ne 0 ]; then
        echo "::error::目录规范门禁自检失败" >&2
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
    check_layout "$root"
}

main "$@"
