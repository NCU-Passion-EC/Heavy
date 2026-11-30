"""HIL 断言库：极简的测试断言，带清晰的失败信息。

不依赖 pytest，方便命令行直接跑，也方便后面套 Web GUI 时复用。
"""
import sys


class AssertionFailure(Exception):
    pass


_failures = []


def check(cond: bool, msg: str = "") -> None:
    if not cond:
        _failures.append(msg or "断言失败")
        raise AssertionFailure(msg or "断言失败")


def check_eq(actual, expected, msg: str = "") -> None:
    if actual != expected:
        m = f"{msg}：期望 {expected!r}，实际 {actual!r}" if msg else \
            f"期望 {expected!r}，实际 {actual!r}"
        _failures.append(m)
        raise AssertionFailure(m)


def reset() -> None:
    _failures.clear()


def report() -> int:
    """打印结果汇总，返回失败数（0 = 全过）。"""
    n = len(_failures)
    if n == 0:
        print("  ✓ 全部断言通过")
    else:
        print(f"  ✗ {n} 个断言失败：")
        for f in _failures:
            print(f"    - {f}")
    return n


def run_case(name: str, fn) -> int:
    """跑一个用例，返回失败数。"""
    print(f"[case] {name}")
    reset()
    try:
        fn()
    except AssertionFailure as e:
        print(f"  ✗ {e}")
    except Exception as e:  # noqa: BLE001
        print(f"  ✗ 意外异常：{type(e).__name__}: {e}")
    return report()
