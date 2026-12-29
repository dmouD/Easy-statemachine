"""回调签名、同步结果与有限实数的公共校验"""

import inspect
from collections.abc import Callable
from math import isfinite
from numbers import Real
from typing import Any


def finite_number(value: float, name: str) -> float:
    """将实数统一为有限浮点数，拒绝布尔标记和隐式字符串转换"""
    # 高频调用的内置数值无需查询抽象基类，其他实数仍按标准接口校验
    if type(value) not in (float, int) and (isinstance(value, bool) or not isinstance(value, Real)):
        raise TypeError(f"{name} must be a real number")
    try:
        number = float(value)  # 只在校验时转换一次，避免混合数值类型参与比较
    except OverflowError as error:
        raise ValueError(f"{name} must be finite") from error
    if not isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def takes_context(handler: Callable[..., Any], *, action: bool = False) -> bool:
    """预先确定回调的参数形式，避免用重试掩盖函数内部的异常"""
    if (
        (not action and inspect.iscoroutinefunction(handler))
        or inspect.isgeneratorfunction(handler)
        or inspect.isasyncgenfunction(handler)
    ):
        if action:
            raise TypeError("An action must not be a generator")
        raise TypeError("Callbacks must be synchronous non-generator functions")
    signature = inspect.signature(handler)  # 检查绑定后的实际签名
    try:
        signature.bind(None)
    except TypeError:
        try:
            signature.bind()
        except TypeError as error:
            raise TypeError("A callback must accept zero arguments or one context") from error
        return False
    return True


def check_synchronous(result: object) -> None:
    """检查包装函数实际返回的对象，主动关闭误返回的协程或生成器"""
    if inspect.isawaitable(result) or inspect.isasyncgen(result) or inspect.isgenerator(result):
        if inspect.iscoroutine(result) or inspect.isgenerator(result):
            result.close()
        raise TypeError("Callbacks must be synchronous non-generator functions")
