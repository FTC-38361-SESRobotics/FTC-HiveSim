"""AUTO 程序的错误类型。

加载错误必须带着 `path`（JSON 里的字段路径）返回，GUI/CLI 直接显示，
不允许静默忽略 —— 用户改错一个字段要能立刻看到是哪一条。
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List


@dataclass(frozen=True)
class AutoIssue:
    """一条加载期问题：字段路径 + 机器可读 code + 人话 message。"""

    path: str
    code: str
    message: str

    def as_dict(self) -> dict:
        return {"path": self.path, "code": self.code, "message": self.message}

    def __str__(self) -> str:
        return f"{self.path or '<root>'}: {self.message} [{self.code}]"


class AutoLoadError(ValueError):
    """AUTO 文件不合法。`issues` 是全部错误，不是只报第一条。"""

    def __init__(self, issues: List[AutoIssue], source: str = ""):
        self.issues = list(issues)
        self.source = source
        head = f"{source}: " if source else ""
        detail = "；".join(str(i) for i in self.issues[:5])
        more = f" 等 {len(self.issues)} 处" if len(self.issues) > 5 else ""
        super().__init__(f"{head}{detail}{more}")

    def as_dict(self) -> dict:
        return {"ok": False, "source": self.source,
                "errors": [i.as_dict() for i in self.issues]}


class AutoRuntimeError(RuntimeError):
    """AUTO 运行期错误（超时且 on_timeout=fail 等）。"""

    def __init__(self, message: str, robot: str = "", step: int = -1):
        self.robot = robot
        self.step = step
        where = f"[{robot} step {step}] " if robot else ""
        super().__init__(where + message)

    def as_dict(self) -> dict:
        return {"robot": self.robot, "step": self.step, "message": str(self)}
