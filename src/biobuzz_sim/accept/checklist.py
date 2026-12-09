"""验收清单：每条含类别、自动化方式、人工看点、期望值。"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple


@dataclass
class CheckItem:
    id: str
    group: str                 # A/B/C/D/CORE/REG
    title: str
    kind: str                  # auto | gui | hybrid | info
    expect: str
    how: str                   # 详细操作步骤
    look_for: Sequence[str]    # 人工确认勾选项
    cmd_hint: str = ""
    auto_key: Optional[str] = None   # runners 里的键
    tags: Tuple[str, ...] = ()


# 序号稳定：验收报告按此顺序
CHECKS: List[CheckItem] = [
    # —— 环境 ——
    CheckItem(
        id="ENV01", group="ENV", title="包版本与 JDK",
        kind="info", expect="biobuzz_sim≥0.8.5；JDK 可被 find_jdk 找到（Java 项需要）",
        how="终端执行 env / 或选本条看详情。不改代码。",
        look_for=["版本号打印正确", "JDK 路径非空（若要跑 Java）"],
        auto_key="env",
        tags=("smoke",),
    ),
    CheckItem(
        id="ENV02", group="ENV", title="CAD 默认框体已开启",
        kind="auto", expect="manifest use_cad_frame=true；MJCF 含 cad_frame / sb_frame",
        how="自动读 manifest + build_simple_robot(cad_mesh=True)。",
        look_for=["默认车身是 STEP 框而非纯程序化轨道"],
        auto_key="cad_frame",
        tags=("D", "visual"),
    ),

    # —— 回归自动 ——
    CheckItem(
        id="REG01", group="REG", title="单元：人手 / 座位 / AIM MAP / 视觉",
        kind="auto",
        expect="pytest 绿：test_human_seats / aim_map / manual_drive / manual_binds / robot_visual_identity",
        how="一键 pytest 子集。失败会贴末尾 traceback。",
        look_for=["全部 passed"],
        auto_key="pytest_manual",
        tags=("A", "B", "D", "smoke"),
    ),
    CheckItem(
        id="REG02", group="REG", title="单元：麦轮 IK / 弹道 / Java stage1",
        kind="auto",
        expect="pytest 绿：mecanum_ik / turret_ballistics / java_auto_stage1 / garden_reach",
        how="物理与 Java 差速/麦轮解码回归。",
        look_for=["wheels_to_body 侧移 vy>0 用例通过"],
        auto_key="pytest_physics",
        tags=("CORE", "smoke"),
    ),
    CheckItem(
        id="REG03", group="REG", title="开环 AutoShoot → LEAVE+TIP≈26",
        kind="auto", expect="seed=0 auto_points≥26 且 tips≥1",
        how="run_java_auto AutoShoot.java + robot_config_A.yaml --seed 0",
        look_for=["breakdown.tips≥1", "leave_points=6", "moved_m≈2"],
        auto_key="java_autoshoot",
        cmd_hint="python run_java_auto.py examples/java/AutoShoot.java "
                 "--config examples/java/robot_config_A.yaml --seed 0",
        tags=("CORE", "TIP"),
    ),
    CheckItem(
        id="REG04", group="REG", title="闭环 AutoShootPinpoint → ≥26",
        kind="auto", expect="seed=0 auto_points≥26；车离开出生点",
        how="Pinpoint P 控制到站再射。每圈必须 idle()（已写入例程）。",
        look_for=["tips≥1", "moved_m>1", "无卡在出生点"],
        auto_key="java_pinpoint",
        cmd_hint="python run_java_auto.py examples/java/AutoShootPinpoint.java "
                 "--config examples/java/robot_config_A_pinpoint.yaml --seed 0",
        tags=("C", "TIP"),
    ),
    CheckItem(
        id="REG05", group="REG", title="双车 DualShoot → ≥26",
        kind="auto", expect="seed=0 auto_points≥26",
        how="DualShoot.java + robot_config_AB.yaml",
        look_for=["双车都有位移或至少 TIP"],
        auto_key="java_dual",
        cmd_hint="python run_java_auto.py examples/java/DualShoot.java "
                 "--config examples/java/robot_config_AB.yaml --seed 0",
        tags=("CORE", "TIP"),
    ),

    # —— A 人手 ——
    CheckItem(
        id="A01", group="A", title="比赛窗：座位 红A / 蓝C / 红双车",
        kind="gui",
        expect="OptionMenu 三档可切；TELEOP 才能开车；AUTO 不抢 AI",
        how=(
            "1) 本终端选「开比赛窗」或输入 gui match\n"
            "2) 勾选「人机」，座位切 red_a → blue_c → red_ab\n"
            "3) 等到 TELEOP（或调速快进），WASD 开车\n"
            "4) 红双车时：A=WASD/QE，B=IJKL + U/O 转向"
        ),
        look_for=[
            "红A：只有 A 听键盘，B 仍 AI",
            "蓝C：C 可开，红方全 AI",
            "红AB：A+B 同时可开，不抢同一 ManualPolicy",
            "AUTO 阶段按键不顶掉 AI（站桩=失败）",
        ],
        cmd_hint="python run_match.py",
        tags=("A", "manual"),
    ),
    CheckItem(
        id="A02", group="A", title="Java 整场观赛 TELEOP 接管",
        kind="gui",
        expect="--mode full 跑完 AUTO 后，座位菜单可接管本方车",
        how=(
            "gui java-full\n"
            "等 AUTO 结束进入 TELEOP → 选座位 → WASD\n"
            "对照驾驶员 HUD 是否出现"
        ),
        look_for=[
            "交接后 Java 停、AI/人手接上",
            "DriverPanel 可见（Z 可藏）",
            "预瞄弧在有球时出现",
        ],
        cmd_hint="python run_java_auto_view.py examples/java/AutoShoot.java "
                 "--config examples/java/robot_config_A.yaml --mode full --speed 2",
        tags=("A", "B"),
    ),

    # —— B 观赛 ——
    CheckItem(
        id="B01", group="B", title="AIM MAP（G 键）",
        kind="gui",
        expect="G 切换：格口环、扇区箭、两侧站位环、本车环；可与投篮弧同屏",
        how=(
            "开比赛窗 + 人机 TELEOP → 有球时对准 HIVE → 按 G\n"
            "再按 G 关闭。Java full 窗同样支持。"
        ),
        look_for=[
            "绿色站位/扇区折线叠在场上",
            "黄色投篮弧（有球时）",
            "关 G 后地图线消失，弧可仍在",
        ],
        tags=("B",),
    ),
    CheckItem(
        id="B02", group="B", title="驾驶员 HUD / 键位表",
        kind="gui",
        expect="左上 DriverPanel：载荷、对准、飞轮 EST、tip%；` 或 H 键位",
        how="人机 TELEOP 下看面板；` 打开 MANUAL 表；Z 隐藏面板。",
        look_for=["tip% 随格内载荷变", "锁炮台 B 后状态文案变", "键位含副驾 IJKL"],
        tags=("B", "A"),
    ),

    # —— C ——
    CheckItem(
        id="C01", group="C", title="Pinpoint 观赛：闭环到站再射",
        kind="hybrid",
        expect="实时窗看到车从出生点拐到西站位再连射；AUTO 分≥26",
        how=(
            "gui java-pinpoint（或先 auto REG04 再观赛）\n"
            "盯轨迹：应明显离开 (-1.24,-0.43)，勿原地空转"
        ),
        look_for=["路径平滑、有侧移/转向", "到站后 shooter 转、球进格", "TIP 动画"],
        cmd_hint="python run_java_auto_view.py examples/java/AutoShootPinpoint.java "
                 "--config examples/java/robot_config_A_pinpoint.yaml --speed 2",
        auto_key="java_pinpoint",
        tags=("C",),
    ),

    # —— D ——
    CheckItem(
        id="D01", group="D", title="默认识别：CAD 框 + 程序化轮",
        kind="hybrid",
        expect="比赛/沙盒里车身是 CAD 框网格；轮仍是程序化滚子（非 CAD 轮）",
        how="开沙盒或比赛窗看近景；对照 ENV02 自动结果。",
        look_for=["框体细节可见", "轮毂/滚子仍可读", "帧率可玩（不卡成幻灯）"],
        auto_key="cad_frame",
        tags=("D",),
    ),

    # —— 总验 ——
    CheckItem(
        id="ALL01", group="ALL", title="一键自动全家桶",
        kind="auto",
        expect="ENV+REG 全部自动项通过（不含纯 GUI）",
        how="命令：auto all   或选本条 run。耗时约数分钟（含多次 Java 30s）。",
        look_for=["汇总表无 FAIL"],
        auto_key="all_auto",
        tags=("smoke", "release"),
    ),
]


def by_id(cid: str) -> Optional[CheckItem]:
    cid = cid.strip().upper()
    for c in CHECKS:
        if c.id == cid:
            return c
    return None


def by_group(group: str) -> List[CheckItem]:
    g = group.strip().upper()
    return [c for c in CHECKS if c.group == g]


def by_tag(tag: str) -> List[CheckItem]:
    t = tag.strip().lower()
    return [c for c in CHECKS if t in (x.lower() for x in c.tags)]


@dataclass
class SessionResult:
    status: str = "PENDING"   # PENDING|PASS|FAIL|SKIP|MANUAL_OK|MANUAL_BAD
    note: str = ""
    detail: str = ""
    elapsed_s: float = 0.0


@dataclass
class Session:
    results: Dict[str, SessionResult] = field(default_factory=dict)

    def get(self, cid: str) -> SessionResult:
        if cid not in self.results:
            self.results[cid] = SessionResult()
        return self.results[cid]

    def set(self, cid: str, status: str, note: str = "",
            detail: str = "", elapsed_s: float = 0.0) -> None:
        self.results[cid] = SessionResult(
            status=status, note=note, detail=detail, elapsed_s=elapsed_s)

    def counts(self) -> Dict[str, int]:
        out: Dict[str, int] = {}
        for r in self.results.values():
            out[r.status] = out.get(r.status, 0) + 1
        return out
