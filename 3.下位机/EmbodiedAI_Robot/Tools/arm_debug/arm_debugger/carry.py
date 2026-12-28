"""Shared Carry routes for PC preview and the separate MCU Carry table."""

import math

from .sequences import number, vector

HALF_PI = math.pi / 2
# Absolute study window, never shifted by changing either default TCP.
BOUNDS = ((0.425, 0.435), (-0.015, 0.015), (0.035, 0.045))
FIELDS = {
    "carry_xz",
    "bridge",
    "front_pick",
    "front_place",
    "pick_lift_m",
    "distance_set",
    "distances_m",
    "return_speed_scale",
    "align_speed_scale",
}


def check_target(target):
    xyz = vector(target, 3, "C TCP")
    if any(not lo <= x <= hi for x, (lo, hi) in zip(xyz, BOUNDS, strict=True)):
        raise ValueError("C 正抓/正放 TCP 超出离线研究窗口 430±5 / 0±15 / 40±5 mm")
    return xyz


def configure(cfg, base):
    data = cfg.data["carry"]
    if not isinstance(data, dict) or data.keys() != FIELDS:
        raise ValueError("carry 参数不完整或存在未知字段")
    cfg.firmware = base
    cfg.settings = base.settings
    cfg.profiles = dict(cfg.data["profiles"])
    if cfg.profiles.keys() != {"top", "release"}:
        raise ValueError("共用 profiles 仅包含 top 和 release")
    cfg.front_pick_enabled = base.front_pick_enabled
    cfg.front_pick_bounds = BOUNDS
    for key in ("front_pick", "front_place"):
        cfg.profiles[key] = {"target_xyz": check_target(data[key])}

    groups = data["distances_m"]
    if not isinstance(groups, dict) or groups.keys() != {"standard", "clearance"}:
        raise ValueError("需要 standard 和 clearance 两组进退距离")
    for group in groups.values():
        if not isinstance(group, dict) or group.keys() != {
            "pick_in",
            "pick_out",
            "place_in",
            "place_out",
        }:
            raise ValueError("每组必须提供四个进退距离")
        for key, value in group.items():
            if not 0.040 <= number(value, key) <= 0.070:
                raise ValueError("C 进退距离超出研究范围 40–70 mm")
    d = groups[data["distance_set"]]
    lift = number(data["pick_lift_m"], "pick_lift_m", positive=True)
    if lift > 0.010:
        raise ValueError("提离高度超出研究范围")
    x, z = vector(data["carry_xz"], 2, "carry_xz")
    bridge = vector(data["bridge"], 5, "bridge")
    if not (
        0.120 <= x <= 0.200
        and 0.035 <= z <= 0.084
        and x < bridge[0] < BOUNDS[0][0] - max(d.values())
        and bridge[1] == 0
        and bridge[2] > z
        and 0 < bridge[3] < HALF_PI
        and 0 < bridge[4] < HALF_PI
    ):
        raise ValueError("公共位或前方过渡几何关系无效")
    # SO101 production yaw convention. The J1 axis is offset from arm_base.
    ox, oy = 0.0388353, -8.97657e-09
    dx, dy = x - ox, -oy
    home = math.asin((-0.018277863 + 0.0181) / math.hypot(dx, dy)) - math.atan2(dy, dx)
    cfg.actions = a = {}
    cfg.sequences = seq = {}
    cfg.routes = routes = {}

    def inherit(name, kind, relative=None):
        row = cfg.data["actions"][name]
        if row["command"] != kind or row.get("relative_to") != relative:
            raise ValueError(f"{name}: C 片段指令或引用不匹配")
        a[name] = row
        return base.action(name).values

    def pose(name, values, line=False, ref=None, speed=1.0):
        row = {"command": "move_linear" if line else "move_pose", "pose": values}
        if line:
            row["speed_scale"] = speed
        if ref:
            row["relative_to"] = ref
        a[name] = row

    for key in ("open", "front_pick.open", "front_place.open", "close_angle"):
        if inherit(key, "gripper")[0] <= 0 and key != "close_angle":
            raise ValueError("张爪角必须为正")
    inherit("grip", "grip")
    inherit("settle", "wait")
    if base.action("settle").seconds < 0.3:
        raise ValueError("释放等待不得短于 0.3 s")
    common = "common.carry"
    via = "common.bridge"
    pose(common, [x, 0, z, 0, HALF_PI])
    pose(via, bridge)
    a["common.return"] = {
        "command": "move_j1",
        "joint_rad": home,
        "speed_scale": data["return_speed_scale"],
    }

    def front(ref, key, off, height, line=True, scale=1.0):
        tx, ty, tz = cfg.profiles[ref]["target_xyz"]
        pose(ref + "." + key, [tx - off, ty, tz + height, HALF_PI, 0], line, ref, scale)

    front("front_pick", "approach", d["pick_in"], 0, False)
    front("front_pick", "contact", 0, 0)
    front("front_pick", "lift", 0, lift)
    front("front_pick", "retract", d["pick_out"], lift)
    front("front_place", "approach", d["place_in"], 0.005, False)
    front("front_place", "insert", 0, 0.005)
    front("front_place", "down", 0, 0, scale=0.2)
    front("front_place", "retreat", d["place_out"], 0)

    def slow(pre, down, limit):
        if abs(pre[2] - down[2] - 0.005) > 1e-6 or down[5] > limit + 1e-6:
            raise ValueError("必须保留最后 5 mm 慢降")

    approach, down, up = [
        inherit("top.pick_" + key, "move_pose" if key == "approach" else "move_linear", "top")
        for key in ("approach", "down", "lift")
    ]
    if (
        any(
            abs(p[4] - HALF_PI) > 1e-6 or p[:2] != down[:2] or p[3:5] != down[3:5]
            for p in (approach, down, up)
        )
        or min(approach[2], up[2]) <= down[2]
    ):
        raise ValueError("顶抓必须竖直进退")
    _, pre, down, _ = [
        inherit("release." + key, "move_pose" if key == "approach" else "move_linear", "release")
        for key in ("approach", "pre_down", "down", "retreat")
    ]
    slow(pre, down, 1 / 6)
    seq["pick.top"] = [
        common,
        "open",
        "top.pick_approach",
        "top.pick_down",
        "grip",
        "top.pick_lift",
        common,
    ]
    seq["pick.front"] = [
        common,
        "front_pick.open",
        via,
        "front_pick.approach",
        "front_pick.contact",
        "grip",
        "front_pick.lift",
        "front_pick.retract",
        via,
        common,
    ]
    # Release and storage tails consume an already established loaded common pose.
    seq["release.top"] = [
        "release.approach",
        "release.pre_down",
        "release.down",
        "open",
        "settle",
        "release.retreat",
        common,
    ]
    seq["release.front"] = [
        via,
        "front_place.approach",
        "front_place.insert",
        "front_place.down",
        "front_place.open",
        "settle",
        "front_place.retreat",
        via,
        common,
    ]
    routes.update(
        {
            "top-pick": ["pick.top"],
            "front-pick": ["pick.front"],
            "release": [common, "release.top"],
            "front-release": [common, "release.front"],
        }
    )
    for side, sign in (("left", 1), ("right", -1)):
        store = f"top.place_{side}_"
        take = f"top.retrieve_{side}_"
        turn = store + "turn"
        joint = inherit(turn, "move_j1")[0]
        if sign * joint >= 0:
            raise ValueError("平台转角方向不匹配")
        theta = home - joint
        c, s = math.cos(theta), math.sin(theta)
        rail = f"common.{side}"
        pose(
            rail,
            [ox + dx * c - dy * s, oy + dx * s + dy * c, z, 0, HALF_PI],
            True,
            speed=data["align_speed_scale"],
        )
        for prefix in (store, take):
            hover, pre, down = [
                inherit(prefix + k, "move_linear") for k in ("hover", "pre_down", "down")
            ]
            slow(pre, down, 1 / 6)
            if sign * hover[1] <= 0 or abs(hover[4] - HALF_PI) > 1e-6:
                raise ValueError("平台悬停方向不匹配")
        inherit(take + "lift", "move_linear")
        put, get = "store." + side, "take." + side
        seq[put] = [
            turn,
            store + "hover",
            store + "pre_down",
            store + "down",
            "open",
            "settle",
            store + "hover",
            rail,
            "common.return",
        ]
        seq[get] = [
            common,
            "open",
            turn,
            take + "hover",
            take + "pre_down",
            take + "down",
            "grip",
            take + "lift",
            rail,
            "common.return",
        ]
        routes["test-" + side] = [common, put]
        routes["place-" + side] = [common, put]
        routes["top-" + side] = ["pick.top", put]
        routes["front-" + side] = ["pick.front", put]
        routes["release-" + side] = [get, "release.top"]
        routes["front-release-" + side] = [get, "release.front"]
    if cfg.data["actions"].keys() - a.keys():
        raise ValueError("存在未使用的共用标定动作")
    for key in a:
        cfg._table_action(key)
    cfg._validate_vertical_paths()
