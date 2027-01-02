#!/usr/bin/env python3
"""Summarize one reproduction. Only evaluated offline checks can be marked passed."""
import argparse
import json
from pathlib import Path
import statistics


def read(path):
    return json.loads(path.read_text())


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def render(root):
    log = root / "builds"
    tests = root / "integration"
    meta = read(log / "summary.json")
    rounds = meta["rounds"]
    require(len(rounds) == meta["planned_rounds"] > 0, "计时轮次不完整")
    metrics = {}
    checks = []
    times = []
    for n, pair in enumerate(rounds, 1):
        ref, new = pair["baseline"], pair["candidate"]
        require(len(new["rebuilt"]) == 1 and new["rebuilt"][0].endswith("/policy_gains.cpp.o"),
                "候选版改参时重编了无关对象")
        for variant in ("baseline", "candidate"):
            sample = pair[variant]
            require(sample["full"]["rl_deploy_sha256"] != sample["incremental"]["rl_deploy_sha256"],
                    "安装的程序未更新")
            flags = read(log / f"round-{n}-{variant}.flags.json")
            sdk = [line for name, value in flags.items() if ("/s10_sdk_deploy/" in name or "/s10_stage/" in name)
                   for line in value.splitlines() if line.startswith("CXX_FLAGS =")]
            require(len(sdk) >= (6 if variant == "candidate" else 2) and all("-O3" in v.split() and "-DNDEBUG" in v.split() for v in sdk),
                    "请复核 Release 编译选项")
        times.append([ref[k]["seconds"] for k in ("full", "incremental")] +
                     [new[k]["seconds"] for k in ("full", "incremental")])
    for index, (key, label, target, stretch) in enumerate(
            (("full", "全量编译", .20, .15), ("incremental", "修改 kp、kd 后重编", .10, .05))):
        ratios = [r[index+2]/r[index] for r in times]
        metrics[key] = max(ratios) <= target
        status = "通过" if metrics[key] else "未通过"
        checks.append(f"| {label} | {statistics.median(ratios):.2%} | ≤ {target:.0%} | ≤ {stretch:.0%} | {status} |")
    candidates = [r[2] for r in times]
    under = sum(x <= 4.38 for x in candidates)
    for n, pair in enumerate(rounds, 1):
        elf = read(log / f"round-{n}-candidate.elf.json")
        require(elf["passed"] and elf["sha256"] == pair["candidate"]["incremental"]["rl_deploy_sha256"],
                "计时安装产物与改参 ELF 记录不一致")
    policy = read(tests / "policy.json")
    interfaces = read(tests / "interfaces.json")
    require(policy["passed"] and interfaces["passed"], "策略或接口检查失败")
    for mode in ("default", "edited"):
        elf = read(tests / f"elf-{mode}.json")
        smoke = read(tests / f"keyboard-{mode}.json")
        require(elf["expected"] == mode and elf["passed"] and
                elf["sha256"] == smoke["rl_deploy_sha256"], "二进制检查与运行程序不一致")
    for mode in ("keyboard-default", "keyboard-edited", "dds-edited"):
        run = read(tests / f"{mode}.json")
        require(run["joints"] == 16 and all(run["frames"].get(k, 0) > 0
                for k in ("idle", "stand", "ramp", "steady", "damping")), "运行记录不完整")
    protocol = (tests / "gamepad.log").read_text()
    require("PASS: gamepad" in protocol and "PASS: 64 keyboard" in protocol and
            "PASS: byte-exact gamepad replies" in protocol, "按键或手柄协议验证缺失")
    continuous = []
    if (root / "continuous/summary.json").is_file():
        series = read(root / "continuous/summary.json")
        require(series["command"] == meta["command"] and series["settings"] == meta["settings"],
                "连续测试与对照组配置不同")
        records = series["runs"]
        durations = [r["seconds"] for r in records]
        passed = sum(t <= 4.38 for t in durations)
        require(durations and series["at_most_4_38"] == passed, "连续测试记录不完整")
        for i, item in enumerate(records, 1):
            folder = root / "continuous"
            objs = read(folder / f"clean-{i}.objects.json")
            require(len(objs) == item["objects"] and any("s10_transport.dir/" in name for name in objs)
                    and any(name.endswith("/policy_gains.cpp.o") for name in objs), "连续构建对象缺失")
        detail = []
        if all("metrics" in item for item in records):
            detail = ["", "### 编译进程与容器资源", "",
                      "CPU 时间为本轮子进程的用户态和内核态用时总和。平均用核数等于 CPU 时间除以全量耗时。"
                      "等待时间来自 cgroup v2 的压力计数器，表示至少一个任务被阻塞的时间。"
                      "容器没有相应计数器时显示空缺。这些指标不能直接测量宿主机的调度或频率。", "",
                      "| 轮次 | CPU 秒 | 平均用核数 | CPU 等待 ms | I/O 等待 ms | 内存等待 ms | 限流 ms |",
                      "|---:|---:|---:|---:|---:|---:|---:|"]
            for i, item in enumerate(records, 1):
                m = item["metrics"]
                waits = [f"{m[k]/1000:.2f}" if k in m else "—" for k in
                         ("cpu_some_us", "io_some_us", "memory_some_us", "throttled_usec")]
                detail.append(f"| {i} | {m['cpu_seconds']:.3f} | {m['average_cores']:.2f} | "
                              + " | ".join(waits) + " |")
            detail.append("")
        continuous = [
            "## 连续全量编译", "",
            f"**{passed}/{len(durations)} 次在 4.38 秒以内**。中位数 {statistics.median(durations):.3f} 秒，"
            f"P95 为 {sorted(durations)[(95*len(durations)-1)//100]:.3f} 秒，最慢 {max(durations):.3f} 秒，最快 {min(durations):.3f} 秒。",
            "", "每轮删除上次工作区后从源码重建，保留系统文件缓存，禁用 ccache，无人为等待。"
            "每轮核对两包安装结果、目标文件和 SDK 编译选项。"
            "详细数据见[连续构建记录](continuous/summary.json)。", "",
            "| 轮次 | 全量耗时（秒） | 距 4.38 秒的余量（毫秒） |", "|---:|---:|---:|",
            *[f"| {i} | {t:.3f} | {(4.38-t)*1000:.0f} |" for i, t in enumerate(durations, 1)], "", *detail
        ]
    lines = [
        "# 山猫 S10 SDK 编译优化 · 离线验收", "",
        "**原版对照的两项耗时比例均达标，等待实机验收。**" if all(metrics.values()) else
        "**尚未全部达标。** 未过线的项目为" + "、".join(label for key, label in
        (("full","全量编译"),("incremental","增量编译")) if not metrics[key]) + "。",
        "", "本报告只统计本地对照与离线功能测试。S10 整机复测和云深处最终确认仍待完成。", "",
        *continuous, "## 原版配对对照", "",
        f"配对测试的全量编译中位数为 **{statistics.median(candidates):.3f} 秒**，"
        f"{under}/{len(times)} 轮在 4.38 秒以内。原版中位数为 {statistics.median(r[0] for r in times):.3f} 秒。"
        "固定时间目标与官方的同机配对比例分别统计。", "",

        "| 场景 | 配对比例中位数 | 官方上限 | 内部目标 | 各轮均满足官方上限 |",
        "|---|---:|---:|---:|---|", *checks, "",
        f"运行环境为 {meta['machine']}，ROS 2 {meta['ros']}，{meta['jobs']} 路并行，"
        f"{meta['tools']['g++']}，{meta['tools']['cmake']}，{meta['tools']['make']}。", "",
        "用同一路径交替构建。每版从空目录构建 drdds 和 s10_sdk_deploy，随后只修改两组增益。"
        f"每次全量构建前统一留出 {meta.get('rest_seconds_before_full', 0)} 秒空闲时间，计时从启动 colcon 开始。"
        "保留系统文件缓存，禁用 ccache。时间包含配置、生成、编译、链接与安装。", "",
        "| 轮次 | 原版全量 s | 优化全量 s | 比例 | 原版增量 s | 优化增量 s | 比例 |",
        "|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for i, (a,b,c,d) in enumerate(times, 1):
        lines.append(f"| {i} | {a:.3f} | {c:.3f} | {c/a:.2%} | {b:.3f} | {d:.3f} | {d/b:.2%} |")
    steady = [read(tests / f"keyboard-{m}.json")["measured"]["steady"] for m in ("default","edited")]
    lines += ["", "## 已通过的离线检查", "",
              "- 每轮候选版修改参数后仅重编 policy_gains.cpp.o。安装程序随参数更新，SDK 保留 -O3 和 -DNDEBUG。",
              f"- 原版和优化版各测默认及修改后参数，每组 {policy['frames_per_variant']} 帧、16 个关节。"
              f"同配置最大绝对差值为 {max(policy['max_absolute_differences'].values()):.3g}。",
              f"- 在隔离的 ROS 图上通过键盘和 DDS 输入测试。实测关节指令中，腿部稳态 kp 从 {steady[0]['leg_kp']:.4g} 改为 {steady[1]['leg_kp']:.4g}，"
              f"kd 从 {steady[0]['leg_kd']:.4g} 改为 {steady[1]['leg_kd']:.4g}，轮部 kd 从 {steady[0]['wheel_kd']:.4g} 改为 {steady[1]['wheel_kd']:.4g}。",
              "- 六个方向键的 64 种组合、超时与续按通过检查。手柄 JSON 在内存中验证了摇杆、按键、响应和异常输入，未连接实体手柄。",
              f"- 固定 Python 哈希种子后，{interfaces['identical_generated_files']} 份生成源码、接口描述和元数据逐字节一致。",
              f"- drdds 对照一致，检查 {interfaces['installed_paths']} 个安装路径、{interfaces['identical_interface_files']} 份接口文件、"
              f"{interfaces['shared_libraries']} 个共享库和 {interfaces['exported_symbols']} 个导出符号。"
              f"两版各完成 {interfaces['serialization_round_trips']['candidate']} 组序列化往返测试。", "",
              "详细数据见 [构建记录](builds/summary.json)、[策略对照](integration/policy.json)、"
              "[DDS 输出](integration/dds-edited.json)和[接口核验](integration/interfaces.json)。",
              "验收条件见[云深处第 2 题原帖](https://developer.deeprobotics.cn/community/t/2-10-000-s10-sdk/337)。", ""]
    return "\n".join(lines)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", type=Path)
    args = parser.parse_args()
    report = render(args.results)
    (args.results / "验收报告.md").write_text(report, encoding="utf-8")
    print(report)
