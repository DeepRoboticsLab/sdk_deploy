# v179：连续步频、方向保持特征与旋转优先恢复

可选模型：`src/S10_sdk_deploy/policy/low_speed_factory_v179.onnx`，SHA256 `5a1b90ca26f2fe2375aada66a3bd566ebcb145c5a34d0ae1ba02f164e0adf48b`。默认原厂 `policy/policy.onnx` 不变。

修复我方旧 .15 硬退出、小旋转指令造成的侧移步频骤降和 Y/Yaw 特征方向失真。学生网络使用方向保持的 C1 向量压缩，真实指令继续进入步频、航向和目标通道；连续恢复在保留纯侧移地形能力的同时让旋转占优工况较早恢复。

部署输入仍为 589：9 帧过去 SDK57 + 当前 SDK76，历史从旧到新，首帧重复填充，OnEnter 清空。当前帧附相位/混合/航向和实测转矩16/50。不读取真实速度、世界位姿、COM、地形或接触力。

严格元数据：`runtime_contract=s10_continuous_dominance_v4`，`history_layout=9past57_then_current76_dominance_v4`，`cadence_mixed_rule=normalized_squared_commands_yaw_priority_recovery`，`recovery_mixed_rule=smooth_yaw_dominance_saturates_at_equal_commands`。旧 SDK 应拒绝新模型。25 项无效元数据拒绝测试通过。冻结模型的 hold/unpublished 字段只用于历史追溯，不表示本次未授权公开或官方已验收。

```bash
# 原有快速检查现默认选择 v179；显式传入旧 v120/v110 可检查兼容。
bash src/S10_sdk_deploy/tests/phase_policy/build_check.sh
# 新版 12200 帧合成回放，完全离线，无 ROS/DDS/机器人接口：
bash src/S10_sdk_deploy/tests/phase_policy/build_v179_check.sh
# 可将训练材料 evidence/native_replay.npz 作为第二参数，比较状态和关节目标。
bash src/S10_sdk_deploy/tests/phase_policy/build_v179_check.sh src/S10_sdk_deploy/policy/low_speed_factory_v179.onnx /path/to/native_replay.npz
```

63000 帧旧模型输出逐字节兼容；12200 帧 C++/Python/Torch 回放最大状态差 2.98e-8、最大目标差 4.82e-7；三轴 +.05 核心和时钟对父版本 round172 保持逐位一致。公开推理权重可再导出字节相同的模型。源码与结果见 [训练材料](https://github.com/maxwelllls/rl_training/tree/s10-low-speed-bounty-01-v59/experiments/s10_low_speed/continuity_v179) 和 [完整便携证据](https://github.com/maxwelllls/rl_training/tree/evidence/s10-sim-v179)。

498 候选 MuJoCo 测试无跌倒；另有官方 300 地形条件：147 通行/145 完成/1 对照已有失败，没有丢失原厂/v120 已通行或已完成工况。同行冻结版本存在的非单调映射、门限退出及仿真真值依赖，与我方修复范围见 [说明](https://github.com/maxwelllls/rl_training/blob/s10-low-speed-bounty-01-v59/experiments/s10_low_speed/continuity_v179/PEER_FINDINGS_AND_REPAIRS.md)。未声称修改其仓库或做完同行全部地形矩阵。

仍有高 Y 饱和、负载误差、部分单关节转矩 RMS 上升；转矩不是温度。申请官方验证真实三单轴响应、步态观感、16 关节实际温升、实机越障及 ARM 集成，尚未完成全部验收。
