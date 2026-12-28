# v120仿真候选：589历史观测与连续恢复

当前可选模型`src/S10_sdk_deploy/policy/low_speed_factory_v120.onnx`，SHA256 `0c5f2eb25c6e7e6e8480d72fc963753df125641ad02fc9da91bf0725ddd4b0bd`。
本次与[训练PR46](https://github.com/DeepRoboticsLab/rl_training/pull/46)一起提交仿真，申请官方实机验证。未连接机器人，**步态平顺性/观感、16关节真实温升待实测**；同时待核对实机三单轴响应、越障和ARM部署。

| 输入维度 | 契约 |
|---|---|
| 57 | 原厂模型原始输入，保留原语义 |
| 76 | SDK57+相位/过渡/航向+实测力矩16，兼容v59/v110 |
| 589 | 9帧过去SDK57+当前SDK76；历史按旧到新排列，第一次用首帧填满；OnEnter清空历史 |

589模型要求显式历史元数据；每20ms追加一次原始SDK57。冻结估计器的指令通道遮蔽，不读真实速度、接触或地形真值。连续恢复根据原始/过滤倾角平滑降低介入权重，Y/Yaw支持各自阈值；旧元数据缺省保留旧行为。PD、动作顺序和缩放保持原接口。原厂policy/policy.onnx保留，v59/v110仍可显式选用。

```bash
# 离线编译及合成600帧；不发送ROS/DDS/机器人命令
bash src/S10_sdk_deploy/tests/phase_policy/build_check.sh
# 兼容旧76模型：
bash src/S10_sdk_deploy/tests/phase_policy/build_check.sh src/S10_sdk_deploy/policy/low_speed_factory_v110.onnx
```

当前验证：旧57目标差0，589状态误差7.45e-9、目标误差1.239e-7；202新工况正向且无摔倒；官方300条件保留原厂全部通过项、无新增失败。常用速度轨迹与原厂一致。并未证实波动/漂移/每关节负载全面改善，部分电机RMS升高，600s偏载扰动侧移均速约0.02135m/s。扭矩不是温度。

[复现与原始数据](https://github.com/maxwelllls/rl_training/tree/s10-low-speed-bounty-01-v59/experiments/s10_low_speed/sota_v120) · [完整证据](https://github.com/maxwelllls/rl_training/tree/evidence/s10-sim-v120) · [官方四项待验清单](https://github.com/maxwelllls/rl_training/tree/s10-low-speed-bounty-01-v59/experiments/s10_low_speed/sota_v120/PENDING_HARDWARE_VALIDATION.md)。归档中的unpublished/hold字段是冻结时历史状态，当前提交不改变模型字节和未完成官方验收的事实。
