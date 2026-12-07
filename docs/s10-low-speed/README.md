# S10 可选低速策略：v179 仿真候选

[v179 连续性修复与部署契约](sim-candidate-v179.md) · [训练 PR46](https://github.com/DeepRoboticsLab/rl_training/pull/46)

589 输入需配套新版严格 v4 运行器，旧 SDK 应拒绝新模型。原厂默认 policy.onnx 保留，候选须显式选择；旧 57/76/589/590 契约兼容检查通过。

提交仿真证据并申请官方实机验证；步态观感、16 关节实际温升、ARM 集成及实机越障待验。

历史 [v120](sim-candidate-v120.md) · [v110](factory-finetune-v110.md) · [v59](README_v59.md)。
