# S10 optional low-speed policy (bounty 1)

The current simulation candidate is [factory fine-tuning v110](factory-finetune-v110.md), with exact ONNX weights in "src/S10_sdk_deploy/policy/low_speed_factory_v110.onnx". The original default model remains available. The native offline harness now defaults to v110; pass a model path as the first argument to select another candidate.

The shared 57/76-observation runner contract and command-unit documentation are in the [v59 reference](README_v59.md). Unlike v59, v110 consumes the existing measured torque channels for reference eligibility. Physical temperature, gait, obstacle, ARM and official acceptance remain pending.
