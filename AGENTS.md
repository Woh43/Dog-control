# Dog-control 开发约定

- 本仓库只维护模型式四足运控及其感知、规划、仿真和硬件接口。RL 训练、策略模型、RL 运控和部署属于独立的 `himloco_custom_dog`，不要搬入本仓库。
- 当前开发分支为 `RC2027`，对应远端 `origin/RC2027`。本阶段提交、推送以及 PR 的合并目标均为 `RC2027`；除非用户另有明确要求，不合入 `main`，不强制推送。
- 当前范围只维护基础 NMPC/WBC 速度控制链路；精准落足及对应 `qr_*` 包已移除，不重新引入。
- 当前硬件只有 IMU 与关节反馈，没有足底接触传感器。接触估计不能标成实测足底力；真实 effort 含义和标定仍需确认。
- 本轮硬件检查限于零力矩、零增益通信和 IMU 数据检查，不自动起身或行走；不以构建、离线求解或通信成功代替真机运动验收。
- README 默认中文并保留英文切换。能力、测试结果和未验证范围须与实际证据一致。
- 本项目新提交使用 `shichanghuang` 及仓库配置的 GitHub 邮箱署名；不要自动添加 AI 工具的 `Co-Authored-By`。保留第三方代码原作者与许可证信息。
- Write Git commit messages in English, including merge commit subjects and bodies. Follow the recent `RC2027` style. Start the subject with a capitalized imperative verb, describe the change in one line, and omit the final period. For example, `Improve motor communication recovery and preserve fault traces`. When a body is useful, separate it from the subject with a blank line and briefly explain the rationale or verification.
- 机器人 URDF/网格可以复用独立来源；这不引入 RL 运行依赖。第三方源码固定来源，生成的 external 工作区、构建产物和大规模日志不提交。
