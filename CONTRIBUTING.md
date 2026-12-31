<!-- Modified by DS-Nav contributors from Walker152/navi_minco_bit @ 8288b752. See UPSTREAM.md. -->
# 贡献指南 / Contributing

## 1. 选择分支 / Choose a base

请从 `main` 创建主题分支，提交 PR 时明确选择 `main` 作为目标。仿真开发如需基于 `simulation`，请在 PR 中注明对应提交。历史分支 `static-maps` 不包含本指南描述的完整工程。

Fork this repository and create a topic branch from `main`. Select the intended base explicitly when opening a pull request. For changes specific to `simulation`, identify the exact base commit and explain the dependency.

```bash
git clone --branch main https://github.com/zhefu-666/ds_nav.git
cd ds_nav
git switch -c fix/replay-example
```

上面的命令用于本地开发。外部贡献者请将克隆地址替换为自己的 fork。
If you contribute from a fork, use your fork URL in the clone command.

## 2. 验证与提交 / Test and document

- 仿真接口变更请运行[快速测试](README.en.md#run-the-headless-demo)，说明种子、命令、预期与实际行为。涉及实车时单独说明硬件和标定条件。
- Include a short reproduction, the affected module, and the checks you actually ran. Mark skipped checks explicitly. Separate offline, simulator and robot results.
- Remove credentials, private addresses, team-only maps and personal data from attachments. Check redistribution rights for third-party assets.
- Keep unrelated formatting and generated run directories out of the patch.

## 3. 代码提交规范 (Commit Message Guide)

请在提交代码时，使用以下前缀来描述你的修改类型，格式：`类型: 描述`

* `feat: ...`   ✨ 新增功能 (Feature)
* `fix: ...`    🐛 修复 Bug
* `docs: ...`   📚 仅修改了文档 (Documentation)
* `style: ...`  🎨 调整代码格式，不影响逻辑 (空格、分号等)
* `refactor: ...` ♻️ 代码重构，既没修 Bug 也没加功能
* `perf: ...`   ⚡️ 性能优化
* `test: ...`   ✅ 增加或修改测试代码


**示例：**
> git commit -m "feat: 补充仿真回放事件标记"
> git commit -m "fix: 修复回放读取空帧时的异常"