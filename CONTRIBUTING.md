# 贡献指南

Heavy 是多板卡产品仓和团队公共模块之间的集成样板。提交应保持小而可回退，避免把公共 API 迁移、控制参数调整和目录重构放在同一个 PR。

## 分支和提交

- `main`：可构建、可发布。
- `feature/*`：功能开发。
- `fix/*`：缺陷修复。
- `chore/rm-common-*`：公共仓升级。

提交信息使用以下格式：

```text
feat: add gimbal offline recovery
fix: correct motor feedback scaling
refactor: move CAN adapters to BSP
test: add remote protocol regression
chore: bump rm-common to v0.1.0
```

## PR 范围

推荐拆分：

1. 公共测试。
2. `rm-common` API 和实现。
3. Heavy 产品适配。
4. 文档和 CI。

禁止在同一个 PR 中顺便修改无关控制参数、格式化整个目录或重命名所有文件。

## 公共模块变更

`rm-common` 的变更必须说明：

- API 是兼容、迁移还是破坏性变更。
- 单位和坐标系是否改变。
- CAN/FDCAN 帧是否改变。
- 是否影响启动、失联和电机使能。
- 已通过哪些主机端测试和硬件编译。

公共模块升级时，`external/rm-common` Gitlink 和 `MANIFEST.md` 必须在同一个提交中更新。

## 板卡代码

- CubeMX 生成代码和 HAL 不进入公共仓。
- 电机 ID、安装方向、限位和标定值属于产品配置。
- BSP 只做硬件适配，不包含云台、底盘或机械臂策略。
- 新增板卡只需修改 `ci/boards.psd1`，不要修改 GitHub Actions 中的板卡列表。
- 文件名不要包含多余空格，源文件使用小写或既有模块命名风格。

## 测试要求

所有 PR 至少完成：

- `.\ci\validate-repo.ps1`。
- `.\ci\build-all.ps1 -ListMatrix`。
- 与修改相关的单板构建。
- `rm-common` 受影响模块的主机端测试。
- 构建后 `git diff --exit-code`。

涉及电机、遥控、通信或安全策略时，还应补充：

- CAN 帧和节点 ID 验证。
- 遥控模式切换验证。
- 电机启停和限位验证。
- 失联、超时和急停验证。

## 生成文件

- Hex、日志和构建元数据只进入 CI 产物，不提交到 Git。
- Keil 工程文件只有在配置真实变化时才提交。
- 构建后不应修改 `.sct`、`.uvprojx` 或 RTE 文件。
- 不提交个人绝对路径、临时调试文件和本地下载包。

## PR 检查

合并前确认：

- [ ] CI 构建通过。
- [ ] 没有新增 warning。
- [ ] 没有未说明的公共 API 变化。
- [ ] `rm-common` 锁文件和 Gitlink一致。
- [ ] 文档已同步。
- [ ] 已说明硬件验证范围。

