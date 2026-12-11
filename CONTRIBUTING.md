# 贡献指南（CONTRIBUTING）

感谢参与。本仓是 RoboMaster 战队电控工程，协作采用 PR 模式。

## 提交流程

1. 从 `main` 切特性分支：`git checkout -b feature/<描述>`（修复用 `fix/`，清理用 `chore/` 前缀）。
2. 开发完成后自测：
   ```sh
   (cd tests && make check)      # 静态检查 + SIL
   (cd <板子> && cmake --preset Debug -B build/ci && cmake --build build/ci --parallel)
   ```
3. 推分支，开 PR 指向 `main`。
4. 等待 CI 全绿（`ci.yml` + `coverage.yml`）与至少一名维护者 review。
5. 合并由维护者执行；本仓不直接推 `main`。

## 提交规范

- 提交信息用祈使语气、简洁描述（如 `fix(gimbal): 修正云台 PID 积分饱和`）。
- 单次提交做一件事，避免"大杂烩"提交。
- 不提交构建产物：`build/`、`*.elf`、`*.bin`、`*.hex`、`*.map` 已在 `.gitignore`。

## 安全红线（务必遵守）

- **禁止提交任何密钥、令牌、口令**（GitHub PAT、`ghp_*`/`gho_*`、API key、SSH 私钥、明文密码）。
- 目标机 IP、账号等环境信息一律通过环境变量或占位符配置，不硬编码。
- 若误提交密钥，立即轮换该密钥，并联系维护者处理历史（不要只删文件）。

## 分层约束

`libs/rm-common` 子仓的分层规则（`algorithm/protocol/driver/utility/interface`）由子仓 CI 强制，本仓改动涉及子仓时先在子仓提 PR，再回来更新 submodule 指针。

## 文档风格

技术文档按教科书风格：先定义术语再使用，章节与图表编号，每个环节写清输入/处理/输出/失败模式。详见团队约定。
