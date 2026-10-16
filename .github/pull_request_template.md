## 变更内容


## 影响范围

- [ ] `rm-common`
- [ ] Gimbal
- [ ] Custom Controller
- [ ] Mechanical Arm
- [ ] Suspend Chassis
- [ ] CI 或构建工具

## 验证

- [ ] `.\ci\validate-repo.ps1`
- [ ] `.\ci\build-all.ps1 -ListMatrix`
- [ ] 相关板卡构建通过
- [ ] `rm-common` 测试通过
- [ ] 构建后 `git diff --exit-code`
- [ ] 已完成必要硬件回归

## 兼容性

- [ ] 无 API 变化
- [ ] 兼容 API 变化
- [ ] 需要产品仓同步迁移
- [ ] 破坏性 API 变化

## 公共仓升级

如适用：

- `rm-common` 提交或 tag：
- `MANIFEST.md` 已同步：是 / 否

## 风险和回退


