# Heavy 多控制板固件

Heavy 是团队多仓固件架构的样板仓库，包含四块控制板的独立 Keil 工程，并通过 Git Submodule 使用公共模块仓 `rm-common`。

本仓库重点解决三件事：

1. 一台机器的多板卡固件在同一个产品仓中集成。
2. 电机、协议、算法等跨机器模块只在 `rm-common` 中维护。
3. 本地构建和 GitHub Actions 使用同一套板卡配置、构建脚本和质量门禁。

## 工程组成

| 板卡 | 工程目录 | 主要职责 |
| --- | --- | --- |
| Gimbal | `Gimbal/MDK-ARM/Gimbal.uvprojx` | 云台、IMU、射击和视觉控制 |
| Custom Controller | `Custom Controller/MDK-ARM/Custom Controller.uvprojx` | 自定义控制器和机械臂控制 |
| Mechanical Arm | `Mechanical Arm/MDK-ARM/Arm_Algorithm.uvprojx` | H7/FDCAN 机械臂算法 |
| Suspend Chassis | `Suspend Chassis/MDK-ARM/Suspend_Chassis.uvprojx` | 悬挂底盘、轮组和关节控制 |

仓库结构：

```text
Heavy/
  .github/workflows/       GitHub Actions
  ci/                      板卡配置、构建和公共仓升级工具
  external/rm-common/      团队公共模块子仓
  Gimbal/                  云台固件
  Custom Controller/       自定义控制器固件
  Mechanical Arm/          机械臂固件
  Suspend Chassis/         悬挂底盘固件
  MANIFEST.md              rm-common 提交锁
```

## 环境要求

- Windows 10/11。
- Git，并启用 PowerShell 5.1 或更高版本。
- Keil MDK-ARM 和 ARM Compiler 6。
- 默认 UV4 路径：`F:\Keil\UV4\UV4.exe`。
- 如果 UV4 安装在其他位置，设置环境变量 `UV4`。

克隆仓库时初始化子模块：

```powershell
git clone --recurse-submodules https://github.com/NCU-Passion-EC/Heavy.git
cd Heavy
git submodule update --init --recursive
```

如果仓库已经克隆：

```powershell
git submodule sync --recursive
git submodule update --init --recursive
```

## 本地构建

先执行仓库预检：

```powershell
.\ci\validate-repo.ps1
```

构建全部四块板：

```powershell
.\ci\build-all.ps1
```

只构建一块板：

```powershell
.\ci\build-all.ps1 -Board 'Suspend Chassis'
```

临时允许 Keil warning 继续构建：

```powershell
.\ci\build-all.ps1 -AllowWarnings
```

默认策略与 CI 一致：只有 Keil 返回 0 才算成功，warning 也会导致失败。使用 `-AllowWarnings` 时，Keil 返回 1 可以继续，但仍会记录在构建结果中。

构建输出默认写入：

```text
ci/logs/
  Gimbal.log
  Gimbal.hex
  Gimbal.build-info.json
  ...
```

`build-info.json` 记录板卡、工程路径、主仓提交、`rm-common` 提交、UV4 路径、UTC 构建时间和 Hex SHA256。

## CI 架构

GitHub Actions 不再单独维护板卡列表。

- `ci/boards.psd1` 是板卡、Keil 工程和 Hex 输出路径的唯一数据源。
- `ci/build-all.ps1 -ListMatrix` 为 GitHub Actions 生成动态矩阵。
- `ci/build-all.ps1 -Board` 执行远程单板构建。
- `.github/workflows/build.yml` 只负责任务编排和产物上传。

CI 对每个 PR 和推送执行：

1. 校验子仓配置、Gitlink、`rm-common` 提交和 `MANIFEST.md`。
2. 从 `ci/boards.psd1` 生成板卡矩阵。
3. 构建矩阵中的控制板。
4. 收集精确的 Hex 和构建元数据。
5. 检查构建没有修改跟踪文件。
6. 上传板卡独立产物。

## 多仓开发流程

公共模块的开发流程如下：

1. 在 `rm-common` 创建功能分支。
2. 先增加主机端测试，再修改实现。
3. 至少在一个 F4/CAN 产品和一个 H7/FDCAN 产品上编译验证。
4. 合并 `rm-common` 后，回到 Heavy 显式升级提交。
5. 在同一个 PR 中提交 `external/rm-common` Gitlink 和 `MANIFEST.md`。

升级 `rm-common` 使用：

```powershell
.\ci\update-rm-common.ps1 -Ref v0.1.0
```

也可以传入完整提交号：

```powershell
.\ci\update-rm-common.ps1 -Ref b97457e6d499d2b8a51b057d1f1e61b26fe0ef5b
```

不要在日常流程中执行 `git submodule update --remote`，因为它会把子仓移动到远端分支的最新状态，不适合可复现构建。

## 公共模块边界

应进入 `rm-common`：

- 电机协议和设备驱动。
- 稳定的通信帧协议。
- CRC、单位换算和跨产品算法。
- CAN/FDCAN、时间和内存等最小适配接口。
- 经过测试的 IMU 通用算法。

应留在 Heavy 产品仓：

- 具体 CubeMX、HAL、FreeRTOS 和 BSP。
- 电机 ID、方向、限位和机械参数。
- 云台、底盘、机械臂的任务调度。
- 产品功率控制、运动学和安全策略。
- 标定参数和机器特有的控制逻辑。

判断一个模块能否进入公共仓的标准是：输入输出、单位、通信帧、错误处理和生命周期至少在两台机器上保持一致。

## 新增板卡

1. 在 `ci/boards.psd1` 增加 `Name`、`Artifact`、`Project` 和 `Hex`。
2. 确认 Keil 工程可以直接从仓库根目录构建。
3. 让 BSP 实现 `rm-common/interfaces` 中的适配接口。
4. 将机器 ID 和标定参数放到板卡配置目录。
5. 先运行本地全量构建，再推送分支。

不要在 `.github/workflows/build.yml` 中重复维护板卡路径。

## 发布建议

- `rm-common` 使用语义化 tag，例如 `v0.1.0`。
- 产品固件使用产品名、板名、版本和提交号命名。
- 发布包至少包含 Hex、构建日志和 `build-info.json`。
- 发布前执行四板全量构建和关键硬件回归。
- 公共 API 的兼容、迁移和破坏性变更必须在 PR 中明确分类。

## 常见问题

### 子仓提交不匹配

运行：

```powershell
git submodule update --init --recursive
.\ci\build-all.ps1
```

如果需要升级公共仓，使用 `.\ci\update-rm-common.ps1`，不要手工修改 `MANIFEST.md`。

### Keil 无法打开工程

检查 `UV4` 环境变量和 `ci/boards.psd1` 中的工程路径。带空格的路径由构建脚本统一加引号，不应手工修改工作流。

### 构建后出现工程文件差异

构建后跟踪文件必须保持干净。如果 Keil 改写了 `.sct`、`.uvprojx` 或 RTE 文件，应检查 `.gitattributes` 和 Keil 版本，不要直接提交无意义生成差异。

## 相关文档

- `CONTRIBUTING.md`：贡献和 PR 规范。
- `MANIFEST.md`：公共仓版本锁。
- `ci/boards.psd1`：板卡构建配置。

