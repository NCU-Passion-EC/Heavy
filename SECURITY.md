# 安全策略（SECURITY）

## 报告漏洞

若发现安全漏洞，请**不要公开提交 issue**，通过 GitHub 私有漏洞报告（Security → Report a vulnerability）或私下联系维护者，我们会尽快确认并响应。

## 敏感信息

本仓不应包含任何密钥、口令、内网地址或个人身份信息。若发现此类内容，请通过上述渠道反馈，勿在公开 issue 中粘贴。

## 支持范围

- 受支持：`main` 分支当前版本、已发布的 Release tag。
- 不受支持：已归档的历史分支、未合入的特性分支。

## 第三方组件

随仓分发的第三方组件（STM32 HAL、CMSIS、FreeRTOS、USB Device 库）许可与版本见 `THIRD_PARTY_NOTICES.md`，其上游漏洞请对应其官方安全公告。
