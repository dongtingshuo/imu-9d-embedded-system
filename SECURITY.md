# Security policy / 安全策略

## Supported version / 支持范围

Only the latest `main` revision is maintained. The project is reference firmware
for development and education, not a certified safety-critical component.

仅维护 `main` 最新版本。本项目是开发与教学参考固件，并非经过认证的安全关键
组件。

## Reporting / 报告方式

For a vulnerability, use GitHub's **Security → Report a vulnerability** flow.
Do not disclose exploitable details in a public issue. Include the affected
revision, hardware, reproduction steps, impact, and any proposed mitigation.

如发现漏洞，请使用 GitHub **Security → Report a vulnerability** 私密报告，
不要在公开 Issue 中披露可利用细节。请提供受影响版本、硬件、复现步骤、影响和
建议缓解方案。

## Hardware caution / 硬件安全

Validate calibration, bounds, sampling rates, and fail-safe behavior on isolated
hardware before integration. Do not use unreviewed builds for navigation,
vehicle control, medical equipment, or other safety-critical decisions.

集成前请在隔离硬件上验证校准、边界、采样率与失效保护。未经审查的构建不得用于
导航、车辆控制、医疗设备或其他安全关键决策。
