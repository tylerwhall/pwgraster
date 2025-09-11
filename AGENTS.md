# Repository Guidelines

本文是 pwgraster 的简明贡献指南；更详细的用法与背景请参考 README.md。

## Project Structure & Module Organization
- `src/lib.rs`：PWG 解码核心（头解析、流读取、像素转换）。
- `src/bin/{pwg2png,png2pwg}.rs`：命令行工具（需启用 feature `png`）。
- `Cargo.toml`：依赖与特性声明；二进制目标和所需特性列于 `[[bin]]`。
- `test/`：示例数据（如 `job-1.pwg`, `job-1.png`）用于本地验证。
- `target/`：构建产物（勿提交）。

## Build, Test, and Development Commands
- 构建：`cargo build --features png`
- 运行示例：
  - `cargo run --bin pwg2png --features png -- test/job-1.pwg`
  - `cargo run --bin png2pwg --features png -- test/job-1.png`
- 代码质量：`cargo fmt`；`cargo clippy -- -D warnings`
- 文档：`cargo doc --open`
- 测试：`cargo test`（如仓库包含测试用例）。

## Coding Style & Naming Conventions
- 统一使用 Rust 2021 与 rustfmt 默认风格；4 空格缩进；每行尽量 ≤100 列。
- 命名：模块/函数/变量用 `snake_case`；类型/枚举用 `PascalCase`；常量用 `SCREAMING_SNAKE_CASE`。
- 错误处理：优先返回 `Result`，避免 `unwrap/expect`；对公共 API 写 `///` 文档注释并附最小示例。

## Testing Guidelines
- 单元测试放在对应模块的 `#[cfg(test)]` 中；集成测试建议置于 `tests/` 目录。
- 使用 `test/` 中样例进行手动回归（见上方运行命令）。
- 覆盖关键路径：头部解析、位深/色彩模式转换、边界与错误分支。

## Commit & Pull Request Guidelines
- 建议采用 Conventional Commits（如 `feat:`, `fix:`, `docs:`, `refactor:`, `test:`）。
- PR 请包含：动机与变更摘要、测试说明/样例、关联 Issue、兼容性与性能影响评估；变更应小而聚焦。

## Security & Configuration Tips
- Windows 需 MSVC 工具链；需启用 `png` 特性才会构建 CLI 二进制。
- 处理大文件时遵循流式读写，避免一次性加载到内存；引入依赖前评估体积与安全性。

## Agent-Specific Instructions
- 本文件对仓库根目录及其子目录生效；对代码风格与结构的要求在其作用域内均需遵循。
- 遵循最小改动原则，避免无关重构；在修改前优先查阅 README.md 以避免重复实现与文档。

