# PWG 批量转换脚本使用说明

## 脚本功能

`batch_convert_pwg_to_cups.ps1` 用于批量将 PWG/PRN 文件转换为 CUPS 优化版本。

**转换流程**：
```
PWG/PRN → (pwg2png) → PNG临时文件 → (png2pwg --mode cups) → CUPS优化PWG/PRN
```

## 前置准备

### 1. 放置可执行文件

将以下文件复制到 `scripts/` 目录：
- `pwg2png.exe`
- `png2pwg.exe`

或确保已编译到 `target/release/` 目录：
```powershell
cargo build --features png --release
```

### 2. 设置执行策略（首次运行）

```powershell
Set-ExecutionPolicy -ExecutionPolicy RemoteSigned -Scope CurrentUser
```

## 基本用法

```powershell
.\scripts\batch_convert_pwg_to_cups.ps1 `
    -SourceDir "Z:\Exchange\PRNFiles\V4-20251024" `
    -TargetDir "Z:\Exchange\PRNFiles\V4-20251024-new"
```

## 参数说明

| 参数 | 必填 | 说明 | 默认值 |
|------|------|------|--------|
| `-SourceDir` | ✓ | 源目录路径（包含PWG/PRN文件） | - |
| `-TargetDir` | ✓ | 目标目录路径（输出CUPS优化版） | - |
| `-ShowDetails` | ✗ | 显示详细转换过程 | 关闭 |
| `-KeepPng` | ✗ | 保留临时PNG文件（调试用） | 删除 |
| `-SkipExisting` | ✗ | 跳过已存在的目标文件 | 覆盖 |
| `-TempDir` | ✗ | 临时目录路径 | %TEMP% |

## 使用示例

### 基本转换
```powershell
.\scripts\batch_convert_pwg_to_cups.ps1 `
    -SourceDir "C:\Input" `
    -TargetDir "C:\Output"
```

### 详细模式 + 跳过已有文件
```powershell
.\scripts\batch_convert_pwg_to_cups.ps1 `
    -SourceDir "Z:\Exchange\PRNFiles\V4-20251024" `
    -TargetDir "Z:\Exchange\PRNFiles\V4-20251024-new" `
    -ShowDetails `
    -SkipExisting
```

### 保留临时PNG用于调试
```powershell
.\scripts\batch_convert_pwg_to_cups.ps1 `
    -SourceDir "C:\Test" `
    -TargetDir "C:\Test-Output" `
    -KeepPng `
    -TempDir "C:\Temp\png_files"
```

## 功能特性

### 自动化处理
- ✅ 递归扫描源目录及所有子目录
- ✅ 自动创建目标子目录（保持结构）
- ✅ 保持原始文件扩展名（`.prn` → `.prn`，`.pwg` → `.pwg`）
- ✅ **保留原始元数据**（MediaColor, MediaType, PrintContentOptimize, PageSizeName 等）
- ✅ 自动清理临时文件

### 安全保护
- ✅ 验证源/目标目录路径
- ✅ 防止目标目录在源目录内（避免递归处理）
- ✅ 检测并跳过符号链接
- ✅ 异常终止时自动清理临时目录

### 错误处理
- ✅ 捕获每个文件的转换错误，继续处理其他文件
- ✅ 显示失败文件的错误输出（前3行）
- ✅ 最终统计成功/失败/跳过数量

## 输出示例

```
========================================
PWG批量转换工具 (PWG → PNG → CUPS PWG)
========================================

🔍 查找转换工具...
  ✅ pwg2png: C:\...\scripts\pwg2png.exe
  ✅ png2pwg: C:\...\scripts\png2pwg.exe
📂 临时目录: C:\...\Temp\pwg_batch_convert_20251121_145000

🔍 扫描源目录...
  找到 42 个文件

[1/42] 处理: subdir\file1.pwg
  ✅ 成功
[2/42] 处理: subdir\file2.prn
  ✅ 成功
[3/42] 处理: subdir\file3.pwg
  ❌ 失败: pwg2png 失败 (退出码: 1)
     输出: ❌ PWG同步字错误...
...

========================================
转换完成统计
========================================
总文件数: 42
成功: 40
失败: 2
目标目录: Z:\Exchange\PRNFiles\V4-20251024-new
```

## 故障排除

### 未找到可执行文件
```
❌ 错误: 未找到 pwg2png.exe
   请将 pwg2png.exe 放到脚本目录: C:\...\scripts
```

**解决方案**：
1. 将 `pwg2png.exe` 和 `png2pwg.exe` 复制到 `scripts/` 目录
2. 或编译项目：`cargo build --features png --release`

### 目标目录位于源目录内
```
❌ 错误: 目标目录不能位于源目录内
```

**解决方案**：选择源目录外的目标路径

### 执行策略受限
```
无法加载文件 batch_convert_pwg_to_cups.ps1，
因为在此系统上禁止运行脚本。
```

**解决方案**：
```powershell
Set-ExecutionPolicy -ExecutionPolicy RemoteSigned -Scope CurrentUser
```

## 性能建议

- 对于大批量文件（>1000个），建议分批处理
- 使用 SSD 作为临时目录可提升速度
- `-SkipExisting` 可用于断点续传

## 技术细节

### 工具查找顺序
1. `scripts/` 目录（优先）
2. `target/release/` 目录
3. `target/debug/` 目录
4. 系统 PATH 环境变量

### 临时文件处理
- 每个文件使用独立的随机文件名
- 转换完成后立即清理
- 脚本异常终止时自动清理整个临时目录
- 使用 `-KeepPng` 可保留用于调试

### 相对路径计算
使用 `[System.IO.Path]::GetRelativePath()` 确保跨平台兼容性

## 限制与注意事项

- 当前为串行处理（未来可能增加并行模式）
- 临时PNG文件会占用磁盘空间（按文件大小而定）
- 转换失败不会中断整体流程，但最终退出码为1

## 更新日志

### 2025-11-21
- ✅ 优先查找 `scripts/` 目录下的工具
- ✅ 增强路径验证（防止目标在源内）
- ✅ 改进错误输出（显示工具输出片段）
- ✅ 全局异常处理和临时目录清理
- ✅ 检测符号链接并跳过
- ✅ 检测 `.cups.pwg` 临时产物冲突

