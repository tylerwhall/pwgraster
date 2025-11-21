# PWG 批量转换脚本 - 快速上手指南

## 功能简介

自动将 PWG/PRN 文件批量转换为 CUPS 优化版本，提升打印效率并减少文件大小。

**转换流程**：`源文件.pwg/prn` → `临时PNG` → `CUPS优化.pwg/prn`

## 快速开始

### 1️⃣ 准备工具（二选一）

**方式 A：直接复制**（推荐）
```powershell
# 将工具复制到脚本目录
copy target\release\pwg2png.exe scripts\
copy target\release\png2pwg.exe scripts\
```

**方式 B：编译项目**
```powershell
cargo build --features png --release
```

### 2️⃣ 运行转换

```powershell
cd scripts
.\batch_convert_pwg_to_cups.ps1 `
    -SourceDir "Z:\Exchange\PRNFiles\V4-20251024" `
    -TargetDir "Z:\Exchange\PRNFiles\V4-20251024-new"
```

### 3️⃣ 等待完成

```
========================================
PWG批量转换工具 (PWG → PNG → CUPS PWG)
========================================

🔍 查找转换工具...
  ✅ pwg2png: C:\...\scripts\pwg2png.exe
  ✅ png2pwg: C:\...\scripts\png2pwg.exe

🔍 扫描源目录...
  找到 42 个文件

[1/42] 处理: document.pwg
  ✅ 成功
[2/42] 处理: report.prn
  ✅ 成功
...

========================================
转换完成统计
========================================
总文件数: 42
成功: 42
目标目录: Z:\Exchange\PRNFiles\V4-20251024-new
```

## 参数说明

### 必填参数
- **`-SourceDir`** : 源目录（包含 `.pwg` 或 `.prn` 文件）
- **`-TargetDir`** : 目标目录（输出 CUPS 优化版）

### 可选参数
- **`-ShowDetails`** : 显示每个文件的详细处理过程
- **`-SkipExisting`** : 跳过已存在的文件（用于断点续传）
- **`-KeepPng`** : 保留临时 PNG 文件（调试用）
- **`-TempDir`** : 指定临时目录（默认：`%TEMP%`）

## 使用场景

### 场景 1：基础批量转换
```powershell
.\batch_convert_pwg_to_cups.ps1 `
    -SourceDir "C:\Input" `
    -TargetDir "C:\Output"
```

### 场景 2：断点续传（已处理的跳过）
```powershell
.\batch_convert_pwg_to_cups.ps1 `
    -SourceDir "Z:\Exchange\PRNFiles\V4-20251024" `
    -TargetDir "Z:\Exchange\PRNFiles\V4-20251024-new" `
    -SkipExisting
```

### 场景 3：详细模式（排查问题）
```powershell
.\batch_convert_pwg_to_cups.ps1 `
    -SourceDir "C:\Test" `
    -TargetDir "C:\Test-Output" `
    -ShowDetails
```

### 场景 4：保留中间文件（调试）
```powershell
.\batch_convert_pwg_to_cups.ps1 `
    -SourceDir "C:\Debug" `
    -TargetDir "C:\Debug-Output" `
    -KeepPng `
    -TempDir "C:\Temp\png_files"
```

## 特性说明

### ✅ 自动化处理
- 递归扫描所有子目录
- 自动创建目标子目录
- 保持原始目录结构
- 保持原始文件扩展名（`.prn` → `.prn`，`.pwg` → `.pwg`）
- **保留原始元数据** - 所有 PWG 头部字段完整保留：
  - MediaColor（纸张颜色）
  - MediaType（纸张类型）
  - PrintContentOptimize（打印内容优化）
  - PageSizeName（纸张规格名称）
  - HWResolution（硬件分辨率）
  - 以及其他所有打印属性

### ✅ 错误处理
- 单个文件失败不影响整体
- 显示失败原因（含工具输出）
- 最终统计成功/失败数量

### ✅ 安全保护
- 防止目标目录在源目录内（避免无限递归）
- 跳过符号链接（防止外部路径踩坑）
- 异常终止时自动清理临时文件

### ✅ 性能优化
- 工具查找优先级：`scripts/` → `target/release` → `target/debug` → `PATH`
- 临时文件立即清理（节省磁盘空间）
- 支持断点续传（`-SkipExisting`）

## 常见问题

### ❓ 执行策略受限
```
无法加载文件，因为在此系统上禁止运行脚本。
```
**解决方案**：
```powershell
Set-ExecutionPolicy -ExecutionPolicy RemoteSigned -Scope CurrentUser
```

### ❓ 未找到工具
```
❌ 错误: 未找到 pwg2png.exe
```
**解决方案**：
1. 将 `pwg2png.exe` 复制到 `scripts/` 目录
2. 或编译项目：`cargo build --features png --release`

### ❓ 目标目录在源目录内
```
❌ 错误: 目标目录不能位于源目录内
```
**解决方案**：选择源目录外的路径作为目标

### ❓ 某些文件转换失败
**诊断步骤**：
1. 使用 `-ShowDetails` 查看详细输出
2. 检查失败文件是否为有效 PWG/PRN 格式
3. 手动测试单个文件：
   ```powershell
   .\pwg2png.exe problem.pwg -o test.png
   .\png2pwg.exe test.png -o test.cups.pwg --mode cups
   ```

## 技术细节

### 文件处理流程
```
1. 扫描源目录 (*.pwg, *.prn)
2. 对每个文件：
   a. pwg2png → 临时PNG（提取像素数据）
   b. png2pwg --mode cups [template] → CUPS优化PWG
      - 使用原始文件作为模板，保留所有元数据
      - 只替换图像数据（应用CUPS压缩优化）
   c. 重命名为原始扩展名
   d. 清理临时PNG
3. 输出统计结果
```

### 工具查找顺序
1. `scripts/pwg2png.exe` （用户放置）
2. `target/release/pwg2png.exe` （Release编译）
3. `target/debug/pwg2png.exe` （Debug编译）
4. 系统 `PATH` 环境变量

### 临时文件管理
- 位置：`%TEMP%\pwg_batch_convert_YYYYMMDD_HHmmss\`
- 命名：随机文件名（避免冲突）
- 清理：转换完成后立即删除（除非 `-KeepPng`）
- 异常保护：脚本中断时自动清理

## 性能建议

| 场景 | 建议 |
|------|------|
| 大批量文件（>1000） | 分批处理，使用 `-SkipExisting` 断点续传 |
| 磁盘空间紧张 | 确保临时目录有足够空间（至少 2GB） |
| 提升速度 | 使用 SSD 作为临时目录 `-TempDir` |
| 网络共享目录 | 避免使用网络路径作为临时目录 |

## 输出文件说明

| 原始文件 | 输出文件 | 说明 |
|----------|----------|------|
| `document.pwg` | `document.pwg` | CUPS 优化版，保持扩展名 |
| `report.prn` | `report.prn` | CUPS 优化版，保持扩展名 |

**大小对比**（典型值）：
- 原始 PWG：21 MB
- CUPS 优化 PWG：15-18 MB（约减小 15-30%）

## 版本信息

- **脚本版本**：1.0
- **更新日期**：2025-11-21
- **兼容性**：Windows PowerShell 5.1+

## 获取帮助

```powershell
# 查看参数说明
Get-Help .\batch_convert_pwg_to_cups.ps1

# 查看详细帮助
Get-Help .\batch_convert_pwg_to_cups.ps1 -Detailed

# 查看示例
Get-Help .\batch_convert_pwg_to_cups.ps1 -Examples
```

---

**提示**：首次运行建议使用少量文件测试，确认工具正常后再处理大批量数据。

