# PWG批量转换脚本：PWG → PNG → PWG(CUPS优化版)
# 
# 功能：
# 1. 递归扫描源目录下的所有 .pwg 和 .prn 文件
# 2. 使用 pwg2png 转换为 PNG（临时文件）
# 3. 使用 png2pwg 转换为 CUPS 优化版 PWG
# 4. 保持原始目录结构和文件扩展名
# 5. 自动清理临时 PNG 文件
#
# 用法：
#   .\batch_convert_pwg_to_cups.ps1 -SourceDir "Z:\Exchange\PRNFiles\V4-20251024" -TargetDir "Z:\Exchange\PRNFiles\V4-20251024-new"
#
# 可选参数：
#   -ShowDetails       显示详细输出
#   -KeepPng          保留临时 PNG 文件（默认删除）
#   -SkipExisting     跳过已存在的目标文件（默认覆盖）
#   -TempDir          指定临时目录（默认使用系统 TEMP）

param(
    [Parameter(Mandatory=$true, HelpMessage="源目录路径（包含 PWG/PRN 文件）")]
    [string]$SourceDir,
    
    [Parameter(Mandatory=$true, HelpMessage="目标目录路径（输出 CUPS 优化版 PWG）")]
    [string]$TargetDir,
    
    [Parameter(HelpMessage="显示详细输出")]
    [switch]$ShowDetails,
    
    [Parameter(HelpMessage="保留临时 PNG 文件")]
    [switch]$KeepPng,
    
    [Parameter(HelpMessage="跳过已存在的目标文件")]
    [switch]$SkipExisting,
    
    [Parameter(HelpMessage="临时目录路径")]
    [string]$TempDir = $env:TEMP
)

# 设置错误处理
$ErrorActionPreference = "Stop"

# 颜色输出函数
function Write-ColorOutput {
    param(
        [string]$Message,
        [string]$Color = "White"
    )
    Write-Host $Message -ForegroundColor $Color
}

# 查找可执行文件
function Find-Executable {
    param([string]$Name)
    
    # 优先查找脚本所在目录（用户指定放置位置）
    $scriptDir = $PSScriptRoot
    $localPath = Join-Path $scriptDir "$Name.exe"
    if (Test-Path $localPath -PathType Leaf) {
        return $localPath
    }
    
    # 查找项目 target/release 目录
    $projectRoot = Split-Path -Parent $scriptDir
    $releasePath = Join-Path $projectRoot "target\release\$Name.exe"
    if (Test-Path $releasePath -PathType Leaf) {
        return $releasePath
    }
    
    # 查找项目 target/debug 目录
    $debugPath = Join-Path $projectRoot "target\debug\$Name.exe"
    if (Test-Path $debugPath -PathType Leaf) {
        return $debugPath
    }
    
    # 在 PATH 中查找
    $pathExe = Get-Command $Name -ErrorAction SilentlyContinue
    if ($pathExe) {
        return $pathExe.Source
    }
    
    return $null
}

# 主函数
function Main {
    Write-ColorOutput "`n========================================" "Cyan"
    Write-ColorOutput "PWG批量转换工具 (PWG → PNG → CUPS PWG)" "Cyan"
    Write-ColorOutput "========================================`n" "Cyan"
    
    # 规范化并验证路径
    try {
        $script:SourceDirResolved = Resolve-Path $SourceDir -ErrorAction Stop
        if (-not (Test-Path $SourceDirResolved -PathType Container)) {
            Write-ColorOutput "❌ 错误: 源路径不是目录: $SourceDir" "Red"
            exit 1
        }
    } catch {
        Write-ColorOutput "❌ 错误: 源目录不存在: $SourceDir" "Red"
        exit 1
    }
    
    # 创建并规范化目标目录
    if (-not (Test-Path $TargetDir)) {
        Write-ColorOutput "📁 创建目标目录: $TargetDir" "Yellow"
        New-Item -Path $TargetDir -ItemType Directory -Force | Out-Null
    }
    
    try {
        $script:TargetDirResolved = Resolve-Path $TargetDir -ErrorAction Stop
        if (-not (Test-Path $TargetDirResolved -PathType Container)) {
            Write-ColorOutput "❌ 错误: 目标路径不是目录: $TargetDir" "Red"
            exit 1
        }
    } catch {
        Write-ColorOutput "❌ 错误: 无法访问目标目录: $TargetDir" "Red"
        exit 1
    }
    
    # 检查目标目录是否在源目录内（防止递归处理）
    # 注意：需要在路径末尾加分隔符，避免误判同级目录（如 dir 和 dir-new）
    $sourcePath = $SourceDirResolved.Path.TrimEnd('\') + '\'
    $targetPath = $TargetDirResolved.Path.TrimEnd('\') + '\'
    
    if ($targetPath.StartsWith($sourcePath, [StringComparison]::OrdinalIgnoreCase)) {
        Write-ColorOutput "❌ 错误: 目标目录不能位于源目录内" "Red"
        Write-ColorOutput "   源目录: $SourceDirResolved" "Yellow"
        Write-ColorOutput "   目标目录: $TargetDirResolved" "Yellow"
        exit 1
    }
    
    # 查找可执行文件（在创建临时目录之前）
    Write-ColorOutput "🔍 查找转换工具..." "Yellow"
    $script:pwg2png = Find-Executable "pwg2png"
    $script:png2pwg = Find-Executable "png2pwg"
    
    if (-not $pwg2png) {
        Write-ColorOutput "❌ 错误: 未找到 pwg2png.exe" "Red"
        Write-ColorOutput "   请将 pwg2png.exe 放到脚本目录: $PSScriptRoot" "Yellow"
        Write-ColorOutput "   或编译项目: cargo build --features png --release" "Yellow"
        exit 1
    }
    
    if (-not $png2pwg) {
        Write-ColorOutput "❌ 错误: 未找到 png2pwg.exe" "Red"
        Write-ColorOutput "   请将 png2pwg.exe 放到脚本目录: $PSScriptRoot" "Yellow"
        Write-ColorOutput "   或编译项目: cargo build --features png --release" "Yellow"
        exit 1
    }
    
    Write-ColorOutput "  ✅ pwg2png: $pwg2png" "Green"
    Write-ColorOutput "  ✅ png2pwg: $png2pwg" "Green"
    
    # 创建临时目录（确认工具存在后）
    $script:tempWorkDir = Join-Path $TempDir "pwg_batch_convert_$(Get-Date -Format 'yyyyMMdd_HHmmss')"
    try {
        New-Item -Path $tempWorkDir -ItemType Directory -Force | Out-Null
        Write-ColorOutput "📂 临时目录: $tempWorkDir`n" "Gray"
    } catch {
        Write-ColorOutput "❌ 错误: 无法创建临时目录: $tempWorkDir" "Red"
        exit 1
    }
    
    # 扫描所有 PWG/PRN 文件（递归，避免符号链接）
    Write-ColorOutput "🔍 扫描源目录..." "Yellow"
    try {
        $files = Get-ChildItem -Path $SourceDirResolved -Include *.pwg,*.prn -Recurse -File -ErrorAction Stop |
                 Where-Object { -not $_.Attributes.HasFlag([System.IO.FileAttributes]::ReparsePoint) }
        $totalFiles = $files.Count
    } catch {
        Write-ColorOutput "❌ 错误: 扫描源目录失败: $_" "Red"
        exit 1
    }
    
    if ($totalFiles -eq 0) {
        Write-ColorOutput "⚠️  未找到任何 .pwg 或 .prn 文件" "Yellow"
        exit 0
    }
    
    Write-ColorOutput "  找到 $totalFiles 个文件`n" "Green"
    
    # 统计变量
    $successCount = 0
    $skipCount = 0
    $failCount = 0
    $currentIndex = 0
    
    # 处理每个文件
    foreach ($file in $files) {
        $currentIndex++
        
        # 计算相对路径（兼容 PowerShell 5.1）
        $sourcePath = $SourceDirResolved.Path.TrimEnd('\', '/')
        $filePath = $file.FullName
        
        if ($filePath.StartsWith($sourcePath, [StringComparison]::OrdinalIgnoreCase)) {
            $relativePath = $filePath.Substring($sourcePath.Length).TrimStart('\', '/')
        } else {
            Write-ColorOutput "⚠️  跳过无效路径: $filePath" "Yellow"
            $skipCount++
            continue
        }
        
        $targetFile = Join-Path $TargetDirResolved $relativePath
        $targetDir = Split-Path -Parent $targetFile
        
        Write-ColorOutput "[$currentIndex/$totalFiles] 处理: $relativePath" "Cyan"
        
        # 检查目标文件及可能的临时产物是否存在
        $cupsFile = $targetFile -replace '\.(pwg|prn)$', '.cups.$1'
        if ($SkipExisting -and ((Test-Path $targetFile) -or (Test-Path $cupsFile))) {
            if (Test-Path $cupsFile) {
                Write-ColorOutput "  ⏭️  跳过（发现临时产物: $(Split-Path -Leaf $cupsFile)）" "Yellow"
            } else {
                Write-ColorOutput "  ⏭️  跳过（目标文件已存在）" "Gray"
            }
            $skipCount++
            continue
        }
        
        # 创建目标子目录
        if (-not (Test-Path $targetDir)) {
            New-Item -Path $targetDir -ItemType Directory -Force | Out-Null
        }
        
        # 生成临时 PNG 文件名
        $tempPng = Join-Path $tempWorkDir "$([System.IO.Path]::GetRandomFileName()).png"
        
        try {
            # 步骤1: PWG → PNG
            if ($ShowDetails) {
                Write-ColorOutput "  → pwg2png: $($file.FullName)" "Gray"
            }
            
            $pwg2pngArgs = @(
                $file.FullName,
                "-o", $tempPng,
                "-q"  # 静默模式
            )
            
            # 捕获输出用于错误诊断
            $output1 = & $pwg2png $pwg2pngArgs 2>&1
            
            if ($LASTEXITCODE -ne 0) {
                $errorMsg = "pwg2png 失败 (退出码: $LASTEXITCODE)"
                if ($output1) {
                    $errorMsg += "`n     输出: $($output1 | Select-Object -First 3 | Out-String)"
                }
                throw $errorMsg
            }
            
            # 验证 PNG 文件生成
            if (-not (Test-Path $tempPng)) {
                throw "PNG 文件未生成"
            }
            
            # 步骤2: PNG → PWG (CUPS)
            if ($ShowDetails) {
                Write-ColorOutput "  → png2pwg: $targetFile" "Gray"
            }
            
            $png2pwgArgs = @(
                $tempPng,
                $file.FullName,    # 模板PWG文件（复制原始头部元数据）
                "-o", $targetFile,
                "--mode", "cups",  # 仅生成 CUPS 版本
                "-q",              # 静默模式
                "--force"          # 覆盖已存在文件
            )
            
            # 捕获输出用于错误诊断
            $output2 = & $png2pwg $png2pwgArgs 2>&1
            
            if ($LASTEXITCODE -ne 0) {
                $errorMsg = "png2pwg 失败 (退出码: $LASTEXITCODE)"
                if ($output2) {
                    $errorMsg += "`n     输出: $($output2 | Select-Object -First 3 | Out-String)"
                }
                throw $errorMsg
            }
            
            # 重命名 .cups.pwg 为原始扩展名
            # png2pwg --mode cups 总是生成 .cups.pwg，需要根据原始扩展名重命名
            $actualCupsFile = [System.IO.Path]::ChangeExtension($targetFile, ".cups.pwg")
            
            if (Test-Path $actualCupsFile) {
                Move-Item -Path $actualCupsFile -Destination $targetFile -Force
            } elseif (Test-Path $targetFile) {
                # 目标文件已存在（可能 --mode cups 直接生成了正确名称）
                # 无需操作
            } else {
                throw "输出文件未生成"
            }
            
            Write-ColorOutput "  ✅ 成功" "Green"
            $successCount++
            
        } catch {
            Write-ColorOutput "  ❌ 失败: $_" "Red"
            $failCount++
        } finally {
            # 清理临时 PNG 文件
            if (-not $KeepPng -and (Test-Path $tempPng)) {
                Remove-Item $tempPng -Force -ErrorAction SilentlyContinue
            }
        }
    }
    
    # 输出提示（清理由全局 finally 处理）
    if ($KeepPng) {
        Write-ColorOutput "`n📂 临时 PNG 文件保存在: $tempWorkDir" "Yellow"
    }
    
    # 输出统计信息
    Write-ColorOutput "`n========================================" "Cyan"
    Write-ColorOutput "转换完成统计" "Cyan"
    Write-ColorOutput "========================================" "Cyan"
    Write-ColorOutput "总文件数: $totalFiles" "White"
    Write-ColorOutput "成功: $successCount" "Green"
    if ($skipCount -gt 0) {
        Write-ColorOutput "跳过: $skipCount" "Yellow"
    }
    if ($failCount -gt 0) {
        Write-ColorOutput "失败: $failCount" "Red"
    }
    Write-ColorOutput "目标目录: $TargetDir`n" "White"
    
    if ($failCount -gt 0) {
        exit 1
    }
}

# 全局异常处理：确保临时目录被清理
trap {
    if ($script:tempWorkDir -and -not $KeepPng -and (Test-Path $script:tempWorkDir)) {
        Write-ColorOutput "`n⚠️  脚本异常终止，清理临时目录..." "Yellow"
        Remove-Item $script:tempWorkDir -Recurse -Force -ErrorAction SilentlyContinue
    }
    Write-ColorOutput "❌ 脚本执行失败: $_" "Red"
    exit 1
}

# 执行主函数（包裹在 try-finally 中确保清理）
try {
    Main
} finally {
    # 最终清理（正常退出时的兜底）
    if ($script:tempWorkDir -and -not $KeepPng -and (Test-Path $script:tempWorkDir)) {
        Remove-Item $script:tempWorkDir -Recurse -Force -ErrorAction SilentlyContinue
    }
}

