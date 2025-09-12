@echo off
REM 设置MSVC编译器路径
set PATH=C:\Program Files\Microsoft Visual Studio\2022\Enterprise\VC\Tools\MSVC\14.44.35207\bin\Hostx64\x64;%PATH%

REM 构建二进制文件
echo Building binaries...
cargo build --features png --bins
if %ERRORLEVEL% NEQ 0 (
    echo Build failed!
    exit /b 1
)

REM 运行测试
echo Running tests...
cargo test --test integration_test -- --test-threads=1