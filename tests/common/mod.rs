//! 集成测试的公共辅助函数模块
//! 
//! 提供测试工具函数、文件管理和断言辅助

use std::process::{Command, Output};
use std::path::{Path, PathBuf};
use std::fs;
use std::io::Write;

/// 执行pwg2png命令并返回输出
/// 
/// # Arguments
/// * `args` - 命令行参数列表
/// 
/// # Returns
/// 进程输出结果，包含stdout、stderr和退出状态
pub fn run_pwg2png(args: &[&str]) -> Output {
    // 直接使用编译好的二进制文件
    let exe_path = PathBuf::from("target/debug/pwg2png");
    let exe_path = if exe_path.exists() {
        exe_path
    } else {
        PathBuf::from("target/debug/pwg2png.exe")
    };
    
    let mut cmd = Command::new(exe_path);
    
    for arg in args {
        cmd.arg(arg);
    }
    
    cmd.output()
       .expect("Failed to execute pwg2png")
}

/// 执行png2pwg命令并返回输出
/// 
/// # Arguments
/// * `args` - 命令行参数列表
/// 
/// # Returns
/// 进程输出结果
pub fn run_png2pwg(args: &[&str]) -> Output {
    // 直接使用编译好的二进制文件
    let exe_path = PathBuf::from("target/debug/png2pwg");
    let exe_path = if exe_path.exists() {
        exe_path
    } else {
        PathBuf::from("target/debug/png2pwg.exe")
    };
    
    let mut cmd = Command::new(exe_path);
    
    for arg in args {
        cmd.arg(arg);
    }
    
    cmd.output()
       .expect("Failed to execute png2pwg")
}

/// 创建测试用的最小有效PWG文件
/// 
/// # Arguments
/// * `path` - 输出文件路径
/// 
/// # Returns
/// 创建成功返回Ok(())
pub fn create_minimal_pwg(path: &Path) -> std::io::Result<()> {
    use std::io::Write;
    let mut file = fs::File::create(path)?;
    
    // PWG同步字
    file.write_all(b"RaS2")?;
    
    // 创建最小头部（1796字节）
    let mut header = vec![0u8; 1796];
    
    // 设置PwgRaster字符串
    let pwg_raster = b"PwgRaster\0";
    header[0..pwg_raster.len()].copy_from_slice(pwg_raster);
    
    // 设置基本参数（大端序 - PWG格式要求）
    // 注意：头部偏移量基于PageHeader结构体定义
    
    // HWResolution @ offset 276 (8 bytes: 2 x uint32)
    header[276..280].copy_from_slice(&300u32.to_be_bytes());
    header[280..284].copy_from_slice(&300u32.to_be_bytes());
    
    // PageSize @ offset 352 (8 bytes: Width, Height)
    header[352..356].copy_from_slice(&612u32.to_be_bytes()); // Width: Letter size in points
    header[356..360].copy_from_slice(&792u32.to_be_bytes()); // Height: Letter size in points
    
    // Width @ offset 372
    header[372..376].copy_from_slice(&1u32.to_be_bytes());
    
    // Height @ offset 376
    header[376..380].copy_from_slice(&1u32.to_be_bytes());
    
    // BitsPerColor @ offset 384
    header[384..388].copy_from_slice(&8u32.to_be_bytes());
    
    // BitsPerPixel @ offset 388
    header[388..392].copy_from_slice(&8u32.to_be_bytes());
    
    // BytesPerLine @ offset 392
    header[392..396].copy_from_slice(&1u32.to_be_bytes());
    
    // ColorOrder @ offset 396 - 0 for chunked
    header[396..400].copy_from_slice(&0u32.to_be_bytes());
    
    // ColorSpace @ offset 400 - 18 for sGray
    header[400..404].copy_from_slice(&18u32.to_be_bytes());
    
    // NumColors @ offset 420
    header[420..424].copy_from_slice(&1u32.to_be_bytes());
    
    file.write_all(&header)?;
    
    // 写入一个像素的数据（无压缩）
    file.write_all(&[1u8, 0x00])?; // 1字节数据，后跟0x00表示未压缩
    
    Ok(())
}

/// 创建测试用的无效PWG文件（错误同步字）
pub fn create_invalid_pwg(path: &Path) -> std::io::Result<()> {
    let mut file = fs::File::create(path)?;
    file.write_all(b"INVALID")?;
    Ok(())
}

/// 验证文件存在且大小大于0
pub fn assert_file_exists_with_content(path: &Path) {
    assert!(path.exists(), "文件不存在: {:?}", path);
    let metadata = fs::metadata(path).expect("无法读取文件元数据");
    assert!(metadata.len() > 0, "文件为空: {:?}", path);
}

/// 清理测试生成的文件
pub fn cleanup_test_files(files: &[&Path]) {
    for file in files {
        if file.exists() {
            let _ = fs::remove_file(file);
        }
    }
}

/// 获取测试输出目录
/// 
/// 在target目录下创建测试专用的临时目录
pub fn get_test_output_dir() -> PathBuf {
    let dir = PathBuf::from("target/test-output");
    if !dir.exists() {
        fs::create_dir_all(&dir).expect("无法创建测试输出目录");
    }
    dir
}

/// 断言命令输出包含指定文本
pub fn assert_output_contains(output: &Output, text: &str) {
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        stdout.contains(text) || stderr.contains(text),
        "输出中未找到文本 '{}'\nstdout: {}\nstderr: {}",
        text, stdout, stderr
    );
}

/// 断言命令输出不包含指定文本
pub fn assert_output_not_contains(output: &Output, text: &str) {
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        !stdout.contains(text) && !stderr.contains(text),
        "输出中不应包含文本 '{}'\nstdout: {}\nstderr: {}",
        text, stdout, stderr
    );
}

/// 创建测试用的PNG文件
pub fn create_test_png(path: &Path, width: u32, height: u32) -> std::io::Result<()> {
    let file = fs::File::create(path)?;
    let mut encoder = png::Encoder::new(file, width, height);
    encoder.set_color(png::ColorType::Grayscale);
    encoder.set_depth(png::BitDepth::Eight);
    
    let mut writer = encoder.write_header().map_err(|e| {
        std::io::Error::new(std::io::ErrorKind::Other, e)
    })?;
    
    // 创建简单的灰度图像数据
    let data = vec![128u8; (width * height) as usize];
    writer.write_image_data(&data).map_err(|e| {
        std::io::Error::new(std::io::ErrorKind::Other, e)
    })?;
    
    Ok(())
}