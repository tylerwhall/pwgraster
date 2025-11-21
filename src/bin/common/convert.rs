//! PWG到PNG转换核心模块
//! 
//! 这个模块实现了PWG格式到PNG格式的转换逻辑，包括文件读取、
//! 格式验证、图像解码和PNG编码等核心功能。

use std::io::{BufReader, Cursor, Read, Write};
use std::fs::OpenOptions;
use std::path::{Path, PathBuf};
use pwgraster::{PWG_HEADER_SIZE, PWG_SYNC_WORD, PageHeader};
use super::cli::Args;
use super::error::{CliError, CliResult};
use super::dump::DumpWriter;

/// PWG图像信息结构
/// 
/// 包含从PWG头部提取的图像参数信息
#[derive(Debug, Clone)]
pub struct ImageInfo {
    pub width: u32,
    pub height: u32,
    pub colors: u32,
    pub bits_per_pixel: u32,
    pub bits_per_color: u32,
}

/// 进度报告trait
/// 
/// 用于在转换过程中报告进度信息
pub trait ProgressReporter {
    fn report_image_info(&self, info: &ImageInfo);
    fn report_step(&self, message: &str);
    fn report_completion(&self, output_path: &Path);
}

/// 标准进度报告器
/// 
/// 根据verbose和quiet参数控制输出
pub struct StandardReporter {
    verbose: bool,
    quiet: bool,
}

impl StandardReporter {
    pub fn new(verbose: bool, quiet: bool) -> Self {
        Self { verbose, quiet }
    }
}

impl ProgressReporter for StandardReporter {
    fn report_image_info(&self, info: &ImageInfo) {
        if !self.quiet {
            println!("图像尺寸: {} x {}", info.width, info.height);
            if self.verbose {
                println!("颜色信息: {} 色, {} bpp, {} bpc", 
                    info.colors, info.bits_per_pixel, info.bits_per_color);
            } else {
                println!("{} 色. {} bpp. {} bpc", 
                    info.colors, info.bits_per_pixel, info.bits_per_color);
            }
        }
    }
    
    fn report_step(&self, message: &str) {
        if self.verbose {
            println!("{}", message);
        }
    }
    
    fn report_completion(&self, output_path: &Path) {
        if !self.quiet {
            println!("✅ 转换完成: {:?}", output_path);
        }
    }
}

/// 执行PWG到PNG的转换
/// 
/// 这是模块的主要入口函数，负责协调整个转换过程。
/// 
/// # Arguments
/// 
/// * `args` - 命令行参数
/// 
/// # Returns
/// 
/// 转换成功返回Ok(())，失败返回相应的错误
/// 
/// # Examples
/// 
/// ```no_run
/// use pwg2png::{Args, convert};
/// 
/// let args = Args {
///     input: "test.pwg".into(),
///     output: Some("output.png".into()),
///     verbose: true,
///     quiet: false,
/// };
/// 
/// convert::pwg_to_png(args).expect("转换失败");
/// ```
pub fn pwg_to_png(args: Args) -> CliResult<()> {
    // 确定输出路径
    let output_path = determine_output_path(&args);
    // 预先确定dump路径（用于头部与解压trace）
    let dump_path_opt = determine_dump_path(&args);
    
    // 创建进度报告器
    let reporter = StandardReporter::new(args.verbose, args.quiet);
    
    // 显示文件路径信息
    if args.verbose {
        println!("输入文件: {:?}", args.input);
        println!("输出文件: {:?}", output_path);
    }
    
    // 打开输入文件
    let file = std::fs::File::open(&args.input)
        .map_err(|e| match e.kind() {
            std::io::ErrorKind::NotFound => CliError::FileNotFound(args.input.clone()),
            std::io::ErrorKind::PermissionDenied => CliError::PermissionDenied(args.input.clone()),
            _ => CliError::IoError(e),
        })?;
    let mut reader = BufReader::new(file);
    
    // 验证同步字
    let mut sync = [0; 4];
    reader.read_exact(&mut sync)?;
    if &sync != PWG_SYNC_WORD {
        return Err(CliError::BadSyncWord(sync));
    }
    
    // 读取并验证头部
    let mut header_buf = [0; PWG_HEADER_SIZE];
    reader.read_exact(&mut header_buf)?;
    let header = PageHeader::from_buf(&header_buf)
        .ok_or_else(|| CliError::InvalidPwgHeader("无法解析PWG头部".to_string()))?;
    
    header.validate()?;
    
    // 如果启用dump，输出头部信息
    if let Some(dump_path) = dump_path_opt.clone() {
        dump_header_info(&dump_path, args.input.to_str().unwrap_or(""), &sync, &header, &header_buf)?;
    }
    
    // 提取图像信息
    let image_info = extract_image_info(&header)?;
    reporter.report_image_info(&image_info);
    
    // 转换图像数据
    reporter.report_step("开始创建PNG编码器...");
    let png_data = convert_image_data_from_reader(header, &mut reader, &image_info, &reporter, dump_path_opt.as_ref())?;
    
    // 写入PNG文件
    reporter.report_step("正在写入PNG文件...");
    write_png_file(&output_path, &image_info, png_data)?;
    
    reporter.report_completion(&output_path);
    Ok(())
}

/// 确定输出文件路径
fn determine_output_path(args: &Args) -> PathBuf {
    match &args.output {
        Some(path) => path.clone(),
        None => args.input.with_extension("png"),
    }
}

/// 确定dump文件路径
fn determine_dump_path(args: &Args) -> Option<PathBuf> {
    match &args.dump {
        None => None,  // 未启用dump
        Some(None) => {  // 启用但未指定路径
            let base = args.output.as_ref().unwrap_or(&args.input);
            Some(base.with_extension("txt"))
        }
        Some(Some(path)) => Some(path.clone()),  // 用户指定路径
    }
}

/// 输出头部信息到dump文件
fn dump_header_info(
    dump_path: &PathBuf,
    input_file: &str,
    sync: &[u8; 4],
    header: &PageHeader,
    raw_header: &[u8],
) -> CliResult<()> {
    let file = std::fs::File::create(dump_path)
        .map_err(CliError::DumpFailed)?;
    let mut writer = DumpWriter::new(file);
    
    writer.write_header_info(input_file)
        .map_err(CliError::DumpFailed)?;
    
    writer.write_sync(sync)
        .map_err(CliError::DumpFailed)?;
    
    writer.write_header(header, raw_header)
        .map_err(CliError::DumpFailed)?;
    
    Ok(())
}


/// 提取图像信息
fn extract_image_info(header: &PageHeader) -> CliResult<ImageInfo> {
    use pwgraster::StreamError;
    
    Ok(ImageInfo {
        width: header.Width()
            .map_err(StreamError::HeaderError)?,
        height: header.Height()
            .map_err(StreamError::HeaderError)?,
        colors: header.NumColors()
            .map_err(StreamError::HeaderError)?,
        bits_per_pixel: header.BitsPerPixel()
            .map_err(StreamError::HeaderError)?,
        bits_per_color: header.BitsPerColor()
            .map_err(StreamError::HeaderError)?,
    })
}

/// 转换图像数据
fn convert_image_data_from_reader<R: Read>(
    header: PageHeader,
    reader: &mut R,
    _info: &ImageInfo,
    reporter: &dyn ProgressReporter,
    dump_trace_path: Option<&PathBuf>,
) -> CliResult<Vec<u8>> {
    // 准备输出缓冲区
    let image_size = header.image_size_bytes()?;
    let buffer = Vec::with_capacity(image_size);
    let mut cursor = Cursor::new(buffer);
    
    // 解包PWG数据（若启用dump，则输出逐行解码trace）
    reporter.report_step("正在解包PWG图像数据...");
    if let Some(path) = dump_trace_path {
        // 以追加方式写入trace
        let mut trace = OpenOptions::new().append(true).create(true).open(path)
            .map_err(CliError::DumpFailed)?;

        // 记录解码上下文信息
        let chunk_bytes = header.chunk_bytes()?;
        let bytes_per_line = header.bytes_per_line()?;
        // 这些字段访问返回 pwgraster::Error，需要映射为 StreamError::HeaderError 以兼容 CliError
        let height = header.Height().map_err(pwgraster::StreamError::HeaderError)? as usize;
        let color_space = header.ColorSpace().map_err(pwgraster::StreamError::HeaderError)? as u32;
        writeln!(trace, "--- Decompression Trace ---").map_err(CliError::DumpFailed)?;
        writeln!(trace, "chunk_bytes: {}", chunk_bytes).map_err(CliError::DumpFailed)?;
        writeln!(trace, "bytes_per_line: {}", bytes_per_line).map_err(CliError::DumpFailed)?;
        writeln!(trace, "height: {}", height).map_err(CliError::DumpFailed)?;
        writeln!(trace, "color_space: {}", color_space).map_err(CliError::DumpFailed)?;

        // 使用带trace的解码器（支持CUPS 0x80优化）
        pwgraster::codec::unpack_page_cups_trace(reader, &mut cursor, chunk_bytes, bytes_per_line, height, color_space, &mut trace)?;
        writeln!(trace).map_err(CliError::DumpFailed)?;
    } else {
        header.unpack_page(reader, &mut cursor)?;
    }
    
    Ok(cursor.into_inner())
}

/// 写入PNG文件
fn write_png_file(
    output_path: &PathBuf,
    info: &ImageInfo,
    image_data: Vec<u8>,
) -> CliResult<()> {
    // 确定PNG颜色类型
    let color_type = match info.colors {
        1 => png::ColorType::Grayscale,
        3 => png::ColorType::RGB,
        _ => return Err(CliError::UnsupportedColorFormat(info.colors)),
    };
    
    // 确定位深
    let bit_depth = match info.bits_per_color {
        8 => png::BitDepth::Eight,
        16 => png::BitDepth::Sixteen,
        _ => return Err(CliError::UnsupportedBitDepth(info.bits_per_color)),
    };
    
    // 创建PNG编码器
    let file = std::fs::File::create(output_path)?;
    let mut encoder = png::Encoder::new(file, info.width, info.height);
    encoder.set_color(color_type);
    encoder.set_depth(bit_depth);
    
    // 写入图像数据
    let mut writer = encoder.write_header()?;
    writer.write_image_data(&image_data)?;
    
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    
    
    #[test]
    fn test_determine_output_path() {
        let args = Args {
            input: PathBuf::from("test.pwg"),
            output: None,
            verbose: false,
            quiet: false,
            dump: None,
        };
        let path = determine_output_path(&args);
        assert_eq!(path, PathBuf::from("test.png"));
        
        let args_with_output = Args {
            input: PathBuf::from("test.pwg"),
            output: Some(PathBuf::from("custom.png")),
            verbose: false,
            quiet: false,
            dump: None,
        };
        let path = determine_output_path(&args_with_output);
        assert_eq!(path, PathBuf::from("custom.png"));
    }
    
    // TODO: 这些测试需要重新设计
    // read_and_validate_pwg 函数已被内联到 pwg_to_png 中
    // 需要创建更合适的单元测试或集成测试
    
    #[test]
    #[ignore] // 暂时忽略，待重新设计
    fn test_read_nonexistent_file() {
        // 测试文件不存在的情况
        // 需要重构以测试 pwg_to_png 函数
    }
    
    #[test] 
    #[ignore] // 暂时忽略，待重新设计
    fn test_bad_sync_word() {
        // 测试错误同步字的情况
        // 需要重构以测试 pwg_to_png 函数
    }
    
    #[test]
    #[ignore] // 待实现
    fn test_image_info_extraction() {
        // 测试图像信息提取
        // 需要创建一个有效的PageHeader模拟
    }
    
    #[test]
    fn test_progress_reporter() {
        let reporter = StandardReporter::new(true, false);
        let info = ImageInfo {
            width: 100,
            height: 200,
            colors: 3,
            bits_per_pixel: 24,
            bits_per_color: 8,
        };
        
        // 这个测试主要验证不会panic
        reporter.report_image_info(&info);
        reporter.report_step("测试步骤");
        reporter.report_completion(&PathBuf::from("test.png"));
    }
    
    #[test]
    fn test_determine_dump_path() {
        // 测试未启用dump
        let args = Args {
            input: PathBuf::from("test.pwg"),
            output: None,
            verbose: false,
            quiet: false,
            dump: None,
        };
        assert_eq!(determine_dump_path(&args), None);
        
        // 测试启用dump但未指定路径
        let args = Args {
            input: PathBuf::from("test.pwg"),
            output: Some(PathBuf::from("output.png")),
            verbose: false,
            quiet: false,
            dump: Some(None),
        };
        assert_eq!(determine_dump_path(&args), Some(PathBuf::from("output.txt")));
        
        // 测试用户指定路径
        let args = Args {
            input: PathBuf::from("test.pwg"),
            output: None,
            verbose: false,
            quiet: false,
            dump: Some(Some(PathBuf::from("custom.txt"))),
        };
        assert_eq!(determine_dump_path(&args), Some(PathBuf::from("custom.txt")));
    }
}