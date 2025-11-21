extern crate png;
extern crate pwgraster;

use std::io::{BufReader, BufWriter};
use std::path::{Path, PathBuf};
use std::fmt;
use std::error::Error as StdError;
use clap::Parser;

use pwgraster::{write_pwg_page_with_stats, EncodeParams, CompressionMode, HeaderTemplate};
use pwgraster::config::PwgConfig;

/// PNG到PWG格式转换工具
///
/// 将PNG图像转换为PWG（Printer Working Group）栅格格式
#[derive(Parser, Debug)]
#[command(author, version, about, long_about = None)]
struct Args {
    /// 输入PNG文件路径
    #[arg(value_name = "INPUT")]
    input: String,

    /// 模板PWG文件（可选，用于复制头部设置）
    #[arg(value_name = "TEMPLATE")]
    template: Option<String>,

    /// 输出文件路径（默认与输入文件同名，扩展名为.pwg）
    #[arg(short, long, value_name = "OUTPUT")]
    output: Option<String>,

    /// 静默模式（不输出任何信息）
    #[arg(short, long)]
    quiet: bool,

    /// 详细输出模式
    #[arg(short, long)]
    verbose: bool,

    /// 强制覆盖已存在的输出文件
    #[arg(short, long)]
    force: bool,

    /// 设置DPI（默认300，覆盖配置文件，同时设置X和Y方向）
    #[arg(long)]
    dpi: Option<u32>,

    /// 设置X方向（水平）DPI（覆盖配置文件和dpi参数）
    #[arg(long)]
    dpi_x: Option<u32>,

    /// 设置Y方向（垂直）DPI（覆盖配置文件和dpi参数）
    #[arg(long)]
    dpi_y: Option<u32>,

    /// JSON配置文件路径
    #[arg(short = 'c', long = "config", value_name = "CONFIG")]
    config: Option<String>,

    /// 纸张类型（覆盖配置文件）
    #[arg(long, value_name = "TYPE")]
    media_type: Option<String>,

    /// 纸张规格名称（覆盖配置文件）
    #[arg(long, value_name = "NAME")]
    page_size_name: Option<String>,

    /// 纸张颜色（覆盖配置文件）
    #[arg(long, value_name = "COLOR")]
    media_color: Option<String>,

    /// 打印内容优化（覆盖配置文件）
    #[arg(long, value_name = "OPTIMIZE")]
    print_content_optimize: Option<String>,

    /// 输出模式：standard（仅标准PWG）、cups（仅CUPS优化）、both（两者都输出，默认）
    #[arg(long, value_name = "MODE", default_value = "both")]
    mode: String,
}

#[derive(Debug)]
enum Png2PwgError {
    IoError(std::io::Error),
    PngError(png::DecodingError),
    PwgError(pwgraster::StreamError),
    UnsupportedFormat(String),
    MissingPalette,
    OutputExists(String),
}

impl fmt::Display for Png2PwgError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Png2PwgError::IoError(e) => write!(f, "文件操作错误: {}", e),
            Png2PwgError::PngError(e) => write!(f, "PNG解码错误: {}", e),
            Png2PwgError::PwgError(e) => write!(f, "PWG编码错误: {:?}", e),
            Png2PwgError::UnsupportedFormat(msg) => write!(f, "不支持的格式: {}", msg),
            Png2PwgError::MissingPalette => write!(f, "索引色PNG缺少调色板"),
            Png2PwgError::OutputExists(path) => write!(f, "输出文件已存在: {} (使用 --force 覆盖)", path),
        }
    }
}

impl StdError for Png2PwgError {}

impl From<std::io::Error> for Png2PwgError {
    fn from(e: std::io::Error) -> Self {
        Png2PwgError::IoError(e)
    }
}

impl From<png::DecodingError> for Png2PwgError {
    fn from(e: png::DecodingError) -> Self {
        Png2PwgError::PngError(e)
    }
}

impl From<pwgraster::StreamError> for Png2PwgError {
    fn from(e: pwgraster::StreamError) -> Self {
        Png2PwgError::PwgError(e)
    }
}

type Result<T> = std::result::Result<T, Png2PwgError>;

fn expand_gray_subbyte_to_u8(src: &[u8], width: usize, height: usize, bits: u8) -> Vec<u8> {
    let mut out = Vec::with_capacity(width * height);
    let in_row_bytes = (width * bits as usize).div_ceil(8);
    let maxv = (1u16 << bits) - 1;
    for y in 0..height {
        let row = &src[y * in_row_bytes..(y + 1) * in_row_bytes];
        let mut bit_pos = 0usize;
        let mut x = 0usize;
        while x < width {
            let byte = row[bit_pos / 8];
            let shift = 8 - bits - (bit_pos % 8) as u8;
            let mask = ((1u16 << bits) - 1) as u8;
            let v = (byte >> shift) & mask;
            let scaled = ((v as u16 * 255) / maxv) as u8;
            out.push(scaled);
            bit_pos += bits as usize;
            x += 1;
        }
    }
    out
}

fn strip_alpha_8(src: &[u8], channels: usize) -> Vec<u8> {
    if channels == 2 {
        let mut out = Vec::with_capacity(src.len() / 2);
        for chunk in src.chunks_exact(2) {
            out.push(chunk[0]);
        }
        out
    } else if channels == 4 {
        let mut out = Vec::with_capacity(src.len() / 4 * 3);
        for chunk in src.chunks_exact(4) {
            out.extend_from_slice(&chunk[0..3]);
        }
        out
    } else {
        src.to_vec()
    }
}

fn strip_alpha_16(src: &[u8], channels: usize) -> Vec<u8> {
    if channels == 4 {
        // RGBA16 -> RGB16
        let mut out = Vec::with_capacity(src.len() / 4 * 3);
        for px in src.chunks_exact(8) {
            out.extend_from_slice(&px[0..6]);
        }
        out
    } else if channels == 2 {
        // GA16 -> G16
        let mut out = Vec::with_capacity(src.len() / 2);
        for px in src.chunks_exact(4) {
            out.extend_from_slice(&px[0..2]);
        }
        out
    } else {
        src.to_vec()
    }
}

fn expand_indices_subbyte_to_u8(src: &[u8], width: usize, height: usize, bits: u8) -> Vec<u8> {
    let mut out = Vec::with_capacity(width * height);
    let in_row_bytes = (width * bits as usize).div_ceil(8);
    for y in 0..height {
        let row = &src[y * in_row_bytes..(y + 1) * in_row_bytes];
        let mut bit_pos = 0usize;
        let mut x = 0usize;
        while x < width {
            let byte = row[bit_pos / 8];
            let shift = 8 - bits - (bit_pos % 8) as u8;
            let mask = ((1u16 << bits) - 1) as u8;
            let v = (byte >> shift) & mask;
            out.push(v);
            bit_pos += bits as usize;
            x += 1;
        }
    }
    out
}

fn process_png_to_pwg(args: &Args) -> Result<()> {
    // 验证输出模式参数
    let mode = args.mode.to_lowercase();
    if mode != "standard" && mode != "cups" && mode != "both" {
        return Err(Png2PwgError::UnsupportedFormat(
            format!("无效的输出模式: '{}'. 支持的模式: standard, cups, both", args.mode)
        ));
    }
    
    // Load configuration from file or use defaults
    let config = if let Some(config_path) = &args.config {
        if args.verbose {
            println!("Loading configuration from: {}", config_path);
        }
        match PwgConfig::from_file(config_path) {
            Ok(cfg) => {
                if args.verbose {
                    println!("  ✅ Configuration loaded successfully");
                }
                cfg
            },
            Err(e) => {
                if !args.quiet {
                    eprintln!("  ⚠️ Failed to load configuration: {}", e);
                    eprintln!("  Using default configuration...");
                }
                PwgConfig::default()
            }
        }
    } else {
        PwgConfig::default()
    };

    // 命令行参数覆盖配置文件
    // DPI优先级: dpi_x/dpi_y > dpi > config.dpi_x/dpi_y > config.dpi
    let dpi_x = args.dpi_x.unwrap_or_else(|| args.dpi.unwrap_or(config.get_dpi_x()));
    let dpi_y = args.dpi_y.unwrap_or_else(|| args.dpi.unwrap_or(config.get_dpi_y()));

    let media_type = args.media_type.clone().or(config.media_type);
    let page_size_name = args.page_size_name.clone().or(config.page_size_name);
    let media_color = args.media_color.clone().or(config.media_color);
    let print_content_optimize = args.print_content_optimize.clone().or(config.print_content_optimize);
    let page_size_override = config.page_size_override.map(|o| (o.width_points, o.height_points));

    // Load template header if provided
    let header_template = if let Some(template_path) = &args.template {
        if args.verbose {
            println!("Loading header template from: {}", template_path);
        }
        match HeaderTemplate::from_file(template_path) {
            Ok(template) => {
                if args.verbose {
                    println!("  ✅ Template header loaded successfully");
                }
                Some(template)
            },
            Err(e) => {
                if !args.quiet {
                    eprintln!("  ⚠️ Failed to load template header: {:?}", e);
                    eprintln!("  Continuing without template...");
                }
                None
            }
        }
    } else {
        None
    };

    let infile = std::fs::File::open(&args.input)?;
    let infile = BufReader::new(infile);

    let decoder = png::Decoder::new(infile);
    let (info, mut reader) = decoder.read_info()?;

    let width = info.width;
    let height = info.height;

    let mut buf = vec![0u8; info.buffer_size()];
    reader.next_frame(&mut buf)?;

    // Determine effective output color type and bit depth from info
    let (pixels, num_colors, color_space, bits_per_color) = match (info.color_type, info.bit_depth) {
        (png::ColorType::Grayscale, png::BitDepth::Eight) => (buf, 1u32, 18u32, 8u32),
        (png::ColorType::Grayscale, png::BitDepth::Sixteen) => (buf, 1u32, 18u32, 16u32),
        (png::ColorType::Grayscale, png::BitDepth::One) => (buf, 1u32, 18u32, 1u32),
        (png::ColorType::Grayscale, png::BitDepth::Two) => {
            let v = expand_gray_subbyte_to_u8(&buf, width as usize, height as usize, 2);
            (v, 1u32, 18u32, 8u32)
        }
        (png::ColorType::Grayscale, png::BitDepth::Four) => {
            let v = expand_gray_subbyte_to_u8(&buf, width as usize, height as usize, 4);
            (v, 1u32, 18u32, 8u32)
        }
        (png::ColorType::GrayscaleAlpha, png::BitDepth::Eight) => (strip_alpha_8(&buf, 2), 1u32, 18u32, 8u32),
        (png::ColorType::GrayscaleAlpha, png::BitDepth::Sixteen) => (strip_alpha_16(&buf, 2), 1u32, 18u32, 16u32),
        (png::ColorType::RGB, png::BitDepth::Eight) => (buf, 3u32, 19u32, 8u32),
        (png::ColorType::RGB, png::BitDepth::Sixteen) => (buf, 3u32, 19u32, 16u32),
        (png::ColorType::RGBA, png::BitDepth::Eight) => (strip_alpha_8(&buf, 4), 3u32, 19u32, 8u32),
        (png::ColorType::RGBA, png::BitDepth::Sixteen) => (strip_alpha_16(&buf, 4), 3u32, 19u32, 16u32),
        (png::ColorType::Indexed, png::BitDepth::Eight) => {
            let palette = reader.info().palette.as_ref()
                .ok_or(Png2PwgError::MissingPalette)?;
            let mut out = Vec::with_capacity((width * height * 3) as usize);
            for idx in buf.iter() {
                let i = *idx as usize * 3;
                if i + 3 <= palette.len() {
                    out.extend_from_slice(&palette[i..i + 3]);
                } else {
                    return Err(Png2PwgError::UnsupportedFormat(
                        format!("调色板索引越界: {}", idx)
                    ));
                }
            }
            (out, 3u32, 19u32, 8u32)
        }
        (png::ColorType::Indexed, png::BitDepth::Four) => {
            let indices = expand_indices_subbyte_to_u8(&buf, width as usize, height as usize, 4);
            let palette = reader.info().palette.as_ref()
                .ok_or(Png2PwgError::MissingPalette)?;
            let mut out = Vec::with_capacity(indices.len() * 3);
            for idx in indices {
                let i = idx as usize * 3;
                if i + 3 <= palette.len() {
                    out.extend_from_slice(&palette[i..i+3]);
                } else {
                    return Err(Png2PwgError::UnsupportedFormat(
                        format!("调色板索引越界: {}", idx)
                    ));
                }
            }
            (out, 3u32, 19u32, 8u32)
        }
        (png::ColorType::Indexed, png::BitDepth::Two) => {
            let indices = expand_indices_subbyte_to_u8(&buf, width as usize, height as usize, 2);
            let palette = reader.info().palette.as_ref()
                .ok_or(Png2PwgError::MissingPalette)?;
            let mut out = Vec::with_capacity(indices.len() * 3);
            for idx in indices {
                let i = idx as usize * 3;
                if i + 3 <= palette.len() {
                    out.extend_from_slice(&palette[i..i+3]);
                } else {
                    return Err(Png2PwgError::UnsupportedFormat(
                        format!("调色板索引越界: {}", idx)
                    ));
                }
            }
            (out, 3u32, 19u32, 8u32)
        }
        (png::ColorType::Indexed, png::BitDepth::One) => {
            let indices = expand_indices_subbyte_to_u8(&buf, width as usize, height as usize, 1);
            let palette = reader.info().palette.as_ref()
                .ok_or(Png2PwgError::MissingPalette)?;
            let mut out = Vec::with_capacity(indices.len() * 3);
            for idx in indices {
                let i = idx as usize * 3;
                if i + 3 <= palette.len() {
                    out.extend_from_slice(&palette[i..i+3]);
                } else {
                    return Err(Png2PwgError::UnsupportedFormat(
                        format!("调色板索引越界: {}", idx)
                    ));
                }
            }
            (out, 3u32, 19u32, 8u32)
        }
        (ct, bd) => {
            return Err(Png2PwgError::UnsupportedFormat(
                format!("颜色类型/位深组合: {:?} {:?}", ct, bd)
            ));
        }
    };

    let params = EncodeParams {
        width,
        height,
        bits_per_color,
        num_colors,
        color_space,
        hw_res_dpi_x: dpi_x,
        hw_res_dpi_y: dpi_y,
        total_page_count: 1,
        header_template: header_template.clone(),
        media_type,
        page_size_name,
        media_color,
        print_content_optimize,
        page_size_override,
    };

    // Generate standard PWG and CUPS optimized version
    let generate_standard = mode == "standard" || mode == "both";
    let generate_cups = mode == "cups" || mode == "both";
    
    if !args.quiet {
        println!("\n📊 PWG压缩对比分析");
        println!("输入文件: {}", args.input);
        if let Some(template) = &args.template {
            println!("模板文件: {}", template);
        }
        if let Some(config_path) = &args.config {
            println!("配置文件: {}", config_path);
        }
        println!("图像尺寸: {}x{} 像素", width, height);
        println!("颜色空间: {}", color_space);
        if dpi_x == dpi_y {
            println!("DPI设置: {}", dpi_x);
        } else {
            println!("DPI设置: {}x{} (水平x垂直)", dpi_x, dpi_y);
        }
        if let Some(ref mt) = params.media_type {
            println!("纸张类型: {}", mt);
        }
        if let Some(ref name) = params.page_size_name {
            println!("纸张规格: {}", name);
        }
        println!("原始大小: {} 字节", pixels.len());
        println!("输出模式: {}\n", match mode.as_str() {
            "standard" => "仅标准PWG",
            "cups" => "仅CUPS优化",
            _ => "标准PWG + CUPS优化"
        });
    }
    
    let mut stats_std = None;
    let mut stats_cups = None;
    
    // Standard PWG (with line repeat)
    if generate_standard {
        let outpath_std = if let Some(output) = &args.output {
            PathBuf::from(output)
        } else {
            Path::new(&args.input).with_extension("pwg")
        };
        
        // 检查文件是否存在
        if !args.force && outpath_std.exists() {
            return Err(Png2PwgError::OutputExists(outpath_std.display().to_string()));
        }
        
        if !args.quiet {
            println!("生成标准PWG: {:?}", outpath_std);
        }
        let outfile_std = std::fs::File::create(&outpath_std)?;
        let mut outfile_std = BufWriter::new(outfile_std);
        let stats = write_pwg_page_with_stats(&mut outfile_std, &params, &pixels, true, CompressionMode::StandardPWG)?;
        
        if args.verbose {
            println!("  压缩后大小: {} 字节", stats.compressed_size);
            println!("  压缩率: {:.1}%", stats.compression_ratio());
            println!("  唯一行数: {}/{}", stats.unique_lines, stats.total_lines);
            println!("  重复行数: {} ({:.1}%)\n", stats.repeated_lines, stats.repeat_ratio());
        }
        
        stats_std = Some(stats);
    }
    
    // CUPS optimized PWG (with 0x80 end-of-line)
    if generate_cups {
        let outpath_cups = if let Some(output) = &args.output {
            // 如果用户指定了 -o，则 CUPS 版本使用相同目录和基础名，扩展名改为 .cups.pwg
            let output_path = Path::new(output);
            let parent = output_path.parent().unwrap_or_else(|| Path::new("."));
            let stem = output_path.file_stem().unwrap_or_else(|| std::ffi::OsStr::new("output"));
            parent.join(format!("{}.cups.pwg", stem.to_string_lossy()))
        } else {
            // 否则使用输入文件同目录
            Path::new(&args.input).with_extension("cups.pwg")
        };
        
        if !args.force && outpath_cups.exists() {
            return Err(Png2PwgError::OutputExists(outpath_cups.display().to_string()));
        }
        
        if !args.quiet {
            println!("生成CUPS优化PWG: {:?}", outpath_cups);
        }
        let outfile_cups = std::fs::File::create(&outpath_cups)?;
        let mut outfile_cups = BufWriter::new(outfile_cups);
        let stats = write_pwg_page_with_stats(&mut outfile_cups, &params, &pixels, true, CompressionMode::CupsOptimized)?;
        
        if args.verbose {
            println!("  压缩后大小: {} 字节", stats.compressed_size);
            println!("  压缩率: {:.1}%", stats.compression_ratio());
            println!("  唯一行数: {}/{}", stats.unique_lines, stats.total_lines);
            println!("  重复行数: {} ({:.1}%)\n", stats.repeated_lines, stats.repeat_ratio());
        }
        
        stats_cups = Some(stats);
    }
    
    // Comparison (only if both versions were generated)
    if !args.quiet && stats_std.is_some() && stats_cups.is_some() {
        let std = stats_std.as_ref().unwrap();
        let cups = stats_cups.as_ref().unwrap();
        let size_diff = std.compressed_size as i32 - cups.compressed_size as i32;
        let size_diff_pct = if std.compressed_size > 0 {
            (size_diff as f32 / std.compressed_size as f32) * 100.0
        } else {
            0.0
        };
        
        println!("\n📈 压缩效果对比:");
        if size_diff > 0 {
            println!("  CUPS优化节省: {} 字节 ({:.1}%)", size_diff, size_diff_pct);
            println!("  ✅ 0x80行尾优化有效，适合有空白边缘的图像");
        } else if size_diff < 0 {
            println!("  CUPS优化增加: {} 字节", -size_diff);
            println!("  ℹ️ 该图像不适合0x80优化（无明显空白边缘）");
        } else {
            println!("  两种压缩方式大小相同");
        }
        
        if args.verbose {
            println!("\n💡 说明:");
            println!("  - 标准PWG：完全符合PWG Raster规范");
            println!("  - CUPS优化：使用0x80清除行尾空白，兼容性可能受限");
        }
    }
    
    Ok(())
}

fn main() {
    let args = Args::parse();
    
    if let Err(e) = process_png_to_pwg(&args) {
        if !args.quiet {
            eprintln!("\n❌ 转换失败: {}", e);
            
            // 提供有用的建议
            match e {
                Png2PwgError::IoError(ref io_err) => {
                    match io_err.kind() {
                        std::io::ErrorKind::NotFound => {
                            eprintln!("💡 建议: 请检查文件路径是否正确");
                        }
                        std::io::ErrorKind::PermissionDenied => {
                            eprintln!("💡 建议: 请检查文件权限");
                        }
                        _ => {}
                    }
                }
                Png2PwgError::UnsupportedFormat(_) => {
                    eprintln!("💡 建议: 目前支持的格式包括:");
                    eprintln!("  - 灰度图 (1/2/4/8/16位)");
                    eprintln!("  - RGB图 (8/16位)");
                    eprintln!("  - 索引色图 (1/2/4/8位)");
                    eprintln!("  - 带Alpha通道的图像会自动去除透明通道");
                }
                Png2PwgError::OutputExists(_) => {
                    eprintln!("💡 建议: 使用 --force 参数覆盖已存在的文件");
                }
                _ => {}
            }
        }
        
        std::process::exit(1);
    }
}