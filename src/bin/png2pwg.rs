extern crate png;
extern crate pwgraster;

use std::io::{BufReader, BufWriter};
use std::path::Path;

use pwgraster::{write_pwg_page_with_stats, EncodeParams, CompressionMode, HeaderTemplate};

fn expand_gray_subbyte_to_u8(src: &[u8], width: usize, height: usize, bits: u8) -> Vec<u8> {
    let mut out = Vec::with_capacity(width * height);
    let in_row_bytes = (width * bits as usize + 7) / 8;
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
    let in_row_bytes = (width * bits as usize + 7) / 8;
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

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 2 {
        eprintln!("Usage: {} <input.png> [template.pwg]", args[0]);
        eprintln!("  input.png    - PNG file to convert");
        eprintln!("  template.pwg - Optional PWG file to copy header settings from");
        std::process::exit(1);
    }
    
    let f = &args[1];
    let template_file = args.get(2);
    
    // Load template header if provided
    let header_template = if let Some(template_path) = template_file {
        println!("Loading header template from: {}", template_path);
        match HeaderTemplate::from_file(template_path) {
            Ok(template) => {
                println!("  ✅ Template header loaded successfully");
                Some(template)
            },
            Err(e) => {
                eprintln!("  ❌ Failed to load template header: {:?}", e);
                eprintln!("  Continuing without template...");
                None
            }
        }
    } else {
        None
    };
    
    let _outpath = Path::new(&f).with_extension("pwg");

    let infile = std::fs::File::open(&f).expect("Failed to open input");
    let infile = BufReader::new(infile);

    let decoder = png::Decoder::new(infile);
    let (info, mut reader) = decoder.read_info().expect("PNG read_info failed");

    let width = info.width as u32;
    let height = info.height as u32;

    let mut buf = vec![0u8; info.buffer_size()];
    reader.next_frame(&mut buf).expect("PNG decode failed");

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
            let palette = reader.info().palette.as_ref().expect("Indexed PNG without palette");
            let mut out = Vec::with_capacity((width * height * 3) as usize);
            for idx in buf.iter() {
                let i = *idx as usize * 3;
                out.extend_from_slice(&palette[i..i + 3]);
            }
            (out, 3u32, 19u32, 8u32)
        }
        (png::ColorType::Indexed, png::BitDepth::Four) => {
            let indices = expand_indices_subbyte_to_u8(&buf, width as usize, height as usize, 4);
            let palette = reader.info().palette.as_ref().expect("Indexed PNG without palette");
            let mut out = Vec::with_capacity(indices.len() * 3);
            for idx in indices { let i = idx as usize * 3; out.extend_from_slice(&palette[i..i+3]); }
            (out, 3u32, 19u32, 8u32)
        }
        (png::ColorType::Indexed, png::BitDepth::Two) => {
            let indices = expand_indices_subbyte_to_u8(&buf, width as usize, height as usize, 2);
            let palette = reader.info().palette.as_ref().expect("Indexed PNG without palette");
            let mut out = Vec::with_capacity(indices.len() * 3);
            for idx in indices { let i = idx as usize * 3; out.extend_from_slice(&palette[i..i+3]); }
            (out, 3u32, 19u32, 8u32)
        }
        (png::ColorType::Indexed, png::BitDepth::One) => {
            let indices = expand_indices_subbyte_to_u8(&buf, width as usize, height as usize, 1);
            let palette = reader.info().palette.as_ref().expect("Indexed PNG without palette");
            let mut out = Vec::with_capacity(indices.len() * 3);
            for idx in indices { let i = idx as usize * 3; out.extend_from_slice(&palette[i..i+3]); }
            (out, 3u32, 19u32, 8u32)
        }
        (ct, bd) => panic!("Unsupported color type/bit depth: {:?} {:?}", ct, bd),
    };

    let params = EncodeParams {
        width,
        height,
        bits_per_color,
        num_colors,
        color_space,
        hw_res_dpi_x: 300,
        hw_res_dpi_y: 300,
        total_page_count: 1,
        header_template: header_template.clone(),
    };

    // Generate standard PWG and CUPS optimized version
    println!("\n📊 PWG压缩对比分析");
    println!("输入文件: {}", f);
    if template_file.is_some() {
        println!("模板文件: {}", template_file.unwrap());
    }
    println!("图像尺寸: {}x{} 像素", width, height);
    println!("颜色空间: {}", color_space);
    println!("原始大小: {} 字节\n", pixels.len());
    
    // Standard PWG (with line repeat)
    let outpath_std = Path::new(&f).with_extension("pwg");
    println!("生成标准PWG: {:?}", outpath_std);
    let outfile_std = std::fs::File::create(&outpath_std).expect("Failed to create standard PWG");
    let mut outfile_std = BufWriter::new(outfile_std);
    let stats_std = write_pwg_page_with_stats(&mut outfile_std, &params, &pixels, true, CompressionMode::StandardPWG)
        .expect("Failed to write standard PWG");
    
    println!("  压缩后大小: {} 字节", stats_std.compressed_size);
    println!("  压缩率: {:.1}%", stats_std.compression_ratio());
    println!("  唯一行数: {}/{}", stats_std.unique_lines, stats_std.total_lines);
    println!("  重复行数: {} ({:.1}%)\n", stats_std.repeated_lines, stats_std.repeat_ratio());
    
    // CUPS optimized PWG (with 0x80 end-of-line)
    let outpath_cups = Path::new(&f).with_extension("cups.pwg");
    println!("生成CUPS优化PWG: {:?}", outpath_cups);
    let outfile_cups = std::fs::File::create(&outpath_cups).expect("Failed to create CUPS PWG");
    let mut outfile_cups = BufWriter::new(outfile_cups);
    let stats_cups = write_pwg_page_with_stats(&mut outfile_cups, &params, &pixels, true, CompressionMode::CupsOptimized)
        .expect("Failed to write CUPS PWG");
    
    println!("  压缩后大小: {} 字节", stats_cups.compressed_size);
    println!("  压缩率: {:.1}%", stats_cups.compression_ratio());
    println!("  唯一行数: {}/{}", stats_cups.unique_lines, stats_cups.total_lines);
    println!("  重复行数: {} ({:.1}%)\n", stats_cups.repeated_lines, stats_cups.repeat_ratio());
    
    // Comparison
    let size_diff = stats_std.compressed_size as i32 - stats_cups.compressed_size as i32;
    let size_diff_pct = if stats_std.compressed_size > 0 {
        (size_diff as f32 / stats_std.compressed_size as f32) * 100.0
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
    
    println!("\n💡 说明:");
    println!("  - 标准PWG：完全符合PWG Raster规范");
    println!("  - CUPS优化：使用0x80清除行尾空白，兼容性可能受限");
}


