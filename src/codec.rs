//! PWG Raster编解码功能
//! 
//! 实现PWG格式的压缩和解压缩算法

use std::io::{self, Read, Write};
use byteorder::ReadBytesExt;
use crate::error::StreamError;

/// 将一段字节写为十六进制字符串（带空格分隔，最多写入max_bytes字节，超出以...结尾）
fn write_hex_sample<W: Write>(mut w: W, bytes: &[u8], max_bytes: usize) -> io::Result<()> {
    let show = bytes.len().min(max_bytes);
    for (i, b) in bytes[..show].iter().enumerate() {
        if i > 0 {
            write!(w, " ")?;
        }
        write!(w, "{:02X}", b)?;
    }
    if bytes.len() > show {
        write!(w, " ...")?;
    }
    Ok(())
}

/// 获取CUPS扩展的填充字节
/// 
/// 根据颜色空间返回合适的填充字节值
pub fn get_fill_byte(color_space: u32) -> u8 {
    match color_space {
        // sGray, Device Gray (Black) - use white
        18 | 3 => 255,
        // sRGB, Device RGB - use white
        19 | 1 => 255,
        // CMYK - use 0 (no ink)
        6 => 0,
        // DeviceN colors - default to 0
        48..=62 => 0,
        // Default to white for unknown color spaces
        _ => 255,
    }
}

/// Unpack a PWG page.
///
/// # Arguments
/// * `reader` - Source of compressed data
/// * `writer` - Destination for unpacked data
/// * `chunk_bytes` - Bytes per pixel chunk (1 for 1bpp, otherwise bpp/8)
/// * `bytes_per_line` - Bytes per line in unpacked data
/// * `height` - Number of lines in the image
pub fn unpack_page<R: Read, W: Write>(reader: &mut R,
                                      writer: &mut W,
                                      chunk_bytes: usize,
                                      bytes_per_line: usize,
                                      height: usize)
                                      -> Result<(), StreamError> {
    let mut pixel_buf = vec![0; chunk_bytes];
    let mut line_buf = vec![0; bytes_per_line];

    let mut lines_complete = 0;
    while lines_complete < height {
        let line_repeat_count = reader.read_u8()? as usize + 1;
        let mut line_bytes = 0;

        if lines_complete + line_repeat_count > height {
            return Err(StreamError::HeightOverflow);
        }

        while line_bytes < bytes_per_line {
            let count = reader.read_u8()?;
            if count < 128 {
                let repeat_count = count + 1;
                reader.read_exact(&mut pixel_buf)?;

                let repeat_length = pixel_buf.len() * repeat_count as usize;
                if (bytes_per_line - line_bytes) < repeat_length {
                    return Err(StreamError::LineOverflow);
                }

                for _ in 0..repeat_count {
                    line_buf[line_bytes..(pixel_buf.len() + line_bytes)].copy_from_slice(&pixel_buf[..]);
                    line_bytes += pixel_buf.len();
                }
            } else {
                // 257 - count = number of literal pixels
                let literal_pixels = (257 - count as u16) as usize;
                let byte_count = literal_pixels * pixel_buf.len();

                if (bytes_per_line - line_bytes) < byte_count {
                    return Err(StreamError::LineOverflow);
                }

                reader.read_exact(&mut line_buf[line_bytes..line_bytes + byte_count])?;
                line_bytes += byte_count;
            }
        }

        for _ in 0..line_repeat_count {
            writer.write_all(&line_buf)?;
        }
        lines_complete += line_repeat_count;
    }
    Ok(())
}

/// Unpack a PWG page with CUPS extensions (0x80 end-of-line marker)
pub fn unpack_page_cups<R: Read, W: Write>(reader: &mut R,
                                           writer: &mut W,
                                           chunk_bytes: usize,
                                           bytes_per_line: usize,
                                           height: usize,
                                           color_space: u32)
                                           -> Result<(), StreamError> {
    let mut pixel_buf = vec![0; chunk_bytes];
    let mut line_buf = vec![0; bytes_per_line];

    let mut lines_complete = 0;
    while lines_complete < height {
        let line_repeat_count = reader.read_u8()? as usize + 1;
        let mut line_bytes = 0;

        if lines_complete + line_repeat_count > height {
            return Err(StreamError::HeightOverflow);
        }

        while line_bytes < bytes_per_line {
            let count = reader.read_u8()?;
            if count == 128 {
                // CUPS extension: 0x80 means clear to end of line
                let fill_byte = get_fill_byte(color_space);
                let remaining = bytes_per_line - line_bytes;
                for i in 0..remaining {
                    line_buf[line_bytes + i] = fill_byte;
                }
                line_bytes = bytes_per_line;  // Done with this line
            } else if count < 128 {
                let repeat_count = count + 1;
                reader.read_exact(&mut pixel_buf)?;

                let repeat_length = pixel_buf.len() * repeat_count as usize;
                if (bytes_per_line - line_bytes) < repeat_length {
                    return Err(StreamError::LineOverflow);
                }

                for _ in 0..repeat_count {
                    line_buf[line_bytes..(pixel_buf.len() + line_bytes)].copy_from_slice(&pixel_buf[..]);
                    line_bytes += pixel_buf.len();
                }
            } else {
                // 257 - count = number of literal pixels
                let literal_pixels = (257 - count as u16) as usize;
                let byte_count = literal_pixels * pixel_buf.len();

                if (bytes_per_line - line_bytes) < byte_count {
                    return Err(StreamError::LineOverflow);
                }

                reader.read_exact(&mut line_buf[line_bytes..line_bytes + byte_count])?;
                line_bytes += byte_count;
            }
        }

        for _ in 0..line_repeat_count {
            writer.write_all(&line_buf)?;
        }
        lines_complete += line_repeat_count;
    }
    Ok(())
}

/// Unpack a PWG page with CUPS extensions and write a human-readable trace.
///
/// 该函数与 `unpack_page_cups` 解码逻辑一致，但会将解码过程逐行、逐token写入 `trace`。
/// - 行分组：记录行重复计数（line_repeat_count）以及影响到的行号范围
/// - token类型：RLE重复、字面量（literal）、以及CUPS 0x80 行尾清空优化
/// - 为避免输出过大，字面量样本仅展示前若干字节（默认32字节）
pub fn unpack_page_cups_trace<R: Read, W: Write, T: Write>(reader: &mut R,
                                                           writer: &mut W,
                                                           chunk_bytes: usize,
                                                           bytes_per_line: usize,
                                                           height: usize,
                                                           color_space: u32,
                                                           trace: &mut T)
                                                           -> Result<(), StreamError> {
    let mut pixel_buf = vec![0; chunk_bytes];
    let mut line_buf = vec![0; bytes_per_line];

    let mut lines_complete = 0usize;
    let mut current_line_index = 0usize;

    while lines_complete < height {
        let line_repeat_count = reader.read_u8()? as usize + 1;
        if lines_complete + line_repeat_count > height {
            return Err(StreamError::HeightOverflow);
        }
        let line_start = current_line_index;
        let line_end = current_line_index + line_repeat_count - 1;
        writeln!(trace, "line {}..{} (repeat={}):", line_start, line_end, line_repeat_count)?;

        let mut line_bytes = 0usize;
        while line_bytes < bytes_per_line {
            let count = reader.read_u8()?;
            if count == 128 {
                // CUPS extension: 0x80 means clear to end of line
                let fill_byte = get_fill_byte(color_space);
                let remaining = bytes_per_line - line_bytes;
                writeln!(trace, "  token: EOL 0x80 -> fill {} bytes with 0x{:02X}", remaining, fill_byte)?;
                for i in 0..remaining {
                    line_buf[line_bytes + i] = fill_byte;
                }
                line_bytes = bytes_per_line;
            } else if count < 128 {
                let repeat_count = count + 1;
                reader.read_exact(&mut pixel_buf)?;

                let repeat_length = pixel_buf.len() * repeat_count as usize;
                if (bytes_per_line - line_bytes) < repeat_length {
                    return Err(StreamError::LineOverflow);
                }

                write!(trace, "  token: RLE x{} value=[", repeat_count)?;
                write_hex_sample(&mut *trace, &pixel_buf, 32)?;
                writeln!(trace, "] bytes+={}", repeat_length)?;

                for _ in 0..repeat_count {
                    line_buf[line_bytes..(pixel_buf.len() + line_bytes)].copy_from_slice(&pixel_buf[..]);
                    line_bytes += pixel_buf.len();
                }
            } else {
                // 257 - count = number of literal pixels
                let literal_pixels = (257 - count as u16) as usize;
                let byte_count = literal_pixels * pixel_buf.len();

                if (bytes_per_line - line_bytes) < byte_count {
                    return Err(StreamError::LineOverflow);
                }

                let start = line_bytes;
                reader.read_exact(&mut line_buf[start..start + byte_count])?;
                write!(trace, "  token: LIT {} chunks ({} bytes) sample=[", literal_pixels, byte_count)?;
                write_hex_sample(&mut *trace, &line_buf[start..start + byte_count], 32)?;
                writeln!(trace, "]")?;
                line_bytes += byte_count;
            }
        }

        for _ in 0..line_repeat_count {
            writer.write_all(&line_buf)?;
        }
        lines_complete += line_repeat_count;
        current_line_index += line_repeat_count;
    }
    Ok(())
}

/// 压缩统计信息
#[derive(Debug, Clone)]
pub struct CompressionStats {
    /// 原始数据大小（字节）
    pub original_size: usize,
    /// 压缩后大小（字节）
    pub compressed_size: usize,
    /// 总行数
    pub total_lines: usize,
    /// 唯一行数（不重复的行）
    pub unique_lines: usize,
    /// 重复行数
    pub repeated_lines: usize,
}

impl CompressionStats {
    /// 计算压缩率（百分比）
    pub fn compression_ratio(&self) -> f32 {
        if self.original_size == 0 {
            0.0
        } else {
            (self.compressed_size as f32 / self.original_size as f32) * 100.0
        }
    }
    
    /// 计算行重复率（百分比）
    pub fn repeat_ratio(&self) -> f32 {
        if self.total_lines == 0 {
            0.0
        } else {
            (self.repeated_lines as f32 / self.total_lines as f32) * 100.0
        }
    }
}

/// 打包一行数据（标准PWG格式）
pub fn pack_line(line: &[u8], chunk_bytes: usize) -> Vec<u8> {
    // 预分配缓冲区，最坏情况下每个像素需要 1+chunk_bytes 字节
    let mut packed = Vec::with_capacity(line.len() + line.len() / chunk_bytes);
    let mut pos = 0;
    
    while pos < line.len() {
        // 查找重复的块
        let chunk = &line[pos..pos + chunk_bytes.min(line.len() - pos)];
        let mut repeat_count = 1;
        let mut next_pos = pos + chunk_bytes;
        
        while next_pos < line.len() && repeat_count < 128 {
            let next_chunk = &line[next_pos..next_pos + chunk_bytes.min(line.len() - next_pos)];
            if next_chunk == chunk {
                repeat_count += 1;
                next_pos += chunk_bytes;
            } else {
                break;
            }
        }
        
        if repeat_count > 1 {
            // 写入重复数据
            packed.push((repeat_count - 1) as u8);
            packed.extend_from_slice(chunk);
            pos = next_pos;
        } else {
            // 查找非重复序列
            let start_pos = pos;
            pos += chunk_bytes;
            
            while pos < line.len() && (pos - start_pos) < 128 * chunk_bytes {
                let chunk = &line[pos..pos + chunk_bytes.min(line.len() - pos)];
                let mut is_repeat = false;
                
                // 检查下一个chunk是否与当前chunk相同（检测重复的开始）
                if pos + chunk_bytes < line.len() {
                    let next_start = pos + chunk_bytes;
                    let next_end = (next_start + chunk_bytes).min(line.len());
                    let next_chunk = &line[next_start..next_end];
                    
                    // 只有当下一个chunk大小相同时才比较
                    if next_end - next_start == chunk_bytes && chunk == next_chunk {
                        is_repeat = true;
                    }
                }
                
                if is_repeat {
                    break;
                }
                pos += chunk_bytes;
            }
            
            // 写入字面数据
            let literal_bytes = pos - start_pos;
            let literal_chunks = literal_bytes / chunk_bytes;
            packed.push((257 - literal_chunks) as u8);
            packed.extend_from_slice(&line[start_pos..pos]);
        }
    }
    
    packed
}

/// 打包一行数据（CUPS优化格式，支持0x80行尾标记）
pub fn pack_line_with_eol(line: &[u8], chunk_bytes: usize, bytes_per_pixel: usize, color_space: u32) -> Vec<u8> {
    // 确保行长度是像素的整数倍
    if line.len() % bytes_per_pixel != 0 {
        // 如果不对齐，直接使用标准打包，不进行0x80优化
        return pack_line(line, chunk_bytes);
    }
    
    let fill_value = get_fill_byte(color_space);
    
    // 创建填充像素的模式（所有字节都是fill_value）
    let fill_pixel: Vec<u8> = vec![fill_value; bytes_per_pixel];
    
    // 按像素从后向前检查，找出有多少完整的尾部填充像素
    let total_pixels = line.len() / bytes_per_pixel;
    let mut trailing_fill_pixels = 0;
    
    for pixel_idx in (0..total_pixels).rev() {
        let pixel_start = pixel_idx * bytes_per_pixel;
        let pixel_end = pixel_start + bytes_per_pixel;
        let pixel = &line[pixel_start..pixel_end];
        
        // 检查整个像素是否都是填充值
        if pixel == fill_pixel {
            trailing_fill_pixels += 1;
        } else {
            break;
        }
    }
    
    // 至少需要2个填充像素才值得使用0x80优化
    let min_fill_pixels = 2;
    
    if trailing_fill_pixels >= min_fill_pixels {
        // 使用0x80优化：只压缩非填充部分
        let non_fill_pixels = total_pixels - trailing_fill_pixels;
        let effective_len = non_fill_pixels * bytes_per_pixel;
        
        // 确保effective_len按chunk_bytes对齐
        let aligned_len = (effective_len / chunk_bytes) * chunk_bytes;
        
        let mut packed = pack_line(&line[..aligned_len], chunk_bytes);
        packed.push(0x80); // End-of-line marker
        packed
    } else {
        // 使用标准打包
        pack_line(line, chunk_bytes)
    }
}

/// 从缓冲区打包PWG页面（标准格式）
pub fn pack_page_from_buf<W: Write>(writer: &mut W,
                                pixels: &[u8],
                                chunk_bytes: usize,
                                bytes_per_line: usize,
                                height: usize) -> Result<(), StreamError> {
    if pixels.len() != bytes_per_line * height {
        return Err(StreamError::IO(io::Error::new(io::ErrorKind::InvalidInput, "pixels buffer size mismatch")));
    }
    
    let mut row = 0;
    while row < height {
        let start = row * bytes_per_line;
        let end = start + bytes_per_line;
        let current_line = &pixels[start..end];
        
        // 查找重复的行
        let mut repeat_count = 1;
        while repeat_count < 256 && row + repeat_count < height {
            let next_start = (row + repeat_count) * bytes_per_line;
            let next_end = next_start + bytes_per_line;
            if &pixels[next_start..next_end] == current_line {
                repeat_count += 1;
            } else {
                break;
            }
        }
        
        // 写入行重复计数
        writer.write_all(&[(repeat_count - 1) as u8])?;
        
        // 打包并写入行数据
        let packed_line = pack_line(current_line, chunk_bytes);
        writer.write_all(&packed_line)?;
        
        row += repeat_count;
    }
    
    Ok(())
}

/// 从缓冲区打包PWG页面并返回统计信息（标准格式）
pub fn pack_page_with_stats<W: Write>(writer: &mut W,
                                      pixels: &[u8],
                                      chunk_bytes: usize,
                                      bytes_per_line: usize,
                                      height: usize) -> Result<CompressionStats, StreamError> {
    if pixels.len() != bytes_per_line * height {
        return Err(StreamError::IO(io::Error::new(io::ErrorKind::InvalidInput, "pixels buffer size mismatch")));
    }
    
    let mut stats = CompressionStats {
        original_size: pixels.len(),
        compressed_size: 0,
        total_lines: height,
        unique_lines: 0,
        repeated_lines: 0,
    };
    
    // 预分配压缩数据缓冲区，估计压缩率为50%
    let mut compressed_data = Vec::with_capacity(pixels.len() / 2);
    
    let mut row = 0;
    while row < height {
        let start = row * bytes_per_line;
        let end = start + bytes_per_line;
        let current_line = &pixels[start..end];
        
        // 查找重复的行
        let mut repeat_count = 1;
        while repeat_count < 256 && row + repeat_count < height {
            let next_start = (row + repeat_count) * bytes_per_line;
            let next_end = next_start + bytes_per_line;
            if &pixels[next_start..next_end] == current_line {
                repeat_count += 1;
            } else {
                break;
            }
        }
        
        // 更新统计
        stats.unique_lines += 1;
        if repeat_count > 1 {
            stats.repeated_lines += repeat_count - 1;
        }
        
        // 写入行重复计数
        compressed_data.push((repeat_count - 1) as u8);
        
        // 打包行数据
        let packed_line = pack_line(current_line, chunk_bytes);
        compressed_data.extend_from_slice(&packed_line);
        
        row += repeat_count;
    }
    
    stats.compressed_size = compressed_data.len();
    writer.write_all(&compressed_data)?;
    
    Ok(stats)
}

/// 从缓冲区打包PWG页面（CUPS优化格式）
pub fn pack_page_cups_optimized<W: Write>(writer: &mut W,
                                          pixels: &[u8],
                                          chunk_bytes: usize,
                                          bytes_per_line: usize,
                                          height: usize,
                                          color_space: u32) -> Result<CompressionStats, StreamError> {
    if pixels.len() != bytes_per_line * height {
        return Err(StreamError::IO(io::Error::new(io::ErrorKind::InvalidInput, "pixels buffer size mismatch")));
    }
    
    let mut stats = CompressionStats {
        original_size: pixels.len(),
        compressed_size: 0,
        total_lines: height,
        unique_lines: 0,
        repeated_lines: 0,
    };
    
    // 预分配压缩数据缓冲区，CUPS模式可能需要更多空间（0x80标记）
    let mut compressed_data = Vec::with_capacity(pixels.len() / 2 + height);
    
    // 计算每像素字节数
    let bytes_per_pixel = match color_space {
        18 | 3 => 1, // Grayscale
        19 | 1 => 3, // RGB
        6 => 4,      // CMYK
        _ => chunk_bytes,
    };
    
    let mut row = 0;
    while row < height {
        let start = row * bytes_per_line;
        let end = start + bytes_per_line;
        let current_line = &pixels[start..end];
        
        // 查找重复的行
        let mut repeat_count = 1;
        while repeat_count < 256 && row + repeat_count < height {
            let next_start = (row + repeat_count) * bytes_per_line;
            let next_end = next_start + bytes_per_line;
            if &pixels[next_start..next_end] == current_line {
                repeat_count += 1;
            } else {
                break;
            }
        }
        
        // 更新统计
        stats.unique_lines += 1;
        if repeat_count > 1 {
            stats.repeated_lines += repeat_count - 1;
        }
        
        // 写入行重复计数
        compressed_data.push((repeat_count - 1) as u8);
        
        // 打包行数据（使用CUPS优化）
        let packed_line = pack_line_with_eol(current_line, chunk_bytes, bytes_per_pixel, color_space);
        compressed_data.extend_from_slice(&packed_line);
        
        row += repeat_count;
    }
    
    stats.compressed_size = compressed_data.len();
    writer.write_all(&compressed_data)?;
    
    Ok(stats)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_unpack() {
        // 创建一个简单的压缩数据测试
        let compressed = vec![
            0u8,                    // line repeat (1 line)
            1,                      // 2 pixel repeat
            0xaa, 0xbb, 0xcc,       // Pixel data (RGB)
            255,                    // (257-255=2) 2 pixels literal
            0x1, 0x2, 0x3,          // 第一个像素
            0x4, 0x5, 0x6,          // 第二个像素
        ];
        let mut reader = &compressed[..];
        let mut out = Vec::new();
        // 解压4个像素（2个重复 + 2个字面）
        unpack_page(&mut reader, &mut out, 3, 4 * 3, 1).unwrap();
        assert_eq!(out.len(), 4 * 3);
        // 验证前两个重复像素
        assert_eq!(&out[0..6], &[0xaa, 0xbb, 0xcc, 0xaa, 0xbb, 0xcc]);
        // 验证后两个字面像素
        assert_eq!(&out[6..12], &[0x1, 0x2, 0x3, 0x4, 0x5, 0x6]);
    }

    #[test]
    fn test_line_overflow() {
        let compressed = vec![
            0u8,                    // line repeat
            47,                     // 48 pixel repeat (full line + overflow)
            0xaa, 0xbb, 0xcc,       // Pixel data
        ];
        let mut reader = &compressed[..];
        let mut out = Vec::new();
        let res = unpack_page(&mut reader, &mut out, 3, 47 * 3, 1);
        assert!(matches!(res.unwrap_err(), StreamError::LineOverflow));
    }

    #[test]
    fn test_height_overflow() {
        let compressed = vec![
            1u8,                    // line repeat (2 lines when height is 1)
            0,                      // 1 pixel repeat
            0xaa, 0xbb, 0xcc,       // Pixel data
        ];
        let mut reader = &compressed[..];
        let mut out = Vec::new();
        let res = unpack_page(&mut reader, &mut out, 3, 3, 1);
        assert!(matches!(res.unwrap_err(), StreamError::HeightOverflow));
    }
    
    #[test]
    fn test_pack_line_with_eol_single_fill_pixel() {
        // 测试单个填充像素（不应启用0x80）
        let line = vec![0xaa, 0xbb, 0xcc, 0xff, 0xff, 0xff]; // 两个RGB像素，最后一个是白色
        let packed = pack_line_with_eol(&line, 3, 3, 1); // RGB color space
        
        // 不应包含0x80，因为只有一个填充像素
        assert!(!packed.contains(&0x80));
    }
    
    #[test]
    fn test_pack_line_with_eol_multiple_fill_pixels() {
        // 测试多个填充像素（应启用0x80）
        let line = vec![0xaa, 0xbb, 0xcc, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff]; // 一个有色像素，两个白色
        let packed = pack_line_with_eol(&line, 3, 3, 1); // RGB color space
        
        // 应该包含0x80，因为有多个填充像素
        assert!(packed.contains(&0x80));
        // 打包后应该只包含第一个像素+0x80
        assert!(packed.len() < line.len());
    }
    
    #[test]
    fn test_pack_line_with_eol_all_fill() {
        // 测试全行填充（应该只输出0x80）
        let line = vec![0xff; 12]; // 4个RGB白色像素
        let packed = pack_line_with_eol(&line, 3, 3, 1); // RGB color space
        
        // 应该只有0x80
        assert_eq!(packed, vec![0x80]);
    }
    
    #[test]
    fn test_pack_line_with_eol_non_aligned() {
        // 测试非像素对齐的行（应该回退到标准pack_line）
        let line = vec![0xaa, 0xbb, 0xcc, 0xdd]; // 4字节，不是3的倍数
        let packed = pack_line_with_eol(&line, 1, 3, 1); // RGB，但行不对齐
        
        // 不应包含0x80，因为行不对齐
        assert!(!packed.contains(&0x80));
    }
    
    #[test]
    fn test_pack_line_with_eol_grayscale() {
        // 测试灰度图像（单字节像素）
        let line = vec![0x00, 0x00, 0xff, 0xff]; // 2个黑色，2个白色像素
        let packed = pack_line_with_eol(&line, 1, 1, 18); // Grayscale color space
        
        // 应该包含0x80，因为有2个白色填充像素
        assert!(packed.contains(&0x80));
        assert!(packed.len() < line.len());
    }
    
    #[test]
    fn test_pack_line_with_eol_cmyk() {
        // 测试CMYK图像（4字节像素）
        let line = vec![0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]; // 2个黑色CMYK像素
        let packed = pack_line_with_eol(&line, 4, 4, 6); // CMYK color space
        
        // 应该包含0x80
        assert!(packed.contains(&0x80));
    }
}