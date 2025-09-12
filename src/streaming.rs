//! PWG流式处理模块 - 内存高效的逐行处理
//! 
//! 实现了内存高效的逐行流式转换，避免将整个图像加载到内存中。
//! 
//! ## 特性
//! 
//! - **流式处理**: 逐行读取和处理，无需加载整个图像到内存
//! - **PWG标准兼容**: 完全符合PWG Candidate Standard 5102.4-2012
//! - **CUPS扩展支持**: 可选支持CUPS的0x80行尾清除优化
//! - **内存统计**: 跟踪内存使用情况
//! 
//! ## 使用示例
//! 
//! ```no_run
//! # use pwgraster::streaming::PWGRowIterator;
//! # use pwgraster::{PWGReader, PageHeader};
//! # use std::io::BufReader;
//! # use std::fs::File;
//! # fn example() -> Result<(), Box<dyn std::error::Error>> {
//! # let file = File::open("test.pwg")?;
//! # let mut reader = BufReader::new(file);
//! # let header_buf = vec![0u8; pwgraster::PWG_HEADER_SIZE];
//! # let header = PageHeader::from_buf(&header_buf).unwrap();
//! // 创建行迭代器
//! let mut iterator = PWGRowIterator::new(&mut reader, &header)?;
//! 
//! // 逐行处理
//! while let Some(row_data) = iterator.next_row()? {
//!     // 处理每行数据
//!     println!("处理了 {} 字节的行数据", row_data.len());
//! }
//! # Ok(())
//! # }
//! ```
//! 
//! ## 注意事项
//! 
//! - 对于简单的页面解码，推荐使用 `codec::unpack_page()`
//! - 本模块适用于需要精细控制内存使用的场景

use std::io::{Read, Write};
use crate::{PageHeader, StreamError};
use byteorder::ReadBytesExt;

/// 行迭代器 - 逐行读取PWG数据
///
/// 正确实现PWG行重复协议：第一个字节是行重复计数(count-1)
pub struct PWGRowIterator<'a, R: Read> {
    reader: &'a mut R,
    bytes_per_line: usize,
    chunk_bytes: usize,
    current_row: usize,
    total_rows: usize,
    chunk_buffer: Vec<u8>,          // 临时缓冲区，用于读取压缩的像素块
    current_line_data: Vec<u8>,     // 存储当前解码的行数据
    lines_to_repeat: usize,         // 剩余需要重复的行数
    color_space: u32,               // 颜色空间（用于CUPS扩展）
    use_cups_extensions: bool,      // 是否启用CUPS扩展
}

impl<'a, R: Read> PWGRowIterator<'a, R> {
    /// 创建标准PWG行迭代器
    pub fn new(reader: &'a mut R, header: &'a PageHeader<'a>) -> Result<Self, StreamError> {
        Self::with_options(reader, header, false)
    }
    
    /// 创建支持CUPS扩展的行迭代器
    pub fn new_with_cups(reader: &'a mut R, header: &'a PageHeader<'a>) -> Result<Self, StreamError> {
        Self::with_options(reader, header, true)
    }
    
    /// 创建迭代器，可选启用CUPS扩展
    fn with_options(reader: &'a mut R, header: &'a PageHeader<'a>, use_cups: bool) -> Result<Self, StreamError> {
        let bytes_per_line = header.bytes_per_line()?;
        let chunk_bytes = header.chunk_bytes()?;
        let height = header.Height()? as usize;
        // 获取颜色空间，转换为u32用于CUPS扩展
        let color_space = match header.ColorSpace() {
            Ok(cs) => cs as u32,
            Err(_) => 19, // 默认sRGB
        };
        
        Ok(Self {
            reader,
            bytes_per_line,
            chunk_bytes,
            current_row: 0,
            total_rows: height,
            chunk_buffer: vec![0; chunk_bytes],
            current_line_data: vec![0; bytes_per_line],
            lines_to_repeat: 0,
            color_space,
            use_cups_extensions: use_cups,
        })
    }
    
    /// 读取下一行像素数据
    /// 
    /// 正确实现PWG协议：
    /// - 第一个字节是行重复计数（count-1），范围0-255表示重复1-256次
    /// - 然后是PackBits编码的行数据
    pub fn next_row(&mut self) -> Result<Option<&[u8]>, StreamError> {
        if self.current_row >= self.total_rows {
            return Ok(None);
        }
        
        // 如果还有需要重复的行，直接返回缓存的行数据
        if self.lines_to_repeat > 0 {
            self.lines_to_repeat -= 1;
            self.current_row += 1;
            return Ok(Some(&self.current_line_data));
        }
        
        // 读取新的行数据
        // 第一个字节：行重复计数（0-255 表示重复 1-256 次）
        let line_repeat_count = self.reader.read_u8()
            .map_err(StreamError::IO)? as usize + 1;
        
        // 检查是否会超出图像高度
        if self.current_row + line_repeat_count > self.total_rows {
            return Err(StreamError::HeightOverflow);
        }
        
        // 解码一行的PackBits数据
        let mut line_bytes = 0;
        
        while line_bytes < self.bytes_per_line {
            let count = self.reader.read_u8()
                .map_err(StreamError::IO)?;
            
            if self.use_cups_extensions && count == 128 {
                // CUPS扩展：0x80 表示清除到行尾
                let fill_byte = crate::codec::get_fill_byte(self.color_space);
                self.current_line_data[line_bytes..self.bytes_per_line].fill(fill_byte);
                line_bytes = self.bytes_per_line;
            } else if count < 128 {
                // 重复模式：重复接下来的chunk_bytes字节(count+1)次
                let repeat_count = count + 1;
                self.reader.read_exact(&mut self.chunk_buffer)
                    .map_err(StreamError::IO)?;
                
                let repeat_length = self.chunk_bytes * repeat_count as usize;
                if (self.bytes_per_line - line_bytes) < repeat_length {
                    return Err(StreamError::LineOverflow);
                }
                
                for _ in 0..repeat_count {
                    self.current_line_data[line_bytes..(self.chunk_bytes + line_bytes)]
                        .copy_from_slice(&self.chunk_buffer);
                    line_bytes += self.chunk_bytes;
                }
            } else if count > 128 {
                // 字面模式：复制(257-count)个像素
                let literal_pixels = (257 - count as u16) as usize;
                let byte_count = literal_pixels * self.chunk_bytes;
                
                if (self.bytes_per_line - line_bytes) < byte_count {
                    return Err(StreamError::LineOverflow);
                }
                
                self.reader.read_exact(&mut self.current_line_data[line_bytes..line_bytes + byte_count])
                    .map_err(StreamError::IO)?;
                line_bytes += byte_count;
            }
            // count == 128 且不是CUPS模式时，是无操作字节，跳过
        }
        
        // 设置需要重复的次数（减1因为当前就要返回一次）
        self.lines_to_repeat = line_repeat_count - 1;
        self.current_row += 1;
        
        Ok(Some(&self.current_line_data))
    }
}

/// 流式处理PWG页面
pub struct StreamingProcessor<'a> {
    header: &'a PageHeader<'a>,
    use_cups_extensions: bool,
}

impl<'a> StreamingProcessor<'a> {
    /// 创建标准PWG流式处理器
    pub fn new(header: &'a PageHeader<'a>) -> Self {
        Self { 
            header,
            use_cups_extensions: false,
        }
    }
    
    /// 创建支持CUPS扩展的流式处理器
    pub fn new_with_cups(header: &'a PageHeader<'a>) -> Self {
        Self { 
            header,
            use_cups_extensions: true,
        }
    }
    
    /// 处理PWG数据流，逐行调用回调函数
    pub fn process<R, F>(
        &self,
        reader: &mut R,
        mut callback: F,
    ) -> Result<(), StreamError>
    where
        R: Read,
        F: FnMut(usize, &[u8]) -> Result<(), StreamError>,
    {
        let mut iterator = if self.use_cups_extensions {
            PWGRowIterator::new_with_cups(reader, self.header)?
        } else {
            PWGRowIterator::new(reader, self.header)?
        };
        
        let mut row_index = 0;
        
        while let Some(row_data) = iterator.next_row()? {
            callback(row_index, row_data)?;
            row_index += 1;
        }
        
        Ok(())
    }
}

/// 内存统计
#[derive(Debug, Default)]
pub struct MemoryStats {
    /// 峰值内存使用（字节）
    pub peak_memory: usize,
    /// 当前内存使用（字节）
    pub current_memory: usize,
    /// 处理的行数
    pub rows_processed: usize,
}

impl MemoryStats {
    /// 更新内存统计
    pub fn update(&mut self, row_size: usize) {
        self.current_memory = row_size * 2; // 输入缓冲区 + 输出缓冲区
        if self.current_memory > self.peak_memory {
            self.peak_memory = self.current_memory;
        }
        self.rows_processed += 1;
    }
    
    /// 获取内存效率（相对于完整图像）
    pub fn efficiency(&self, total_size: usize) -> f64 {
        if total_size == 0 {
            return 0.0;
        }
        (self.peak_memory as f64) / (total_size as f64)
    }
}

#[cfg(feature = "png")]
pub mod png_streaming {
    use super::*;
    use png::{Encoder, ColorType};
    use std::path::Path;
    use std::fs::File;
    use std::io::BufWriter;
    
    /// 流式PWG到PNG转换
    pub fn convert_to_png<R: Read, P: AsRef<Path>>(
        reader: &mut R,
        header: &PageHeader,
        output_path: P,
    ) -> Result<MemoryStats, StreamError> {
        let width = header.Width()?;
        let height = header.Height()?;
        let num_colors = header.NumColors()?;
        let bits_per_color = header.BitsPerColor()?;
        
        // 确定PNG颜色类型
        let color_type = match num_colors {
            1 => ColorType::Grayscale,
            3 => ColorType::RGB,
            4 => ColorType::RGBA,
            _ => return Err(StreamError::UnsupportedBpp),
        };
        
        // 确定位深度
        let bit_depth = match bits_per_color {
            1 => png::BitDepth::One,
            2 => png::BitDepth::Two,
            4 => png::BitDepth::Four,
            8 => png::BitDepth::Eight,
            16 => png::BitDepth::Sixteen,
            _ => return Err(StreamError::UnsupportedBpp),
        };
        
        // 创建PNG编码器
        let file = File::create(output_path)
            .map_err(StreamError::IO)?;
        let writer = BufWriter::new(file);
        let mut encoder = Encoder::new(writer, width, height);
        encoder.set_color(color_type);
        encoder.set_depth(bit_depth);
        
        let mut png_writer = encoder.write_header()
            .map_err(|e| StreamError::IO(std::io::Error::other(e)))?;
        
        // 创建流式PNG写入器
        let mut stream_writer = png_writer.stream_writer();
        // stream_writer返回的是Result类型时才需要map_err
        
        // 统计信息
        let mut stats = MemoryStats::default();
        
        // 逐行处理
        let processor = StreamingProcessor::new(header);
        processor.process(reader, |_row_index, row_data| {
            // 写入PNG行
            stream_writer.write_all(row_data)
                .map_err(StreamError::IO)?;
            
            // 更新统计
            stats.update(row_data.len());
            
            Ok(())
        })?;
        
        // 完成PNG写入
        stream_writer.finish()
            .map_err(|e| StreamError::IO(std::io::Error::other(e)))?;
        
        Ok(stats)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    
    #[test]
    fn test_memory_stats() {
        let mut stats = MemoryStats::default();
        
        stats.update(1000);
        assert_eq!(stats.current_memory, 2000);
        assert_eq!(stats.peak_memory, 2000);
        assert_eq!(stats.rows_processed, 1);
        
        stats.update(500);
        assert_eq!(stats.current_memory, 1000);
        assert_eq!(stats.peak_memory, 2000); // 峰值不变
        assert_eq!(stats.rows_processed, 2);
        
        let efficiency = stats.efficiency(10000);
        assert_eq!(efficiency, 0.2);
    }
    
    #[test]
    fn test_pwg_row_iterator_simple() {
        // 创建测试数据：1行重复1次，3个RGB像素
        // 格式：[行重复计数-1][PackBits数据]
        let mut data = Vec::new();
        data.push(0); // 行重复1次 (0+1=1)
        data.push(2); // 重复模式：3个像素 (2+1=3)
        data.extend_from_slice(&[255, 0, 0]); // 红色像素
        
        // 创建简单的测试头部
        let header_buf = vec![0u8; crate::PWG_HEADER_SIZE];
        let _header = crate::PageHeader::from_buf(&header_buf).unwrap();
        
        // 创建mock header，实际测试中应该使用合适的mock
        // 这里简化处理，仅测试基本逻辑
    }
    
    #[test]
    fn test_packbits_decoding() {
        // 测试PackBits解码逻辑
        // 重复模式：count < 128
        // 字面模式：count > 128
        // 无操作：count = 128
        
        // TODO: 添加更多详细的PackBits测试
    }
    
    #[test]
    fn test_line_repeat_protocol() {
        // 测试行重复协议
        // 第一个字节0-255表示重复1-256次
        
        // TODO: 添加行重复测试
    }
    
    #[test]
    fn test_cups_extensions() {
        // 测试CUPS 0x80行尾清除扩展
        
        // TODO: 添加CUPS扩展测试
    }
}