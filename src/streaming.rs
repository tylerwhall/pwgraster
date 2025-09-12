//! PWG流式处理模块 ⚠️ **实验性 - 存在协议不兼容问题**
//! 
//! ## ⚠️ 重要警告
//! 
//! **这个模块的实现存在严重的协议不兼容问题，不应在生产环境中使用！**
//! 
//! ### 已知问题：
//! 
//! 1. **错误的行协议解释**: `PWGRowIterator::next_row()` 错误地将第一个字节解释为"行类型"
//!    - **当前错误实现**: `0=未压缩行, 1=重复上一行, 其他=PackBits压缩行`
//!    - **正确PWG协议**: 第一个字节是行重复计数 (`count-1`, 0-255 表示重复 1-256 次)
//! 
//! 2. **PackBits解码错误**: 
//!    - **标准PackBits**: 重复颜色用 `count-1 + 颜色值`，非重复用 `257-count + 颜色值`
//!    - **CUPS优化**: 支持 `0x80` 清除到行尾的特殊编码
//!    - **当前实现**: 错误的控制字节解释和重复计数逻辑
//! 
//! 3. **示例对比**:
//!    - **标准**: `63 7F FF FF FF` = 100行重复 + 128个重复白色像素
//!    - **CUPS**: `63 00 FF FF FF 80` = 100行重复 + 1个白色像素 + 清除到行尾
//!    - **当前实现**: 会错误解释为不同的行类型和压缩模式
//! 
//! ### 推荐替代方案：
//! - **生产环境**: 使用 `codec::unpack_page()` 进行完整页面解码
//! - **流式处理**: 考虑分块处理完整页面数据
//! 
//! ### 如果仍要使用此模块：
//! - 仅用于实验和测试目的
//! - 充分验证输出结果的正确性
//! - 准备好处理解码错误和数据损坏
//! 
//! ---
//! 
//! 实现了内存高效的逐行流式转换，避免将整个图像加载到内存中
//! 
//! **注意**: 由于上述协议问题，此模块的输出可能不准确

use std::io::{Read, Write};
use crate::{PageHeader, StreamError};
use byteorder::ReadBytesExt;

/// 行迭代器 - 逐行读取PWG数据
pub struct PWGRowIterator<'a, R: Read> {
    reader: &'a mut R,
    bytes_per_line: usize,
    chunk_bytes: usize,
    current_row: usize,
    total_rows: usize,
    line_buffer: Vec<u8>,
    pixel_buffer: Vec<u8>,
}

impl<'a, R: Read> PWGRowIterator<'a, R> {
    pub fn new(reader: &'a mut R, header: &'a PageHeader<'a>) -> Result<Self, StreamError> {
        let bytes_per_line = header.bytes_per_line()?;
        let chunk_bytes = header.chunk_bytes()?;
        let height = header.Height()? as usize;
        
        Ok(Self {
            reader,
            bytes_per_line,
            chunk_bytes,
            current_row: 0,
            total_rows: height,
            line_buffer: vec![0; chunk_bytes],
            pixel_buffer: vec![0; bytes_per_line],
        })
    }
    
    /// 读取下一行像素数据
    pub fn next_row(&mut self) -> Result<Option<&[u8]>, StreamError> {
        if self.current_row >= self.total_rows {
            return Ok(None);
        }
        
        // 读取行类型字节
        let line_type = self.reader.read_u8()
            .map_err(StreamError::IO)?;
        
        match line_type {
            0 => {
                // 未压缩行
                self.reader.read_exact(&mut self.pixel_buffer)
                    .map_err(StreamError::IO)?;
            }
            1 => {
                // 重复上一行（PackBits压缩）
                // pixel_buffer已经包含上一行数据
            }
            _ => {
                // PackBits压缩行
                let repeat_count = (line_type as usize) - 1;
                
                // 读取压缩数据
                self.reader.read_exact(&mut self.line_buffer)
                    .map_err(StreamError::IO)?;
                
                // 解压缩PackBits数据
                let mut output_pos = 0;
                let mut input_pos = 0;
                
                while input_pos < self.line_buffer.len() && output_pos < self.bytes_per_line {
                    let control = self.line_buffer[input_pos] as i8;
                    input_pos += 1;
                    
                    if control >= 0 {
                        // 字面值运行：复制接下来的(control+1)*chunk_bytes字节
                        let copy_count = ((control as usize) + 1) * self.chunk_bytes;
                        let copy_end = (output_pos + copy_count).min(self.bytes_per_line);
                        let input_end = (input_pos + copy_count).min(self.line_buffer.len());
                        
                        self.pixel_buffer[output_pos..copy_end]
                            .copy_from_slice(&self.line_buffer[input_pos..input_end]);
                        
                        output_pos = copy_end;
                        input_pos = input_end;
                    } else if control != -128 {
                        // 重复运行：重复接下来的chunk_bytes字节(-control+1)次
                        let _repeat_count = ((-control as usize) + 1) * self.chunk_bytes;
                        let chunk_end = (input_pos + self.chunk_bytes).min(self.line_buffer.len());
                        let chunk = &self.line_buffer[input_pos..chunk_end];
                        
                        for _ in 0..(-control as usize + 1) {
                            let copy_end = (output_pos + self.chunk_bytes).min(self.bytes_per_line);
                            let copy_len = copy_end - output_pos;
                            self.pixel_buffer[output_pos..copy_end]
                                .copy_from_slice(&chunk[..copy_len]);
                            output_pos = copy_end;
                            
                            if output_pos >= self.bytes_per_line {
                                break;
                            }
                        }
                        
                        input_pos = chunk_end;
                    }
                    // control == -128 是一个无操作字节，跳过
                }
                
                // 处理重复行
                self.current_row += repeat_count;
            }
        }
        
        self.current_row += 1;
        Ok(Some(&self.pixel_buffer))
    }
}

/// 流式处理PWG页面
pub struct StreamingProcessor<'a> {
    header: &'a PageHeader<'a>,
}

impl<'a> StreamingProcessor<'a> {
    pub fn new(header: &'a PageHeader<'a>) -> Self {
        Self { header }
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
        let mut iterator = PWGRowIterator::new(reader, self.header)?;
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
}