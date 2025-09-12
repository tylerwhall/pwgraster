//! streaming.rs 模块的完整测试套件

use pwgraster::streaming::{PWGRowIterator, StreamingProcessor, MemoryStats};
use pwgraster::{PageHeader, StreamError, PWG_HEADER_SIZE};
use std::io::Cursor;

/// 创建测试用的PageHeader
fn create_test_header(width: u32, height: u32, bits_per_pixel: u32) -> Vec<u8> {
    let mut header = vec![0u8; PWG_HEADER_SIZE];
    
    // 设置PwgRaster标识 (偏移0x0000)
    header[0..8].copy_from_slice(b"PwgRaste");
    header[8] = b'r';
    
    // 设置宽度 (偏移 372-375)
    header[372..376].copy_from_slice(&width.to_be_bytes());
    
    // 设置高度 (偏移 376-379)  
    header[376..380].copy_from_slice(&height.to_be_bytes());
    
    // 设置BitsPerColor (偏移 384-387)
    let bits_per_color: u32 = if bits_per_pixel == 1 { 1 } else { 8 };
    header[384..388].copy_from_slice(&bits_per_color.to_be_bytes());
    
    // 设置BitsPerPixel (偏移 388-391)
    header[388..392].copy_from_slice(&bits_per_pixel.to_be_bytes());
    
    // 计算并设置BytesPerLine (偏移 392-395)
    let bytes_per_line = ((width * bits_per_pixel + 7) / 8) as u32;
    header[392..396].copy_from_slice(&bytes_per_line.to_be_bytes());
    
    // 设置ColorSpace为sRGB (19) (偏移 400-403)
    header[400..404].copy_from_slice(&19u32.to_be_bytes());
    
    // 设置NumColors (偏移 420-423)
    let num_colors = if bits_per_pixel == 1 { 1 } else { bits_per_pixel / 8 };
    header[420..424].copy_from_slice(&num_colors.to_be_bytes());
    
    header
}

#[cfg(test)]
mod protocol_tests {
    use super::*;
    
    #[test]
    fn test_pwg_line_repeat_single() {
        // 测试单行不重复（count=0，表示重复1次）
        let header_buf = create_test_header(3, 2, 24); // 3x2 RGB图像
        let header = PageHeader::from_buf(&header_buf).unwrap();
        
        // 创建测试数据：1行重复1次，3个RGB像素（9字节）
        let mut data = Vec::new();
        data.push(0); // 行重复1次 (0+1=1)
        
        // PackBits: 重复模式，3个红色像素
        data.push(2); // 重复3次 (2+1=3)
        data.extend_from_slice(&[255, 0, 0]); // 红色像素
        
        // 第二行：1行重复1次，3个蓝色像素
        data.push(0); // 行重复1次
        data.push(2); // 重复3次
        data.extend_from_slice(&[0, 0, 255]); // 蓝色像素
        
        let mut reader = Cursor::new(data);
        let mut iterator = PWGRowIterator::new(&mut reader, &header).unwrap();
        
        // 读取第一行
        let row1 = iterator.next_row().unwrap().unwrap();
        assert_eq!(row1.len(), 9);
        assert_eq!(&row1[0..3], &[255, 0, 0]); // 第一个像素
        assert_eq!(&row1[3..6], &[255, 0, 0]); // 第二个像素
        assert_eq!(&row1[6..9], &[255, 0, 0]); // 第三个像素
        
        // 读取第二行
        let row2 = iterator.next_row().unwrap().unwrap();
        assert_eq!(row2.len(), 9);
        assert_eq!(&row2[0..3], &[0, 0, 255]); // 蓝色像素
        
        // 确认没有更多行
        assert!(iterator.next_row().unwrap().is_none());
    }
    
    #[test]
    fn test_pwg_line_repeat_multiple() {
        // 测试多行重复（count=127，表示重复128次）
        let header_buf = create_test_header(2, 256, 24); // 2x256 RGB图像
        let header = PageHeader::from_buf(&header_buf).unwrap();
        
        let mut data = Vec::new();
        // 第一组：128行重复
        data.push(127); // 行重复128次 (127+1=128)
        data.push(1); // 重复2次 (1+1=2)
        data.extend_from_slice(&[255, 255, 255]); // 白色像素
        
        // 第二组：128行重复
        data.push(127); // 行重复128次
        data.push(1); // 重复2次
        data.extend_from_slice(&[0, 0, 0]); // 黑色像素
        
        let mut reader = Cursor::new(data);
        let mut iterator = PWGRowIterator::new(&mut reader, &header).unwrap();
        
        // 读取前128行（都应该是白色）
        for i in 0..128 {
            let row = iterator.next_row().unwrap().unwrap();
            assert_eq!(row.len(), 6, "Row {} length mismatch", i);
            assert_eq!(&row[0..3], &[255, 255, 255], "Row {} color mismatch", i);
            assert_eq!(&row[3..6], &[255, 255, 255], "Row {} color mismatch", i);
        }
        
        // 读取后128行（都应该是黑色）
        for i in 128..256 {
            let row = iterator.next_row().unwrap().unwrap();
            assert_eq!(row.len(), 6, "Row {} length mismatch", i);
            assert_eq!(&row[0..3], &[0, 0, 0], "Row {} color mismatch", i);
        }
        
        // 确认没有更多行
        assert!(iterator.next_row().unwrap().is_none());
    }
    
    #[test]
    fn test_pwg_line_repeat_max() {
        // 测试最大行重复（count=255，表示重复256次）
        let header_buf = create_test_header(1, 256, 8); // 1x256 灰度图像
        let header = PageHeader::from_buf(&header_buf).unwrap();
        
        let mut data = Vec::new();
        data.push(255); // 行重复256次 (255+1=256)
        data.push(0); // 重复1次 (0+1=1)
        data.push(128); // 灰色像素
        
        let mut reader = Cursor::new(data);
        let mut iterator = PWGRowIterator::new(&mut reader, &header).unwrap();
        
        // 读取所有256行
        for _ in 0..256 {
            let row = iterator.next_row().unwrap().unwrap();
            assert_eq!(row.len(), 1);
            assert_eq!(row[0], 128);
        }
        
        // 确认没有更多行
        assert!(iterator.next_row().unwrap().is_none());
    }
}

#[cfg(test)]
mod packbits_tests {
    use super::*;
    
    #[test]
    fn test_packbits_repeat_mode() {
        // 测试PackBits重复模式 (count < 128)
        let header_buf = create_test_header(10, 1, 8); // 10x1 灰度图像
        let header = PageHeader::from_buf(&header_buf).unwrap();
        
        let mut data = Vec::new();
        data.push(0); // 行重复1次
        
        // 重复模式：5个相同像素
        data.push(4); // 重复5次 (4+1=5)
        data.push(200); // 像素值200
        
        // 重复模式：5个相同像素
        data.push(4); // 重复5次
        data.push(100); // 像素值100
        
        let mut reader = Cursor::new(data);
        let mut iterator = PWGRowIterator::new(&mut reader, &header).unwrap();
        
        let row = iterator.next_row().unwrap().unwrap();
        assert_eq!(row.len(), 10);
        assert_eq!(&row[0..5], &[200, 200, 200, 200, 200]);
        assert_eq!(&row[5..10], &[100, 100, 100, 100, 100]);
    }
    
    #[test]
    fn test_packbits_literal_mode() {
        // 测试PackBits字面模式 (count > 128)
        let header_buf = create_test_header(8, 1, 8); // 8x1 灰度图像
        let header = PageHeader::from_buf(&header_buf).unwrap();
        
        let mut data = Vec::new();
        data.push(0); // 行重复1次
        
        // 字面模式：4个不同像素
        data.push(253); // 257-253=4个字面像素
        data.extend_from_slice(&[10, 20, 30, 40]);
        
        // 字面模式：4个不同像素
        data.push(253); // 257-253=4个字面像素
        data.extend_from_slice(&[50, 60, 70, 80]);
        
        let mut reader = Cursor::new(data);
        let mut iterator = PWGRowIterator::new(&mut reader, &header).unwrap();
        
        let row = iterator.next_row().unwrap().unwrap();
        assert_eq!(row.len(), 8);
        assert_eq!(row, &[10, 20, 30, 40, 50, 60, 70, 80]);
    }
    
    #[test]
    fn test_packbits_noop() {
        // 测试PackBits无操作字节 (count = 128)
        let header_buf = create_test_header(4, 1, 8); // 4x1 灰度图像
        let header = PageHeader::from_buf(&header_buf).unwrap();
        
        let mut data = Vec::new();
        data.push(0); // 行重复1次
        
        data.push(1); // 重复2次
        data.push(255); // 白色
        
        data.push(128); // 无操作字节（不使用CUPS扩展时）
        
        data.push(1); // 重复2次
        data.push(0); // 黑色
        
        let mut reader = Cursor::new(data);
        let mut iterator = PWGRowIterator::new(&mut reader, &header).unwrap();
        
        let row = iterator.next_row().unwrap().unwrap();
        assert_eq!(row.len(), 4);
        assert_eq!(row, &[255, 255, 0, 0]);
    }
    
    #[test]
    fn test_packbits_mixed_modes() {
        // 测试混合的PackBits编码
        let header_buf = create_test_header(12, 1, 8); // 12x1 灰度图像
        let header = PageHeader::from_buf(&header_buf).unwrap();
        
        let mut data = Vec::new();
        data.push(0); // 行重复1次
        
        // 重复模式：3个像素
        data.push(2); // 重复3次
        data.push(100);
        
        // 字面模式：4个像素
        data.push(253); // 257-253=4
        data.extend_from_slice(&[10, 20, 30, 40]);
        
        // 重复模式：5个像素
        data.push(4); // 重复5次
        data.push(200);
        
        let mut reader = Cursor::new(data);
        let mut iterator = PWGRowIterator::new(&mut reader, &header).unwrap();
        
        let row = iterator.next_row().unwrap().unwrap();
        assert_eq!(row.len(), 12);
        assert_eq!(&row[0..3], &[100, 100, 100]);
        assert_eq!(&row[3..7], &[10, 20, 30, 40]);
        assert_eq!(&row[7..12], &[200, 200, 200, 200, 200]);
    }
}

#[cfg(test)]
mod cups_extension_tests {
    use super::*;
    
    #[test]
    fn test_cups_0x80_eol_clear_srgb() {
        // 测试CUPS 0x80行尾清除（sRGB颜色空间）
        let header_buf = create_test_header(10, 1, 24); // 10x1 RGB图像
        let header = PageHeader::from_buf(&header_buf).unwrap();
        
        let mut data = Vec::new();
        data.push(0); // 行重复1次
        
        // 2个红色像素
        data.push(1); // 重复2次
        data.extend_from_slice(&[255, 0, 0]);
        
        // CUPS扩展：清除到行尾（应该填充白色）
        data.push(128); // 0x80
        
        let mut reader = Cursor::new(data);
        let mut iterator = PWGRowIterator::new_with_cups(&mut reader, &header).unwrap();
        
        let row = iterator.next_row().unwrap().unwrap();
        assert_eq!(row.len(), 30); // 10个RGB像素 = 30字节
        
        // 前2个像素是红色
        assert_eq!(&row[0..6], &[255, 0, 0, 255, 0, 0]);
        
        // 剩余8个像素应该是白色（RGB=255,255,255）
        for i in 2..10 {
            let offset = i * 3;
            assert_eq!(&row[offset..offset+3], &[255, 255, 255], 
                       "Pixel {} should be white", i);
        }
    }
    
    #[test]
    fn test_cups_0x80_eol_clear_cmyk() {
        // 测试CUPS 0x80行尾清除（CMYK颜色空间）
        let mut header_buf = create_test_header(5, 1, 32); // 5x1 CMYK图像
        // 设置ColorSpace为CMYK (6) (偏移 400-403)
        header_buf[400..404].copy_from_slice(&6u32.to_be_bytes());
        let header = PageHeader::from_buf(&header_buf).unwrap();
        
        let mut data = Vec::new();
        data.push(0); // 行重复1次
        
        // 1个黑色像素（CMYK）
        data.push(0); // 重复1次
        data.extend_from_slice(&[0, 0, 0, 255]); // 纯黑
        
        // CUPS扩展：清除到行尾（CMYK应该填充0）
        data.push(128); // 0x80
        
        let mut reader = Cursor::new(data);
        let mut iterator = PWGRowIterator::new_with_cups(&mut reader, &header).unwrap();
        
        let row = iterator.next_row().unwrap().unwrap();
        assert_eq!(row.len(), 20); // 5个CMYK像素 = 20字节
        
        // 第一个像素是黑色
        assert_eq!(&row[0..4], &[0, 0, 0, 255]);
        
        // 剩余4个像素应该是无色（CMYK=0,0,0,0）
        for i in 1..5 {
            let offset = i * 4;
            assert_eq!(&row[offset..offset+4], &[0, 0, 0, 0], 
                       "Pixel {} should be clear", i);
        }
    }
    
    #[test]
    fn test_cups_disabled_0x80_is_noop() {
        // 测试禁用CUPS扩展时，0x80是无操作字节
        let header_buf = create_test_header(4, 1, 8); // 4x1 灰度图像
        let header = PageHeader::from_buf(&header_buf).unwrap();
        
        let mut data = Vec::new();
        data.push(0); // 行重复1次
        
        data.push(1); // 重复2次
        data.push(100);
        
        data.push(128); // 应该是无操作字节
        
        data.push(1); // 重复2次
        data.push(200);
        
        let mut reader = Cursor::new(data);
        // 使用标准迭代器（不启用CUPS）
        let mut iterator = PWGRowIterator::new(&mut reader, &header).unwrap();
        
        let row = iterator.next_row().unwrap().unwrap();
        assert_eq!(row.len(), 4);
        assert_eq!(row, &[100, 100, 200, 200]);
    }
}

#[cfg(test)]
mod boundary_tests {
    use super::*;
    
    #[test]
    fn test_height_overflow() {
        // 测试高度溢出检测
        let header_buf = create_test_header(2, 2, 8); // 2x2 灰度图像
        let header = PageHeader::from_buf(&header_buf).unwrap();
        
        let mut data = Vec::new();
        // 尝试重复3行（超出2行的高度）
        data.push(2); // 行重复3次 (2+1=3)
        data.push(1); // 重复2次
        data.push(100);
        
        let mut reader = Cursor::new(data);
        let mut iterator = PWGRowIterator::new(&mut reader, &header).unwrap();
        
        // 应该返回高度溢出错误
        let result = iterator.next_row();
        assert!(matches!(result, Err(StreamError::HeightOverflow)));
    }
    
    #[test]
    fn test_line_overflow() {
        // 测试行宽度溢出检测
        let header_buf = create_test_header(3, 1, 8); // 3x1 灰度图像
        let header = PageHeader::from_buf(&header_buf).unwrap();
        
        let mut data = Vec::new();
        data.push(0); // 行重复1次
        
        // 尝试重复4个像素（超出3个像素的宽度）
        data.push(3); // 重复4次 (3+1=4)
        data.push(100);
        
        let mut reader = Cursor::new(data);
        let mut iterator = PWGRowIterator::new(&mut reader, &header).unwrap();
        
        // 应该返回行溢出错误
        let result = iterator.next_row();
        assert!(matches!(result, Err(StreamError::LineOverflow)));
    }
    
    #[test]
    fn test_empty_image() {
        // 测试空图像（0高度）
        let header_buf = create_test_header(10, 0, 8); // 10x0 灰度图像
        let header = PageHeader::from_buf(&header_buf).unwrap();
        
        let data = Vec::new();
        let mut reader = Cursor::new(data);
        let mut iterator = PWGRowIterator::new(&mut reader, &header).unwrap();
        
        // 应该立即返回None
        assert!(iterator.next_row().unwrap().is_none());
    }
    
    #[test]
    fn test_single_pixel_image() {
        // 测试单像素图像
        let header_buf = create_test_header(1, 1, 8); // 1x1 灰度图像
        let header = PageHeader::from_buf(&header_buf).unwrap();
        
        let mut data = Vec::new();
        data.push(0); // 行重复1次
        data.push(0); // 重复1次
        data.push(42); // 像素值42
        
        let mut reader = Cursor::new(data);
        let mut iterator = PWGRowIterator::new(&mut reader, &header).unwrap();
        
        let row = iterator.next_row().unwrap().unwrap();
        assert_eq!(row.len(), 1);
        assert_eq!(row[0], 42);
        
        // 确认没有更多行
        assert!(iterator.next_row().unwrap().is_none());
    }
    
    #[test]
    fn test_premature_eof() {
        // 测试数据不完整的情况
        let header_buf = create_test_header(5, 1, 8); // 5x1 灰度图像
        let header = PageHeader::from_buf(&header_buf).unwrap();
        
        let mut data = Vec::new();
        data.push(0); // 行重复1次
        data.push(4); // 重复5次
        // 缺少像素数据！
        
        let mut reader = Cursor::new(data);
        let mut iterator = PWGRowIterator::new(&mut reader, &header).unwrap();
        
        // 应该返回IO错误
        let result = iterator.next_row();
        assert!(matches!(result, Err(StreamError::IO(_))));
    }
}

#[cfg(test)]
mod streaming_processor_tests {
    use super::*;
    use std::sync::{Arc, Mutex};
    
    #[test]
    fn test_streaming_processor_callback() {
        // 测试StreamingProcessor的回调功能
        let header_buf = create_test_header(2, 3, 8); // 2x3 灰度图像
        let header = PageHeader::from_buf(&header_buf).unwrap();
        
        let mut data = Vec::new();
        // 3行数据
        for i in 0..3 {
            data.push(0); // 行重复1次
            data.push(1); // 重复2次
            data.push(i * 10); // 像素值
        }
        
        let mut reader = Cursor::new(data);
        let processor = StreamingProcessor::new(&header);
        
        let rows_processed = Arc::new(Mutex::new(Vec::new()));
        let rows_clone = rows_processed.clone();
        
        processor.process(&mut reader, |row_index, row_data| {
            let mut rows = rows_clone.lock().unwrap();
            rows.push((row_index, row_data.to_vec()));
            Ok(())
        }).unwrap();
        
        let rows = rows_processed.lock().unwrap();
        assert_eq!(rows.len(), 3);
        assert_eq!(rows[0].0, 0);
        assert_eq!(rows[0].1, vec![0, 0]);
        assert_eq!(rows[1].0, 1);
        assert_eq!(rows[1].1, vec![10, 10]);
        assert_eq!(rows[2].0, 2);
        assert_eq!(rows[2].1, vec![20, 20]);
    }
}

#[test]
fn test_memory_stats() {
    let mut stats = MemoryStats::default();
    
    stats.update(1024);
    assert_eq!(stats.current_memory, 2048); // 输入+输出缓冲区
    assert_eq!(stats.peak_memory, 2048);
    assert_eq!(stats.rows_processed, 1);
    
    stats.update(512);
    assert_eq!(stats.current_memory, 1024);
    assert_eq!(stats.peak_memory, 2048); // 峰值保持不变
    assert_eq!(stats.rows_processed, 2);
    
    let efficiency = stats.efficiency(10240);
    assert!((efficiency - 0.2).abs() < 0.001);
}