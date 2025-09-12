//! PWG/CUPS格式检测模块
//! 
//! 自动识别PWG标准格式和CUPS扩展格式

use std::io::Read;
use byteorder::{BigEndian, ByteOrder};

/// PWG栅格格式类型
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RasterFormat {
    /// 标准PWG格式
    StandardPWG,
    /// CUPS v2格式
    CupsV2,
    /// CUPS v3格式
    CupsV3,
    /// 未知格式
    Unknown,
}

/// 格式检测结果
#[derive(Debug, Clone)]
pub struct FormatDetection {
    /// 检测到的格式
    pub format: RasterFormat,
    /// 是否使用CUPS扩展（0x80行尾标记）
    pub uses_cups_extensions: bool,
    /// 同步字
    pub sync_word: [u8; 4],
    /// 头部大小
    pub header_size: usize,
}

impl FormatDetection {
    /// 从文件头检测格式
    pub fn detect_from_header(header: &[u8]) -> Self {
        // 检查同步字
        let mut sync_word = [0u8; 4];
        if header.len() >= 4 {
            sync_word.copy_from_slice(&header[0..4]);
        }
        
        let format = match &sync_word {
            b"RaS2" => {
                // 标准PWG格式
                RasterFormat::StandardPWG
            }
            b"RaSt" | b"tSaR" => {
                // CUPS v2格式（可能是不同字节序）
                RasterFormat::CupsV2
            }
            b"RaS3" | b"3SaR" => {
                // CUPS v3格式
                RasterFormat::CupsV3
            }
            _ => {
                // 检查是否是Apple Raster或其他变体
                if header.len() >= 8 {
                    let magic = BigEndian::read_u32(&header[0..4]);
                    if magic == 0x41707052 { // "ApR" - Apple Raster
                        RasterFormat::CupsV2
                    } else {
                        RasterFormat::Unknown
                    }
                } else {
                    RasterFormat::Unknown
                }
            }
        };
        
        // 确定头部大小
        let header_size = match format {
            RasterFormat::StandardPWG => 1796, // PWG标准头部大小
            RasterFormat::CupsV2 => 1796,      // CUPS v2使用相同大小
            RasterFormat::CupsV3 => 1900,      // CUPS v3扩展头部
            RasterFormat::Unknown => 1796,      // 默认假设标准大小
        };
        
        // 检测是否使用CUPS扩展
        let uses_cups_extensions = format == RasterFormat::CupsV2 || format == RasterFormat::CupsV3;
        
        FormatDetection {
            format,
            uses_cups_extensions,
            sync_word,
            header_size,
        }
    }
    
    /// 从压缩数据流检测CUPS扩展
    /// 
    /// 扫描压缩数据查找0x80字节，这是CUPS的行尾标记
    pub fn detect_cups_extensions_from_data(data: &[u8]) -> bool {
        // 查找0x80字节（CUPS行尾标记）
        data.contains(&0x80)
    }
    
    /// 检测字节序
    pub fn detect_endianness(&self) -> Endianness {
        match &self.sync_word {
            b"RaS2" | b"RaSt" | b"RaS3" => Endianness::BigEndian,
            b"2SaR" | b"tSaR" | b"3SaR" => Endianness::LittleEndian,
            _ => Endianness::Unknown,
        }
    }
}

/// 字节序
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Endianness {
    BigEndian,
    LittleEndian,
    Unknown,
}

/// 格式兼容性检查
pub struct CompatibilityChecker {
    format: RasterFormat,
}

impl CompatibilityChecker {
    pub fn new(format: RasterFormat) -> Self {
        Self { format }
    }
    
    /// 检查是否支持标准PWG功能
    pub fn supports_standard_pwg(&self) -> bool {
        match self.format {
            RasterFormat::StandardPWG => true,
            RasterFormat::CupsV2 | RasterFormat::CupsV3 => true, // CUPS兼容PWG
            RasterFormat::Unknown => false,
        }
    }
    
    /// 检查是否支持CUPS扩展
    pub fn supports_cups_extensions(&self) -> bool {
        match self.format {
            RasterFormat::StandardPWG => false,
            RasterFormat::CupsV2 | RasterFormat::CupsV3 => true,
            RasterFormat::Unknown => false,
        }
    }
    
    /// 获取推荐的解码方法
    pub fn recommended_decoder(&self) -> DecoderType {
        match self.format {
            RasterFormat::StandardPWG => DecoderType::Standard,
            RasterFormat::CupsV2 | RasterFormat::CupsV3 => DecoderType::CupsOptimized,
            RasterFormat::Unknown => DecoderType::Standard, // 默认使用标准解码
        }
    }
}

/// 解码器类型
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DecoderType {
    /// 标准PWG解码器
    Standard,
    /// CUPS优化解码器（支持0x80行尾标记）
    CupsOptimized,
}

/// 自动格式检测器
pub struct AutoFormatDetector<R: Read> {
    reader: R,
    detected_format: Option<FormatDetection>,
    header_buffer: Vec<u8>,
}

impl<R: Read> AutoFormatDetector<R> {
    pub fn new(reader: R) -> Self {
        Self {
            reader,
            detected_format: None,
            header_buffer: Vec::new(),
        }
    }
    
    /// 执行自动检测
    pub fn detect(&mut self) -> std::io::Result<FormatDetection> {
        // 读取前2000字节（足够包含任何格式的头部）
        let mut buffer = vec![0u8; 2000];
        let bytes_read = self.reader.read(&mut buffer)?;
        buffer.truncate(bytes_read);
        
        // 保存头部数据
        self.header_buffer = buffer.clone();
        
        // 检测格式
        let detection = FormatDetection::detect_from_header(&buffer);
        self.detected_format = Some(detection.clone());
        
        Ok(detection)
    }
    
    /// 获取已读取的头部数据
    pub fn header_buffer(&self) -> &[u8] {
        &self.header_buffer
    }
    
    /// 获取检测结果
    pub fn detected_format(&self) -> Option<&FormatDetection> {
        self.detected_format.as_ref()
    }
}

/// 格式转换建议
pub struct FormatAdvice {
    source_format: RasterFormat,
    target_format: RasterFormat,
}

impl FormatAdvice {
    pub fn new(source: RasterFormat, target: RasterFormat) -> Self {
        Self {
            source_format: source,
            target_format: target,
        }
    }
    
    /// 是否需要转换
    pub fn needs_conversion(&self) -> bool {
        self.source_format != self.target_format
    }
    
    /// 获取转换建议
    pub fn conversion_advice(&self) -> String {
        match (self.source_format, self.target_format) {
            (RasterFormat::StandardPWG, RasterFormat::CupsV2) => {
                "标准PWG转CUPS：可以添加0x80行尾优化以减小文件大小".to_string()
            }
            (RasterFormat::CupsV2, RasterFormat::StandardPWG) => {
                "CUPS转标准PWG：将移除0x80行尾标记，可能增大文件大小".to_string()
            }
            (RasterFormat::CupsV3, RasterFormat::StandardPWG) => {
                "CUPS v3转标准PWG：将丢失扩展头部信息".to_string()
            }
            _ => "格式转换可能导致某些特性丢失".to_string()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    
    #[test]
    fn test_format_detection() {
        // 测试标准PWG格式
        let pwg_header = b"RaS2\x00\x00\x00\x00";
        let detection = FormatDetection::detect_from_header(pwg_header);
        assert_eq!(detection.format, RasterFormat::StandardPWG);
        assert!(!detection.uses_cups_extensions);
        
        // 测试CUPS v2格式
        let cups_header = b"RaSt\x00\x00\x00\x00";
        let detection = FormatDetection::detect_from_header(cups_header);
        assert_eq!(detection.format, RasterFormat::CupsV2);
        assert!(detection.uses_cups_extensions);
        
        // 测试CUPS v3格式
        let cups3_header = b"RaS3\x00\x00\x00\x00";
        let detection = FormatDetection::detect_from_header(cups3_header);
        assert_eq!(detection.format, RasterFormat::CupsV3);
        assert!(detection.uses_cups_extensions);
    }
    
    #[test]
    fn test_endianness_detection() {
        let big_endian = b"RaS2";
        let detection = FormatDetection::detect_from_header(big_endian);
        assert_eq!(detection.detect_endianness(), Endianness::BigEndian);
        
        let little_endian = b"2SaR";
        let detection = FormatDetection::detect_from_header(little_endian);
        assert_eq!(detection.detect_endianness(), Endianness::LittleEndian);
    }
    
    #[test]
    fn test_cups_extension_detection() {
        // 包含0x80的数据
        let data_with_eol = vec![0x01, 0x02, 0x80, 0x03];
        assert!(FormatDetection::detect_cups_extensions_from_data(&data_with_eol));
        
        // 不包含0x80的数据
        let data_without_eol = vec![0x01, 0x02, 0x03, 0x04];
        assert!(!FormatDetection::detect_cups_extensions_from_data(&data_without_eol));
    }
    
    #[test]
    fn test_compatibility_checker() {
        let checker = CompatibilityChecker::new(RasterFormat::CupsV2);
        assert!(checker.supports_standard_pwg());
        assert!(checker.supports_cups_extensions());
        assert_eq!(checker.recommended_decoder(), DecoderType::CupsOptimized);
        
        let checker = CompatibilityChecker::new(RasterFormat::StandardPWG);
        assert!(checker.supports_standard_pwg());
        assert!(!checker.supports_cups_extensions());
        assert_eq!(checker.recommended_decoder(), DecoderType::Standard);
    }
    
    #[test]
    fn test_format_advice() {
        let advice = FormatAdvice::new(RasterFormat::StandardPWG, RasterFormat::CupsV2);
        assert!(advice.needs_conversion());
        assert!(advice.conversion_advice().contains("0x80"));
    }
}