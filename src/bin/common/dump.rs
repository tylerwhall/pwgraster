//! PWG头部信息dump模块
//! 
//! 该模块提供将PWG文件的同步字和页面头部信息输出为人类可读文本格式的功能。

use std::io::{self, Write};
use pwgraster::{PageHeader, types};
use chrono::Local;

/// Dump写入器，用于格式化输出PWG头部信息
pub struct DumpWriter<W: Write> {
    writer: W,
}

impl<W: Write> DumpWriter<W> {
    /// 创建新的DumpWriter
    pub fn new(writer: W) -> Self {
        Self { writer }
    }
    
    /// 写入文件头部信息
    pub fn write_header_info(&mut self, input_file: &str) -> io::Result<()> {
        writeln!(self.writer, "===============================================")?;
        writeln!(self.writer, "PWG Raster Document Dump")?;
        writeln!(self.writer, "===============================================")?;
        writeln!(self.writer, "File: {}", input_file)?;
        writeln!(self.writer, "Date: {}", Local::now().format("%Y-%m-%d %H:%M:%S"))?;
        writeln!(self.writer)?;
        Ok(())
    }
    
    /// 写入同步字信息
    pub fn write_sync(&mut self, sync: &[u8; 4]) -> io::Result<()> {
        writeln!(self.writer, "--- Synchronization Word ---")?;
        write!(self.writer, "Hex: ")?;
        for (i, byte) in sync.iter().enumerate() {
            if i > 0 {
                write!(self.writer, " ")?;
            }
            write!(self.writer, "0x{:02X}", byte)?;
        }
        writeln!(self.writer)?;
        
        write!(self.writer, "ASCII: \"")?;
        for byte in sync {
            if byte.is_ascii_graphic() || *byte == b' ' {
                write!(self.writer, "{}", *byte as char)?;
            } else {
                write!(self.writer, ".")?;
            }
        }
        writeln!(self.writer, "\"")?;
        writeln!(self.writer)?;
        Ok(())
    }
    
    /// 写入页面头部信息  
    pub fn write_header(&mut self, header: &PageHeader, _raw: &[u8]) -> io::Result<()> {
        writeln!(self.writer, "--- PWG Raster Page Header (Page 1) ---")?;
        
        // Document Information
        writeln!(self.writer, "[Document Information]")?;
        self.write_field("PwgRaster", &format_pwg_raster(header.PwgRaster()))?;
        self.write_field("TotalPageCount", &format_u32_result(header.TotalPageCount()))?;
        writeln!(self.writer)?;
        
        // Media Settings
        writeln!(self.writer, "[Media Settings]")?;
        self.write_field("MediaColor", &format_cstring(header.MediaColor()))?;
        self.write_field("MediaType", &format_cstring(header.MediaType()))?;
        self.write_field("MediaPosition", &format_media_position(header.MediaPosition()))?;
        self.write_field("MediaWeight", &format_u32_with_unit(header.MediaWeight(), "g/m²"))?;
        
        // PageSize需要特殊处理
        if let Ok(page_size) = header.PageSize() {
            self.write_field("PageSize", &format!("{}x{} points", 
                page_size.width,
                page_size.height))?;
        } else {
            self.write_field("PageSize", "(invalid)")?;
        }
        
        self.write_field("PageSizeName", &format_cstring(header.PageSizeName()))?;
        writeln!(self.writer)?;
        
        // Print Settings
        writeln!(self.writer, "[Print Settings]")?;
        
        // HWResolution需要特殊处理
        if let Ok(hw_res) = header.HWResolution() {
            self.write_field("HWResolution", &format!("{}x{} dpi",
                hw_res.feed_res_dpi,
                hw_res.cross_feed_res_dpi))?;
        } else {
            self.write_field("HWResolution", "(invalid)")?;
        }
        
        self.write_field("Duplex", &format_bool_result(header.Duplex()))?;
        self.write_field("Tumble", &format_bool_result(header.Tumble()))?;
        self.write_field("NumCopies", &format_u32_result(header.NumCopies()))?;
        self.write_field("CutMedia", &format_when(header.CutMedia()))?;
        self.write_field("InsertSheet", &format_bool_result(header.InsertSheet()))?;
        self.write_field("Jog", &format_when(header.Jog()))?;
        self.write_field("LeadingEdge", &format_edge(header.LeadingEdge()))?;
        self.write_field("Orientation", &format_orientation(header.Orientation()))?;
        self.write_field("PrintQuality", &format_print_quality(header.PrintQuality()))?;
        self.write_field("PrintContentOptimize", &format_cstring(header.PrintContentOptimize()))?;
        writeln!(self.writer)?;
        
        // Image Information
        writeln!(self.writer, "[Image Information]")?;
        self.write_field("Width", &format_u32_with_unit(header.Width(), "pixels"))?;
        self.write_field("Height", &format_u32_with_unit(header.Height(), "pixels"))?;
        self.write_field("BitsPerColor", &format_u32_result(header.BitsPerColor()))?;
        self.write_field("BitsPerPixel", &format_u32_result(header.BitsPerPixel()))?;
        self.write_field("BytesPerLine", &format_u32_result(header.BytesPerLine()))?;
        self.write_field("ColorOrder", &format_color_order(header.ColorOrder()))?;
        self.write_field("ColorSpace", &format_color_space(header.ColorSpace()))?;
        self.write_field("NumColors", &format_u32_result(header.NumColors()))?;
        writeln!(self.writer)?;
        
        // Transform Settings
        writeln!(self.writer, "[Transform Settings]")?;
        self.write_field("CrossFeedTransform", &format_i32_result(header.CrossFeedTransform()))?;
        self.write_field("FeedTransform", &format_i32_result(header.FeedTransform()))?;
        self.write_field("ImageBoxLeft", &format_u32_result(header.ImageBoxLeft()))?;
        self.write_field("ImageBoxTop", &format_u32_result(header.ImageBoxTop()))?;
        self.write_field("ImageBoxRight", &format_u32_result(header.ImageBoxRight()))?;
        self.write_field("ImageBoxBottom", &format_u32_result(header.ImageBoxBottom()))?;
        writeln!(self.writer)?;
        
        // Color Settings
        writeln!(self.writer, "[Color Settings]")?;
        self.write_field("AlternatePrimary", &format_srgb_color(header.AlternatePrimary()))?;
        self.write_field("RenderingIntent", &format_cstring(header.RenderingIntent()))?;
        writeln!(self.writer)?;
        
        // Vendor Extensions
        writeln!(self.writer, "[Vendor Extensions]")?;
        self.write_field("VendorIdentifier", &format_u32_result(header.VendorIdentifier()))?;
        let vendor_length = header.VendorLength().ok();
        self.write_field("VendorLength", &format_u32_option(vendor_length))?;
        
        // VendorData处理：根据VendorLength限制输出
        if let Some(length) = vendor_length {
            if length > 0 {
                // 获取VendorData并输出前N个字节的十六进制
                if header.VendorData().is_ok() {
                    writeln!(self.writer, "VendorData: ({} bytes)", length)?;
                } else {
                    self.write_field("VendorData", "(invalid)")?;
                }
            } else {
                self.write_field("VendorData", "(none)")?;
            }
        } else {
            self.write_field("VendorData", "(invalid length)")?;
        }
        
        writeln!(self.writer)?;
        writeln!(self.writer, "===============================================")?;
        Ok(())
    }
    
    /// 写入单个字段
    fn write_field(&mut self, name: &str, value: &str) -> io::Result<()> {
        writeln!(self.writer, "{}: {}", name, value)
    }
}

// 格式化辅助函数

fn format_pwg_raster(value: Result<types::PwgRaster, pwgraster::Error>) -> String {
    match value {
        Ok(_) => "\"PwgRaster\"".to_string(),
        Err(_) => "(invalid)".to_string(),
    }
}

fn format_cstring(value: Result<types::CString, pwgraster::Error>) -> String {
    match value {
        Ok(s) => {
            let str_ref = s.0;  // CString包含一个公共字段&str
            if str_ref.is_empty() {
                "\"\"".to_string()
            } else {
                format!("\"{}\"", str_ref)
            }
        }
        Err(_) => "(invalid)".to_string(),
    }
}

fn format_u32_result(value: Result<u32, pwgraster::Error>) -> String {
    value.map_or("(invalid)".to_string(), |v| v.to_string())
}

fn format_u32_option(value: Option<u32>) -> String {
    value.map_or("(invalid)".to_string(), |v| v.to_string())
}

fn format_i32_result(value: Result<i32, pwgraster::Error>) -> String {
    value.map_or("(invalid)".to_string(), |v| v.to_string())
}

fn format_u32_with_unit(value: Result<u32, pwgraster::Error>, unit: &str) -> String {
    value.map_or("(invalid)".to_string(), |v| format!("{} {}", v, unit))
}

fn format_bool_result(value: Result<bool, pwgraster::Error>) -> String {
    value.map_or("(invalid)".to_string(), |v| v.to_string())
}

// 枚举格式化函数，使用as u32转换
fn format_media_position(value: Result<types::MediaPosition, pwgraster::Error>) -> String {
    match value {
        Ok(v) => {
            let num = v as u32;
            let name = match num {
                0 => "Auto",
                _ => "Position",
            };
            format!("{} ({})", name, num)
        }
        Err(_) => "(invalid)".to_string(),
    }
}

fn format_when(value: Result<types::When, pwgraster::Error>) -> String {
    match value {
        Ok(v) => {
            let num = v as u32;
            let name = match num {
                0 => "Never",
                1 => "AfterDocument",
                2 => "AfterJob",
                3 => "AfterSet",
                4 => "AfterPage",
                _ => "Unknown",
            };
            format!("{} ({})", name, num)
        }
        Err(_) => "(invalid)".to_string(),
    }
}

fn format_edge(value: Result<types::Edge, pwgraster::Error>) -> String {
    match value {
        Ok(v) => {
            let num = v as u32;
            let name = match num {
                0 => "ShortEdgeFirst",
                1 => "LongEdgeFirst",
                _ => "Unknown",
            };
            format!("{} ({})", name, num)
        }
        Err(_) => "(invalid)".to_string(),
    }
}

fn format_orientation(value: Result<types::Orientation, pwgraster::Error>) -> String {
    match value {
        Ok(v) => {
            let num = v as u32;
            let name = match num {
                0 | 3 => "Portrait",
                4 | 5 => "Landscape",
                6 | 7 => "ReversePortrait",
                _ => "Unknown",
            };
            format!("{} ({})", name, num)
        }
        Err(_) => "(invalid)".to_string(),
    }
}

fn format_print_quality(value: Result<types::PrintQuality, pwgraster::Error>) -> String {
    match value {
        Ok(v) => {
            let num = v as u32;
            let name = match num {
                0 => "Default",
                3 => "Draft",
                4 => "Normal",
                5 => "High",
                _ => "Unknown",
            };
            format!("{} ({})", name, num)
        }
        Err(_) => "(invalid)".to_string(),
    }
}

fn format_color_order(value: Result<types::ColorOrder, pwgraster::Error>) -> String {
    match value {
        Ok(v) => {
            let num = v as u32;
            let name = match num {
                0 => "Chunked",
                1 => "Banded",
                2 => "Planar",
                _ => "Unknown",
            };
            format!("{} ({})", name, num)
        }
        Err(_) => "(invalid)".to_string(),
    }
}

fn format_color_space(value: Result<types::ColorSpace, pwgraster::Error>) -> String {
    match value {
        Ok(v) => {
            let num = v as u32;
            let name = match num {
                1 => "RGB",
                3 => "Black",
                6 => "CMYK",
                18 => "sGray",
                19 => "sRGB",
                20 => "AdobeRGB",
                48..=63 => &format!("Device{}", num - 47),
                _ => "Unknown",
            };
            format!("{} ({})", name, num)
        }
        Err(_) => "(invalid)".to_string(),
    }
}

fn format_srgb_color(value: Result<types::SrgbColor, pwgraster::Error>) -> String {
    // SrgbColor有red(), green(), blue()方法
    match value {
        Ok(color) => {
            format!("RGB({}, {}, {})", color.red(), color.green(), color.blue())
        }
        Err(_) => "(invalid)".to_string(),
    }
}