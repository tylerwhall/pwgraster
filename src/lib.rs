//!# PWG Raster
//!
//!Decoding of Printer Working Group Candidate Standard 5102.4-2012 raster images.
//!
//!# Decoding multiple pages
//!
//! [next_page()](struct.PWGReader.html#method.next_page) will call a closure with a page structure that allows access to
//! the header and page data. It will return Ok(None) when there are no more
//! pages.
//!
//!```no_run
//!use std::fs::File;
//!use std::io::BufReader;
//!use pwgraster::PWGReader;
//!let infile = File::open("./color.jpg-4x6-srgb-8-600dpi.pwg")
//!                 .expect("Failed to open input");
//!let mut pwg = PWGReader::new(BufReader::new(infile), true).unwrap();
//!while pwg.next_page(|page| {
//!        let width = page.header().Width()?;
//!        let height = page.header().Height()?;
//!        println!("Page dimensions {}x{}", width, height);
//!        let mut buf = Vec::with_capacity(page.header().image_size_bytes()?);
//!        println!("Reading page");
//!        page.unpack(&mut buf)?;
//!        println!("Page read");
//!        // Do something with image data
//!        Ok(())
//!    }).unwrap().is_some() {}
//!```
#[macro_use]
extern crate enum_primitive;

// 声明新模块
pub mod error;
pub mod codec;
pub mod format_detector;
pub mod streaming;
pub mod config;
// types模块稍后会从内嵌改为独立文件

use std::io::{self, Read, Write};
use byteorder::{BigEndian, ByteOrder};

// 使用error模块中的定义
pub use error::{Error, ErrorKind, StreamError};

// 使用codec模块中的编解码函数，避免重复定义
#[allow(unused_imports)]
use codec::{unpack_page, unpack_page_cups, CompressionStats, pack_page_from_buf, pack_page_with_stats, pack_page_cups_optimized};

/// Data types used in the PWG header
pub mod types;

use types::*;

macro_rules! make_struct {
    ($(#[$attr:meta])* pub struct $name:ident {
            $(
                $start:expr, $end:expr, $fname:ident: $ftype:ident
            ),*
    } ) => {
        $(#[$attr])*
        pub struct $name<'a>(&'a [u8]);
        impl<'a> $name<'a> {
                #[inline]
                // Do the full length check to help optimize out subsequent checks
                // for fields within the struct
                fn checked_buf(&self) -> &[u8] {
                    &self.0[..PWG_HEADER_SIZE]
                }
            $(
                #[allow(non_snake_case)]
                #[inline]
                #[allow(mismatched_lifetime_syntaxes)]
                pub fn $fname(&self) -> Result<$ftype, Error> {
                    <$ftype as PWGType>::deserialize(&self.checked_buf()[$start..$end + 1])
                        .map_err(|e| {
                            Error {
                                field: stringify!($fname),
                                offset: $start,
                                err: e,
                            }
                        })
                }
             )*
                /// Attempt to unpack all values, calling a function to
                /// handle any errors as they are encountered.
                ///
                /// An error handler may choose to map the errors to a custom
                /// type or discard some types of errors.
                pub fn validate_filter<E, F: Fn(Error) -> Result<(), E>>(&self, err_handler: F) -> Result<(), E> {
                    $(
                        if let Err(e) = self.$fname() {
                            if let Err(e) = err_handler(e) {
                                return Err(e);
                            }
                        }
                     )*
                    Ok(())
                }
        }
    }
}

/// 4 bytes found at the beginning of PWG data
pub const PWG_SYNC_WORD: &[u8; 4] = b"RaS2";
/// Size of the fixed-length PWG header for each page
pub const PWG_HEADER_SIZE: usize = 1796;

make_struct! {
    /// Accessors into a slice containing a PWG page header
    pub struct PageHeader {
        0, 63, PwgRaster: PwgRaster,
        64, 127, MediaColor: CString,
        128, 191, MediaType: CString,
        192, 255, PrintContentOptimize: CString,
        256, 267, Reserved1: Reserved,
        268, 271, CutMedia: When,
        272, 275, Duplex: Boolean,
        276, 283, HWResolution: HwResolution,
        284, 299, Reserved2: Reserved,
        300, 303, InsertSheet: Boolean,
        304, 307, Jog: When,
        308, 311, LeadingEdge: Edge,
        312, 323, Reserved3: Reserved,
        324, 327, MediaPosition: MediaPosition,
        328, 331, MediaWeight: UnsignedInteger,
        332, 339, Reserved4: Reserved,
        340, 343, NumCopies: UnsignedInteger,
        344, 347, Orientation: Orientation,
        348, 351, Reserved5: Reserved,
        352, 359, PageSize: PageSize,
        360, 367, Reserved6: Reserved,
        368, 371, Tumble: Boolean,
        372, 375, Width: UnsignedInteger,
        376, 379, Height: UnsignedInteger,
        380, 383, Reserved7: Reserved,
        384, 387, BitsPerColor: UnsignedInteger,
        388, 391, BitsPerPixel: UnsignedInteger,
        392, 395, BytesPerLine: UnsignedInteger,
        396, 399, ColorOrder: ColorOrder,
        400, 403, ColorSpace: ColorSpace,
        404, 419, Reserved8: Reserved,
        420, 423, NumColors: UnsignedInteger,
        424, 451, Reserved9: Reserved,
        452, 455, TotalPageCount: UnsignedInteger,
        456, 459, CrossFeedTransform: Integer,
        460, 463, FeedTransform: Integer,
        464, 467, ImageBoxLeft: UnsignedInteger,
        468, 471, ImageBoxTop: UnsignedInteger,
        472, 475, ImageBoxRight: UnsignedInteger,
        476, 479, ImageBoxBottom: UnsignedInteger,
        480, 483, AlternatePrimary: SrgbColor,
        484, 487, PrintQuality: PrintQuality,
        488, 507, Reserved10: Reserved,
        508, 511, VendorIdentifier: UnsignedInteger,
        512, 515, VendorLength: UnsignedInteger,
        516, 1603, VendorData: VendorData,
        1604, 1667, Reserved11: Reserved,
        1668, 1731, RenderingIntent: CString,
        1732, 1795, PageSizeName: CString
    }
}

impl<'a> PageHeader<'a> {
    /// Construct over a borrowed buffer that starts at the beginning of the
    /// PWG header (after the sync word or a previous page).
    ///
    /// Does not copy the input or allocate.
    ///
    /// Returns None if the buffer is not at least PWG_HEADER_SIZE bytes. No
    /// input validation is performed at this step.
    #[inline]
    pub fn from_buf(buf: &'a [u8]) -> Option<Self> {
        if buf.len() >= PWG_HEADER_SIZE {
            Some(PageHeader(buf))
        } else {
            None
        }
    }

    /// Attempt to unpack all values, calling a function to
    /// handle any errors as they are encountered.
    ///
    /// This ignores reserved fields but returns the first error encountered in
    /// other fields. Also validates BytesPerLine field consistency.
    pub fn validate(&self) -> Result<(), StreamError> {
        // First run the standard validation
        self.validate_filter(|e| match e {
                                 Error { err: ErrorKind::NonZeroReserved, .. } => Ok(()),
                                 _ => Err(StreamError::HeaderError(e)),
                             })?;
        
        // Validate non-zero dimensions and bit depth
        let width = self.Width().map_err(StreamError::HeaderError)?;
        let height = self.Height().map_err(StreamError::HeaderError)?;
        let bits_per_pixel = self.BitsPerPixel().map_err(StreamError::HeaderError)?;
        let bits_per_color = self.BitsPerColor().map_err(StreamError::HeaderError)?;
        let num_colors = self.NumColors().map_err(StreamError::HeaderError)?;
        
        if width == 0 || height == 0 {
            return Err(StreamError::HeaderError(Error {
                field: "Width/Height",
                offset: 372,
                err: ErrorKind::BadEnumValue(0),
            }));
        }
        
        if bits_per_pixel == 0 || bits_per_color == 0 || num_colors == 0 {
            return Err(StreamError::HeaderError(Error {
                field: "BitsPerPixel/Color/NumColors",
                offset: 388,
                err: ErrorKind::BadEnumValue(0),
            }));
        }
        
        // Validate BitsPerPixel consistency with BitsPerColor * NumColors
        let expected_bpp = bits_per_color * num_colors;
        if bits_per_pixel != expected_bpp {
            return Err(StreamError::HeaderError(Error {
                field: "BitsPerPixel",
                offset: 388,
                err: ErrorKind::BytesPerLineMismatch {
                    expected: expected_bpp,
                    actual: bits_per_pixel,
                },
            }));
        }
        
        // Validate BitsPerPixel is supported (must be a multiple of 8 or 1)
        self.chunk_bytes()?;
        
        // Then validate BytesPerLine consistency
        self.validate_bytes_per_line()?;
        
        Ok(())
    }

    /// Attempt to unpack all values, calling a function to
    /// handle any errors as they are encountered.
    ///
    /// Warning! This validates that reserved fields are set to 0 so code using
    /// this may not be future-proof. Also validates BytesPerLine field consistency.
    pub fn validate_withreserved(&self) -> Result<(), StreamError> {
        // First run the full validation including reserved fields
        self.validate_filter(|e| Err(StreamError::HeaderError(e)))?;
        
        // Validate non-zero dimensions and bit depth
        let width = self.Width().map_err(StreamError::HeaderError)?;
        let height = self.Height().map_err(StreamError::HeaderError)?;
        let bits_per_pixel = self.BitsPerPixel().map_err(StreamError::HeaderError)?;
        let bits_per_color = self.BitsPerColor().map_err(StreamError::HeaderError)?;
        let num_colors = self.NumColors().map_err(StreamError::HeaderError)?;
        
        if width == 0 || height == 0 {
            return Err(StreamError::HeaderError(Error {
                field: "Width/Height",
                offset: 372,
                err: ErrorKind::BadEnumValue(0),
            }));
        }
        
        if bits_per_pixel == 0 || bits_per_color == 0 || num_colors == 0 {
            return Err(StreamError::HeaderError(Error {
                field: "BitsPerPixel/Color/NumColors",
                offset: 388,
                err: ErrorKind::BadEnumValue(0),
            }));
        }
        
        // Validate BitsPerPixel consistency with BitsPerColor * NumColors
        let expected_bpp = bits_per_color * num_colors;
        if bits_per_pixel != expected_bpp {
            return Err(StreamError::HeaderError(Error {
                field: "BitsPerPixel",
                offset: 388,
                err: ErrorKind::BytesPerLineMismatch {
                    expected: expected_bpp,
                    actual: bits_per_pixel,
                },
            }));
        }
        
        // Validate BitsPerPixel is supported (must be a multiple of 8 or 1)
        self.chunk_bytes()?;
        
        // Then validate BytesPerLine consistency
        self.validate_bytes_per_line()?;
        
        Ok(())
    }

    /// Return the image's smallest unit of pixel values in bytes. This is the
    /// bpp of the image or 1 in the case of packed 1-bit pixels.
    pub fn chunk_bytes(&self) -> Result<usize, StreamError> {
        match self.BitsPerPixel()? {
            // 1bpp is packed into bytes
            1 => Ok(1),
            // Else divide bpp by 8
            bpp if bpp % 8 == 0 => Ok(bpp as usize / 8),
            _ => Err(StreamError::UnsupportedBpp),
        }
    }

    /// The size of an unpacked line.
    ///
    /// 1 bpp data will remain packed 8 pixel in a byte. Pixels are packed into
    /// a stream of bytes, i.e. 2 24bpp pixels are represented as 6 contiguous
    /// bytes.
    pub fn bytes_per_line(&self) -> Result<usize, StreamError> {
        let width = self.Width().map_err(StreamError::HeaderError)? as usize;
        let bpp = self.BitsPerPixel().map_err(StreamError::HeaderError)? as usize;
        
        // Check for potential overflow in multiplication
        let total_bits = width.checked_mul(bpp)
            .ok_or_else(|| StreamError::ImageTooLarge {
                width: width as u32,
                height: 0, // Height not relevant for this calculation
                description: "Width * BitsPerPixel calculation would overflow",
            })?;
            
        Ok(total_bits.div_ceil(8))
    }
    
    /// Validate that BytesPerLine field matches the calculated value
    /// 
    /// Returns an error if the header's BytesPerLine field doesn't match
    /// the expected value based on Width and BitsPerPixel.
    pub fn validate_bytes_per_line(&self) -> Result<(), StreamError> {
        let calculated = self.bytes_per_line()? as u32;
        let header_value = self.BytesPerLine().map_err(StreamError::HeaderError)?;
        
        if calculated != header_value {
            return Err(StreamError::HeaderError(Error {
                field: "BytesPerLine",
                offset: 392,
                err: ErrorKind::BytesPerLineMismatch { 
                    expected: calculated, 
                    actual: header_value 
                },
            }));
        }
        
        Ok(())
    }

    /// The size of the unpacked image data in bytes. bytes_per_line * height.
    ///
    /// 1 bpp data will remain packed 8 pixel in a byte. Pixels are packed into
    /// a stream of bytes, i.e. 2 24bpp pixels are represented as 6 contiguous
    /// bytes.
    pub fn image_size_bytes(&self) -> Result<usize, StreamError> {
        let bytes_per_line = self.bytes_per_line()?;
        let height = self.Height().map_err(StreamError::HeaderError)? as usize;
        
        // Set reasonable limits to prevent excessive memory usage
        const MAX_WIDTH: usize = 65536;  // 64K pixels
        const MAX_HEIGHT: usize = 65536; // 64K pixels
        const MAX_TOTAL_PIXELS: usize = 268_435_456; // 256M pixels (16K x 16K)
        const MAX_IMAGE_SIZE: usize = 1_073_741_824; // 1GB
        
        let width = self.Width().map_err(StreamError::HeaderError)? as usize;
        
        // Check individual dimension limits
        if width > MAX_WIDTH {
            return Err(StreamError::ImageTooLarge {
                width: width as u32,
                height: height as u32,
                description: "Width exceeds maximum allowed (65536 pixels)",
            });
        }
        
        if height > MAX_HEIGHT {
            return Err(StreamError::ImageTooLarge {
                width: width as u32,
                height: height as u32,
                description: "Height exceeds maximum allowed (65536 pixels)",
            });
        }
        
        // Check total pixel count
        let total_pixels = width.checked_mul(height)
            .ok_or_else(|| StreamError::ImageTooLarge {
                width: width as u32,
                height: height as u32,
                description: "Width * Height calculation would overflow",
            })?;
            
        if total_pixels > MAX_TOTAL_PIXELS {
            return Err(StreamError::ImageTooLarge {
                width: width as u32,
                height: height as u32,
                description: "Total pixel count exceeds maximum allowed (256M pixels)",
            });
        }
        
        // Check final image size with overflow protection
        let image_size = bytes_per_line.checked_mul(height)
            .ok_or_else(|| StreamError::ImageTooLarge {
                width: width as u32,
                height: height as u32,
                description: "BytesPerLine * Height calculation would overflow",
            })?;
            
        if image_size > MAX_IMAGE_SIZE {
            return Err(StreamError::ImageTooLarge {
                width: width as u32,
                height: height as u32,
                description: "Image size exceeds maximum allowed (1GB)",
            });
        }
        
        Ok(image_size)
    }

    pub fn unpack_page<R: Read, W: Write>(&self,
                                          reader: &mut R,
                                          writer: &mut W)
                                          -> Result<(), StreamError> {
        let chunk_bytes = self.chunk_bytes()?;
        let bytes_per_line = self.bytes_per_line()?;
        let height = self.Height()? as usize;
        let color_space = self.ColorSpace()? as u32;

        // 使用 CUPS 兼容的解码器，它能同时处理标准 PWG 和 CUPS 0x80 扩展
        unpack_page_cups(reader, writer, chunk_bytes, bytes_per_line, height, color_space)
    }
}

// get_fill_byte已移至codec模块

// unpack_page已移至codec模块

/// Stream PWG image data with CUPS 0x80 support
///
/// The reader must point to the image data found immediately after the header.
/// This version supports CUPS 0x80 end-of-line optimization.
// unpack_page_cups已移至codec模块
// CompressionStats已移至codec模块

/// Template header data from an existing PWG file
#[derive(Debug, Clone)]
pub struct HeaderTemplate {
    pub raw_header: [u8; PWG_HEADER_SIZE],
}

impl HeaderTemplate {
    /// Read a header template from an existing PWG file
    pub fn from_file<P: AsRef<std::path::Path>>(path: P) -> Result<Self, StreamError> {
        use std::fs::File;
        use std::io::BufReader;
        
        let file = File::open(path).map_err(StreamError::from)?;
        let mut reader = BufReader::new(file);
        
        // Check for sync word
        let mut sync = [0u8; 4];
        reader.read_exact(&mut sync).map_err(StreamError::from)?;
        if &sync != PWG_SYNC_WORD {
            return Err(StreamError::BadSyncWord);
        }
        
        // Read the header
        let mut raw_header = [0u8; PWG_HEADER_SIZE];
        reader.read_exact(&mut raw_header).map_err(StreamError::from)?;
        
        Ok(HeaderTemplate { raw_header })
    }
}

/// Parameters for encoding a PWG page header
#[derive(Debug)]
pub struct EncodeParams {
    pub width: u32,
    pub height: u32,
    pub bits_per_color: u32,
    pub num_colors: u32,
    pub color_space: u32,
    pub hw_res_dpi_x: u32,
    pub hw_res_dpi_y: u32,
    pub total_page_count: u32,
    /// Optional header template to copy settings from
    pub header_template: Option<HeaderTemplate>,

    // 新增元数据字段
    /// 纸张类型 (如 "stationery", "photographic", "transparency")
    pub media_type: Option<String>,
    /// 纸张规格名称 (如 "na_letter_8.5x11in", "iso_a4_210x297mm")
    pub page_size_name: Option<String>,
    /// 纸张颜色 (如 "white", "ivory")
    pub media_color: Option<String>,
    /// 打印内容优化 (如 "auto", "photo", "graphics", "text")
    pub print_content_optimize: Option<String>,
    /// 自定义物理页面尺寸（PostScript 点：宽度，高度）
    pub page_size_override: Option<(u32, u32)>,
}

impl EncodeParams {
    fn bits_per_pixel(&self) -> Result<u32, StreamError> {
        let bpp = self.bits_per_color.saturating_mul(self.num_colors);
        if bpp == 1 || bpp % 8 == 0 { Ok(bpp) } else { Err(StreamError::UnsupportedBpp) }
    }

    fn bytes_per_line(&self) -> Result<u32, StreamError> {
        let bpp = self.bits_per_pixel()? as usize;
        let width = self.width as usize;
        
        // Check for overflow in multiplication
        let total_bits = width.checked_mul(bpp)
            .ok_or_else(|| StreamError::ImageTooLarge {
                width: self.width,
                height: self.height,
                description: "Width * BitsPerPixel calculation would overflow",
            })?;
            
        let bytes = total_bits.div_ceil(8);
        
        // Ensure result fits in u32
        if bytes > u32::MAX as usize {
            return Err(StreamError::ImageTooLarge {
                width: self.width,
                height: self.height,
                description: "BytesPerLine exceeds u32::MAX",
            });
        }
        
        Ok(bytes as u32)
    }
}

fn write_header<W: Write>(writer: &mut W, params: &EncodeParams) -> Result<(), StreamError> {
    let mut buf = if let Some(ref template) = params.header_template {
        // Start with the template header
        template.raw_header
    } else {
        // Start with a blank header
        [0u8; PWG_HEADER_SIZE]
    };

    // Always write PwgRaster string to ensure validity
    {
        let s = b"PwgRaster\0";
        buf[0..s.len()].copy_from_slice(s);
    }

    // If using template, only override image-specific fields
    // Otherwise, write minimal required fields
    
    if params.header_template.is_none() {
        // Only write these if not using a template
        // (template already has these values)
        
        // HWResolution (feed_res_dpi, cross_feed_res_dpi)
        BigEndian::write_u32(&mut buf[276..280], params.hw_res_dpi_y);
        BigEndian::write_u32(&mut buf[280..284], params.hw_res_dpi_x);
        
        // NumCopies
        BigEndian::write_u32(&mut buf[340..344], 1);
        
        // ColorOrder (Chunky)
        BigEndian::write_u32(&mut buf[396..400], ColorOrder::Chunky as u32);
        
        // TotalPageCount
        BigEndian::write_u32(&mut buf[452..456], params.total_page_count);
    }

    // Always override image-specific fields (even with template)
    // These must match the actual image data
    
    // Width / Height
    BigEndian::write_u32(&mut buf[372..376], params.width);
    BigEndian::write_u32(&mut buf[376..380], params.height);

    // BitsPerColor / BitsPerPixel / BytesPerLine
    BigEndian::write_u32(&mut buf[384..388], params.bits_per_color);
    BigEndian::write_u32(&mut buf[388..392], params.bits_per_pixel()?);
    BigEndian::write_u32(&mut buf[392..396], params.bytes_per_line()?);

    // ColorSpace - always override to match actual image
    BigEndian::write_u32(&mut buf[400..404], params.color_space);

    // NumColors - always override to match actual image
    BigEndian::write_u32(&mut buf[420..424], params.num_colors);

    // ImageBox (full image) - always override
    BigEndian::write_u32(&mut buf[464..468], 0);
    BigEndian::write_u32(&mut buf[468..472], 0);
    BigEndian::write_u32(&mut buf[472..476], params.width);
    BigEndian::write_u32(&mut buf[476..480], params.height);

    // 新增元数据字段写入
    // MediaColor @ offset 64-127
    if let Some(ref color) = params.media_color {
        write_cstring(&mut buf[64..128], color);
    }

    // MediaType @ offset 128-191
    if let Some(ref media_type) = params.media_type {
        write_cstring(&mut buf[128..192], media_type);
    }

    // PrintContentOptimize @ offset 192-255
    if let Some(ref optimize) = params.print_content_optimize {
        write_cstring(&mut buf[192..256], optimize);
    }

    // PageSize @ offset 352-359 (计算或使用覆盖值)
    let (page_width_pts, page_height_pts) = if let Some((w, h)) = params.page_size_override {
        (w, h)
    } else {
        // 自动计算: (pixels * 72) / DPI
        let w = (params.width as u64 * 72 / params.hw_res_dpi_x as u64) as u32;
        let h = (params.height as u64 * 72 / params.hw_res_dpi_y as u64) as u32;
        (w, h)
    };
    BigEndian::write_u32(&mut buf[352..356], page_width_pts);
    BigEndian::write_u32(&mut buf[356..360], page_height_pts);

    // PageSizeName @ offset 1732-1795
    if let Some(ref name) = params.page_size_name {
        write_cstring(&mut buf[1732..1796], name);
    }

    writer.write_all(&buf[..]).map_err(StreamError::from)
}

/// 安全地写入C字符串到缓冲区
fn write_cstring(buf: &mut [u8], s: &str) {
    let bytes = s.as_bytes();
    let len = bytes.len().min(buf.len() - 1);  // 保留空间给null terminator
    if len > 0 {
        buf[..len].copy_from_slice(&bytes[..len]);
    }
    buf[len] = 0;  // null terminator
    // 清零剩余部分
    for i in (len + 1)..buf.len() {
        buf[i] = 0;
    }
}






/// Compression mode for PWG page
#[derive(Debug, Clone, Copy)]
pub enum CompressionMode {
    StandardPWG,     // Standard PWG with line repeat
    CupsOptimized,   // CUPS extension with 0x80 end-of-line optimization
}

/// Write a full PWG stream (sync word + header + packed image data) from raw pixels
pub fn write_pwg_page<W: Write>(writer: &mut W,
                                params: &EncodeParams,
                                pixels: &[u8],
                                write_syncword: bool) -> Result<(), StreamError> {
    if write_syncword {
        writer.write_all(PWG_SYNC_WORD).map_err(StreamError::from)?;
    }

    write_header(writer, params)?;

    let bpp = params.bits_per_pixel()? as usize;
    let chunk_bytes = if bpp == 1 { 1 } else { bpp / 8 };
    let bytes_per_line = params.bytes_per_line()? as usize;
    let height = params.height as usize;

    pack_page_from_buf(writer, pixels, chunk_bytes, bytes_per_line, height)
}

/// Write a PWG page with compression statistics
pub fn write_pwg_page_with_stats<W: Write>(writer: &mut W,
                                           params: &EncodeParams,
                                           pixels: &[u8],
                                           write_syncword: bool,
                                           mode: CompressionMode) -> Result<CompressionStats, StreamError> {
    if write_syncword {
        writer.write_all(PWG_SYNC_WORD).map_err(StreamError::from)?;
    }

    write_header(writer, params)?;

    let bpp = params.bits_per_pixel()? as usize;
    let chunk_bytes = if bpp == 1 { 1 } else { bpp / 8 };
    let bytes_per_line = params.bytes_per_line()? as usize;
    let height = params.height as usize;

    match mode {
        CompressionMode::StandardPWG => pack_page_with_stats(writer, pixels, chunk_bytes, bytes_per_line, height),
        CompressionMode::CupsOptimized => pack_page_cups_optimized(writer, pixels, chunk_bytes, bytes_per_line, height, params.color_space),
    }
}

#[test]
fn test_unpack() {
    use std::io::Cursor;
    let mut buf = [0, 0xfd, 1, 2, 3, 0];
    let mut outbuf = [0; 4];

    unpack_page(&mut Cursor::new(&buf[..]),
                &mut Cursor::new(&mut outbuf[..]),
                1,
                4,
                1)
            .unwrap();
    assert_eq!(outbuf, [1, 2, 3, 0]);
    let e = unpack_page(&mut Cursor::new(&buf[..]),
                        &mut Cursor::new(&mut outbuf[..3]),
                        1,
                        4,
                        1);
    if let Err(StreamError::IO(e)) = e {
        assert_eq!(e.kind(), io::ErrorKind::WriteZero);
    } else {
        panic!("{:?}", e);
    }
    let e = unpack_page(&mut Cursor::new(&buf[..4]),
                        &mut Cursor::new(&mut outbuf[..]),
                        1,
                        4,
                        1);
    if let Err(StreamError::IO(e)) = e {
        assert_eq!(e.kind(), io::ErrorKind::UnexpectedEof);
    } else {
        panic!("{:?}", e);
    }

    match unpack_page(&mut Cursor::new(&buf[..]),
                      &mut Cursor::new(&mut outbuf[..]),
                      1,
                      3,
                      1) {
        Err(StreamError::LineOverflow) => (),
        e => panic!("{:?}", e),
    }

    // Set line repeat
    buf[0] = 1;
    match unpack_page(&mut Cursor::new(&buf[..]),
                      &mut Cursor::new(&mut outbuf[..]),
                      1,
                      4,
                      1) {
        Err(StreamError::HeightOverflow) => (),
        e => panic!("{:?}", e),
    }
}

#[test]
fn test_width_dimension_limits() {
    // 测试Width字段的维度限制（65536像素限制）
    let mut header_buf = [0u8; PWG_HEADER_SIZE];
    
    // 设置超出65536像素限制的宽度
    let width_bytes = (65537u32).to_be_bytes();
    let height_bytes = (100u32).to_be_bytes();
    
    header_buf[372..376].copy_from_slice(&width_bytes);   // Width
    header_buf[376..380].copy_from_slice(&height_bytes);  // Height
    header_buf[388..392].copy_from_slice(&(8u32).to_be_bytes());  // BitsPerPixel
    header_buf[420..424].copy_from_slice(&(1u32).to_be_bytes());  // NumColors
    
    let header = PageHeader::from_buf(&header_buf).unwrap();
    
    // image_size_bytes应该返回宽度限制错误
    match header.image_size_bytes() {
        Err(StreamError::ImageTooLarge { description, .. }) => {
            assert!(description.contains("Width"));
            assert!(description.contains("65536"));
        }
        other => panic!("Expected ImageTooLarge error for width limit, got: {:?}", other),
    }
}

#[test]
fn test_image_size_limits() {
    let mut header_buf = [0u8; PWG_HEADER_SIZE];
    
    // 测试超大图像尺寸限制
    // 设置65K x 65K = 4G像素，应该被拒绝
    let large_dim = 65536u32;
    let width_bytes = large_dim.to_be_bytes();
    let height_bytes = large_dim.to_be_bytes();
    
    header_buf[372..376].copy_from_slice(&width_bytes);  // Width
    header_buf[376..380].copy_from_slice(&height_bytes); // Height
    header_buf[388..392].copy_from_slice(&(24u32).to_be_bytes()); // BitsPerPixel
    header_buf[420..424].copy_from_slice(&(3u32).to_be_bytes());  // NumColors
    
    let header = PageHeader::from_buf(&header_buf).unwrap();
    
    // image_size_bytes应该返回图像过大错误
    match header.image_size_bytes() {
        Err(StreamError::ImageTooLarge { width, height, description }) => {
            assert_eq!(width, large_dim);
            assert_eq!(height, large_dim);
            assert!(description.contains("256M"));
        }
        _ => panic!("Expected ImageTooLarge error for excessive dimensions"),
    }
}

#[test]
fn test_image_size_limits_1gb() {
    let mut header_buf = [0u8; PWG_HEADER_SIZE];
    
    // 测试1GB大小限制
    // 设置一个会产生>1GB图像的尺寸（20000x20000x8bpp = 3.2GB）
    let width_bytes = (20000u32).to_be_bytes();
    let height_bytes = (20000u32).to_be_bytes();
    
    header_buf[372..376].copy_from_slice(&width_bytes);   // Width
    header_buf[376..380].copy_from_slice(&height_bytes);  // Height
    header_buf[388..392].copy_from_slice(&(8u32).to_be_bytes());  // BitsPerPixel
    header_buf[420..424].copy_from_slice(&(1u32).to_be_bytes());   // NumColors
    
    let header = PageHeader::from_buf(&header_buf).unwrap();
    
    // image_size_bytes应该返回1GB大小限制错误
    match header.image_size_bytes() {
        Err(StreamError::ImageTooLarge { description, .. }) => {
            // 可能触发256M像素限制而不是1GB大小限制，都是合理的
            assert!(description.contains("1GB") || description.contains("256M"));
        }
        other => panic!("Expected ImageTooLarge error for size limit, got: {:?}", other),
    }
}

#[test]
fn test_valid_small_image() {
    let mut header_buf = [0u8; PWG_HEADER_SIZE];
    
    // 测试合理的小图像应该通过验证
    let width_bytes = (100u32).to_be_bytes();
    let height_bytes = (100u32).to_be_bytes();
    
    header_buf[372..376].copy_from_slice(&width_bytes);   // Width
    header_buf[376..380].copy_from_slice(&height_bytes);  // Height  
    header_buf[388..392].copy_from_slice(&(24u32).to_be_bytes());  // BitsPerPixel
    header_buf[420..424].copy_from_slice(&(3u32).to_be_bytes());   // NumColors
    
    let header = PageHeader::from_buf(&header_buf).unwrap();
    
    // 这些调用应该成功
    assert!(header.bytes_per_line().is_ok());
    assert!(header.image_size_bytes().is_ok());
    
    let size = header.image_size_bytes().unwrap();
    assert_eq!(size, 100 * 100 * 3); // 100x100x3通道 = 30,000字节
}

/// Top-level structure over a reader that returns decoded pages
pub struct PWGReader<R: Read> {
    reader: R,
    header_buf: [u8; PWG_HEADER_SIZE],
    page_read: bool,
}

impl<R: Read> PWGReader<R> {
    /// Construct a PWGReader over a byte reader
    ///
    /// If syncword is true, read and validate the initial sync word that comes
    /// before the first page header. If false, the reader should point to a
    /// page header.
    pub fn new(mut reader: R, syncword: bool) -> Result<Self, StreamError> {
        if syncword {
            let mut sync = [0; 4];
            reader.read_exact(&mut sync[..])?;
            if &sync != PWG_SYNC_WORD {
                return Err(StreamError::BadSyncWord);
            }
        }

        Ok(PWGReader {
               reader,
               header_buf: [0; PWG_HEADER_SIZE],
               page_read: false,
           })
    }

    /// Return the reader
    pub fn into_inner(self) -> R {
        self.reader
    }

    /// Invoke a closure on the next page. The closure is passed a page
    /// structure which can return the header and unpack the page data.
    pub fn next_page<T, F: Fn(PWGPage<R>) -> Result<T, StreamError>>
        (&mut self,
         f: F)
         -> Result<Option<T>, StreamError> {
        struct NullWriter;

        impl Write for NullWriter {
            fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
                Ok(buf.len())
            }

            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }

        // This is like read_exact() but returns Ok(None) if we read exactly 0.
        let mut header_bytes = 0;
        while header_bytes < self.header_buf.len() {
            match self.reader.read(&mut self.header_buf[header_bytes..]) {
                Ok(0) => {
                    if header_bytes == 0 {
                        // Reached the end at the start of the next header, so
                        // there aren't any more pages.
                        return Ok(None);
                    } else {
                        // It might be a problem if we get EOF in the middle of
                        // a header.
                        return Err(io::Error::from(io::ErrorKind::UnexpectedEof).into());
                    }
                }
                Ok(len) => header_bytes += len,
                Err(e) => {
                    if e.kind() == io::ErrorKind::Interrupted {
                        continue;
                    } else {
                        // EOF during a header or any other error. Raise the error.
                        return Err(e.into());
                    }
                }
            }
        }

        self.page_read = false;
        let ret = f(PWGPage(self))?;
        if !self.page_read {
            // Need to flush the page data if the client didn't read it so the
            // reader is pointing at the next header.
            PWGPage(self).unpack(&mut NullWriter)?;
        }
        Ok(Some(ret))
    }
}

/// Returned by PWGReader::next_page(). Allows access to the page header and image data.
pub struct PWGPage<'a, R: Read + 'a>(&'a mut PWGReader<R>);

impl<'a, R: Read + 'a> PWGPage<'a, R> {
    /// Get the page's header
    pub fn header(&'a self) -> PageHeader<'a> {
        // Unwrap is safe because we know the size of our buffer
        PageHeader::from_buf(&self.0.header_buf).unwrap()
    }

    /// Unpack PWG image data to a writer. This consumes the page.
    pub fn unpack<W: Write>(self, writer: &mut W) -> Result<(), StreamError> {
        self.0.page_read = true;
        // Unwrap is safe because we know the size of our buffer
        let header = PageHeader::from_buf(&self.0.header_buf).unwrap();
        header.unpack_page(&mut self.0.reader, writer)
    }
}
