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

use std::io::{self, Read, Write};
use byteorder::{ReadBytesExt, BigEndian, ByteOrder};

#[derive(Debug, PartialEq, Eq)]
pub enum ErrorKind {
    UnterminatedString,
    InvalidUTF8,
    BadPwgRasterString,
    BadEnumValue(u32),
    /// A reserved field contained a non-zero byte
    NonZeroReserved,
    /// The unused high byte was set in SrgbColor
    InvalidColor,
}

#[derive(Debug)]
pub struct Error {
    field: &'static str,
    offset: usize,
    err: ErrorKind,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "header error at field '{}' (offset {}): {:?}", self.field, self.offset, self.err)
    }
}

impl std::error::Error for Error {}

#[derive(Debug)]
pub enum StreamError {
    /// Decoding a header field failed
    HeaderError(Error),
    /// Error from Read or Write
    IO(io::Error),
    /// Initial sync word != PWG_SYNC_WORD
    BadSyncWord,
    /// Pixel repeat exceeded line length
    LineOverflow,
    /// Line repeat exceeded image height
    HeightOverflow,
    /// bpp is not 1 or a multiple of 8
    UnsupportedBpp,
}

impl From<Error> for StreamError {
    fn from(e: Error) -> Self {
        StreamError::HeaderError(e)
    }
}

impl From<io::Error> for StreamError {
    fn from(e: io::Error) -> Self {
        StreamError::IO(e)
    }
}

/// Data types used in the PWG header
pub mod types {
    use std::str;
    use byteorder::{ByteOrder, BigEndian};
    use enum_primitive::FromPrimitive;
    use memchr::memchr;
    use crate::ErrorKind;

    pub trait PWGType<'a>: Sized {
        fn deserialize(buf: &'a [u8]) -> Result<Self, ErrorKind>;
    }

    // Marker for enums that should be represented as u32.
    // This is currently all of them.
    pub trait EnumU32: FromPrimitive {}

    impl<'a, T: EnumU32> PWGType<'a> for T {
        fn deserialize(buf: &'a [u8]) -> Result<Self, ErrorKind> {
            let val = BigEndian::read_u32(buf);
            Self::from_u32(val).ok_or(ErrorKind::BadEnumValue(val))
        }
    }

    // 4.3.1.1
    pub type Boolean = bool;

    impl<'a> PWGType<'a> for Boolean {
        fn deserialize(buf: &'a [u8]) -> Result<Self, ErrorKind> {
            let val = BigEndian::read_u32(buf);
            Ok(val != 0)
        }
    }

    // 4.3.1.2
    #[derive(Debug, PartialEq, Eq)]
    pub struct CString<'a>(pub &'a str);

    impl<'a> PWGType<'a> for CString<'a> {
        fn deserialize(buf: &'a [u8]) -> Result<Self, ErrorKind> {
            if let Some(end) = memchr(0, buf) {
                str::from_utf8(&buf[0..end])
                    .map(|s| CString(s))
                    .map_err(|_| ErrorKind::InvalidUTF8)
            } else {
                Err(ErrorKind::UnterminatedString)
            }
        }
    }

    #[test]
    fn test_cstring() {
        assert_eq!(CString::deserialize(b"abcd\0abcd").unwrap().0, "abcd")
    }

    // 4.3.1.3
    enum_from_primitive! {
    pub enum ColorOrder {
        // Chunky pixels, e.g. CMYK CMYK CMYK ...
        Chunky = 0,
    }
    }

    impl EnumU32 for ColorOrder {}

    // 4.3.1.4
    enum_from_primitive! {
    pub enum ColorSpace {
        // Device RGB (red green blue)
        Rgb = 1,
        // Device black
        Black = 3,
        // Device CMYK (cyan magenta yellow black)
        Cmyk = 6,
        // sRGB grayscale
        Sgray = 18,
        // sRGB color
        Srgb = 19,
        // Adobe RGB color
        AdobeRgb = 20,
        // Device color, 1 colorant
        Device1 = 48,
        // Device color, 2 colorants
        Device2 = 49,
        // Device color, 3 colorants
        Device3 = 50,
        // Device color, 4 colorants
        Device4 = 51,
        // Device color, 5 colorants
        Device5 = 52,
        // Device color, 6 colorants
        Device6 = 53,
        // Device color, 7 colorants
        Device7 = 54,
        // Device color, 8 colorants
        Device8 = 55,
        // Device color, 9 colorants
        Device9 = 56,
        // Device color, 10 colorants
        Device10 = 57,
        // Device color, 11 colorants
        Device11 = 58,
        // Device color, 12 colorants
        Device12 = 59,
        // Device color, 13 colorants
        Device13 = 60,
        // Device color, 14 colorants
        Device14 = 61,
        // Device color, 15 colorants
        Device15 = 62,
    }
    }

    impl EnumU32 for ColorSpace {}

    // 4.3.1.5
    enum_from_primitive! {
    pub enum Edge {
        // The short edge of the media is first.
        ShortEdgeFirst = 0,
        // The long edge of the media is first.
        LongEdgeFirst = 1,
    }
    }

    impl EnumU32 for Edge {}

    // 4.3.1.6
    pub type Integer = i32;

    impl<'a> PWGType<'a> for Integer {
        fn deserialize(buf: &'a [u8]) -> Result<Self, ErrorKind> {
            Ok(BigEndian::read_i32(buf))
        }
    }

    // 4.3.1.7
    enum_from_primitive! {
    pub enum MediaPosition {
        // Default or automatically selected source.
        Auto = 0,
        // The primary or main source.
        Main = 1,
        // The secondary or alternate source.
        Alternate = 2,
        // The large capacity source.
        LargeCapacity = 3,
        // The manual feed source.
        Manual = 4,
        // The envelope feed source.
        Envelope = 5,
        // The CD/DVD/Bluray disc source.
        Disc = 6,
        // The photo media source.
        Photo = 7,
        // The Hagaki media source.
        Hagaki = 8,
        // The primary or main roll.
        MainRoll = 9,
        // The secondary or alternate roll.
        AlternateRoll = 10,
        // The topmost source.
        Top = 11,
        // The middle source.
        Middle = 12,
        // The bottommost source.
        Bottom = 13,
        // The side source.
        Side = 14,
        // The leftmost source.
        Left = 15,
        // The rightmost source.
        Right = 16,
        // The center source.
        Center = 17,
        // The rear source.
        Rear = 18,
        // The by-pass or multi-purpose source.
        ByPassTray = 19,
        // Tray 1.
        Tray1 = 20,
        // Tray 2.
        Tray2 = 21,
        // Tray 3.
        Tray3 = 22,
        // Tray 4.
        Tray4 = 23,
        // Tray 5.
        Tray5 = 24,
        // Tray 6.
        Tray6 = 25,
        // Tray 7.
        Tray7 = 26,
        // Tray 8.
        Tray8 = 27,
        // Tray 9.
        Tray9 = 28,
        // Tray 10.
        Tray10 = 29,
        // Tray 11.
        Tray11 = 30,
        // Tray 12.
        Tray12 = 31,
        // Tray 13.
        Tray13 = 32,
        // Tray 14.
        Tray14 = 33,
        // Tray 15.
        Tray15 = 34,
        // Tray 16.
        Tray16 = 35,
        // Tray 17.
        Tray17 = 36,
        // Tray 18.
        Tray18 = 37,
        // Tray 19.
        Tray19 = 38,
        // Tray 20.
        Tray20 = 39,
        // Roll 1.
        Roll1 = 40,
        // Roll 2.
        Roll2 = 41,
        // Roll 3.
        Roll3 = 42,
        // Roll 4.
        Roll4 = 43,
        // Roll 5.
        Roll5 = 44,
        // Roll 6.
        Roll6 = 45,
        // Roll 7.
        Roll7 = 46,
        // Roll 8.
        Roll8 = 47,
        // Roll 9.
        Roll9 = 48,
        // Roll 10.
        Roll10 = 49,
    }
    }

    impl EnumU32 for MediaPosition {}

    // 4.3.1.8
    enum_from_primitive! {
    pub enum Orientation {
        //Not rotated
        Portrait = 0,
        // Rotated 90 degrees counter-clockwise
        Landscape = 1,
        // Rotated 180 degrees
        ReversePortrait = 2,
        // Rotated 90 degrees clockwise
        ReverseLandscape = 3,
    }
    }

    impl EnumU32 for Orientation {}

    // 4.3.1.9
    enum_from_primitive! {
    pub enum PrintQuality {
        // The default print quality.
        Default = 0,
        // Draft/fast print quality.
        Draft = 3,
        // Normal print quality.
        Normal = 4,
        // High/best/photo print quality.
        High = 5,
    }
    }

    impl EnumU32 for PrintQuality {}

    // 4.3.1.10
    pub struct Reserved;

    impl<'a> PWGType<'a> for Reserved {
        fn deserialize(buf: &'a [u8]) -> Result<Self, ErrorKind> {
            for byte in buf {
                if *byte != 0 {
                    return Err(ErrorKind::NonZeroReserved);
                }
            }
            Ok(Reserved)
        }
    }

    // 4.3.1.11
    pub struct SrgbColor(u32);

    impl SrgbColor {
        pub fn red(&self) -> u8 {
            (self.0 >> 16) as u8
        }

        pub fn green(&self) -> u8 {
            (self.0 >> 8) as u8
        }

        pub fn blue(&self) -> u8 {
            self.0 as u8
        }
    }

    impl<'a> PWGType<'a> for SrgbColor {
        fn deserialize(buf: &'a [u8]) -> Result<Self, ErrorKind> {
            let val = BigEndian::read_u32(buf);
            if (val & 0xff000000) != 0 {
                Err(ErrorKind::InvalidColor)
            } else {
                Ok(SrgbColor(val))
            }
        }
    }

    // 4.3.1.12
    pub type UnsignedInteger = u32;

    impl<'a> PWGType<'a> for UnsignedInteger {
        fn deserialize(buf: &'a [u8]) -> Result<Self, ErrorKind> {
            Ok(BigEndian::read_u32(buf))
        }
    }

    // 4.3.1.13
    #[allow(dead_code)]
    pub struct VendorData<'a>(&'a [u8]);

    impl<'a> PWGType<'a> for VendorData<'a> {
        fn deserialize(buf: &'a [u8]) -> Result<Self, ErrorKind> {
            Ok(VendorData(buf))
        }
    }

    // 4.3.1.14
    enum_from_primitive! {
    pub enum When {
        // Never apply feature.
        Never = 0,
        // Apply feature after current document/file.
        AfterDocument = 1,
        // Apply feature after current job.
        AfterJob = 2,
        // Apply feature after current set/copy.
        AfterSet = 3,
        // Apply feature after current page.
        AfterPage = 4,
    }
    }

    impl EnumU32 for When {}

    // 4.3.2.1
    pub struct PwgRaster<'a>(pub CString<'a>);

    impl<'a> PWGType<'a> for PwgRaster<'a> {
        fn deserialize(buf: &'a [u8]) -> Result<Self, ErrorKind> {
            let s = CString::deserialize(buf)?;
            if s.0 == "PwgRaster" {
                Ok(PwgRaster(s))
            } else {
                Err(ErrorKind::BadPwgRasterString)
            }
        }
    }

    // 4.3.2.2
    pub struct HwResolution {
        pub feed_res_dpi: UnsignedInteger,
        pub cross_feed_res_dpi: UnsignedInteger,
    }

    impl<'a> PWGType<'a> for HwResolution {
        fn deserialize(buf: &'a [u8]) -> Result<Self, ErrorKind> {
            Ok(HwResolution {
                   feed_res_dpi: UnsignedInteger::deserialize(&buf[..4])?,
                   cross_feed_res_dpi: UnsignedInteger::deserialize(&buf[4..])?,
               })
        }
    }

    // 4.3.3.11
    pub struct PageSize {
        pub width: UnsignedInteger,
        pub height: UnsignedInteger,
    }

    impl<'a> PWGType<'a> for PageSize {
        fn deserialize(buf: &'a [u8]) -> Result<Self, ErrorKind> {
            Ok(PageSize {
                   width: UnsignedInteger::deserialize(&buf[..4])?,
                   height: UnsignedInteger::deserialize(&buf[4..])?,
               })
        }
    }
}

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
pub const PWG_SYNC_WORD: &'static [u8; 4] = b"RaS2";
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
    /// other fields.
    pub fn validate(&self) -> Result<(), Error> {
        self.validate_filter(|e| match e {
                                 Error { err: ErrorKind::NonZeroReserved, .. } => Ok(()),
                                 _ => Err(e),
                             })
    }

    /// Attempt to unpack all values, calling a function to
    /// handle any errors as they are encountered.
    ///
    /// Warning! This validates that reserved fields are set to 0 so code using
    /// this may not be future-proof.
    pub fn validate_withreserved(&self) -> Result<(), Error> {
        self.validate_filter(|e| Err(e))
    }

    /// Return the image's smallest unit of pixel values in bytes. This is the
    /// bpp of the image or 1 in the case of packed 1-bit pixels.
    fn chunk_bytes(&self) -> Result<usize, StreamError> {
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
    pub fn bytes_per_line(&self) -> Result<usize, Error> {
        Ok((self.Width()? as usize * self.BitsPerPixel()? as usize + 7) / 8)
    }

    /// The size of the unpacked image data in bytes. bytes_per_line * height.
    ///
    /// 1 bpp data will remain packed 8 pixel in a byte. Pixels are packed into
    /// a stream of bytes, i.e. 2 24bpp pixels are represented as 6 contiguous
    /// bytes.
    pub fn image_size_bytes(&self) -> Result<usize, Error> {
        Ok(self.bytes_per_line()? * self.Height()? as usize)
    }

    pub fn unpack_page<R: Read, W: Write>(&self,
                                          reader: &mut R,
                                          writer: &mut W)
                                          -> Result<(), StreamError> {
        let chunk_bytes = self.chunk_bytes()?;
        let bytes_per_line = self.bytes_per_line()?;
        let height = self.Height()? as usize;

        unpack_page(reader, writer, chunk_bytes, bytes_per_line, height)
    }
}

/// Get fill byte value based on color space for 0x80 optimization
fn get_fill_byte(color_space: u32) -> u8 {
    match color_space {
        1 => 0xFF,   // RGB - white
        3 => 0xFF,   // Black - white (in B&W printing, white is "empty")
        6 => 0x00,   // CMYK - black (no ink)
        18 => 0xFF,  // sGray - white
        19 => 0xFF,  // sRGB - white
        20 => 0xFF,  // AdobeRGB - white
        48..=62 => 0x00,  // Device1-15 - black (no ink)
        _ => 0x00,   // Default to black
    }
}

/// Stream PWG image data from a reader to a writer
///
/// The reader must point to the image data found immediately after the header.
pub fn unpack_page<R: Read, W: Write>(reader: &mut R,
                                      writer: &mut W,
                                      chunk_bytes: usize,
                                      bytes_per_line: usize,
                                      height: usize)
                                      -> Result<(), StreamError> {
    let mut pixel_buf = Vec::with_capacity(chunk_bytes);
    pixel_buf.resize(chunk_bytes, 0);
    let mut line_buf = Vec::with_capacity(bytes_per_line);
    line_buf.resize(bytes_per_line, 0);

    let mut lines_complete = 0;
    while lines_complete < height {
        let line_repeat = reader.read_u8()? as usize + 1;
        let mut line_bytes = 0;

        if (lines_complete + line_repeat) > height {
            return Err(StreamError::HeightOverflow);
        }

        while line_bytes < bytes_per_line {
            let count = reader.read_u8()?;
            if count < 128 {
                let repeat_count = count + 1;
                reader.read_exact(&mut pixel_buf[..])?;

                let repeat_length = pixel_buf.len() * repeat_count as usize;
                if (bytes_per_line - line_bytes) < repeat_length {
                    return Err(StreamError::LineOverflow);
                }

                for _ in 0..repeat_count {
                    line_buf[line_bytes..line_bytes + pixel_buf.len()]
                        .clone_from_slice(&pixel_buf[..]);
                    line_bytes += pixel_buf.len();
                }
            } else {
                let count = 257 - count as usize;
                let byte_count = count * pixel_buf.len();

                if (bytes_per_line - line_bytes) < byte_count {
                    return Err(StreamError::LineOverflow);
                }
                reader
                    .read_exact(&mut line_buf[line_bytes..line_bytes + byte_count])?;
                line_bytes += byte_count;
            }
        }

        for _ in 0..line_repeat {
            writer.write_all(&line_buf[..])?;
            lines_complete += 1;
        }
    }
    Ok(())
}

/// Stream PWG image data with CUPS 0x80 support
///
/// The reader must point to the image data found immediately after the header.
/// This version supports CUPS 0x80 end-of-line optimization.
pub fn unpack_page_cups<R: Read, W: Write>(reader: &mut R,
                                           writer: &mut W,
                                           chunk_bytes: usize,
                                           bytes_per_line: usize,
                                           height: usize,
                                           color_space: u32)
                                           -> Result<(), StreamError> {
    let mut pixel_buf = Vec::with_capacity(chunk_bytes);
    pixel_buf.resize(chunk_bytes, 0);
    let mut line_buf = Vec::with_capacity(bytes_per_line);
    line_buf.resize(bytes_per_line, 0);

    let mut lines_complete = 0;
    while lines_complete < height {
        let line_repeat = reader.read_u8()? as usize + 1;
        let mut line_bytes = 0;

        if (lines_complete + line_repeat) > height {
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
                reader.read_exact(&mut pixel_buf[..])?;

                let repeat_length = pixel_buf.len() * repeat_count as usize;
                if (bytes_per_line - line_bytes) < repeat_length {
                    return Err(StreamError::LineOverflow);
                }

                for _ in 0..repeat_count {
                    line_buf[line_bytes..line_bytes + pixel_buf.len()]
                        .clone_from_slice(&pixel_buf[..]);
                    line_bytes += pixel_buf.len();
                }
            } else {
                let count = 257 - count as usize;
                let byte_count = count * pixel_buf.len();

                if (bytes_per_line - line_bytes) < byte_count {
                    return Err(StreamError::LineOverflow);
                }
                reader
                    .read_exact(&mut line_buf[line_bytes..line_bytes + byte_count])?;
                line_bytes += byte_count;
            }
        }

        for _ in 0..line_repeat {
            writer.write_all(&line_buf[..])?;
            lines_complete += 1;
        }
    }
    Ok(())
}

/// Compression statistics
#[derive(Debug)]
pub struct CompressionStats {
    pub original_size: usize,
    pub compressed_size: usize,
    pub total_lines: usize,
    pub repeated_lines: usize,
    pub unique_lines: usize,
}

impl CompressionStats {
    pub fn compression_ratio(&self) -> f32 {
        if self.original_size == 0 {
            0.0
        } else {
            (self.compressed_size as f32 / self.original_size as f32) * 100.0
        }
    }
    
    pub fn repeat_ratio(&self) -> f32 {
        if self.total_lines == 0 {
            0.0
        } else {
            (self.repeated_lines as f32 / self.total_lines as f32) * 100.0
        }
    }
}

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
}

impl EncodeParams {
    fn bits_per_pixel(&self) -> Result<u32, StreamError> {
        let bpp = self.bits_per_color.saturating_mul(self.num_colors);
        if bpp == 1 || bpp % 8 == 0 { Ok(bpp) } else { Err(StreamError::UnsupportedBpp) }
    }

    fn bytes_per_line(&self) -> Result<u32, StreamError> {
        let bpp = self.bits_per_pixel()? as usize;
        Ok(((self.width as usize * bpp + 7) / 8) as u32)
    }
}

fn write_header<W: Write>(writer: &mut W, params: &EncodeParams) -> Result<(), StreamError> {
    let mut buf = if let Some(ref template) = params.header_template {
        // Start with the template header
        template.raw_header.clone()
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

    writer.write_all(&buf[..]).map_err(StreamError::from)
}

fn pack_line<W: Write>(writer: &mut W, line: &[u8], chunk_bytes: usize) -> Result<(), StreamError> {
    let num_pixels = line.len() / chunk_bytes;

    let mut i = 0usize;
    while i < num_pixels {
        let remaining = num_pixels - i;
        
        // Get current pixel
        let start = i * chunk_bytes;
        let current_pixel = &line[start..start + chunk_bytes];
        
        // Count how many consecutive pixels are the same
        let mut repeat_count = 1usize;
        while repeat_count < remaining && repeat_count < 128 {
            let next_start = (i + repeat_count) * chunk_bytes;
            let next_pixel = &line[next_start..next_start + chunk_bytes];
            if current_pixel == next_pixel {
                repeat_count += 1;
            } else {
                break;
            }
        }
        
        if repeat_count >= 2 {
            // Use repeat run (count < 128)
            // count = repeat_count - 1 (0..127 means repeat 1..128 times)
            let count_byte = (repeat_count - 1) as u8;
            writer.write_all(&[count_byte]).map_err(StreamError::from)?;
            writer.write_all(current_pixel).map_err(StreamError::from)?;
            i += repeat_count;
        } else {
            // Use literal run - find how many consecutive different pixels
            let mut lit_len = 1usize;
            while lit_len < remaining && lit_len < 129 {
                let next_start = (i + lit_len) * chunk_bytes;
                
                // Stop if we hit a repeat sequence
                if lit_len + 1 < remaining {
                    let next_next_start = (i + lit_len + 1) * chunk_bytes;
                    let next_pixel = &line[next_start..next_start + chunk_bytes];
                    let next_next_pixel = &line[next_next_start..next_next_start + chunk_bytes];
                    if next_pixel == next_next_pixel {
                        break;
                    }
                }
                lit_len += 1;
            }
            
            // Write literal run (count >= 128)
            // count = 257 - lit_len (2..129 -> 255..128)
            let count_byte = (257 - lit_len) as u8;
            writer.write_all(&[count_byte]).map_err(StreamError::from)?;
            let end = start + lit_len * chunk_bytes;
            writer.write_all(&line[start..end]).map_err(StreamError::from)?;
            i += lit_len;
        }
    }

    Ok(())
}

/// Pack line with CUPS 0x80 end-of-line optimization
fn pack_line_with_eol<W: Write>(writer: &mut W, 
                                line: &[u8], 
                                chunk_bytes: usize,
                                color_space: u32) -> Result<(), StreamError> {
    let num_pixels = line.len() / chunk_bytes;
    
    // Use unified fill byte determination
    let fill_byte = get_fill_byte(color_space);
    
    // Find the last non-fill pixel from the end
    let mut end_pixel = num_pixels;
    while end_pixel > 0 {
        let pixel_start = (end_pixel - 1) * chunk_bytes;
        let pixel_end = pixel_start + chunk_bytes;
        let pixel = &line[pixel_start..pixel_end];
        
        // Check if all bytes in this pixel match fill_byte
        if pixel.iter().all(|&b| b == fill_byte) {
            end_pixel -= 1;
        } else {
            break;
        }
    }
    
    // Dynamic threshold based on bytes per pixel
    let min_fill_pixels = match chunk_bytes {
        1 => 5,   // 1-byte pixels (grayscale)
        3 => 8,   // 3-byte pixels (RGB)
        4 => 10,  // 4-byte pixels (CMYK)
        _ => 8,   // Default
    };
    
    // If significant trailing fill pixels exist, use 0x80 optimization
    let fill_pixels = num_pixels - end_pixel;
    
    // Handle three cases for optimal compression
    if end_pixel == 0 && num_pixels > 0 {
        // Case 1: Entire line is fill color - most optimal case
        // Write minimal data: 1 pixel + 0x80
        writer.write_all(&[0x00]).map_err(StreamError::from)?; // repeat count = 1
        let fill_data = vec![fill_byte; chunk_bytes];
        writer.write_all(&fill_data).map_err(StreamError::from)?;
        writer.write_all(&[0x80]).map_err(StreamError::from)?; // clear to end of line
    } else if fill_pixels >= min_fill_pixels && end_pixel > 0 {
        // Case 2: Significant trailing fill pixels
        // Compress the non-fill portion normally
        let mut i = 0usize;
        while i < end_pixel {
            let remaining = end_pixel - i;
            
            // Get current pixel
            let start = i * chunk_bytes;
            let current_pixel = &line[start..start + chunk_bytes];
            
            // Count how many consecutive pixels are the same
            let mut repeat_count = 1usize;
            while repeat_count < remaining && repeat_count < 128 {
                let next_start = (i + repeat_count) * chunk_bytes;
                let next_pixel = &line[next_start..next_start + chunk_bytes];
                if current_pixel == next_pixel {
                    repeat_count += 1;
                } else {
                    break;
                }
            }
            
            if repeat_count >= 2 {
                // Use repeat run
                let count_byte = (repeat_count - 1) as u8;
                writer.write_all(&[count_byte]).map_err(StreamError::from)?;
                writer.write_all(current_pixel).map_err(StreamError::from)?;
                i += repeat_count;
            } else {
                // Use literal run
                let mut lit_len = 1usize;
                while lit_len < remaining && lit_len < 129 {
                    let next_start = (i + lit_len) * chunk_bytes;
                    
                    if lit_len + 1 < remaining {
                        let next_next_start = (i + lit_len + 1) * chunk_bytes;
                        let next_pixel = &line[next_start..next_start + chunk_bytes];
                        let next_next_pixel = &line[next_next_start..next_next_start + chunk_bytes];
                        if next_pixel == next_next_pixel {
                            break;
                        }
                    }
                    lit_len += 1;
                }
                
                let count_byte = (257 - lit_len) as u8;
                writer.write_all(&[count_byte]).map_err(StreamError::from)?;
                let end = start + lit_len * chunk_bytes;
                writer.write_all(&line[start..end]).map_err(StreamError::from)?;
                i += lit_len;
            }
        }
        
        // Write 0x80 to clear to end of line
        writer.write_all(&[0x80]).map_err(StreamError::from)?;
    } else {
        // Case 3: No significant trailing fill, use normal compression
        pack_line(writer, line, chunk_bytes)?;
    }
    
    Ok(())
}

fn pack_page_from_buf<W: Write>(writer: &mut W,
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
        
        // Count how many consecutive rows are the same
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
        
        // Write line repeat count (0-255, means repeat 1-256 times)
        writer.write_all(&[(repeat_count - 1) as u8]).map_err(StreamError::from)?;
        
        // Compress and write the line data (only once)
        pack_line(writer, current_line, chunk_bytes)?;
        
        row += repeat_count;
    }
    Ok(())
}


/// Pack page with statistics
pub fn pack_page_with_stats<W: Write>(writer: &mut W,
                                      pixels: &[u8],
                                      chunk_bytes: usize,
                                      bytes_per_line: usize,
                                      height: usize) -> Result<CompressionStats, StreamError> {
    if pixels.len() != bytes_per_line * height {
        return Err(StreamError::IO(io::Error::new(io::ErrorKind::InvalidInput, "pixels buffer size mismatch")));
    }

    let original_size = pixels.len();
    let mut compressed_data = Vec::new();
    let mut stats = CompressionStats {
        original_size,
        compressed_size: 0,
        total_lines: height,
        repeated_lines: 0,
        unique_lines: 0,
    };

    let mut row = 0;
    while row < height {
        let start = row * bytes_per_line;
        let end = start + bytes_per_line;
        let current_line = &pixels[start..end];
        
        // Count how many consecutive rows are the same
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
        
        // Update statistics
        stats.unique_lines += 1;
        if repeat_count > 1 {
            stats.repeated_lines += repeat_count - 1;
        }
        
        // Write line repeat count
        compressed_data.push((repeat_count - 1) as u8);
        
        // Compress and write the line data
        pack_line(&mut compressed_data, current_line, chunk_bytes)?;
        
        row += repeat_count;
    }
    
    stats.compressed_size = compressed_data.len();
    writer.write_all(&compressed_data).map_err(StreamError::from)?;
    Ok(stats)
}

/// Pack page with CUPS 0x80 optimization (no line repeat)
pub fn pack_page_cups_optimized<W: Write>(writer: &mut W,
                                          pixels: &[u8],
                                          chunk_bytes: usize,
                                          bytes_per_line: usize,
                                          height: usize,
                                          color_space: u32) -> Result<CompressionStats, StreamError> {
    if pixels.len() != bytes_per_line * height {
        return Err(StreamError::IO(io::Error::new(io::ErrorKind::InvalidInput, "pixels buffer size mismatch")));
    }

    let original_size = pixels.len();
    let mut compressed_data = Vec::new();
    let mut stats = CompressionStats {
        original_size,
        compressed_size: 0,
        total_lines: height,
        repeated_lines: 0,
        unique_lines: 0, // Will be calculated during processing
    };

    // CUPS mode: use line repeat + 0x80 optimization (dual optimization)
    let mut row = 0;
    while row < height {
        let start = row * bytes_per_line;
        let end = start + bytes_per_line;
        let current_line = &pixels[start..end];
        
        // Count how many consecutive rows are the same (restore line repeat logic)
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
        
        // Update statistics
        stats.unique_lines += 1;
        if repeat_count > 1 {
            stats.repeated_lines += repeat_count - 1;
        }
        
        // Write line repeat count (KEY: this was missing!)
        compressed_data.push((repeat_count - 1) as u8);
        
        // Compress with 0x80 optimization (difference from standard PWG)
        pack_line_with_eol(&mut compressed_data, current_line, chunk_bytes, color_space)?;
        
        row += repeat_count;
    }
    
    stats.compressed_size = compressed_data.len();
    writer.write_all(&compressed_data).map_err(StreamError::from)?;
    Ok(stats)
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
               reader: reader,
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
                Ok(len) if len == 0 => {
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
