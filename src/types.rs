//! PWG Raster数据类型定义
//! 
//! 实现了PWG Candidate Standard 5102.4-2012中定义的所有数据类型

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
                .map(CString)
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