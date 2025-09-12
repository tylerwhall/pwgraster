//! PWG Raster错误类型定义

use std::io;
use std::fmt;
use std::error::Error as StdError;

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
    /// BytesPerLine field doesn't match calculated value
    BytesPerLineMismatch { expected: u32, actual: u32 },
}

#[derive(Debug)]
pub struct Error {
    pub(crate) field: &'static str,
    pub(crate) offset: usize,
    pub(crate) err: ErrorKind,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "header error at field '{}' (offset {}): {:?}", self.field, self.offset, self.err)
    }
}

impl StdError for Error {}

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
    /// Image dimensions are too large (risk of integer overflow or excessive memory usage)
    ImageTooLarge {
        width: u32,
        height: u32,
        description: &'static str,
    },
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

impl fmt::Display for StreamError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            StreamError::HeaderError(e) => write!(f, "Header error: {}", e),
            StreamError::IO(e) => write!(f, "IO error: {}", e),
            StreamError::BadSyncWord => write!(f, "Invalid sync word"),
            StreamError::LineOverflow => write!(f, "Line overflow"),
            StreamError::HeightOverflow => write!(f, "Height overflow"),
            StreamError::UnsupportedBpp => write!(f, "Unsupported bits per pixel"),
            StreamError::ImageTooLarge { width, height, description } => {
                write!(f, "Image too large ({}x{}): {}", width, height, description)
            }
        }
    }
}

impl StdError for StreamError {}