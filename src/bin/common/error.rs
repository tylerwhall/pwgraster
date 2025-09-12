//! 错误处理模块
//! 
//! 这个模块定义了所有可能的错误类型，并提供了统一的错误处理机制。
//! 所有错误都实现了用户友好的中文错误消息。

use std::fmt;
use std::path::PathBuf;
use pwgraster::{StreamError, PWG_SYNC_WORD};

/// CLI应用程序的统一错误类型
/// 
/// 这个枚举涵盖了PWG到PNG转换过程中可能遇到的所有错误情况，
/// 包括文件系统错误、格式错误、不支持的特性等。
#[derive(Debug)]
pub enum CliError {
    /// 输入文件不存在
    FileNotFound(PathBuf),
    
    /// 文件权限不足
    PermissionDenied(PathBuf),
    
    /// IO操作失败（读取、写入等）
    IoError(std::io::Error),
    
    /// PWG格式解析错误
    PwgError(StreamError),
    
    /// PWG头部验证失败
    InvalidPwgHeader(String),
    
    /// PWG同步字错误
    BadSyncWord([u8; 4]),
    
    /// 不支持的颜色格式
    UnsupportedColorFormat(u32),
    
    /// 不支持的位深
    UnsupportedBitDepth(u32),
    
    /// PNG编码错误
    PngError(png::EncodingError),
    
    /// Dump文件写入错误
    DumpFailed(std::io::Error),
}

impl fmt::Display for CliError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CliError::FileNotFound(path) => {
                write!(f, "❌ 文件不存在：'{}'", path.display())?;
                write!(f, "\n💡 请检查：")? ;
                write!(f, "\n   • 文件路径是否正确")?;
                write!(f, "\n   • 文件名拼写是否正确")?;
                write!(f, "\n   • 文件是否已被删除或移动")
            },
            CliError::PermissionDenied(path) => {
                write!(f, "❌ 权限不足：无法访问文件 '{}'", path.display())?;
                write!(f, "\n💡 解决方案：")?;
                write!(f, "\n   • 检查文件权限设置")?;
                write!(f, "\n   • 使用管理员权限运行")?;
                write!(f, "\n   • 确认文件未被其他程序占用")
            },
            CliError::IoError(e) => {
                write!(f, "❌ IO错误：{}", e)?;
                write!(f, "\n💡 这通常是由于磁盘空间不足、权限问题或文件被占用导致的")
            },
            CliError::PwgError(e) => {
                use pwgraster::StreamError::*;
                match e {
                    HeaderError(err) => {
                        write!(f, "❌ PWG头部错误：{:?}", err)?;
                        write!(f, "\n💡 文件头部损坏或格式不正确")
                    },
                    IO(io_err) => {
                        write!(f, "❌ 读取PWG文件时发生IO错误：{}", io_err)?;
                        write!(f, "\n💡 检查文件是否完整，磁盘是否有问题")
                    },
                    BadSyncWord => {
                        write!(f, "❌ PWG同步字错误")?;
                        write!(f, "\n💡 文件不是有效的PWG格式，或文件已损坏")
                    },
                    LineOverflow => {
                        write!(f, "❌ 行数据溢出")?;
                        write!(f, "\n💡 PWG文件的行数据超出预期，文件可能已损坏")
                    },
                    HeightOverflow => {
                        write!(f, "❌ 图像高度溢出")?;
                        write!(f, "\n💡 解码的行数超过了声明的图像高度")
                    },
                    UnsupportedBpp => {
                        write!(f, "❌ 不支持的每像素位数")?;
                        write!(f, "\n💡 当前仅支持特定的位深格式")
                    },
                    ImageTooLarge { width, height, description } => {
                        write!(f, "❌ 图像尺寸过大 ({}x{}): {}", width, height, description)?;
                        write!(f, "\n💡 图像尺寸超出安全限制，以防止内存溢出或过度消耗系统资源")
                    },
                }
            },
            CliError::InvalidPwgHeader(msg) => {
                write!(f, "❌ PWG头部验证失败：{}", msg)?;
                write!(f, "\n💡 文件可能已损坏或不是标准PWG格式")
            },
            CliError::BadSyncWord(sync) => {
                write!(f, "❌ PWG同步字错误：发现 {:?}，期望 {:?}", sync, PWG_SYNC_WORD)?;
                write!(f, "\n💡 这不是有效的PWG文件，或文件已损坏")
            },
            CliError::UnsupportedColorFormat(colors) => {
                write!(f, "❌ 不支持的颜色格式：{} 色", colors)?;
                write!(f, "\n💡 当前仅支持：")?;
                write!(f, "\n   • 1色灰度图像")?;
                write!(f, "\n   • 3色RGB图像")
            },
            CliError::UnsupportedBitDepth(bpc) => {
                write!(f, "❌ 不支持的位深：{} 位", bpc)?;
                write!(f, "\n💡 当前仅支持8位和16位颜色深度")
            },
            CliError::PngError(e) => {
                write!(f, "❌ PNG编码错误：{}", e)?;
                write!(f, "\n💡 可能是输出路径无效或磁盘空间不足")
            },
            CliError::DumpFailed(e) => {
                write!(f, "❌ Dump文件写入失败：{}", e)?;
                write!(f, "\n💡 请检查输出路径权限和磁盘空间")
            },
        }
    }
}

impl std::error::Error for CliError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            CliError::IoError(e) => Some(e),
            // StreamError doesn't implement Error trait, so we can't include it
            CliError::PngError(e) => Some(e),
            _ => None,
        }
    }
}

// 自动转换实现
impl From<std::io::Error> for CliError {
    fn from(error: std::io::Error) -> Self {
        CliError::IoError(error)
    }
}

impl From<StreamError> for CliError {
    fn from(error: StreamError) -> Self {
        CliError::PwgError(error)
    }
}

impl From<png::EncodingError> for CliError {
    fn from(error: png::EncodingError) -> Self {
        CliError::PngError(error)
    }
}

/// CLI操作的结果类型
/// 
/// 这是一个类型别名，简化了返回CliError的Result类型的使用。
pub type CliResult<T> = Result<T, CliError>;

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn test_file_not_found_display() {
        let error = CliError::FileNotFound(PathBuf::from("test.pwg"));
        let display = format!("{}", error);
        assert!(display.contains("文件不存在"));
        assert!(display.contains("test.pwg"));
    }

    #[test]
    fn test_bad_sync_word_display() {
        let error = CliError::BadSyncWord([1, 2, 3, 4]);
        let display = format!("{}", error);
        assert!(display.contains("同步字错误"));
        assert!(display.contains("[1, 2, 3, 4]"));
    }

    #[test]
    fn test_unsupported_color_format_display() {
        let error = CliError::UnsupportedColorFormat(4);
        let display = format!("{}", error);
        assert!(display.contains("不支持的颜色格式"));
        assert!(display.contains("4 色"));
    }

    #[test]
    fn test_error_chain() {
        let io_error = std::io::Error::new(std::io::ErrorKind::NotFound, "File not found");
        let cli_error = CliError::from(io_error);
        
        match cli_error {
            CliError::IoError(_) => {}, // Expected
            _ => panic!("Unexpected error type"),
        }
    }
}