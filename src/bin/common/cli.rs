//! CLI参数定义和解析
//! 
//! 这个模块定义了pwg2png工具的命令行接口，包括所有支持的参数和选项。

use clap::Parser;
use std::path::PathBuf;

/// PWG到PNG格式转换工具的命令行参数
/// 
/// 这个结构体定义了所有可用的命令行选项，包括输入文件路径、
/// 可选的输出路径、详细模式和静默模式等。
#[derive(Parser, Debug, Clone)]
#[command(
    name = "pwg2png",
    version = "0.1.0", 
    about = "将PWG (Printer Working Group) 栅格图像转换为PNG格式",
    long_about = "这是一个命令行工具，用于将PWG (Printer Working Group) Candidate Standard 5102.4-2012栅格图像文件转换为标准PNG格式。支持1色灰度和3色RGB格式，位深支持8位和16位。\n\n支持的PWG格式:\n- 1色灰度图像 (8位/16位)\n- 3色RGB图像 (8位/16位)\n\n示例用法:\n  pwg2png input.pwg                    # 转换为同名PNG文件\n  pwg2png input.pwg -o output.png      # 指定输出文件名\n  pwg2png input.pwg -v                 # 详细输出\n  pwg2png input.pwg -q                 # 静默模式"
)]
pub struct Args {
    /// 输入的PWG文件路径
    /// 
    /// 指定要转换的PWG格式文件。文件必须符合PWG Candidate Standard 5102.4-2012规范。
    #[arg(
        value_name = "INPUT_FILE", 
        help = "要转换的PWG文件路径",
        long_help = "指定输入的PWG格式文件路径。文件必须是有效的PWG栅格图像文件。"
    )]
    pub input: PathBuf,
    
    /// 输出PNG文件路径（可选）
    /// 
    /// 如果未指定，将使用输入文件名并替换扩展名为.png
    #[arg(
        short = 'o', 
        long = "output", 
        value_name = "OUTPUT_FILE",
        help = "输出PNG文件路径",
        long_help = "指定输出PNG文件的路径。如果未提供，将自动使用输入文件名并替换扩展名为.png。支持相对路径和绝对路径。"
    )]
    pub output: Option<PathBuf>,
    
    /// 详细输出模式
    /// 
    /// 启用后会显示详细的转换进度信息，包括图像参数、文件路径和处理步骤。
    #[arg(
        short = 'v', 
        long = "verbose", 
        help = "显示详细的转换信息",
        long_help = "启用详细输出模式。会显示图像尺寸、颜色信息、文件路径以及每个处理步骤的进度信息。"
    )]
    pub verbose: bool,
    
    /// 静默模式
    /// 
    /// 启用后只在出错时输出信息，正常转换时不显示任何输出。
    /// 与详细模式互斥，不能同时使用。
    #[arg(
        short = 'q', 
        long = "quiet", 
        help = "静默模式，只在出错时输出信息",
        long_help = "启用静默模式。除了错误信息外，不会显示任何输出内容。适合在脚本或自动化环境中使用。与--verbose选项互斥。",
        conflicts_with = "verbose"
    )]
    pub quiet: bool,
    
    /// Dump PWG头部与解压逐行信息到文本文件
    /// 
    /// 输出同步字、PWG Raster页面头部以及图像数据解压的逐行过程（含CUPS 0x80优化）。
    /// 如果不指定路径，将使用输出PNG文件同名的.txt文件（当前仅输出首页）。
    #[arg(
        long = "dump",
        value_name = "PATH",
        help = "输出PWG头部与解压逐行trace到文本文件",
        long_help = "将PWG文件的同步字、页面头部字段以及图像数据解压的逐行解析过程写入文本文件（含CUPS 0x80行尾标记）。若不指定路径，将使用输出PNG文件同名的.txt文件；当前仅输出首页的trace。\n\n示例：\n  pwg2png input.pwg --dump              # 输出到input.txt\n  pwg2png input.pwg --dump info.txt     # 输出到info.txt\n  pwg2png input.pwg -o out.png --dump   # 输出到out.txt"
    )]
    pub dump: Option<Option<PathBuf>>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use clap::Parser;

    #[test]
    fn test_basic_args() {
        let args = Args::try_parse_from(&["pwg2png", "test.pwg"]).unwrap();
        assert_eq!(args.input, PathBuf::from("test.pwg"));
        assert_eq!(args.output, None);
        assert!(!args.verbose);
        assert!(!args.quiet);
    }

    #[test]
    fn test_output_arg() {
        let args = Args::try_parse_from(&["pwg2png", "test.pwg", "-o", "custom.png"]).unwrap();
        assert_eq!(args.input, PathBuf::from("test.pwg"));
        assert_eq!(args.output, Some(PathBuf::from("custom.png")));
    }

    #[test]
    fn test_verbose_flag() {
        let args = Args::try_parse_from(&["pwg2png", "test.pwg", "--verbose"]).unwrap();
        assert!(args.verbose);
        assert!(!args.quiet);
    }

    #[test]
    fn test_quiet_flag() {
        let args = Args::try_parse_from(&["pwg2png", "test.pwg", "-q"]).unwrap();
        assert!(args.quiet);
        assert!(!args.verbose);
    }

    #[test]
    fn test_verbose_quiet_conflict() {
        let result = Args::try_parse_from(&["pwg2png", "test.pwg", "-v", "-q"]);
        assert!(result.is_err());
    }

    #[test]
    fn test_missing_input() {
        let result = Args::try_parse_from(&["pwg2png"]);
        assert!(result.is_err());
    }
    
    #[test]
    fn test_dump_flag_without_path() {
        let args = Args::try_parse_from(&["pwg2png", "test.pwg", "--dump"]).unwrap();
        assert_eq!(args.dump, Some(None));
    }
    
    #[test]
    fn test_dump_flag_with_path() {
        let args = Args::try_parse_from(&["pwg2png", "test.pwg", "--dump", "info.txt"]).unwrap();
        assert_eq!(args.dump, Some(Some(PathBuf::from("info.txt"))));
    }
    
    #[test]
    fn test_dump_with_output() {
        let args = Args::try_parse_from(&["pwg2png", "test.pwg", "-o", "out.png", "--dump"]).unwrap();
        assert_eq!(args.output, Some(PathBuf::from("out.png")));
        assert_eq!(args.dump, Some(None));
    }
}