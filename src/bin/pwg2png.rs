mod pwg2png_lib;

use pwg2png_lib::cli::Args;
use pwg2png_lib::convert;
use clap::Parser;



/// 应用程序入口点
/// 
/// 解析命令行参数并执行PWG到PNG的转换操作。
/// 所有错误都会以用户友好的方式显示，并返回适当的退出码。
fn main() {
    // 解析命令行参数
    let args = match Args::try_parse() {
        Ok(args) => args,
        Err(e) => {
            // clap会自动处理--help和--version，这里处理其他错误
            e.exit();
        }
    };
    
    // 执行转换并处理错误
    if let Err(e) = convert::pwg_to_png(args) {
        eprintln!("{}", e);
        std::process::exit(1);
    }
}
