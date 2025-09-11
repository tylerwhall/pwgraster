# pwgraster [![](http://meritbadge.herokuapp.com/pwgraster)](https://crates.io/crates/pwgraster) [![](https://docs.rs/pwgraster/badge.svg)](https://docs.rs/pwgraster)
Decoding of Printer Working Group Candidate Standard 5102.4-2012 raster images.

## Tools

- `pwg2png`: 读取 PWG，输出 PNG（需启用 feature `png`）。支持 `--dump` 参数输出 PWG 头部信息到文本文件。
- `png2pwg`: 读取 PNG，输出 PWG（需启用 feature `png`）。支持 1/8/16bpp 灰度，8/16bpp RGB；带 Alpha 的 PNG 会被去除 Alpha 后写入。

## Build

```
cargo build --features png
```

Bash编译需要使用下面的形式：
```
Bash(export PATH="/c/Program Files/Microsoft Visual
      Studio/2022/Enterprise/VC/Tools/MSVC/14.44.35207/bin/Hostx64/x64:$PATH"
      && cargo build --bin png2pwg --features p…)
```

## Usage

### PWG 转 PNG

```bash
# 基本转换
pwg2png <input.pwg>

# 指定输出文件
pwg2png <input.pwg> --output <output.png>

# 输出 PWG 头部信息（默认路径）
pwg2png <input.pwg> --dump

# 指定 dump 文件路径
pwg2png <input.pwg> --dump <dump.txt>

# 详细输出模式
pwg2png <input.pwg> --verbose

# 静默模式
pwg2png <input.pwg> --quiet
```

### PNG 转 PWG

```bash
# 基本转换
png2pwg <input.png>
```

生成文件将与输入同名，扩展名改为 `.png` 或 `.pwg`（除非使用 `--output` 指定）。

### Dump 功能说明

使用 `--dump` 参数可以将 PWG 文件的头部信息输出到文本文件，包括：
- **Synchronization Word**: PWG 格式标识符
- **Document Information**: 文档信息（页数等）
- **Media Settings**: 媒体设置（纸张大小、类型等）
- **Print Settings**: 打印设置（分辨率、方向、质量等）
- **Image Information**: 图像信息（尺寸、颜色空间、位深等）
- **Transform Settings**: 变换设置
- **Color Settings**: 颜色设置
- **Vendor Extensions**: 厂商扩展信息

这对于调试 PWG 文件格式问题或了解 PWG 文件内部结构非常有用。

## License

Licensed under either of

 * Apache License, Version 2.0, ([LICENSE-APACHE](LICENSE-APACHE) or http://www.apache.org/licenses/LICENSE-2.0)
 * MIT license ([LICENSE-MIT](LICENSE-MIT) or http://opensource.org/licenses/MIT)

at your option.

### Contribution

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall
be dual licensed as above, without any additional terms or conditions.
