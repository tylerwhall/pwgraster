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

## 安全限制

为了防止内存溢出和资源耗尽，此库实施了以下安全限制：

- **最大宽度**: 65,536 像素
- **最大高度**: 65,536 像素
- **最大总像素数**: 256M 像素
- **最大图像大小**: 1GB

这些限制是为了保护系统资源，不是 PWG 标准的一部分。如果您需要处理更大的图像，请考虑修改源代码中的相应常量。

## 实验性功能

### streaming 模块

`src/streaming.rs` 模块包含实验性的流式处理实现。

⚠️ **警告**: 此模块存在严重的协议不兼容问题，不应在生产环境中使用。主要问题包括：

- 错误的行协议解释（将首字节错误地解释为"行类型"而非行重复计数）
- 不完整的 PackBits 解码实现

**推荐**: 生产环境请使用 `codec::unpack_page()` 进行完整页面解码。

## CUPS 扩展支持

此库现已默认支持 CUPS 0x80 行尾优化扩展，能够同时处理：
- 标准 PWG 格式
- CUPS 扩展格式（使用 0x80 清除到行尾）

解码器会自动识别并正确处理两种格式。
