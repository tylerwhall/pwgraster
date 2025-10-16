# pwgraster [![](http://meritbadge.herokuapp.com/pwgraster)](https://crates.io/crates/pwgraster) [![](https://docs.rs/pwgraster/badge.svg)](https://docs.rs/pwgraster)
Decoding of Printer Working Group Candidate Standard 5102.4-2012 raster images.

## Tools

- `pwg2png`: 读取 PWG，输出 PNG（需启用 feature `png`）。支持 `--dump` 参数输出 PWG 头部信息到文本文件。
- `png2pwg`: 读取 PNG，输出 PWG（需启用 feature `png`）。支持 1/8/16bpp 灰度，8/16bpp RGB；带 Alpha 的 PNG 会被去除 Alpha 后写入。

## Build

### 标准编译

#### Debug 版本（开发调试）

```bash
cargo build --features png
```

生成位置：`target/debug/`

#### Release 版本（生产使用，推荐）

```bash
cargo build --release --features png
```

生成位置：`target/release/`

**Release vs Debug**：
- **Debug**: 编译快，包含调试信息，未优化，文件较大
- **Release**: 编译慢，优化性能，体积更小，运行速度快 **（推荐生产使用）**

### Windows Git Bash 编译

Windows下使用Git Bash需要设置正确的MSVC链接器路径：

```bash
# 设置PATH（一次性，在当前shell会话有效）
export PATH="/c/Program Files/Microsoft Visual Studio/2022/Enterprise/VC/Tools/MSVC/14.44.35207/bin/Hostx64/x64:$PATH"

# Debug版本（开发调试）
cargo build --features png

# Release版本（生产使用，推荐）
cargo build --release --features png

# 只编译特定工具（Release版本）
cargo build --release --bin png2pwg --features png  # PNG转PWG工具
cargo build --release --bin pwg2png --features png  # PWG转PNG工具
```

**验证编译结果**：

```bash
# Debug版本
ls -lh target/debug/*.exe
./target/debug/png2pwg.exe --help

# Release版本（推荐）
ls -lh target/release/*.exe
./target/release/png2pwg.exe --help
./target/release/pwg2png.exe --help
```

**注意**：
- MSVC版本号（`14.44.35207`）可能因Visual Studio版本而异
- Release版本性能更优，文件更小，**推荐生产环境使用**
- Debug版本包含调试信息，适合开发调试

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
# 基本转换（默认300 DPI）
png2pwg <input.png>

# 使用配置文件
png2pwg <input.png> --config examples/letter-300dpi.json

# 命令行参数覆盖配置文件
png2pwg <input.png> --config examples/a4-600dpi.json --dpi 1200

# 指定纸张类型和规格
png2pwg <input.png> --dpi 600 --media-type photographic --page-size-name na_letter_8.5x11in

# 非对称DPI（不同的水平和垂直分辨率）
png2pwg <input.png> --dpi-x 4800 --dpi-y 1200

# 使用非对称DPI配置文件
png2pwg <input.png> --config examples/a4-4800x1200.json

# 指定输出文件
png2pwg <input.png> --output <output.pwg>

# 强制覆盖已存在的文件
png2pwg <input.png> --force

# 使用PWG模板文件（复制头部设置）
png2pwg <input.png> <template.pwg> --output <output.pwg>
```

生成文件将与输入同名，扩展名改为 `.png` 或 `.pwg`（除非使用 `--output` 指定）。

#### 配置文件支持

png2pwg 支持使用 JSON 配置文件来设置 PWG 元数据字段，包括：

- **dpi**: 分辨率（默认 300），用于X和Y方向相同分辨率
- **dpi_x**: X方向（水平）分辨率 - 可选，用于非对称DPI，覆盖dpi
- **dpi_y**: Y方向（垂直）分辨率 - 可选，用于非对称DPI，覆盖dpi
- **media_type**: 纸张类型（如 `stationery`, `photographic`, `transparency`）
- **page_size_name**: 纸张规格名称（如 `na_letter_8.5x11in`, `iso_a4_210x297mm`）
- **media_color**: 纸张颜色（如 `white`, `ivory`）
- **print_content_optimize**: 打印内容优化（如 `auto`, `photo`, `graphics`, `text`, `text-and-graphics`）

**示例配置文件** (`examples/letter-300dpi.json`):

```json
{
  "dpi": 300,
  "media_type": "stationery",
  "page_size_name": "na_letter_8.5x11in",
  "media_color": "white",
  "print_content_optimize": "auto"
}
```

**预定义配置**：

标准对称DPI：
- `examples/letter-300dpi.json` - Letter纸张，300 DPI
- `examples/letter-600dpi.json` - Letter纸张，600 DPI
- `examples/a4-300dpi.json` - A4纸张，300 DPI
- `examples/a4-600dpi.json` - A4纸张，600 DPI
- `examples/photo-4x6-300dpi.json` - 4×6英寸相片，300 DPI

非对称DPI（高级）：
- `examples/asymmetric-4800x1200.json` - Letter纸张，4800×1200 DPI
- `examples/a4-4800x1200.json` - A4纸张，4800×1200 DPI

详细说明请参阅 [examples/README.md](examples/README.md)。

**PageSize 自动计算**：

PageSize（物理页面尺寸）会根据图像尺寸和 DPI 自动计算：

```
PageSize.width = (Width像素 × 72) / DPI_X
PageSize.height = (Height像素 × 72) / DPI_Y
```

示例：
- 2550×3300像素 @ 300 DPI → 612×792点（Letter纸张，8.5"×11"）
- 2480×3508像素 @ 300 DPI → 595×842点（A4纸张，210mm×297mm）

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
