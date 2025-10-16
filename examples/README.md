# PWG配置文件示例

本目录包含预定义的PWG转换配置文件，用于png2pwg工具。

## 可用配置

### Letter纸张（8.5" × 11"）

- **letter-300dpi.json** - Letter纸张，300 DPI标准打印
- **letter-600dpi.json** - Letter纸张，600 DPI高质量打印

### A4纸张（210mm × 297mm）

- **a4-300dpi.json** - A4纸张，300 DPI标准打印
- **a4-600dpi.json** - A4纸张，600 DPI高质量打印

### 相片纸

- **photo-4x6-300dpi.json** - 4×6英寸相片，300 DPI

### 非对称DPI（高级）

- **asymmetric-4800x1200.json** - Letter纸张，非对称分辨率（水平4800 DPI，垂直1200 DPI）
- **a4-4800x1200.json** - A4纸张，非对称分辨率（水平4800 DPI，垂直1200 DPI）
  - 水平和垂直方向可以使用不同的分辨率

## 使用方法

```bash
# 使用预定义配置
png2pwg --config examples/letter-300dpi.json input.png

# 配置文件 + 命令行参数覆盖
png2pwg --config examples/a4-600dpi.json --dpi 1200 input.png
```

## 配置文件格式

```json
{
  "dpi": 300,
  "media_type": "stationery",
  "page_size_name": "na_letter_8.5x11in",
  "media_color": "white",
  "print_content_optimize": "auto"
}
```

### 字段说明

- **dpi**: 分辨率（常见值：300, 600, 1200, 4800）- 当X和Y方向相同时使用
- **dpi_x**: X方向（水平）分辨率 - 可选，用于非对称DPI，覆盖dpi
- **dpi_y**: Y方向（垂直）分辨率 - 可选，用于非对称DPI，覆盖dpi
- **media_type**: 纸张类型
  - `stationery` - 普通纸
  - `photographic` - 相片纸
  - `transparency` - 透明胶片
- **page_size_name**: 纸张规格名称（PWG标准）
  - `na_letter_8.5x11in` - Letter (US)
  - `iso_a4_210x297mm` - A4 (国际)
  - `na_index-4x6_4x6in` - 4×6相片
- **media_color**: 纸张颜色（如：`white`, `ivory`）
- **print_content_optimize**: 打印内容优化类型（根据内容类型优化打印质量）
  - `auto` - 自动选择（默认，由打印机根据内容自动判断）
  - `photo` - 相片优化（适合照片，优化色彩和渐变效果）
  - `graphics` - 图形优化（适合图表、插图，锐化边缘和鲜艳色彩）
  - `text` - 文本优化（适合文档，提高清晰度和对比度）
  - `text-and-graphics` - 文本与图形混合优化（适合包含文字和图像的混合内容）

## 自定义配置

您可以复制任一示例文件并修改参数以创建自己的配置：

```bash
cp examples/letter-300dpi.json my-config.json
# 编辑 my-config.json
png2pwg --config my-config.json input.png
```

### 非对称DPI配置示例

对于需要不同水平和垂直分辨率的应用：

```json
{
  "dpi": 300,
  "dpi_x": 4800,
  "dpi_y": 1200,
  "media_type": "stationery",
  "page_size_name": "na_letter_8.5x11in"
}
```

这将设置水平分辨率为4800 DPI，垂直分辨率为1200 DPI。

**命令行覆盖**：

```bash
# 使用配置文件中的非对称DPI
png2pwg --config examples/asymmetric-4800x1200.json input.png

# 命令行指定非对称DPI（覆盖配置文件）
png2pwg --dpi-x 4800 --dpi-y 1200 input.png

# 只覆盖X方向DPI
png2pwg --config examples/letter-300dpi.json --dpi-x 4800 input.png
```

## PageSize自动计算

PageSize字段（物理页面尺寸，PostScript点）会根据图像尺寸和DPI自动计算：

```
PageSize.width = (Width像素 × 72) / DPI_X
PageSize.height = (Height像素 × 72) / DPI_Y
```

示例：
- 2550×3300像素 @ 300 DPI → 612×792点（Letter纸张）
- 2480×3508像素 @ 300 DPI → 595×842点（A4纸张）

如需覆盖自动计算，可在配置中添加：

```json
{
  "dpi": 300,
  "page_size_override": {
    "width_points": 612,
    "height_points": 792
  }
}
```
