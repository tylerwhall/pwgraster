//! PWG 配置模块
//!
//! 提供 JSON 配置文件支持，用于设置 PWG 栅格图像的元数据字段。

use serde::{Deserialize, Serialize};
use std::error::Error;
use std::fs;
use std::path::Path;

/// PWG 转换配置
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct PwgConfig {
    /// DPI 分辨率 (300, 600, 1200, 4800 等) - 用于X和Y方向相同分辨率
    pub dpi: u32,

    /// X方向（水平）DPI分辨率 - 可选，如果指定则覆盖dpi
    pub dpi_x: Option<u32>,

    /// Y方向（垂直）DPI分辨率 - 可选，如果指定则覆盖dpi
    pub dpi_y: Option<u32>,

    /// 纸张类型 (如 "plain", "photo", "glossy", "transparency")
    pub media_type: Option<String>,

    /// 纸张规格名称 (如 "na_letter_8.5x11in", "iso_a4_210x297mm")
    pub page_size_name: Option<String>,

    /// 纸张颜色 (如 "white", "ivory", "blue")
    pub media_color: Option<String>,

    /// 打印内容优化 (如 "auto", "photo", "graphics", "text", "text-and-graphics")
    pub print_content_optimize: Option<String>,

    /// 自定义物理页面尺寸（PostScript 点，优先级高于自动计算）
    pub page_size_override: Option<PageSizeOverride>,
}

/// 自定义页面尺寸（PostScript 点：1/72 英寸）
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PageSizeOverride {
    /// 宽度（PostScript 点）
    pub width_points: u32,
    /// 高度（PostScript 点）
    pub height_points: u32,
}

impl Default for PwgConfig {
    fn default() -> Self {
        Self {
            dpi: 300,
            dpi_x: None,
            dpi_y: None,
            media_type: None,
            page_size_name: None,
            media_color: None,
            print_content_optimize: None,
            page_size_override: None,
        }
    }
}

impl PwgConfig {
    /// 从 JSON 文件加载配置
    ///
    /// # 示例
    ///
    /// ```no_run
    /// use pwgraster::config::PwgConfig;
    ///
    /// let config = PwgConfig::from_file("letter-300dpi.json").unwrap();
    /// println!("DPI: {}", config.dpi);
    /// ```
    pub fn from_file<P: AsRef<Path>>(path: P) -> Result<Self, Box<dyn Error>> {
        let content = fs::read_to_string(path)?;
        let config = serde_json::from_str(&content)?;
        Ok(config)
    }

    /// 从 JSON 字符串加载配置
    ///
    /// # 示例
    ///
    /// ```
    /// use pwgraster::config::PwgConfig;
    ///
    /// let json = r#"{"dpi": 600, "media_type": "photo"}"#;
    /// let config = PwgConfig::from_json(json).unwrap();
    /// assert_eq!(config.dpi, 600);
    /// ```
    pub fn from_json(json: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(json)
    }

    /// 获取预定义配置
    ///
    /// 支持的预设：
    /// - "letter-300dpi": Letter 纸张，300 DPI，普通纸
    /// - "letter-600dpi": Letter 纸张，600 DPI，普通纸
    /// - "a4-300dpi": A4 纸张，300 DPI，普通纸
    /// - "a4-600dpi": A4 纸张，600 DPI，普通纸
    /// - "photo-4x6-300dpi": 4x6 英寸相片，300 DPI
    ///
    /// # 示例
    ///
    /// ```
    /// use pwgraster::config::PwgConfig;
    ///
    /// let config = PwgConfig::preset("letter-300dpi").unwrap();
    /// assert_eq!(config.dpi, 300);
    /// ```
    pub fn preset(name: &str) -> Option<Self> {
        match name {
            "letter-300dpi" => Some(Self {
                dpi: 300,
                dpi_x: None,
                dpi_y: None,
                media_type: Some("stationery".to_string()),
                page_size_name: Some("na_letter_8.5x11in".to_string()),
                media_color: Some("white".to_string()),
                print_content_optimize: Some("auto".to_string()),
                page_size_override: None,
            }),
            "letter-600dpi" => Some(Self {
                dpi: 600,
                dpi_x: None,
                dpi_y: None,
                media_type: Some("stationery".to_string()),
                page_size_name: Some("na_letter_8.5x11in".to_string()),
                media_color: Some("white".to_string()),
                print_content_optimize: Some("auto".to_string()),
                page_size_override: None,
            }),
            "a4-300dpi" => Some(Self {
                dpi: 300,
                dpi_x: None,
                dpi_y: None,
                media_type: Some("stationery".to_string()),
                page_size_name: Some("iso_a4_210x297mm".to_string()),
                media_color: Some("white".to_string()),
                print_content_optimize: Some("auto".to_string()),
                page_size_override: None,
            }),
            "a4-600dpi" => Some(Self {
                dpi: 600,
                dpi_x: None,
                dpi_y: None,
                media_type: Some("stationery".to_string()),
                page_size_name: Some("iso_a4_210x297mm".to_string()),
                media_color: Some("white".to_string()),
                print_content_optimize: Some("auto".to_string()),
                page_size_override: None,
            }),
            "photo-4x6-300dpi" => Some(Self {
                dpi: 300,
                dpi_x: None,
                dpi_y: None,
                media_type: Some("photographic".to_string()),
                page_size_name: Some("na_index-4x6_4x6in".to_string()),
                media_color: Some("white".to_string()),
                print_content_optimize: Some("photo".to_string()),
                page_size_override: None,
            }),
            _ => None,
        }
    }

    /// 将配置导出为 JSON 字符串
    ///
    /// # 示例
    ///
    /// ```
    /// use pwgraster::config::PwgConfig;
    ///
    /// let config = PwgConfig::preset("letter-300dpi").unwrap();
    /// let json = config.to_json_pretty().unwrap();
    /// println!("{}", json);
    /// ```
    pub fn to_json_pretty(&self) -> Result<String, serde_json::Error> {
        serde_json::to_string_pretty(self)
    }

    /// 获取X方向（水平）DPI分辨率
    ///
    /// 如果指定了 `dpi_x`，返回该值；否则返回 `dpi`
    ///
    /// # 示例
    ///
    /// ```
    /// use pwgraster::config::PwgConfig;
    ///
    /// let mut config = PwgConfig::default();
    /// assert_eq!(config.get_dpi_x(), 300);  // 使用默认的 dpi
    ///
    /// config.dpi_x = Some(4800);
    /// assert_eq!(config.get_dpi_x(), 4800);  // 使用指定的 dpi_x
    /// ```
    pub fn get_dpi_x(&self) -> u32 {
        self.dpi_x.unwrap_or(self.dpi)
    }

    /// 获取Y方向（垂直）DPI分辨率
    ///
    /// 如果指定了 `dpi_y`，返回该值；否则返回 `dpi`
    ///
    /// # 示例
    ///
    /// ```
    /// use pwgraster::config::PwgConfig;
    ///
    /// let mut config = PwgConfig::default();
    /// assert_eq!(config.get_dpi_y(), 300);  // 使用默认的 dpi
    ///
    /// config.dpi_y = Some(1200);
    /// assert_eq!(config.get_dpi_y(), 1200);  // 使用指定的 dpi_y
    /// ```
    pub fn get_dpi_y(&self) -> u32 {
        self.dpi_y.unwrap_or(self.dpi)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_default_config() {
        let config = PwgConfig::default();
        assert_eq!(config.dpi, 300);
        assert!(config.media_type.is_none());
    }

    #[test]
    fn test_from_json() {
        let json = r#"{
            "dpi": 600,
            "media_type": "photo",
            "page_size_name": "na_letter_8.5x11in"
        }"#;
        let config = PwgConfig::from_json(json).unwrap();
        assert_eq!(config.dpi, 600);
        assert_eq!(config.media_type.as_deref(), Some("photo"));
        assert_eq!(config.page_size_name.as_deref(), Some("na_letter_8.5x11in"));
    }

    #[test]
    fn test_preset_letter() {
        let config = PwgConfig::preset("letter-300dpi").unwrap();
        assert_eq!(config.dpi, 300);
        assert_eq!(config.page_size_name.as_deref(), Some("na_letter_8.5x11in"));
    }

    #[test]
    fn test_preset_a4() {
        let config = PwgConfig::preset("a4-600dpi").unwrap();
        assert_eq!(config.dpi, 600);
        assert_eq!(config.page_size_name.as_deref(), Some("iso_a4_210x297mm"));
    }

    #[test]
    fn test_preset_photo() {
        let config = PwgConfig::preset("photo-4x6-300dpi").unwrap();
        assert_eq!(config.dpi, 300);
        assert_eq!(config.media_type.as_deref(), Some("photographic"));
        assert_eq!(config.print_content_optimize.as_deref(), Some("photo"));
    }

    #[test]
    fn test_unknown_preset() {
        let config = PwgConfig::preset("unknown");
        assert!(config.is_none());
    }

    #[test]
    fn test_dpi_x_y_defaults() {
        let config = PwgConfig::default();
        assert_eq!(config.get_dpi_x(), 300);
        assert_eq!(config.get_dpi_y(), 300);
    }

    #[test]
    fn test_dpi_x_y_override() {
        let json = r#"{
            "dpi": 300,
            "dpi_x": 4800,
            "dpi_y": 1200
        }"#;
        let config = PwgConfig::from_json(json).unwrap();
        assert_eq!(config.dpi, 300);
        assert_eq!(config.get_dpi_x(), 4800);
        assert_eq!(config.get_dpi_y(), 1200);
    }

    #[test]
    fn test_dpi_x_only() {
        let json = r#"{
            "dpi": 600,
            "dpi_x": 4800
        }"#;
        let config = PwgConfig::from_json(json).unwrap();
        assert_eq!(config.get_dpi_x(), 4800);
        assert_eq!(config.get_dpi_y(), 600);  // 使用 dpi 值
    }

    #[test]
    fn test_dpi_y_only() {
        let json = r#"{
            "dpi": 600,
            "dpi_y": 1200
        }"#;
        let config = PwgConfig::from_json(json).unwrap();
        assert_eq!(config.get_dpi_x(), 600);   // 使用 dpi 值
        assert_eq!(config.get_dpi_y(), 1200);
    }
}
