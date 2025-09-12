//! PWG栅格化库基准测试
//! 
//! 测试编解码性能和内存使用

use criterion::{black_box, criterion_group, criterion_main, Criterion, BenchmarkId};
use pwgraster::{write_pwg_page_with_stats, EncodeParams, CompressionMode};
use std::io::Cursor;

/// 生成测试图像数据
fn generate_test_image(width: u32, height: u32, colors: u32) -> Vec<u8> {
    let bytes_per_pixel = colors as usize;
    let size = (width * height) as usize * bytes_per_pixel;
    
    // 生成渐变图像数据
    let mut data = Vec::with_capacity(size);
    for y in 0..height {
        for x in 0..width {
            let value = ((x + y) % 256) as u8;
            for _ in 0..bytes_per_pixel {
                data.push(value);
            }
        }
    }
    data
}

/// 生成带有重复行的测试图像
fn generate_repetitive_image(width: u32, height: u32, colors: u32) -> Vec<u8> {
    let bytes_per_pixel = colors as usize;
    let bytes_per_line = (width as usize) * bytes_per_pixel;
    let mut data = Vec::with_capacity((width * height) as usize * bytes_per_pixel);
    
    // 生成10种不同的行，然后重复
    let pattern_count = 10;
    let mut patterns = Vec::new();
    for i in 0..pattern_count {
        let mut line = Vec::with_capacity(bytes_per_line);
        for _ in 0..width {
            for _ in 0..bytes_per_pixel {
                line.push((i * 25) as u8);
            }
        }
        patterns.push(line);
    }
    
    // 重复这些模式
    for y in 0..height {
        let pattern_idx = (y as usize) % pattern_count;
        data.extend_from_slice(&patterns[pattern_idx]);
    }
    
    data
}

/// 基准测试：PWG编码性能
fn bench_pwg_encoding(c: &mut Criterion) {
    let mut group = c.benchmark_group("pwg_encoding");
    
    // 测试不同大小的图像
    for (width, height) in [(100, 100), (500, 500), (1000, 1000)].iter() {
        let image_data = generate_test_image(*width, *height, 3);
        let params = EncodeParams {
            width: *width,
            height: *height,
            bits_per_color: 8,
            num_colors: 3,
            color_space: 19, // sRGB
            hw_res_dpi_x: 300,
            hw_res_dpi_y: 300,
            total_page_count: 1,
            header_template: None,
        };
        
        group.bench_with_input(
            BenchmarkId::new("standard", format!("{}x{}", width, height)),
            &(&params, &image_data),
            |b, (params, data)| {
                b.iter(|| {
                    let mut output = Cursor::new(Vec::new());
                    write_pwg_page_with_stats(
                        &mut output,
                        params,
                        black_box(data),
                        true,
                        CompressionMode::StandardPWG,
                    ).unwrap();
                });
            },
        );
        
        group.bench_with_input(
            BenchmarkId::new("cups", format!("{}x{}", width, height)),
            &(&params, &image_data),
            |b, (params, data)| {
                b.iter(|| {
                    let mut output = Cursor::new(Vec::new());
                    write_pwg_page_with_stats(
                        &mut output,
                        params,
                        black_box(data),
                        true,
                        CompressionMode::CupsOptimized,
                    ).unwrap();
                });
            },
        );
    }
    
    group.finish();
}

/// 基准测试：行重复压缩效率
fn bench_repetitive_compression(c: &mut Criterion) {
    let mut group = c.benchmark_group("repetitive_compression");
    
    let width = 1000;
    let height = 1000;
    
    // 测试重复图像
    let repetitive_data = generate_repetitive_image(width, height, 3);
    let params = EncodeParams {
        width,
        height,
        bits_per_color: 8,
        num_colors: 3,
        color_space: 19,
        hw_res_dpi_x: 300,
        hw_res_dpi_y: 300,
        total_page_count: 1,
        header_template: None,
    };
    
    group.bench_with_input(
        BenchmarkId::new("repetitive", "1000x1000"),
        &(&params, &repetitive_data),
        |b, (params, data)| {
            b.iter(|| {
                let mut output = Cursor::new(Vec::new());
                write_pwg_page_with_stats(
                    &mut output,
                    params,
                    black_box(data),
                    true,
                    CompressionMode::StandardPWG,
                ).unwrap();
            });
        },
    );
    
    // 测试随机图像（无重复）
    let random_data = generate_test_image(width, height, 3);
    group.bench_with_input(
        BenchmarkId::new("random", "1000x1000"),
        &(&params, &random_data),
        |b, (params, data)| {
            b.iter(|| {
                let mut output = Cursor::new(Vec::new());
                write_pwg_page_with_stats(
                    &mut output,
                    params,
                    black_box(data),
                    true,
                    CompressionMode::StandardPWG,
                ).unwrap();
            });
        },
    );
    
    group.finish();
}

/// 基准测试：不同颜色深度
fn bench_color_depths(c: &mut Criterion) {
    let mut group = c.benchmark_group("color_depths");
    
    let width = 500;
    let height = 500;
    
    // 8位灰度
    let gray_8bit = generate_test_image(width, height, 1);
    let params_gray_8 = EncodeParams {
        width,
        height,
        bits_per_color: 8,
        num_colors: 1,
        color_space: 18, // sGray
        hw_res_dpi_x: 300,
        hw_res_dpi_y: 300,
        total_page_count: 1,
        header_template: None,
    };
    
    group.bench_with_input(
        BenchmarkId::new("gray", "8bit"),
        &(&params_gray_8, &gray_8bit),
        |b, (params, data)| {
            b.iter(|| {
                let mut output = Cursor::new(Vec::new());
                write_pwg_page_with_stats(
                    &mut output,
                    params,
                    black_box(data),
                    true,
                    CompressionMode::StandardPWG,
                ).unwrap();
            });
        },
    );
    
    // 8位RGB
    let rgb_8bit = generate_test_image(width, height, 3);
    let params_rgb_8 = EncodeParams {
        width,
        height,
        bits_per_color: 8,
        num_colors: 3,
        color_space: 19, // sRGB
        hw_res_dpi_x: 300,
        hw_res_dpi_y: 300,
        total_page_count: 1,
        header_template: None,
    };
    
    group.bench_with_input(
        BenchmarkId::new("rgb", "8bit"),
        &(&params_rgb_8, &rgb_8bit),
        |b, (params, data)| {
            b.iter(|| {
                let mut output = Cursor::new(Vec::new());
                write_pwg_page_with_stats(
                    &mut output,
                    params,
                    black_box(data),
                    true,
                    CompressionMode::StandardPWG,
                ).unwrap();
            });
        },
    );
    
    // 16位RGB
    let rgb_16bit: Vec<u8> = rgb_8bit.iter()
        .flat_map(|&b| vec![b, 0]) // 简单地扩展为16位
        .collect();
    let params_rgb_16 = EncodeParams {
        width,
        height,
        bits_per_color: 16,
        num_colors: 3,
        color_space: 19,
        hw_res_dpi_x: 300,
        hw_res_dpi_y: 300,
        total_page_count: 1,
        header_template: None,
    };
    
    group.bench_with_input(
        BenchmarkId::new("rgb", "16bit"),
        &(&params_rgb_16, &rgb_16bit),
        |b, (params, data)| {
            b.iter(|| {
                let mut output = Cursor::new(Vec::new());
                write_pwg_page_with_stats(
                    &mut output,
                    params,
                    black_box(data),
                    true,
                    CompressionMode::StandardPWG,
                ).unwrap();
            });
        },
    );
    
    group.finish();
}

/// 基准测试：内存使用模式
fn bench_memory_patterns(c: &mut Criterion) {
    let mut group = c.benchmark_group("memory_patterns");
    
    // 小图像（适合缓存）
    let small_data = generate_test_image(64, 64, 3);
    let small_params = EncodeParams {
        width: 64,
        height: 64,
        bits_per_color: 8,
        num_colors: 3,
        color_space: 19,
        hw_res_dpi_x: 300,
        hw_res_dpi_y: 300,
        total_page_count: 1,
        header_template: None,
    };
    
    group.bench_with_input(
        BenchmarkId::new("cache_friendly", "64x64"),
        &(&small_params, &small_data),
        |b, (params, data)| {
            b.iter(|| {
                let mut output = Cursor::new(Vec::with_capacity(data.len() * 2));
                write_pwg_page_with_stats(
                    &mut output,
                    params,
                    black_box(data),
                    true,
                    CompressionMode::StandardPWG,
                ).unwrap();
            });
        },
    );
    
    // 大图像（超出缓存）
    let large_data = generate_test_image(2000, 2000, 3);
    let large_params = EncodeParams {
        width: 2000,
        height: 2000,
        bits_per_color: 8,
        num_colors: 3,
        color_space: 19,
        hw_res_dpi_x: 300,
        hw_res_dpi_y: 300,
        total_page_count: 1,
        header_template: None,
    };
    
    group.bench_with_input(
        BenchmarkId::new("cache_unfriendly", "2000x2000"),
        &(&large_params, &large_data),
        |b, (params, data)| {
            b.iter(|| {
                let mut output = Cursor::new(Vec::with_capacity(data.len() * 2));
                write_pwg_page_with_stats(
                    &mut output,
                    params,
                    black_box(data),
                    true,
                    CompressionMode::StandardPWG,
                ).unwrap();
            });
        },
    );
    
    group.finish();
}

criterion_group!(
    benches,
    bench_pwg_encoding,
    bench_repetitive_compression,
    bench_color_depths,
    bench_memory_patterns
);
criterion_main!(benches);