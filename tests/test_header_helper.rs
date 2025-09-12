// 测试一个最小的有效header
use pwgraster::{PageHeader, PWG_HEADER_SIZE};

fn main() {
    let mut header = vec![0u8; PWG_HEADER_SIZE];
    
    // 设置PwgRaster标识 (偏移0x0000)
    header[0..8].copy_from_slice(b"PwgRaste");
    header[8] = b'r';
    
    // 设置宽度 = 10 (偏移0x0180 = 384)
    header[384..388].copy_from_slice(&10u32.to_be_bytes());
    
    // 设置高度 = 10 (偏移0x0184 = 388)  
    header[388..392].copy_from_slice(&10u32.to_be_bytes());
    
    // 设置BytesPerLine = 10 (偏移0x0188 = 392)
    header[392..396].copy_from_slice(&10u32.to_be_bytes());
    
    // 设置BitsPerColor = 8 (偏移0x0250 = 592)
    header[592..596].copy_from_slice(&8u32.to_be_bytes());
    
    // 设置BitsPerPixel = 8 (偏移0x0254 = 596)
    header[596..600].copy_from_slice(&8u32.to_be_bytes());
    
    // 设置ColorSpace = 19 (sRGB) (偏移0x0260 = 608)
    header[608..612].copy_from_slice(&19u32.to_be_bytes());
    
    // 设置NumColors = 1 (偏移0x0264 = 612)
    header[612..616].copy_from_slice(&1u32.to_be_bytes());
    
    let page_header = PageHeader::from_buf(&header).unwrap();
    
    println!("Width: {:?}", page_header.Width());
    println!("Height: {:?}", page_header.Height());
    println!("BytesPerLine: {:?}", page_header.BytesPerLine());
    println!("BitsPerPixel: {:?}", page_header.BitsPerPixel());
    println!("chunk_bytes: {:?}", page_header.chunk_bytes());
    println!("bytes_per_line: {:?}", page_header.bytes_per_line());
}