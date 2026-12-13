//! YUV_420_888 frames as delivered by Android's `ImageReader`, downscaled 4×
//! to RGB and encoded as JPEG.

use std::fmt;

pub const DOWNSCALE: usize = 4;
const CHROMA_DOWNSCALE: usize = DOWNSCALE / 2;

/// Borrowed planes of a YUV_420_888 image. U and V share row and pixel strides
/// (guaranteed by Android). The last row of a plane may be shorter than the
/// row stride.
#[derive(Clone, Copy, Debug)]
pub struct YuvPlanes<'a> {
    pub y: &'a [u8],
    pub u: &'a [u8],
    pub v: &'a [u8],
    pub y_row_stride: usize,
    pub uv_row_stride: usize,
    pub uv_pixel_stride: usize,
    pub width: usize,
    pub height: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameError {
    OddSize {
        width: usize,
        height: usize,
    },
    PlaneTooSmall {
        plane: &'static str,
        len: usize,
        required: usize,
    },
    StrideTooSmall,
}

impl fmt::Display for FrameError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            FrameError::OddSize { width, height } => {
                write!(f, "frame size {width}x{height} is not a multiple of {DOWNSCALE}")
            }
            FrameError::PlaneTooSmall { plane, len, required } => {
                write!(f, "{plane} plane has {len} bytes, needs {required}")
            }
            FrameError::StrideTooSmall => write!(f, "row stride smaller than the row"),
        }
    }
}

impl std::error::Error for FrameError {}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RgbImage {
    pub width: usize,
    pub height: usize,
    pub pixels: Vec<u8>,
}

impl<'a> YuvPlanes<'a> {
    fn validate(&self) -> Result<(), FrameError> {
        let is_valid_size = |size: usize| size > 0 && size.is_multiple_of(DOWNSCALE);
        if !is_valid_size(self.width) || !is_valid_size(self.height) {
            return Err(FrameError::OddSize {
                width: self.width,
                height: self.height,
            });
        }
        let chroma_width = self.width / 2;
        let chroma_height = self.height / 2;
        if self.y_row_stride < self.width
            || self.uv_pixel_stride == 0
            || self.uv_row_stride < (chroma_width - 1) * self.uv_pixel_stride + 1
        {
            return Err(FrameError::StrideTooSmall);
        }
        let y_required = (self.height - 1) * self.y_row_stride + self.width;
        let uv_required =
            (chroma_height - 1) * self.uv_row_stride + (chroma_width - 1) * self.uv_pixel_stride + 1;
        for (plane, data, required) in [
            ("Y", self.y, y_required),
            ("U", self.u, uv_required),
            ("V", self.v, uv_required),
        ] {
            if data.len() < required {
                return Err(FrameError::PlaneTooSmall {
                    plane,
                    len: data.len(),
                    required,
                });
            }
        }
        Ok(())
    }
}

/// Box-filters Y over 4×4 and U/V over 2×2 blocks of the half-resolution
/// chroma, then converts to RGB.
pub fn downscale_to_rgb(planes: &YuvPlanes) -> Result<RgbImage, FrameError> {
    planes.validate()?;
    let out_width = planes.width / DOWNSCALE;
    let out_height = planes.height / DOWNSCALE;
    let mut pixels = Vec::with_capacity(out_width * out_height * 3);
    let mut y_sums = vec![0u32; out_width];

    for out_row in 0..out_height {
        y_sums.fill(0);
        for row in out_row * DOWNSCALE..(out_row + 1) * DOWNSCALE {
            let y_row = &planes.y[row * planes.y_row_stride..][..planes.width];
            for (sum, block) in y_sums.iter_mut().zip(y_row.as_chunks::<DOWNSCALE>().0) {
                *sum += block.iter().map(|&value| u32::from(value)).sum::<u32>();
            }
        }

        for (out_col, y_sum) in y_sums.iter().enumerate() {
            let mut u_sum = 0u32;
            let mut v_sum = 0u32;
            for row in out_row * CHROMA_DOWNSCALE..(out_row + 1) * CHROMA_DOWNSCALE {
                for col in out_col * CHROMA_DOWNSCALE..(out_col + 1) * CHROMA_DOWNSCALE {
                    let index = row * planes.uv_row_stride + col * planes.uv_pixel_stride;
                    u_sum += u32::from(planes.u[index]);
                    v_sum += u32::from(planes.v[index]);
                }
            }
            let y = rounded_mean(*y_sum, (DOWNSCALE * DOWNSCALE) as u32);
            let u = rounded_mean(u_sum, (CHROMA_DOWNSCALE * CHROMA_DOWNSCALE) as u32);
            let v = rounded_mean(v_sum, (CHROMA_DOWNSCALE * CHROMA_DOWNSCALE) as u32);
            pixels.extend_from_slice(&yuv_to_rgb(y, u, v));
        }
    }

    Ok(RgbImage {
        width: out_width,
        height: out_height,
        pixels,
    })
}

fn rounded_mean(sum: u32, count: u32) -> u8 {
    ((sum + count / 2) / count) as u8
}

/// BT.601 full range (JFIF), which is what Android cameras deliver.
pub fn yuv_to_rgb(y: u8, u: u8, v: u8) -> [u8; 3] {
    let y = f32::from(y);
    let u = f32::from(u) - 128.0;
    let v = f32::from(v) - 128.0;
    let to_u8 = |value: f32| value.round().clamp(0.0, 255.0) as u8;
    [
        to_u8(y + 1.402 * v),
        to_u8(y - 0.344_136 * u - 0.714_136 * v),
        to_u8(y + 1.772 * u),
    ]
}

pub fn encode_jpeg(image: &RgbImage, quality: u8) -> Result<Vec<u8>, jpeg_encoder::EncodingError> {
    let mut jpeg = Vec::new();
    jpeg_encoder::Encoder::new(&mut jpeg, quality).encode(
        &image.pixels,
        image.width as u16,
        image.height as u16,
        jpeg_encoder::ColorType::Rgb,
    )?;
    Ok(jpeg)
}

#[cfg(test)]
mod tests {
    use super::*;

    const WIDTH: usize = 16;
    const HEIGHT: usize = 8;
    const Y_ROW_STRIDE: usize = 20;

    /// Y value of a pixel; every 4×4 block has a distinct mean.
    fn luma(col: usize, row: usize) -> u8 {
        (10 * (col / 4) + 50 * (row / 4) + (col % 4) * 2 + (row % 4)) as u8
    }

    fn chroma_u(col: usize, row: usize) -> u8 {
        (100 + 3 * col + 7 * row) as u8
    }

    fn chroma_v(col: usize, row: usize) -> u8 {
        (60 + 5 * col + 11 * row) as u8
    }

    fn y_plane() -> Vec<u8> {
        let mut y = vec![0xEE; (HEIGHT - 1) * Y_ROW_STRIDE + WIDTH];
        for row in 0..HEIGHT {
            for col in 0..WIDTH {
                y[row * Y_ROW_STRIDE + col] = luma(col, row);
            }
        }
        y
    }

    /// U and V views into one interleaved buffer, as most HALs deliver NV21.
    fn semi_planar_chroma(uv_row_stride: usize) -> (Vec<u8>, Vec<u8>) {
        let mut vu = vec![0xEE; (HEIGHT / 2 - 1) * uv_row_stride + WIDTH];
        for row in 0..HEIGHT / 2 {
            for col in 0..WIDTH / 2 {
                vu[row * uv_row_stride + 2 * col] = chroma_v(col, row);
                vu[row * uv_row_stride + 2 * col + 1] = chroma_u(col, row);
            }
        }
        let u = vu[1..].to_vec();
        let v = vu[..vu.len() - 1].to_vec();
        (u, v)
    }

    fn planar_chroma(uv_row_stride: usize) -> (Vec<u8>, Vec<u8>) {
        let len = (HEIGHT / 2 - 1) * uv_row_stride + WIDTH / 2;
        let mut u = vec![0xEE; len];
        let mut v = vec![0xEE; len];
        for row in 0..HEIGHT / 2 {
            for col in 0..WIDTH / 2 {
                u[row * uv_row_stride + col] = chroma_u(col, row);
                v[row * uv_row_stride + col] = chroma_v(col, row);
            }
        }
        (u, v)
    }

    fn expected_rgb(out_col: usize, out_row: usize) -> [u8; 3] {
        let mut y_sum = 0u32;
        for row in 4 * out_row..4 * out_row + 4 {
            for col in 4 * out_col..4 * out_col + 4 {
                y_sum += u32::from(luma(col, row));
            }
        }
        let mut u_sum = 0u32;
        let mut v_sum = 0u32;
        for row in 2 * out_row..2 * out_row + 2 {
            for col in 2 * out_col..2 * out_col + 2 {
                u_sum += u32::from(chroma_u(col, row));
                v_sum += u32::from(chroma_v(col, row));
            }
        }
        yuv_to_rgb(
            rounded_mean(y_sum, 16),
            rounded_mean(u_sum, 4),
            rounded_mean(v_sum, 4),
        )
    }

    fn assert_downscaled(image: &RgbImage) {
        assert_eq!((image.width, image.height), (WIDTH / 4, HEIGHT / 4));
        for out_row in 0..image.height {
            for out_col in 0..image.width {
                let index = 3 * (out_row * image.width + out_col);
                assert_eq!(
                    image.pixels[index..index + 3],
                    expected_rgb(out_col, out_row),
                    "pixel ({out_col}, {out_row})"
                );
            }
        }
    }

    #[test]
    fn downscales_semi_planar_with_row_padding() {
        let y = y_plane();
        let uv_row_stride = WIDTH + 4;
        let (u, v) = semi_planar_chroma(uv_row_stride);

        let image = downscale_to_rgb(&YuvPlanes {
            y: &y,
            u: &u,
            v: &v,
            y_row_stride: Y_ROW_STRIDE,
            uv_row_stride,
            uv_pixel_stride: 2,
            width: WIDTH,
            height: HEIGHT,
        })
        .unwrap();

        assert_downscaled(&image);
    }

    #[test]
    fn downscales_planar_with_row_padding() {
        let y = y_plane();
        let uv_row_stride = WIDTH / 2 + 3;
        let (u, v) = planar_chroma(uv_row_stride);

        let image = downscale_to_rgb(&YuvPlanes {
            y: &y,
            u: &u,
            v: &v,
            y_row_stride: Y_ROW_STRIDE,
            uv_row_stride,
            uv_pixel_stride: 1,
            width: WIDTH,
            height: HEIGHT,
        })
        .unwrap();

        assert_downscaled(&image);
    }

    #[test]
    fn rejects_truncated_plane() {
        let y = y_plane();
        let (u, v) = planar_chroma(WIDTH / 2);

        let result = downscale_to_rgb(&YuvPlanes {
            y: &y[..y.len() - 1],
            u: &u,
            v: &v,
            y_row_stride: Y_ROW_STRIDE,
            uv_row_stride: WIDTH / 2,
            uv_pixel_stride: 1,
            width: WIDTH,
            height: HEIGHT,
        });

        assert!(matches!(
            result,
            Err(FrameError::PlaneTooSmall { plane: "Y", .. })
        ));
    }

    #[test]
    fn neutral_chroma_is_grey() {
        assert_eq!(yuv_to_rgb(128, 128, 128), [128, 128, 128]);
        assert_eq!(yuv_to_rgb(0, 128, 128), [0, 0, 0]);
        assert_eq!(yuv_to_rgb(255, 128, 128), [255, 255, 255]);
    }

    #[test]
    fn pure_colours_match_reference() {
        // JFIF YCbCr of pure red, green and blue.
        let cases = [
            ((76, 85, 255), [255, 0, 0]),
            ((150, 44, 21), [0, 255, 0]),
            ((29, 255, 107), [0, 0, 255]),
        ];
        for ((y, u, v), expected) in cases {
            let rgb = yuv_to_rgb(y, u, v);
            assert!(
                rgb.iter()
                    .zip(expected)
                    .all(|(actual, reference)| actual.abs_diff(reference) <= 2),
                "YUV ({y}, {u}, {v}) -> {rgb:?}, expected {expected:?}"
            );
        }
    }

    #[test]
    fn jpeg_decodes_to_expected_size() {
        let image = RgbImage {
            width: 40,
            height: 24,
            pixels: (0..40 * 24 * 3).map(|i| (i % 251) as u8).collect(),
        };

        let jpeg = encode_jpeg(&image, 75).unwrap();

        let mut decoder = jpeg_decoder::Decoder::new(jpeg.as_slice());
        let decoded = decoder.decode().unwrap();
        let info = decoder.info().unwrap();
        assert_eq!((info.width, info.height), (40, 24));
        assert_eq!(decoded.len(), 40 * 24 * 3);
    }
}
