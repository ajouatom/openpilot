use super::{native_error, ready, size};
use crate::{bridge::ffi, Dimensions, Error, Format, Image, ImageLayout, ImageView, Rect};
#[derive(Debug)]
pub struct Component {
    pub bounds: [i32; 4],
    pub area: i32,
    pub center: [f64; 2],
}
#[derive(Debug)]
pub struct Components {
    pub labels: Vec<i32>,
    pub stats: Vec<Component>,
}
#[derive(Debug)]
pub struct Contour {
    pub bounds: Rect,
    pub area: f64,
}
fn format(input: ImageView<'_>, expected: Format) -> Result<(), Error> {
    if input.layout().format() != expected {
        return Err(Error::Contract("OpenCV primitive input format mismatch"));
    }
    ready()
}
pub fn rgb_to_gray_into(input: ImageView<'_>, dst: &mut [u8]) -> Result<(), Error> {
    format(input, Format::Rgb)?;
    let dims = input.layout().dimensions();
    if dst.len() != dims.pixels()? {
        return Err(Error::Contract("RGB gray destination extent mismatch"));
    }
    ffi::rgb_gray_into(input.data(), size(dims), dst).map_err(|e| native_error("RGB2GRAY", e))
}
pub fn rgb_to_hsv_into(input: ImageView<'_>, dst: &mut [u8]) -> Result<(), Error> {
    format(input, Format::Rgb)?;
    if dst.len() != input.data().len() {
        return Err(Error::Contract("RGB HSV destination extent mismatch"));
    }
    ffi::rgb_hsv_into(input.data(), size(input.layout().dimensions()), dst)
        .map_err(|e| native_error("RGB2HSV", e))
}
pub fn rgb_to_gray(input: ImageView<'_>) -> Result<Image, Error> {
    format(input, Format::Rgb)?;
    let dims = input.layout().dimensions();
    let data = ffi::rgb_gray(input.data(), size(dims)).map_err(|e| native_error("RGB2GRAY", e))?;
    Image::from_parts(ImageLayout::new(dims, Format::Gray)?, data)
}
pub fn rgb_to_hsv(input: ImageView<'_>) -> Result<Image, Error> {
    format(input, Format::Rgb)?;
    let dims = input.layout().dimensions();
    let data = ffi::rgb_hsv(input.data(), size(dims)).map_err(|e| native_error("RGB2HSV", e))?;
    Image::from_parts(ImageLayout::new(dims, Format::Hsv)?, data)
}
pub fn connected_components(input: ImageView<'_>) -> Result<Components, Error> {
    format(input, Format::Gray)?;
    let out = ffi::components(input.data(), size(input.layout().dimensions()))
        .map_err(|e| native_error("connectedComponentsWithStats", e))?;
    Ok(Components {
        labels: out.labels,
        stats: stats(out.stats),
    })
}
fn stats(values: Vec<ffi::Component>) -> Vec<Component> {
    values
        .into_iter()
        .map(|s| Component {
            bounds: [s.x, s.y, s.width, s.height],
            area: s.area,
            center: [s.center_x, s.center_y],
        })
        .collect()
}
/// Identical component order and stats without exporting the per-pixel label image.
pub fn component_stats(input: ImageView<'_>) -> Result<Vec<Component>, Error> {
    format(input, Format::Gray)?;
    ffi::component_stats(input.data(), size(input.layout().dimensions()))
        .map(stats)
        .map_err(|e| native_error("connectedComponentsWithStats", e))
}
pub fn morphology_open(input: ImageView<'_>, kernel: Dimensions) -> Result<Image, Error> {
    format(input, Format::Gray)?;
    let dims = input.layout().dimensions();
    let data = ffi::morphology_open(input.data(), size(dims), size(kernel))
        .map_err(|e| native_error("morphologyEx OPEN", e))?;
    Image::from_parts(ImageLayout::new(dims, Format::Gray)?, data)
}
pub fn external_contours(input: ImageView<'_>) -> Result<Vec<Contour>, Error> {
    format(input, Format::Gray)?;
    let out = ffi::external_contours(input.data(), size(input.layout().dimensions()))
        .map_err(|e| native_error("findContours EXTERNAL SIMPLE", e))?;
    Ok(contours(out))
}
/// OpenCV external contours for each opened strict less-than mask, in level order.
pub fn dark_contours(
    input: ImageView<'_>,
    kernel: Dimensions,
    levels: &[u8],
) -> Result<Vec<Contour>, Error> {
    format(input, Format::Gray)?;
    ffi::dark_contours(
        input.data(),
        size(input.layout().dimensions()),
        size(kernel),
        levels,
    )
    .map(contours)
    .map_err(|e| native_error("dark contours", e))
}
fn contours(out: Vec<ffi::Contour>) -> Vec<Contour> {
    out.into_iter()
        .map(|c| Contour {
            bounds: Rect {
                x: c.bounds.x,
                y: c.bounds.y,
                width: c.bounds.width,
                height: c.bounds.height,
            },
            area: c.area,
        })
        .collect()
}
pub fn match_template(
    input: ImageView<'_>,
    template: ImageView<'_>,
    mask: Option<ImageView<'_>>,
) -> Result<Vec<f32>, Error> {
    format(input, Format::Gray)?;
    format(template, Format::Gray)?;
    let (dims, patch) = (input.layout().dimensions(), template.layout().dimensions());
    if patch.width() > dims.width() || patch.height() > dims.height() {
        return Err(Error::Contract("template exceeds source"));
    }
    let mask = if let Some(mask) = mask {
        format(mask, Format::Gray)?;
        if mask.layout().dimensions() != patch {
            return Err(Error::Contract("template mask differs from template"));
        }
        mask.data()
    } else {
        &[]
    };
    ffi::match_template(input.data(), size(dims), template.data(), size(patch), mask)
        .map_err(|e| native_error("matchTemplate CCOEFF_NORMED", e))
}

pub fn match_template_ccorr(
    input: ImageView<'_>,
    template: ImageView<'_>,
    mask: Option<ImageView<'_>>,
) -> Result<Vec<f32>, Error> {
    format(input, Format::Gray)?;
    format(template, Format::Gray)?;
    let (dims, patch) = (input.layout().dimensions(), template.layout().dimensions());
    if patch.width() > dims.width() || patch.height() > dims.height() {
        return Err(Error::Contract("template exceeds source"));
    }
    let mask = if let Some(mask) = mask {
        format(mask, Format::Gray)?;
        if mask.layout().dimensions() != patch {
            return Err(Error::Contract("template mask differs from template"));
        }
        mask.data()
    } else {
        &[]
    };
    ffi::match_template_ccorr(input.data(), size(dims), template.data(), size(patch), mask)
        .map_err(|e| native_error("matchTemplate CCORR_NORMED", e))
}

pub fn morphology_tophat(input: ImageView<'_>, kernel: Dimensions) -> Result<Image, Error> {
    format(input, Format::Gray)?;
    let dims = input.layout().dimensions();
    let data = ffi::morphology_tophat(input.data(), size(dims), size(kernel))
        .map_err(|e| native_error("morphologyEx TOPHAT", e))?;
    Image::from_parts(ImageLayout::new(dims, Format::Gray)?, data)
}
pub fn distance_transform(input: ImageView<'_>) -> Result<Vec<f32>, Error> {
    format(input, Format::Gray)?;
    ffi::distance_transform(input.data(), size(input.layout().dimensions()))
        .map_err(|e| native_error("distanceTransform L2 mask5", e))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dark_contours_preserve_level_order_and_even_kernel_borders() {
        crate::initialize(2).unwrap();
        let levels = [45, 70, 100, 130];
        for (w, h) in [(17, 9), (739, 335), (1344, 456)] {
            let dims = cv_dims(w, h);
            let layout = ImageLayout::new(dims, Format::Gray).unwrap();
            let kernel = cv_dims(3, 2);
            let bytes: Vec<u8> = (0..layout.len())
                .map(|i| {
                    let cell = (i / w as usize / 5 + i % w as usize / 13) % 8;
                    levels[cell / 2] - u8::from(cell % 2 == 1)
                })
                .collect();
            let view = ImageView::new(&bytes, layout).unwrap();
            let mut expected = Vec::new();
            for level in levels {
                let mask: Vec<u8> = bytes.iter().map(|&p| u8::from(p < level) * 255).collect();
                let opened =
                    morphology_open(ImageView::new(&mask, layout).unwrap(), kernel).unwrap();
                expected.extend(external_contours(opened.view()).unwrap());
            }
            let combined = dark_contours(view, kernel, &levels).unwrap();
            assert_eq!(combined.len(), expected.len());
            for (a, b) in combined.iter().zip(expected) {
                assert_eq!(a.bounds, b.bounds);
                assert_eq!(a.area, b.area);
            }
        }
    }
    fn cv_dims(w: u32, h: u32) -> Dimensions {
        Dimensions::new(w, h).unwrap()
    }

    #[test]
    fn hsv_rows_and_stats_match_originals() {
        crate::initialize(2).unwrap();
        let size = cv_dims(739, 31);
        let layout = ImageLayout::new(size, Format::Rgb).unwrap();
        let data: Vec<u8> = (0..layout.len()).map(|i| (i * 37 + i / 83) as u8).collect();
        let full = ImageView::new(&data, layout).unwrap();
        let result = rgb_to_hsv(full).unwrap();
        let mut row = vec![0; 739 * 3];
        let layout = ImageLayout::new(cv_dims(739, 1), Format::Rgb).unwrap();
        for (src, want) in data
            .chunks_exact(739 * 3)
            .zip(result.view().data().chunks_exact(739 * 3))
        {
            rgb_to_hsv_into(ImageView::new(src, layout).unwrap(), &mut row).unwrap();
            assert!(row == want);
            for (p, h) in src.chunks_exact(3).zip(row.chunks_exact(3)) {
                assert_eq!(p[0].max(p[1]).max(p[2]), h[2]);
            }
        }
        let gray = rgb_to_gray(full).unwrap();
        let mask: Vec<_> = gray
            .view()
            .data()
            .iter()
            .map(|&v| u8::from(v > 180))
            .collect();
        let binary = ImageView::new(&mask, gray.view().layout()).unwrap();
        for img in [gray.view(), binary] {
            let full = connected_components(img).unwrap();
            let stats = component_stats(img).unwrap();
            assert_eq!(stats.len(), full.stats.len());
            for (a, b) in stats.iter().zip(full.stats) {
                assert_eq!((a.bounds, a.area), (b.bounds, b.area));
                // Empty background has a NaN centroid. Compare every bit, including NaN.
                assert_eq!(a.center.map(f64::to_bits), b.center.map(f64::to_bits));
            }
        }
    }
}
