//! 같은 화면을 GPU 와 CPU 로 그려 비교한다. GLES 3 을 쓸 수 없는 곳에서는 건너뛴다.
//!
//! 카메라는 메모리로 올린 영상만 견준다. dmabuf 영상은 드라이버가 색을 바꿔 주는데 Mesa 는 밝기 범위를 CPU 쪽과
//! 다르게 읽고, 기기의 드라이버는 또 다를 수 있어 PC 에서 맞춰 봐야 뜻이 없다.

use std::path::Path;

use glow::HasContext;
use platform::egl::Offscreen;
use raster::cpu::{self, Canvas};
use raster::gles::{self, Readback, Video};
use raster::{Assets, Nv12, Stage};
use scene::{
    Axis, CameraView, Cap, Fonts, ImageId, Lay, Painter, Point, Rect, Rgba, Ribbon, Scene, StrokeStyle,
    TextStyle, Transform, Under,
};

const SIZE: (usize, usize) = (640, 320);
const WHITE: Rgba = Rgba::hex(0xf7f5f2);
/// 서로 다를 수 있는 평균과, 그보다 크면 세는 차이. ARM 의 소프트웨어 GPU 는 영상을 읽고 지수를 셈할 때 정밀도가 낮아
/// 화면 전체가 1 쯤 어둡다. 모양이 어긋나면 어느 쪽이든 이 한계를 크게 넘는다.
const LIMIT: (f64, u8) = if cfg!(target_arch = "aarch64") { (2.0, 8) } else { (1.0, 3) };
const ORANGE: Rgba = Rgba::hex(0xf58a45);

fn folder(name: &str) -> std::path::PathBuf {
    Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets")).join(name)
}

fn fonts() -> Fonts {
    Fonts::new(std::fs::read(folder("fonts/PretendardVariable.ttf")).unwrap(), Vec::new()).unwrap()
}

fn stage() -> Stage {
    enlarged_stage(1.0)
}

fn enlarged_stage(k: f32) -> Stage {
    Stage::enlarged(Assets::load(&folder("images")).unwrap(), SIZE.0 as f32, k)
}

fn under() -> Under {
    Under {
        color: Rgba::hex(0x050504),
        outline: 2.4,
        outline_alpha: 0.8,
        shadow_alpha: 0.5,
        shadow_shift: Point::new(0.0, 2.0),
        shadow_sigma: 5.0,
    }
}

/// 그리는 방법을 모두 한 번씩 쓰는 화면.
fn everything(fonts: &Fonts) -> Scene {
    enlarged(fonts, 1.0)
}

/// [`everything`]을 `k`배로 담은 화면.
fn enlarged(fonts: &Fonts, k: f32) -> Scene {
    let mut scene = Scene::default();
    scene.enlarge(k);
    scene.begin(SIZE.0 as f32, SIZE.1 as f32, Rgba::hex(0x080707));
    let mut p = Painter::new(&mut scene);
    p.set_camera(CameraView {
        rect: Rect::new(-20.0, -40.0, 700.0, 420.0),
        clip: Rect::new(0.0, 0.0, 640.0, 320.0),
        gamma: 0.78125,
        saturation: 0.8,
        contrast: 1.1,
        offset: -0.05,
        brightness: 0.95,
    });
    p.set_thin_areas([Rect::new(240.0, 90.0, 120.0, 60.0)], 14.0, 12.0);
    p.fade_rect(
        Rect::new(0.0, 0.0, 640.0, 90.0),
        Axis::Down,
        &[(0.0, WHITE.alpha(0.0)), (1.0, WHITE.alpha(0.4))],
    );
    let rows: Vec<_> = (0..=20)
        .map(|i| {
            let (y, half) = (300.0 - i as f32 * 12.3, 120.0 - i as f32 * 5.4);
            let middle = 320.0 + (i as f32 * 0.3).sin() * 20.0;
            [Point::new(middle - half, y), Point::new(middle + half, y)]
        })
        .collect();
    let mut thinned = p.thinned(0.9, true);
    thinned.set_hole(Rect::new(290.0, 170.0, 60.0, 40.0), 9.0, 0.94);
    thinned.ribbon(Ribbon::new(&rows).columns(&[0.0, 0.2, 0.8, 1.0]), |at| {
        ORANGE.alpha(0.2 + (at.u - 0.5).abs() + at.row as f32 * 0.01)
    });
    let wave: Vec<_> =
        (0..40).map(|i| Point::new(20.0 + i as f32 * 5.0, 250.0 + (i as f32 * 0.4).sin() * 30.0)).collect();
    p.stroke(&wave, StrokeStyle::round(0.6), |_| WHITE);
    p.transformed(Transform::around(Point::new(320.0, 160.0), 1.05)).stroke(
        &wave,
        StrokeStyle::round(7.0),
        |_| ORANGE.alpha(0.6),
    );
    p.soft_shadow(Rect::new(30.0, 30.0, 90.0, 50.0), 12.0, 4.0, 18.0, Rgba::hex(0x050504).alpha(0.6));
    p.fill_rounded(Rect::new(30.3, 30.6, 90.2, 50.1), 12.0, WHITE.alpha(0.9));
    p.stroke_rounded(Rect::new(140.0, 30.0, 80.0, 50.0), 14.0, 3.0, ORANGE);
    p.stroke_circle(Point::new(260.0, 55.0), 22.0, 0.5, WHITE);
    p.glow(Point::new(560.0, 60.0), 70.0, 50.0, Rgba::hex(0xf0384e), 0.7);
    let style = TextStyle { size: 64.0, color: WHITE, under: Some(under()) };
    let run = fonts.shape("52 경고 Aeg", 900);
    p.text(900, &style, |put| put(&run, Point::new(330.0, 80.0)));
    p.icon(Point::new(580.0, 200.0), WHITE, Some(under()), |icon| {
        icon.stroke(8.0, Cap::Round, |i| {
            i.move_to(-30.0, 20.0);
            i.quad_to(0.0, -40.0, 30.0, 20.0);
        });
        icon.fill(|i| i.circle(0.0, 10.0, 9.0));
    });
    let lay = Lay { middle: 400.0, top: 200.0, depth: 124.0, height: 96.0, far: 0.7, near: 0.96 };
    let mut laid = p.laid(lay);
    laid.stroke(&[Point::new(-60.0, 4.0), Point::new(-60.0, 120.0)], StrokeStyle::butt(3.0), |_| ORANGE);
    laid.text(900, &style, |put| put(&run, Point::new(-120.0, 88.0)));
    laid.icon(Point::new(90.0, 60.0), WHITE, Some(under()), |icon| {
        icon.stroke(8.0, Cap::Butt, |i| {
            i.move_to(-20.0, 30.0);
            i.line_to(10.0, -30.0);
        });
    });
    p.image(ImageId::Wheel, Point::new(60.0, 180.0), 64.0, 64.0).draw();
    p.image(ImageId::Wheel, Point::new(140.0, 180.0), 64.0, 64.0).rotated(0.7).draw();
    p.image(ImageId::Carrot, Point::new(480.0, 260.0), 70.0, 70.0).shadow(Rgba::hex(0x050504), 12.0).draw();
    p.image(ImageId::Carrot, Point::new(480.0, 260.0), 70.0, 70.0).draw();
    p.clip(Some(Rect::new(500.0, 100.0, 60.0, 30.0)));
    p.fill_rect(Rect::new(0.0, 0.0, 640.0, 320.0), ORANGE.alpha(0.5));
    p.clip(None);
    scene
}

/// 두 그림이 `LIMIT` 안에서 같은지. 아래에 다른 평면이 있을 때를 위해 투명도까지 본다.
fn assert_close(expected: &Canvas, canvas: &Canvas) {
    let gap = |(a, b): (&[u8; 4], &[u8; 4])| (0..4).map(|c| a[c].abs_diff(b[c])).max().unwrap_or(0);
    let differences: Vec<u8> = expected.pixels.iter().zip(&canvas.pixels).map(gap).collect();
    let mean = differences.iter().map(|d| *d as f64).sum::<f64>() / differences.len() as f64;
    let far = differences.iter().filter(|d| **d > LIMIT.1).count();
    let worst = differences.iter().max();
    assert!(
        mean < LIMIT.0 && far < 60,
        "평균 {mean:.3}, {} 넘게 다른 px {far}, 가장 큰 차이 {worst:?}",
        LIMIT.1
    );
}

struct Frame {
    y: Vec<u8>,
    uv: Vec<u8>,
}

/// 줄 끝에 빈 칸이 있는 128 x 80 영상.
fn frame() -> Frame {
    let y = (0..160 * 80).map(|i| ((i % 160) + (i / 160) * 2).min(255) as u8).collect();
    let uv = (0..160 * 40).map(|i| if i % 2 == 0 { 100 + (i / 160) as u8 } else { 150 }).collect();
    Frame { y, uv }
}

fn on_cpu(scene: &Scene, fonts: &Fonts, video: Option<Nv12<'_>>) -> Canvas {
    let mut stage = enlarged_stage(scene.enlarged.scale);
    let mut canvas = Canvas::default();
    cpu::Renderer::new(&stage).draw(scene, fonts, &mut stage, video, &mut canvas);
    assert_eq!(stage.missing(), 0);
    canvas
}

fn save(name: &str, canvas: &Canvas) {
    let Ok(folder) = std::env::var("CARROT_TEST_IMAGES") else { return };
    let file = std::fs::File::create(Path::new(&folder).join(name)).unwrap();
    let mut encoder = png::Encoder::new(file, canvas.width as u32, canvas.height as u32);
    encoder.set_color(png::ColorType::Rgba);
    encoder.write_header().unwrap().write_image_data(canvas.pixels.as_flattened()).unwrap();
}

fn offscreen() -> Option<Offscreen> {
    match Offscreen::new() {
        Ok(offscreen) => Some(offscreen),
        Err(error) => {
            assert!(std::env::var("CARROT_REQUIRE_GLES").is_err(), "{error}");
            eprintln!("GLES 없이 건너뜀: {error}");
            None
        }
    }
}

#[test]
fn gpu_and_cpu_agree() {
    let fonts = fonts();
    let mut scene = everything(&fonts);
    compare_both(&scene, &fonts);
    // 감마만 거는 영상은 다른 셰이더로 칠한다.
    let camera = scene.camera.as_mut().unwrap();
    (camera.saturation, camera.contrast, camera.offset, camera.brightness) = (1.0, 1.0, 0.0, 1.0);
    compare_both(&scene, &fonts);
    // 휴대폰처럼 화면 크기가 다른 곳. 판의 크기까지 바뀐다.
    for k in [0.6, 1.7] {
        compare_both(&enlarged(&fonts, k), &fonts);
    }
}

fn compare_both(scene: &Scene, fonts: &Fonts) {
    let Some(offscreen) = offscreen() else { return };
    let frame = frame();
    let video = Nv12 { width: 128, height: 80, stride: 160, y: &frame.y, uv: &frame.uv };
    let expected = on_cpu(scene, fonts, Some(video));
    save("cpu.png", &expected);

    // 그리는 쪽은 그대로 두고 판만 새로 만들어도 된다.
    let mut renderer = gles::Renderer::new(offscreen.gl().clone(), &stage()).unwrap();
    let mut stage = enlarged_stage(scene.enlarged.scale);
    let gl = offscreen.gl().clone();
    let readback = Readback::new(gl, expected.width, expected.height).unwrap();
    let mut canvas = Canvas::default();
    // 두 번째에는 구워 둔 것을 다시 쓴다. 결과가 달라지면 안 된다.
    for _ in 0..2 {
        renderer.draw(scene, fonts, &mut stage, Video::Memory(video), readback.target()).unwrap();
        readback.read(&mut canvas);
        save("gles.png", &canvas);
        assert_close(&expected, &canvas);
    }
}

/// 네모난 칸 `n * n`개를 하나로 줄인다.
fn shrunk(canvas: &Canvas, n: usize) -> Canvas {
    let (width, height) = (canvas.width / n, canvas.height / n);
    let pixel = |x: usize, y: usize| {
        let cells = (0..n * n).map(|i| canvas.pixels[(y * n + i / n) * canvas.width + x * n + i % n]);
        let sum = cells.fold([0u32; 4], |sum, cell| core::array::from_fn(|c| sum[c] + u32::from(cell[c])));
        sum.map(|sum| ((sum + (n * n / 2) as u32) / (n * n) as u32) as u8)
    };
    let pixels = (0..width * height).map(|i| pixel(i % width, i / width)).collect();
    Canvas { width, height, pixels }
}

fn mean_gap(a: &Canvas, b: &Canvas) -> f64 {
    assert_eq!((a.width, a.height), (b.width, b.height));
    let gaps =
        a.pixels.iter().zip(&b.pixels).map(|(a, b)| (0..3).map(|c| a[c].abs_diff(b[c])).max().unwrap());
    gaps.map(f64::from).sum::<f64>() / a.pixels.len() as f64
}

/// 키운 화면은 원래 화면을 늘인 것과 같은 그림이다. 작은 자리 맞춤과 글자 가장자리만 다르다.
#[test]
fn an_enlarged_screen_is_the_same_picture() {
    let fonts = fonts();
    let frame = frame();
    let video = Some(Nv12 { width: 128, height: 80, stride: 160, y: &frame.y, uv: &frame.uv });
    let paint = |k: f32| {
        let canvas = on_cpu(&enlarged(&fonts, k), &fonts, video);
        save(&format!("enlarged-{k}.png"), &canvas);
        canvas
    };
    let plain = paint(1.0);
    // 한 px 이 밀리면 한계의 두 배를 넘는다. 작은 화면에서는 글자를 px 에 맞추는 몫이 더 크다.
    for (large, small, n, limit) in
        [(&paint(2.0), &plain, 2, 2.0), (&paint(3.0), &plain, 3, 2.0), (&plain, &paint(0.5), 2, 3.5)]
    {
        let gap = mean_gap(&shrunk(large, n), small);
        assert!(gap < limit, "{}px: {gap}", small.width);
    }
}

/// 브라우저가 올린 영상처럼, 색이 다 된 텍스처도 같은 셈으로 깔린다.
#[test]
fn a_plain_texture_is_painted_like_the_planes() {
    let Some(offscreen) = offscreen() else { return };
    let fonts = fonts();
    let scene = everything(&fonts);
    let (width, height, chroma) = (128usize, 80usize, [110u8, 150u8]);
    let y: Vec<u8> = (0..width * height).map(|i| (i % width + i / width) as u8).collect();
    let uv = chroma.repeat(width / 2 * height / 2);
    let [cb, cr] = chroma.map(|c| f32::from(c) - 128.0);
    let color = |y: &u8| {
        let y = f32::from(*y);
        [y + 1.402 * cr, y - 0.344136 * cb - 0.714136 * cr, y + 1.772 * cb, 255.0].map(|v| (v + 0.5) as u8)
    };
    let rgba: Vec<u8> = y.iter().flat_map(color).collect();

    let gl = offscreen.gl().clone();
    // SAFETY: 이 스레드에 묶인 컨텍스트이고 rgba 는 폭 x 높이 x 4 바이트이다.
    let texture = unsafe {
        let texture = gl.create_texture().unwrap();
        gl.bind_texture(glow::TEXTURE_2D, Some(texture));
        gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_MIN_FILTER, glow::LINEAR as i32);
        gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_WRAP_S, glow::CLAMP_TO_EDGE as i32);
        gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_WRAP_T, glow::CLAMP_TO_EDGE as i32);
        let data = glow::PixelUnpackData::Slice(Some(&rgba));
        let (w, h) = (width as i32, height as i32);
        gl.tex_image_2d(
            glow::TEXTURE_2D,
            0,
            glow::RGBA8 as i32,
            w,
            h,
            0,
            glow::RGBA,
            glow::UNSIGNED_BYTE,
            data,
        );
        texture
    };
    let mut stage = stage();
    let mut renderer = gles::Renderer::new(gl.clone(), &stage).unwrap();
    let readback = Readback::new(gl, SIZE.0, SIZE.1).unwrap();
    let mut draw = |video| {
        let mut canvas = Canvas::default();
        renderer.draw(&scene, &fonts, &mut stage, video, readback.target()).unwrap();
        readback.read(&mut canvas);
        canvas
    };
    let planes = draw(Video::Memory(Nv12 { width, height, stride: width, y: &y, uv: &uv }));
    assert_close(&planes, &draw(Video::Texture(texture)));
}

/// 바탕이 비치는 화면에 진하기가 1 을 넘는 색(이미 칠한 곳 위라야 드러난다)과 뒤집힌 클립까지 얹는다.
#[test]
fn transparency_and_odd_values_agree() {
    let Some(offscreen) = offscreen() else { return };
    let fonts = fonts();
    let mut scene = everything(&fonts);
    (scene.background, scene.camera) = (Rgba::hex(0x000000).alpha(0.0), None);
    let mut p = Painter::new(&mut scene);
    p.fill_rounded(Rect::new(40.0, 40.0, 60.0, 30.0), 8.0, Rgba { a: 1.5, ..ORANGE });
    p.clip(Some(Rect::new(200.0, 200.0, -80.0, -60.0)));
    p.fill_rect(Rect::new(0.0, 0.0, 640.0, 320.0), WHITE);
    p.clip(None);
    let expected = on_cpu(&scene, &fonts, None);
    let clear = expected.pixels.iter().filter(|pixel| pixel[3] == 0).count();
    assert!(clear > 1000 && clear < expected.pixels.len(), "비치는 px {clear}");

    let mut stage = stage();
    let gl = offscreen.gl().clone();
    let mut renderer = gles::Renderer::new(gl.clone(), &stage).unwrap();
    let readback = Readback::new(gl, SIZE.0, SIZE.1).unwrap();
    let mut canvas = Canvas::default();
    renderer.draw(&scene, &fonts, &mut stage, Video::None, readback.target()).unwrap();
    readback.read(&mut canvas);
    assert_close(&expected, &canvas);
}

#[test]
fn drawing_again_gives_the_same_picture() {
    let fonts = fonts();
    let scene = everything(&fonts);
    assert_eq!(on_cpu(&scene, &fonts, None).pixels, on_cpu(&scene, &fonts, None).pixels);
}

/// 보정한 화면은 보정하지 않은 화면의 각 px 에 식을 건 것과 같다. 패널처럼 돌려 그려도 같아야 한다.
#[test]
fn colors_are_corrected_once_over_the_whole_screen() {
    let Some(offscreen) = offscreen() else { return };
    let fonts = fonts();
    let scene = everything(&fonts);
    let mut stage = stage();
    let gl = offscreen.gl().clone();
    let mut renderer = gles::Renderer::new(gl.clone(), &stage).unwrap();
    let readback = Readback::new(gl, SIZE.1, SIZE.0).unwrap();
    let target = gles::Target { turn: gles::Turn::Clockwise, ..readback.target() };
    let mut draw = |correction| {
        let mut canvas = Canvas::default();
        renderer.set_correction(correction);
        renderer.draw(&scene, &fonts, &mut stage, Video::None, target).unwrap();
        readback.read(&mut canvas);
        canvas
    };
    let matrix = [0.9, 0.02, 0.01, 0.05, 0.85, 0.0, -0.02, 0.1, 1.1];
    let plain = draw(None);
    let corrected = draw(Some(gles::Correction { matrix, exponent: 1.0 / 2.0 }));
    assert_eq!(draw(None).pixels, plain.pixels);
    let worst = plain.pixels.iter().zip(&corrected.pixels).flat_map(|(from, to)| {
        let light = [0, 1, 2].map(|c| (from[c] as f32 / 255.0).powf(2.2));
        [0, 1, 2].map(|row| {
            let sum: f32 = (0..3).map(|column| matrix[column * 3 + row] * light[column]).sum();
            let expected = (sum.max(0.0).powf(0.5) * 255.0).min(255.0);
            (expected - to[row] as f32).abs()
        })
    });
    assert!(worst.fold(0.0, f32::max) < 1.5);
}
