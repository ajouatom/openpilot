//! Rotation helpers of `ui-application` `onroad::calibration`.
pub type Matrix = [[f64; 3]; 3];

#[must_use]
pub fn multiply(a: Matrix, b: Matrix) -> Matrix {
    std::array::from_fn(|row| {
        std::array::from_fn(|col| {
            a[row][0] * b[0][col] + a[row][1] * b[1][col] + a[row][2] * b[2][col]
        })
    })
}
#[must_use]
pub fn rotation([roll, pitch, yaw]: [f64; 3]) -> Matrix {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    let rx = [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]];
    let ry = [[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]];
    let rz = [[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]];
    multiply(multiply(rz, ry), rx)
}
