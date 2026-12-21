//! Small dense layers on f32 slices, and the binary16 rounding the network's
//! training stores used.
use std::collections::BTreeMap;

#[derive(Debug, thiserror::Error)]
#[error("Parallax: {0}")]
pub struct Error(pub &'static str);

/// `f32` to IEEE binary16 bits, ties to even, as NumPy's `astype(float16)`.
#[must_use]
pub fn to_half(value: f32) -> u16 {
    let bits = value.to_bits();
    let sign = ((bits >> 16) & 0x8000) as u16;
    let magnitude = bits & 0x7fff_ffff;
    if magnitude > 0x7f80_0000 {
        return sign | 0x7e00;
    }
    if magnitude >= 0x477f_f000 {
        return sign | 0x7c00; // rounds past 65504
    }
    if magnitude >= 0x3880_0000 {
        let rebased = magnitude - 0x3800_0000;
        let (kept, rest) = (rebased >> 13, rebased & 0x1fff);
        return sign
            | (kept + u32::from(rest > 0x1000 || (rest == 0x1000 && kept & 1 == 1))) as u16;
    }
    // Subnormal: a multiple of 2^-24.
    let scaled = f32::from_bits(magnitude) * 16_777_216.;
    sign | scaled.round_ties_even() as u16
}

#[must_use]
pub fn from_half(half: u16) -> f32 {
    let sign = u32::from(half & 0x8000) << 16;
    let exponent = u32::from(half >> 10) & 31;
    let fraction = u32::from(half & 0x3ff);
    let magnitude = match exponent {
        0 => (fraction as f32 * 5.960_464_5e-8).to_bits(),
        31 => 0x7f80_0000 | fraction << 13,
        _ => (exponent + 112) << 23 | fraction << 13,
    };
    f32::from_bits(sign | magnitude)
}

#[must_use]
pub fn round_half(value: f32) -> f32 {
    from_half(to_half(value))
}

/// e^x for the activations, within 2 ulp; the plain form the compiler turns
/// into vector code.
#[inline(always)]
#[must_use]
pub fn exp(x: f32) -> f32 {
    let x = x.clamp(-87., 88.);
    let shifted = x * std::f32::consts::LOG2_E + 12_582_912.;
    let n = shifted - 12_582_912.;
    let r = (x - n * 0.693_359_4) + n * 2.121_944_4e-4;
    let mut p = 1.987_569_1e-4f32;
    for c in [
        1.398_2e-3,
        8.333_452e-3,
        4.166_579_6e-2,
        0.166_666_65,
        0.5,
        1.,
        1.,
    ] {
        p = p * r + c;
    }
    p * f32::from_bits(((n as i32 + 127) as u32) << 23)
}

pub fn silu(values: &mut [f32]) {
    for x in values {
        *x /= 1. + exp(-*x);
    }
}

#[must_use]
pub fn sigmoid(x: f32) -> f32 {
    1. / (1. + exp(-x))
}

#[must_use]
pub fn dot(a: &[f32], b: &[f32]) -> f32 {
    let mut lanes = [0f32; 8];
    let (left, right) = (a.chunks_exact(8), b.chunks_exact(8));
    let tail: f32 = left
        .remainder()
        .iter()
        .zip(right.remainder())
        .map(|(a, b)| a * b)
        .sum();
    for (a, b) in left.zip(right) {
        for (lane, (a, b)) in lanes.iter_mut().zip(a.iter().zip(b)) {
            *lane += a * b;
        }
    }
    lanes.iter().sum::<f32>() + tail
}

pub fn add_scaled(out: &mut [f32], scale: f32, values: &[f32]) {
    for (y, x) in out.iter_mut().zip(values) {
        *y += scale * x;
    }
}

/// Softmax in place; -inf is a masked entry, and at least one must be open.
pub fn softmax(values: &mut [f32]) {
    let peak = values.iter().copied().fold(f32::NEG_INFINITY, f32::max);
    let mut total = 0.;
    for value in values.iter_mut() {
        // exp() clamps, so a masked entry must be zeroed here.
        *value = if *value == f32::NEG_INFINITY {
            0.
        } else {
            exp(*value - peak)
        };
        total += *value;
    }
    values.iter_mut().for_each(|value| *value /= total);
}

/// `y = x A` for one row, `A` `[x.len(), out]` row-major.
pub fn row_times(x: &[f32], matrix: &[f32], out: &mut [f32]) {
    out.fill(0.);
    for (x, row) in x.iter().zip(matrix.chunks_exact(out.len())) {
        add_scaled(out, *x, row);
    }
}

pub struct Tensor {
    pub shape: Vec<usize>,
    pub data: Vec<f32>,
}

/// The tensors of `data/weights.bin` (`tools/pack_weights.py`).
pub struct Weights(BTreeMap<String, Tensor>);

impl Weights {
    pub fn embedded() -> Result<Self, Error> {
        Self::parse(include_bytes!("../data/weights.bin"))
    }
    fn parse(bytes: &[u8]) -> Result<Self, Error> {
        const BAD: Error = Error("weights file");
        let mut rest = bytes;
        let mut take = |n: usize| -> Result<&[u8], Error> {
            let (head, tail) = rest.split_at_checked(n).ok_or(BAD)?;
            rest = tail;
            Ok(head)
        };
        if take(4)? != b"PXW1" {
            return Err(BAD);
        }
        let word = |b: &[u8]| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize;
        let count = word(take(4)?);
        let mut tensors = BTreeMap::new();
        for _ in 0..count {
            let size = take(2)?;
            let name = take(usize::from(u16::from_le_bytes([size[0], size[1]])))?;
            let name = std::str::from_utf8(name).map_err(|_| BAD)?.to_owned();
            let rank = usize::from(take(1)?[0]);
            let shape: Vec<usize> = take(4 * rank)?.chunks_exact(4).map(word).collect();
            let data = take(4 * shape.iter().product::<usize>())?
                .chunks_exact(4)
                .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
                .collect();
            tensors.insert(name, Tensor { shape, data });
        }
        Ok(Self(tensors))
    }
    pub fn get(&self, name: &str) -> Result<&Tensor, Error> {
        self.0.get(name).ok_or(Error("weight missing"))
    }
    pub fn values(&self, name: &str) -> Result<Vec<f32>, Error> {
        Ok(self.get(name)?.data.clone())
    }
    pub fn fixed<const N: usize>(&self, name: &str) -> Result<[f32; N], Error> {
        self.get(name)?
            .data
            .as_slice()
            .try_into()
            .map_err(|_| Error("weight size"))
    }
    /// A PyTorch linear layer, `[out, in]`, kept transposed.
    pub fn linear(&self, name: &str) -> Result<Linear, Error> {
        let weight = self.get(&format!("{name}.weight"))?;
        let [out, input] = weight.shape[..] else {
            return Err(Error("linear weight rank"));
        };
        let mut columns = vec![0.; out * input];
        for (o, row) in weight.data.chunks_exact(input).enumerate() {
            for (i, value) in row.iter().enumerate() {
                columns[i * out + o] = *value;
            }
        }
        let bias = self
            .values(&format!("{name}.bias"))
            .unwrap_or_else(|_| vec![0.; out]);
        Ok(Linear { out, columns, bias })
    }
    pub fn norm(&self, name: &str) -> Result<Norm, Error> {
        Ok(Norm {
            weight: self.values(&format!("{name}.weight"))?,
            bias: self.values(&format!("{name}.bias"))?,
        })
    }
}

pub struct Linear {
    pub out: usize,
    columns: Vec<f32>,
    bias: Vec<f32>,
}
impl Linear {
    /// Each row of `x` (`[rows, in]`) through the layer.
    #[must_use]
    pub fn apply(&self, x: &[f32]) -> Vec<f32> {
        let input = self.columns.len() / self.out;
        let mut out = Vec::with_capacity(x.len() / input * self.out);
        for row in x.chunks_exact(input) {
            let start = out.len();
            out.extend_from_slice(&self.bias);
            for (x, column) in row.iter().zip(self.columns.chunks_exact(self.out)) {
                add_scaled(&mut out[start..], *x, column);
            }
        }
        out
    }
    #[must_use]
    pub fn silu(&self, x: &[f32]) -> Vec<f32> {
        let mut y = self.apply(x);
        silu(&mut y);
        y
    }
}

pub struct Norm {
    weight: Vec<f32>,
    bias: Vec<f32>,
}
impl Norm {
    /// LayerNorm of each row, epsilon 1e-5.
    #[must_use]
    pub fn apply(&self, x: &[f32]) -> Vec<f32> {
        let n = self.weight.len();
        let mut out = x.to_vec();
        for row in out.chunks_exact_mut(n) {
            let mean = row.iter().sum::<f32>() / n as f32;
            row.iter_mut().for_each(|x| *x -= mean);
            let scale = 1. / (dot(row, row) / n as f32 + 1e-5).sqrt();
            for (x, (w, b)) in row.iter_mut().zip(self.weight.iter().zip(&self.bias)) {
                *x = *x * scale * w + b;
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn halves_round_like_numpy() {
        for (value, bits) in [
            (0., 0),
            (1., 0x3c00),
            (-2.5, 0xc100),
            (65504., 0x7bff),
            (65519., 0x7bff),
            (65520., 0x7c00),
            (1.000_488_3, 0x3c00),
            (1.001_464_8, 0x3c02),
            (6e-8, 1),
            (3.1e-5, 0x0208),
        ] {
            assert_eq!(to_half(value), bits, "{value}");
        }
        for bits in (0..0x7c00).step_by(7) {
            assert_eq!(to_half(from_half(bits)), bits);
        }
    }

    #[test]
    fn exp_is_close() {
        for i in -800..800 {
            let x = i as f32 * 0.1;
            assert!((exp(x) / x.exp() - 1.).abs() < 1e-6, "{x}");
        }
    }
}
