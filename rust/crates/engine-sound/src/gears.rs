//! The gearbox of the virtual gears (`VirtualShiftGears`), which card drives and
//! Carrot Web > Tools edits. Here because both already build on this crate.

/// Gear ratios and final drives.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gears {
    /// First gear first; 0 for gears the box does not have.
    pub ratios: [f64; 8],
    /// A dual clutch box has two: this one for gears 1, 2, 5 and 6, and one for
    /// 3, 4, 7 and 8. Other boxes have the same number twice.
    pub finals: [f64; 2],
}

/// Hyundai Avante N 2.0T, 8-speed wet DCT.
pub const AVANTE_N: Gears = Gears {
    ratios: [3.714, 2.261, 2.174, 1.621, 0.927, 0.767, 0.878, 0.698],
    finals: [3.8, 2.714],
};

impl Gears {
    /// Eight ratios and the two final drives, separated by commas. None unless
    /// they make a gearbox: at least two gears, none missing in between, and each
    /// turning the engine slower than the one before.
    pub fn parse(text: &str) -> Option<Self> {
        let numbers = text.split(',').map(|number| number.trim().parse().ok());
        let numbers = numbers.collect::<Option<Vec<f64>>>()?;
        let gears = Self {
            ratios: numbers.get(..8)?.try_into().ok()?,
            finals: numbers.get(8..)?.try_into().ok()?,
        };
        let totals = gears.totals();
        let count = gears.count();
        let (used, unused) = totals.split_at(count);
        (count >= 2
            && unused.iter().all(|total| *total == 0.)
            && used.iter().all(|total| (0.5..=40.).contains(total))
            && used.windows(2).all(|two| two[1] <= two[0] * 0.98))
        .then_some(gears)
    }

    /// Gears before the first empty one.
    pub fn count(&self) -> usize {
        let empty = self.ratios.iter().position(|ratio| *ratio == 0.);
        empty.unwrap_or(self.ratios.len())
    }

    /// Turns of the engine for one of the wheels.
    pub fn totals(&self) -> [f64; 8] {
        std::array::from_fn(|index| self.ratios[index] * self.finals[index / 2 % 2])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_reads_what_the_page_writes_and_nothing_else() {
        let text = "3.714,2.261,2.174,1.621,0.927,0.767,0.878,0.698,3.8,2.714";
        assert_eq!(Gears::parse(text), Some(AVANTE_N));
        let six = "4.4, 2.7, 1.8, 1.4, 1.0, 0.77, 0, 0, 3.3, 3.3";
        assert_eq!(Gears::parse(six).unwrap().count(), 6);
        for bad in [
            "",
            "1",
            "3.7,2.2,2.1,1.6,0.9,0.7,0.8,0.6,3.8", // one final
            "3.714,2.261,2.174,1.621,0.927,0.767,0.878,0.698,3.8,2.714,1", // too many
            "3.7,0,2.1,1.6,0.9,0.7,0.8,0.6,3.8,2.7", // no second gear
            "3.7,0,0,0,0,0,0,0,3.8,2.7",           // one gear
            "2.2,3.7,2.1,1.6,0.9,0.7,0.8,0.6,3.8,2.7", // the wrong way round
            "3.7,2.2,2.1,1.6,0.9,0.7,0.8,0.6,0,2.7", // no final drive
            "3.7,2.2,2.1,1.6,0.9,0.7,0.8,NaN,3.8,2.7",
            "inf,2.2,2.1,1.6,0.9,0.7,0.8,0.6,3.8,2.7",
            "-3.7,2.2,2.1,1.6,0.9,0.7,0.8,0.6,3.8,2.7",
            "37,2.2,2.1,1.6,0.9,0.7,0.8,0.6,3.8,2.7", // a slipped point
        ] {
            assert_eq!(Gears::parse(bad), None, "{bad}");
        }
    }
}
