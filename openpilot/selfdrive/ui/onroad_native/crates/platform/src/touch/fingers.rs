use super::{ABS_MT_POSITION_X, ABS_MT_POSITION_Y, ABS_MT_SLOT, Phase};

/// raylib 의 `MAX_TOUCH_POINTS`보다 넉넉하다
pub const SLOTS: usize = 10;

const EV_SYN: u16 = 0;
const EV_ABS: u16 = 3;
const SYN_REPORT: u16 = 0;
const SYN_DROPPED: u16 = 3;
const ABS_MT_TRACKING_ID: u32 = 0x39;

/// `struct input_event`에서 시각을 뺀 것.
#[derive(Clone, Copy, Debug)]
pub struct Input {
    kind: u16,
    code: u16,
    value: i32,
}

impl Input {
    /// `bytes`는 24 바이트다. 앞의 16 바이트는 시각이다.
    pub fn parse(bytes: &[u8]) -> Self {
        Self {
            kind: u16::from_ne_bytes([bytes[16], bytes[17]]),
            code: u16::from_ne_bytes([bytes[18], bytes[19]]),
            value: i32::from_ne_bytes([bytes[20], bytes[21], bytes[22], bytes[23]]),
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Finger {
    x: i32,
    y: i32,
    /// 지금 닿아 있다
    touching: bool,
    /// 이번 묶음에서 새로 닿았다
    landed: bool,
    /// 이번 묶음에서 떨어졌다
    lifted: bool,
    moved: bool,
    /// 누름을 알렸고 아직 뗌을 알리지 않았다
    told: bool,
}

/// 손가락마다의 상태. 한 묶음(SYN_REPORT)이 끝날 때 바뀐 것을 알린다. 좌표는 패널 px 다.
#[derive(Debug)]
pub struct Fingers {
    slot: usize,
    fingers: [Finger; SLOTS],
    /// 커널이 넘쳐서 버렸다. 다음 묶음까지 믿지 않는다
    lost: bool,
}

impl Fingers {
    pub fn new(slot: i32, x: [i32; SLOTS], y: [i32; SLOTS]) -> Self {
        let fingers = core::array::from_fn(|i| Finger { x: x[i], y: y[i], ..Finger::default() });
        Self { slot: usize::try_from(slot).unwrap_or(SLOTS), fingers, lost: false }
    }

    pub fn take(&mut self, input: Input, tell: impl FnMut(Phase, u8, [f32; 2])) {
        match (input.kind, input.code) {
            (EV_SYN, SYN_DROPPED) => self.lost = true,
            (EV_SYN, SYN_REPORT) => self.report(tell),
            (EV_ABS, code) if !self.lost => self.change(u32::from(code), input.value),
            _ => {}
        }
    }

    fn change(&mut self, code: u32, value: i32) {
        if code == ABS_MT_SLOT {
            self.slot = usize::try_from(value).unwrap_or(SLOTS);
            return;
        }
        let Some(finger) = self.fingers.get_mut(self.slot) else { return };
        match code {
            ABS_MT_TRACKING_ID => {
                // 떼지 않고 번호만 바뀌면 다른 손가락이다.
                finger.lifted |= finger.told;
                finger.touching = value != -1;
                finger.landed |= finger.touching;
            }
            ABS_MT_POSITION_X => {
                finger.moved |= finger.x != value;
                finger.x = value;
            }
            ABS_MT_POSITION_Y => {
                finger.moved |= finger.y != value;
                finger.y = value;
            }
            _ => {}
        }
    }

    fn report(&mut self, mut tell: impl FnMut(Phase, u8, [f32; 2])) {
        let lost = core::mem::take(&mut self.lost);
        for (index, finger) in (0..).zip(&mut self.fingers) {
            if lost {
                // 사이에 무엇이 있었는지 모른다. 눌린 채 남지 않게 모두 뗀 것으로 본다.
                *finger =
                    Finger { x: finger.x, y: finger.y, lifted: true, told: finger.told, ..Finger::default() };
            }
            let at = [finger.x as f32, finger.y as f32];
            if finger.lifted && finger.told {
                tell(Phase::Up, index, at);
                finger.told = false;
            }
            if finger.landed {
                tell(Phase::Down, index, at);
                finger.told = true;
                if !finger.touching {
                    tell(Phase::Up, index, at);
                    finger.told = false;
                }
            } else if finger.moved && finger.told {
                tell(Phase::Move, index, at);
            }
            (finger.landed, finger.lifted, finger.moved) = (false, false, false);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use Phase::{Down, Move, Up};

    const SLOT: u16 = ABS_MT_SLOT as u16;
    const ID: u16 = ABS_MT_TRACKING_ID as u16;
    const X: u16 = ABS_MT_POSITION_X as u16;
    const Y: u16 = ABS_MT_POSITION_Y as u16;

    /// 한 묶음을 넣고 알린 것을 모은다.
    fn feed(fingers: &mut Fingers, changes: &[(u16, i32)]) -> Vec<(Phase, u8, [f32; 2])> {
        let mut told = Vec::new();
        for &(code, value) in changes {
            fingers.take(Input { kind: EV_ABS, code, value }, |p, f, at| told.push((p, f, at)));
        }
        fingers.take(Input { kind: EV_SYN, code: SYN_REPORT, value: 0 }, |p, f, at| told.push((p, f, at)));
        told
    }

    fn untouched() -> Fingers {
        Fingers::new(0, [0; SLOTS], [0; SLOTS])
    }

    #[test]
    fn press_drag_and_release() {
        let mut f = untouched();
        assert_eq!(feed(&mut f, &[(ID, 7), (X, 10), (Y, 20)]), [(Down, 0, [10.0, 20.0])]);
        assert_eq!(feed(&mut f, &[(X, 12)]), [(Move, 0, [12.0, 20.0])]);
        assert_eq!(feed(&mut f, &[]), []);
        assert_eq!(feed(&mut f, &[(ID, -1)]), [(Up, 0, [12.0, 20.0])]);
        assert_eq!(feed(&mut f, &[(X, 90)]), []);
    }

    #[test]
    fn a_tap_inside_one_report_is_not_missed() {
        let told = feed(&mut untouched(), &[(ID, 7), (X, 5), (Y, 6), (ID, -1)]);
        assert_eq!(told, [(Down, 0, [5.0, 6.0]), (Up, 0, [5.0, 6.0])]);
    }

    #[test]
    fn a_second_finger_has_its_own_place() {
        let mut f = untouched();
        feed(&mut f, &[(ID, 1), (X, 1), (Y, 1)]);
        assert_eq!(feed(&mut f, &[(SLOT, 1), (ID, 2), (X, 50), (Y, 60)]), [(Down, 1, [50.0, 60.0])]);
        assert_eq!(feed(&mut f, &[(SLOT, 0), (ID, -1)]), [(Up, 0, [1.0, 1.0])]);
        assert_eq!(feed(&mut f, &[(SLOT, 40), (ID, 3), (X, 9)]), []);
    }

    #[test]
    fn a_replaced_finger_lifts_and_lands() {
        let mut f = untouched();
        feed(&mut f, &[(ID, 1), (X, 1), (Y, 1)]);
        assert_eq!(feed(&mut f, &[(ID, 2), (X, 9)]), [(Up, 0, [9.0, 1.0]), (Down, 0, [9.0, 1.0])]);
    }

    #[test]
    fn the_place_known_before_opening_is_used() {
        let mut f = Fingers::new(0, [300; SLOTS], [400; SLOTS]);
        assert_eq!(feed(&mut f, &[(ID, 1)]), [(Down, 0, [300.0, 400.0])]);
    }

    #[test]
    fn nothing_stays_pressed_after_lost_events() {
        let mut f = untouched();
        feed(&mut f, &[(ID, 1), (X, 1), (Y, 1)]);
        f.take(Input { kind: EV_SYN, code: SYN_DROPPED, value: 0 }, |_, _, _| panic!("아직 모른다"));
        assert_eq!(feed(&mut f, &[(ID, 5), (X, 80)]), [(Up, 0, [1.0, 1.0])]);
        assert_eq!(feed(&mut f, &[(ID, 6), (X, 80)]), [(Down, 0, [80.0, 1.0])]);
    }

    #[test]
    fn parses_the_kernel_layout() {
        let mut bytes = [0; 24];
        bytes[16..18].copy_from_slice(&3_u16.to_ne_bytes());
        bytes[18..20].copy_from_slice(&0x35_u16.to_ne_bytes());
        bytes[20..].copy_from_slice(&(-9_i32).to_ne_bytes());
        let input = Input::parse(&bytes);
        assert_eq!((input.kind, input.code, input.value), (3, 0x35, -9));
    }
}
