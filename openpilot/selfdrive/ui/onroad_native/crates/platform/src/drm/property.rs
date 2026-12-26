use super::card::Card;
use super::raw;
use crate::Error;

/// 우리가 쓰는 plane 속성. 이름은 커널이 정한 것이다.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Prop {
    Type,
    Fb,
    Crtc,
    CrtcX,
    CrtcY,
    CrtcW,
    CrtcH,
    SrcX,
    SrcY,
    SrcW,
    SrcH,
    Rotation,
    Zpos,
    /// 4.9 벤더 커널(SDE)에만 있다
    BlendOp,
    /// 회전기가 내놓는 크기. 회전할 수 있는 plane 에만 있다
    RotDstX,
    RotDstY,
    RotDstW,
    RotDstH,
}

const COUNT: usize = 18;

/// [`Prop`]의 차례와 같다.
const NAMES: [&str; COUNT] = [
    "type",
    "FB_ID",
    "CRTC_ID",
    "CRTC_X",
    "CRTC_Y",
    "CRTC_W",
    "CRTC_H",
    "SRC_X",
    "SRC_Y",
    "SRC_W",
    "SRC_H",
    "rotation",
    "zpos",
    "blend_op",
    "rot_dst_x",
    "rot_dst_y",
    "rot_dst_w",
    "rot_dst_h",
];

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Entry {
    /// 없는 속성이면 0
    id: u32,
    value: u64,
}

/// plane 하나의 속성 번호와, 읽었을 때의 값.
#[derive(Clone, Debug)]
pub struct Properties {
    pub plane: u32,
    entries: [Entry; COUNT],
}

impl Properties {
    pub fn read(card: &Card, plane: u32) -> Result<Self, Error> {
        let failed = Error::os("plane 속성");
        let mut head = raw::ObjectProperties { object: plane, kind: raw::OBJECT_PLANE, ..Default::default() };
        // SAFETY: 개수가 0 이라 커널은 개수만 적는다.
        unsafe { card.call(raw::GET_OBJECT_PROPERTIES, &mut head) }.map_err(&failed)?;
        let mut ids = vec![0_u32; head.count as usize];
        let mut values = vec![0_u64; head.count as usize];
        let mut filled = raw::ObjectProperties {
            ids: ids.as_mut_ptr() as u64,
            values: values.as_mut_ptr() as u64,
            count: head.count,
            object: plane,
            kind: raw::OBJECT_PLANE,
        };
        // SAFETY: 두 목록 모두 적은 개수만큼 길다.
        unsafe { card.call(raw::GET_OBJECT_PROPERTIES, &mut filled) }.map_err(&failed)?;
        let mut found = Self { plane, entries: [Entry::default(); COUNT] };
        for (id, value) in ids.into_iter().zip(values).take(filled.count as usize) {
            let mut property = raw::Property { id, ..Default::default() };
            // SAFETY: 개수가 0 이라 커널은 이름과 개수만 적는다.
            unsafe { card.call(raw::GET_PROPERTY, &mut property) }.map_err(&failed)?;
            found.keep(&property.name, id, value);
        }
        Ok(found)
    }

    fn keep(&mut self, name: &[u8; 32], id: u32, value: u64) {
        let name = name.split(|byte| *byte == 0).next().unwrap_or_default();
        if let Some(at) = NAMES.iter().position(|known| known.as_bytes() == name) {
            self.entries[at] = Entry { id, value };
        }
    }

    /// 속성 번호. 없으면 `None`.
    pub fn id(&self, prop: Prop) -> Option<u32> {
        Some(self.entries[prop as usize].id).filter(|id| *id != 0)
    }

    pub fn value(&self, prop: Prop) -> u64 {
        self.entries[prop as usize].value
    }

    pub fn has(&self, props: &[Prop]) -> bool {
        props.iter().all(|prop| self.id(*prop).is_some())
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;

    impl Properties {
        /// 속성이 모두 있는 plane. 번호는 차례에 1 을 더한 것이다.
        pub fn full(plane: u32) -> Self {
            let entries = core::array::from_fn(|at| Entry { id: at as u32 + 1, value: 0 });
            Self { plane, entries }
        }

        pub fn without(mut self, prop: Prop) -> Self {
            self.entries[prop as usize].id = 0;
            self
        }

        pub fn with(mut self, prop: Prop, value: u64) -> Self {
            self.entries[prop as usize].value = value;
            self
        }
    }

    #[test]
    fn names_follow_the_order_of_the_props() {
        assert_eq!(Prop::RotDstH as usize, COUNT - 1);
        for (prop, name) in [(Prop::Fb, "FB_ID"), (Prop::SrcH, "SRC_H"), (Prop::BlendOp, "blend_op")] {
            assert_eq!(NAMES[prop as usize], name);
        }
    }

    #[test]
    fn keeps_known_names_only() {
        let mut found = Properties { plane: 9, entries: [Entry::default(); COUNT] };
        let mut name = [0; 32];
        name[..4].copy_from_slice(b"zpos");
        found.keep(&name, 33, 2);
        name[..5].copy_from_slice(b"zpos2");
        found.keep(&name, 34, 5);
        assert_eq!((found.id(Prop::Zpos), found.value(Prop::Zpos)), (Some(33), 2));
        assert!(!found.has(&[Prop::Zpos, Prop::BlendOp]));
    }
}
