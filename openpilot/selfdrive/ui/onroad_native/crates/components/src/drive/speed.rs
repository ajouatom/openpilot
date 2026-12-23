//! 현재속도. 화면에서 가장 큰 숫자이고, 자리마다 폭이 같아 값이 바뀌어도 흔들리지 않는다.

use scene::Painter;

use crate::layout::SpeedBlock;
use crate::{Look, Ui, tokens};

pub fn draw(ui: &Ui<'_>, block: &SpeedBlock, p: &mut Painter<'_>) {
    let s = &block.speed;
    let tracking = tokens::speed::get(ui.device).tracking;
    ui.number(p, &s.text, s.x, s.y, Look::value(s.size, s.color).tracking(tracking));
}
