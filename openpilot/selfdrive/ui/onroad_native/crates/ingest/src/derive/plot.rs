use model::PlotSample;

use super::Frame;

/// 디버그 그래프에 이번에 더할 값. 끊긴 서비스의 값은 마지막 값을 끌지 않고 비운다.
pub(crate) fn sample(frame: &Frame) -> Option<PlotSample> {
    let plot = &frame.msg.plot;
    let live = |service| frame.link.alive(service) && frame.this_drive(service);
    let values = plot.lines()?.map(|(service, value)| value.filter(|_| live(service)));
    Some(PlotSample { mode: plot.mode(), values })
}
