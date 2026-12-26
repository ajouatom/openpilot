use model::UiSnapshot;

/// 기기 앞에서만 뜻이 있는 것을 뺀다.
pub fn tidy(now: &mut UiSnapshot) {
    // 안내는 기기를 만져야 취소된다. 여기서 세는 초도 기기의 것과 다르다.
    now.shell.impact = None;
    // 기기가 제 화면을 녹화한다는 표시다.
    now.recording = false;
    // 클러스터에 도로를 내준 것은 기기의 화면이다. 보는 사람은 도로를 보러 왔다.
    now.shell.hide_road = false;
}

#[cfg(test)]
mod tests {
    use model::{BridgeLink, ImpactNotice};

    use super::*;

    #[test]
    fn only_things_for_the_one_in_the_car_are_left_out() {
        let mut now = UiSnapshot { recording: true, gps_fix: true, ..UiSnapshot::default() };
        now.shell.impact = Some(ImpactNotice::default());
        now.shell.hide_road = true;
        now.shell.bridge = Some(BridgeLink::Ready);
        tidy(&mut now);
        assert!(!now.recording && now.shell.impact.is_none() && !now.shell.hide_road);
        assert!(now.gps_fix && now.shell.bridge.is_some());
    }
}
