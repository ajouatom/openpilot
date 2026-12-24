use core::fmt::Write;

use model::DrivingMode;

use crate::layout::Row;

/// 화면 문구. 기능 이름(vturn, cam, APN …)은 번역하지 않고 그대로 쓴다.
#[derive(Debug, PartialEq, Eq)]
pub struct Words {
    days: [&'static str; 7],
    modes: [&'static str; 4],
    hours: &'static str,
    minutes: &'static str,
    pub destination: &'static str,
    pub slow: &'static str,
    /// 한 줄짜리와 두 줄짜리
    pub standby: (&'static str, [&'static str; 2]),
    pub blocked: (&'static str, [&'static str; 2]),
    plots: [PlotWords; 8],
}

/// 디버그 그래프 하나의 제목과 줄 이름. 이름이 빈 줄은 그리지 않는다.
#[derive(Debug, PartialEq, Eq)]
pub struct PlotWords {
    pub title: &'static str,
    pub lines: [&'static str; 3],
}

const KO: Words = Words {
    days: ["일", "월", "화", "수", "목", "금", "토"],
    modes: ["연비", "안전", "일반", "고속"],
    hours: "시간 ",
    minutes: "분",
    destination: "도착",
    slow: "감속",
    standby: ("시동 대기 · 차량 시동을 켜면 시작됩니다", ["차량 시동을 켜면", "시작됩니다"]),
    blocked: ("openpilot can't start · 경고를 확인하세요", ["openpilot can't start", "경고를 확인하세요"]),
    plots: [
        PlotWords { title: "가속도", lines: ["실제", "계획", "명령"] },
        PlotWords { title: "속도·가속도", lines: ["계획", "속도", "가속"] },
        PlotWords { title: "모델 10초 예측", lines: ["거리", "속도", "현재"] },
        PlotWords { title: "앞차 가속·속도차", lines: ["계획", "앞차", "속도차"] },
        PlotWords { title: "앞차 가속·저크", lines: ["내 차", "앞차", "저크"] },
        PlotWords { title: "횡가속도 ×10", lines: ["실제", "목표", "출력"] },
        PlotWords { title: "조향·오프셋×10", lines: ["실제", "목표", "오프셋"] },
        PlotWords { title: "곡률 ×10000", lines: ["명령", "", ""] },
    ],
};

const EN: Words = Words {
    days: ["Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"],
    modes: ["Eco", "Safe", "Norm", "High"],
    hours: "h ",
    minutes: "m",
    destination: "DEST",
    slow: "SLOW",
    standby: ("Start the car to engage openpilot", ["Start the car to", "use openpilot"]),
    blocked: ("openpilot can't start · check alerts", ["openpilot can't start", "check alerts"]),
    plots: [
        PlotWords { title: "Acceleration", lines: ["Actual", "Plan", "Cmd"] },
        PlotWords { title: "Speed · accel", lines: ["Plan", "Speed", "Accel"] },
        PlotWords { title: "Model in 10 s", lines: ["Dist", "Speed", "Now"] },
        PlotWords { title: "Lead · closing", lines: ["Plan", "Lead", "Δ Speed"] },
        PlotWords { title: "Lead · jerk", lines: ["Ego", "Lead", "Jerk"] },
        PlotWords { title: "Lat accel ×10", lines: ["Actual", "Target", "Output"] },
        PlotWords { title: "Steer·offset×10", lines: ["Actual", "Target", "Offset"] },
        PlotWords { title: "Curve ×10000", lines: ["Cmd", "", ""] },
    ],
};

const ZH: Words = Words {
    days: ["日", "一", "二", "三", "四", "五", "六"],
    modes: ["节能", "安全", "标准", "高速"],
    hours: "时",
    minutes: "分",
    destination: "到达",
    slow: "减速",
    standby: ("等待启动 · 启动车辆后开始", ["启动车辆以使用", "openpilot"]),
    blocked: ("openpilot 无法启动 · 请检查警报", ["无法启动", "请检查警报"]),
    plots: [
        PlotWords { title: "加速度", lines: ["实际", "计划", "指令"] },
        PlotWords { title: "速度·加速度", lines: ["计划", "速度", "加速"] },
        PlotWords { title: "模型10秒预测", lines: ["距离", "速度", "当前"] },
        PlotWords { title: "前车加速·速差", lines: ["计划", "前车", "速差"] },
        PlotWords { title: "前车加速·急动", lines: ["本车", "前车", "急动"] },
        PlotWords { title: "横向加速 ×10", lines: ["实际", "目标", "输出"] },
        PlotWords { title: "转向·偏移×10", lines: ["实际", "目标", "偏移"] },
        PlotWords { title: "曲率 ×10000", lines: ["指令", "", ""] },
    ],
};

const ZH_TW: Words = Words {
    days: ["日", "一", "二", "三", "四", "五", "六"],
    modes: ["節能", "安全", "標準", "高速"],
    hours: "時",
    minutes: "分",
    destination: "到達",
    slow: "減速",
    standby: ("等待啟動 · 啟動車輛後開始", ["啟動車輛以使用", "openpilot"]),
    blocked: ("openpilot 無法啟動 · 請檢查警報", ["無法啟動", "請檢查警報"]),
    plots: [
        PlotWords { title: "加速度", lines: ["實際", "計畫", "指令"] },
        PlotWords { title: "速度·加速度", lines: ["計畫", "速度", "加速"] },
        PlotWords { title: "模型10秒預測", lines: ["距離", "速度", "目前"] },
        PlotWords { title: "前車加速·速差", lines: ["計畫", "前車", "速差"] },
        PlotWords { title: "前車加速·急動", lines: ["本車", "前車", "急動"] },
        PlotWords { title: "橫向加速 ×10", lines: ["實際", "目標", "輸出"] },
        PlotWords { title: "轉向·偏移×10", lines: ["實際", "目標", "偏移"] },
        PlotWords { title: "曲率 ×10000", lines: ["指令", "", ""] },
    ],
};

impl Words {
    /// 기기 언어 값(`main_ko`, `zh-CHS`, `en` …)에 맞는 문구. 모르는 언어는 영어다.
    pub fn for_language(language: &str) -> &'static Self {
        let language = language.trim_start_matches("main_");
        match language.get(..2) {
            _ if language == "zh-CHT" => &ZH_TW,
            Some("ko") => &KO,
            Some("zh") => &ZH,
            _ => &EN,
        }
    }

    pub fn day(&self, weekday: u8) -> &'static str {
        self.days[usize::from(weekday) % 7]
    }

    pub fn mode(&self, mode: DrivingMode) -> &'static str {
        self.modes[mode as usize]
    }

    /// 설정 `ShowPlotMode`의 1 ~ 8.
    pub fn plot(&self, mode: i32) -> Option<&PlotWords> {
        usize::try_from(mode).ok()?.checked_sub(1).and_then(|at| self.plots.get(at))
    }

    /// `1시간 5분`처럼. 1분이 안 되면 1분으로 적는다.
    pub fn duration(&self, seconds: f32) -> Row {
        let mut out = Row::new();
        let minutes = (seconds / 60.0).round().max(1.0) as u32;
        let _ = match minutes / 60 {
            0 => write!(out, "{minutes}{}", self.minutes),
            hours => write!(out, "{hours}{}{}{}", self.hours, minutes % 60, self.minutes),
        };
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn language_values_of_the_device_are_known() {
        for (value, words) in [
            ("main_ko", &KO),
            ("ko", &KO),
            ("zh-CHS", &ZH),
            ("zh-CHT", &ZH_TW),
            ("en", &EN),
            ("", &EN),
            ("th", &EN),
        ] {
            assert_eq!(Words::for_language(value), words, "{value}");
        }
    }

    #[test]
    fn durations_read_naturally() {
        assert_eq!(KO.duration(20.0).as_str(), "1분");
        assert_eq!(KO.duration(3900.0).as_str(), "1시간 5분");
        assert_eq!(EN.duration(7200.0).as_str(), "2h 0m");
    }
}
