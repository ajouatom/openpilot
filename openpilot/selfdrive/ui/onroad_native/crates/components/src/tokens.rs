//! tools/tokens.py 가 만든 파일. 고치지 말고 디자인 시스템을 고친 뒤 다시 만든다.

use model::Device;
use scene::Rgba;

pub mod ambient {
    /// 이보다 작은 변화는 무시
    pub const HOLD: f32 = 0.08;
    /// 어두울 때 흐린 회색을 밝은 글자 쪽으로 끌어올리는 몫
    pub const LIFT: f32 = 0.45;
    /// 눈부실 때 외곽선 진하기
    pub const OUTLINE_ALPHA: f32 = 0.95;
    /// 눈부실 때 외곽선 두께 배수
    pub const OUTLINE_GROW: f32 = 1.3;
    /// 따라가는 시간. 기기 화면 밝기가 바뀌는 속도와 같다 (초)
    pub const SETTLE: f32 = 2.0;
    /// 눈부실 때 그림자 진하기
    pub const SHADOW_ALPHA: f32 = 0.9;

    pub mod dark {
        /// 광각 카메라 노출값 %. 여기서부터 어두움으로 본다
        pub const FROM: f32 = 8.0;
        /// 가장 어두움
        pub const TO: f32 = 45.0;
    }

    pub mod glare {
        /// 영상 위쪽 평균 밝기. 여기서부터 눈부심으로 본다
        pub const FROM: f32 = 0.5;
        /// 가장 눈부심
        pub const TO: f32 = 0.75;
    }
}

pub mod badge {
    use super::Rgba;

    /// 판 진하기. 위험 알림 카드와 같다
    pub const ALPHA: f32 = 0.92;
    pub const BODY: Rgba = Rgba::hex(0xC9253B);
    /// 글자 크기 대비 기준선에서 판 아래 끝까지
    pub const DROP: f32 = 0.2;
    pub const INK: Rgba = Rgba::hex(0xF7F5F2);
    /// 글자 크기 대비 좌우 여백
    pub const PAD_X: f32 = 0.2;
    /// 글자 크기 대비 모서리
    pub const RADIUS: f32 = 0.32;
    /// 글자 크기 대비 기준선에서 판 위 끝까지
    pub const RISE: f32 = 0.93;
    /// 원래 글자 크기 대비 판 안의 글자 크기. 판까지 원래 자리에 들어간다
    pub const SCALE: f32 = 0.93;
}

pub mod color {
    use super::Rgba;

    /// 위험 카드 바탕
    pub const ALARM: Rgba = Rgba::hex(0xC9253B);
    /// 카메라가 없을 때 바탕
    pub const CANVAS: Rgba = Rgba::hex(0x080707);
    /// 영상이 없을 때 땅
    pub const GROUND_FALLBACK: Rgba = Rgba::hex(0x0D0C0B);
    /// 외곽선 · 음영
    pub const SCRIM: Rgba = Rgba::hex(0x050504);
    /// 영상이 없을 때 하늘
    pub const SKY_FALLBACK: Rgba = Rgba::hex(0x161513);
    /// 판 바탕
    pub const SURFACE: Rgba = Rgba::hex(0x100F0E);

    pub mod lens {
        use super::Rgba;

        /// 신호등과 알림 카드 바탕
        pub const BODY: Rgba = Rgba::hex(0x0A0A09);
        /// 어두울 때 신호등 바탕
        pub const BODY_NIGHT: Rgba = Rgba::hex(0x262420);
        /// 신호등 렌즈 반사
        pub const SHINE: Rgba = Rgba::hex(0xFFFFFF);
    }

    pub mod road {
        use super::Rgba;

        /// 정지 콘
        pub const CONE: Rgba = Rgba::hex(0xF5C84C);
        /// 도로 경계
        pub const EDGE: Rgba = Rgba::hex(0xB8B2A7);
        /// 흰 차선
        pub const LANE: Rgba = Rgba::hex(0xF7F5F2);
        /// 파란 차선
        pub const LANE_BLUE: Rgba = Rgba::hex(0x4FA3FF);
        /// 노란 차선
        pub const LANE_YELLOW: Rgba = Rgba::hex(0xF5C84C);
        /// 앞차 테두리
        pub const LEAD: Rgba = Rgba::hex(0xF7F5F2);
        /// 차 레이더(SCC)가 잡은 앞차
        pub const LEAD_SCC: Rgba = Rgba::hex(0xF4576D);
        /// 차 레이더(SCC)가 잡은 앞차 · 위쪽
        pub const LEAD_SCC_TOP: Rgba = Rgba::hex(0xF58A86);
        /// 레이더 트랙이 잡은 앞차
        pub const LEAD_TRACK: Rgba = Rgba::hex(0xF5A13C);
        /// 레이더 트랙이 잡은 앞차 · 위쪽
        pub const LEAD_TRACK_TOP: Rgba = Rgba::hex(0xF8C577);
        /// 카메라로만 본 앞차
        pub const LEAD_VISION: Rgba = Rgba::hex(0x4F9DF7);
        /// 카메라로만 본 앞차 · 위쪽
        pub const LEAD_VISION_TOP: Rgba = Rgba::hex(0x86C6F7);
        /// 당근이 달리는 길
        pub const PATH: Rgba = Rgba::hex(0xF58A45);
        /// 꺼진 길
        pub const PATH_OFF: Rgba = Rgba::hex(0xD4CFC5);
        /// 운전자 개입 중 길 · 켜질 때 흐르는 빛
        pub const PATH_OVERRIDE: Rgba = Rgba::hex(0xF3B285);
    }

    pub mod sign {
        use super::Rgba;

        /// 표지판 흰 판
        pub const FACE: Rgba = Rgba::hex(0xF6F4EF);
        /// 표지판 숫자
        pub const INK: Rgba = Rgba::hex(0x121110);
        /// 갈 수 없는 차로 화살표
        pub const OFF: Rgba = Rgba::hex(0x6F6A62);
        /// 표지판 빨간 띠
        pub const RING: Rgba = Rgba::hex(0xA3211E);
    }

    pub mod status {
        use super::Rgba;

        /// 주의
        pub const CAUTION: Rgba = Rgba::hex(0xF5C84C);
        /// 위험
        pub const DANGER: Rgba = Rgba::hex(0xF0384E);
        /// 당근이 운전 중
        pub const ENGAGED: Rgba = Rgba::hex(0xF0823E);
        /// 신호등 초록 · 방향지시등
        pub const GO: Rgba = Rgba::hex(0x42C285);
        /// 운전자가 개입 중
        pub const OVERRIDE: Rgba = Rgba::hex(0xF7F5F2);
    }

    pub mod text {
        use super::Rgba;

        /// 값이 없을 때 --
        pub const DIM: Rgba = Rgba::hex(0x9A948A);
        /// 꺼진 항목. 자리는 지키고 눈에는 띄지 않게 한다
        pub const OFF: Rgba = Rgba::hex(0x6F6A62);
        /// 값과 핵심 글자
        pub const PRIMARY: Rgba = Rgba::hex(0xF7F5F2);
        /// 이름표와 보조 글자
        pub const SECONDARY: Rgba = Rgba::hex(0xE6E2DA);
    }
}

pub mod font {
    pub mod c3 {
        /// 앞차 거리 · 경고 문구 · 도로 이름
        pub const BODY: f32 = 76.0;
        /// 현재속도
        pub const HERO: f32 = 216.0;
        /// 알림 카드 안 둘째 줄의 하한. 카메라 위에는 쓰지 않는다
        pub const NOTE: f32 = 44.0;
        /// 설정속도
        pub const SET: f32 = 92.0;
        /// 날짜 · 상태 값 · 속도 이유 · 안내 두 번째 줄
        pub const SUB: f32 = 60.0;
        /// 상태 글자
        pub const TAG: f32 = 48.0;
        /// 시각 · 회전까지 거리 · 큰 경고
        pub const TITLE: f32 = 108.0;
    }

    pub mod c4 {
        /// 경고 문구
        pub const BODY: f32 = 42.0;
        /// 현재속도 두 자리
        pub const HERO: f32 = 100.0;
        /// 현재속도 세 자리
        pub const HERO_WIDE: f32 = 88.0;
        /// 설정속도
        pub const SET: f32 = 50.0;
        /// 경고 두 번째 줄
        pub const SUB: f32 = 28.0;
        /// 상태 글자
        pub const TAG: f32 = 18.0;
        /// 큰 경고
        pub const TITLE: f32 = 54.0;
    }

    pub mod weight {
        /// 값 앞의 작은 이름표
        pub const LABEL: u16 = 700;
        /// 보조 글자
        pub const TEXT: u16 = 800;
        /// 한눈에 볼 값
        pub const VALUE: u16 = 900;
    }
}

pub mod layout {
    pub mod c3 {
        /// 아래 기준선 여백. 속도, 회전 안내, 차로 모드가 함께 쓴다
        pub const BOTTOM: f32 = 44.0;
        pub const HEIGHT: f32 = 1080.0;
        /// 좌우 여백
        pub const PAD_X: f32 = 52.0;
        /// 위 여백
        pub const PAD_Y: f32 = 42.0;
        /// 위쪽 첫 줄 기준선. 시각과 상태 값이 함께 쓴다
        pub const ROW1: f32 = 128.0;
        /// 위쪽 둘째 줄 기준선. 날짜와 연결 상태가 함께 쓴다
        pub const ROW2: f32 = 200.0;
        pub const VIEW_HEIGHT: f32 = 1020.0;
        pub const VIEW_WIDTH: f32 = 2100.0;
        /// 원본 도로 좌표 왼쪽
        pub const VIEW_X: f32 = 30.0;
        /// 원본 도로 좌표 위
        pub const VIEW_Y: f32 = 30.0;
        pub const WIDTH: f32 = 2160.0;
    }

    pub mod c4 {
        /// 운전 정보가 놓이는 폭
        pub const CONTENT_WIDTH: f32 = 476.0;
        pub const HEIGHT: f32 = 240.0;
        /// 원본 오른쪽 열
        pub const RAIL_WIDTH: f32 = 60.0;
        /// 위쪽 첫 줄 기준선. 시각과 상태 값이 함께 쓴다
        pub const ROW1: f32 = 35.0;
        /// 위쪽 둘째 줄 기준선. 날짜와 연결 상태가 함께 쓴다
        pub const ROW2: f32 = 58.0;
        pub const WIDTH: f32 = 536.0;
    }
}

pub mod metric {
    /// 글자 크기 대비 실제 글자 높이
    pub const CAP_RATIO: f32 = 0.707;
    /// 눈과 화면 사이 mm
    pub const VIEW_DISTANCE: f32 = 600.0;

    pub mod c3 {
        /// 1px 의 실제 크기 mm
        pub const MM_PER_PX: f32 = 0.0631;
    }

    pub mod c4 {
        /// 1px 의 실제 크기 mm
        pub const MM_PER_PX: f32 = 0.0847;
    }
}

pub mod motion {
    /// 한 번 깜박임에서 켜진 비율
    pub const BLINKER_DUTY: f32 = 0.65;
    /// 방향지시등 1초 반복 횟수
    pub const BLINKER_HZ: f32 = 1.5;
    /// 값이 바뀐 뒤 식는 시간 (초)
    pub const CHANGE: f32 = 0.9;
    /// 나타나는 첫 프레임의 진하기
    pub const FLOOR: f32 = 0.35;
    /// 이보다 오래 끊기면 움직임 없이 끝 상태로 (초)
    pub const GAP: f32 = 0.6;
    /// 사라짐 (초)
    pub const HIDE: f32 = 0.25;
    /// 꺼질 때 빛이 한 번 모임 (초)
    pub const OFF: f32 = 0.5;
    /// 켜질 때 빛이 한 번 흐름 (초)
    pub const ON: f32 = 0.7;
    /// 바뀐 숫자가 들어오는 시간 (초)
    pub const ROLL: f32 = 0.2;
    /// 바뀐 숫자의 빛이 가라앉는 시간. 기존 화면과 같은 빠르기 (초)
    pub const SETTLE: f32 = 0.45;
    /// 나타남 (초)
    pub const SHOW: f32 = 0.2;
    /// 화면 한 번 갱신. 모든 시간은 이 값의 배수 (초)
    pub const STEP: f32 = 0.05;
}

pub mod outline {
    /// 진하기
    pub const ALPHA: f32 = 0.8;

    pub mod c3 {
        pub const MAX: f32 = 5.0;
        pub const MIN: f32 = 2.6;
        /// 글자 크기 대비 한쪽 두께
        pub const RATIO: f32 = 0.042;
    }

    pub mod c4 {
        pub const MAX: f32 = 2.2;
        pub const MIN: f32 = 1.2;
        /// 글자 크기 대비 한쪽 두께
        pub const RATIO: f32 = 0.028;
    }
}

pub mod plate {
    /// 바탕 진하기. 아래 깔린 그림자와 겹쳐 뒤가 약 20% 비친다
    pub const ALPHA: f32 = 0.62;
    /// 어두울 때 둘레 선 진하기. 검은 영상 위에서 판의 모양을 남긴다
    pub const NIGHT_RIM_ALPHA: f32 = 0.5;
    /// 둘레 선 진하기
    pub const RIM_ALPHA: f32 = 0.22;
    /// 그림자 진하기
    pub const SHADOW_ALPHA: f32 = 0.82;
}

pub mod shadow {
    /// 진하기
    pub const ALPHA: f32 = 0.8;
    /// 글자 크기 대비 번짐(시그마)
    pub const RATIO: f32 = 0.16;

    pub mod c3 {
        /// 번짐의 한계
        pub const MAX: f32 = 12.0;
    }

    pub mod c4 {
        /// 번짐의 한계
        pub const MAX: f32 = 2.5;
    }
}

pub mod alert {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub caution: Rgba,
        pub danger: Rgba,
        /// 접힌 안내
        pub folded_size: f32,
        /// 전체 화면 테두리
        pub frame: f32,
        pub frame_mid: f32,
        /// 전체 화면 경고 · 가장자리 색
        pub frame_near: f32,
        pub full_size: f32,
        pub full_sub_size: f32,
        pub info: Rgba,
        pub mid_size: f32,
        /// 테두리에서 안으로 번지는 폭
        pub reach: f32,
        /// 한 줄 안내
        pub small_size: f32,
        pub sub: Rgba,
        pub sub_size: f32,
    }

    pub const C3: Tokens = Tokens {
        caution: Rgba::hex(0xF5C84C),
        danger: Rgba::hex(0xF0384E),
        folded_size: 48.0,
        frame: 26.0,
        frame_mid: 0.16,
        frame_near: 0.46,
        full_size: 128.0,
        full_sub_size: 76.0,
        info: Rgba::hex(0xF7F5F2),
        mid_size: 100.0,
        reach: 300.0,
        small_size: 76.0,
        sub: Rgba::hex(0xF7F5F2),
        sub_size: 60.0,
    };

    pub const C4: Tokens = Tokens {
        caution: Rgba::hex(0xF5C84C),
        danger: Rgba::hex(0xF0384E),
        folded_size: 20.0,
        frame: 9.0,
        frame_mid: 0.16,
        frame_near: 0.46,
        full_size: 42.0,
        full_sub_size: 28.0,
        info: Rgba::hex(0xF7F5F2),
        mid_size: 34.0,
        reach: 90.0,
        small_size: 34.0,
        sub: Rgba::hex(0xF7F5F2),
        sub_size: 22.0,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }
}

pub mod auto_signal {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub color: Rgba,
        /// 점등이 확인됨
        pub confirmed: Rgba,
        pub ended: Rgba,
        pub size: f32,
        pub sub_size: f32,
    }

    pub const C3: Tokens = Tokens {
        color: Rgba::hex(0xF7F5F2),
        confirmed: Rgba::hex(0x42C285),
        ended: Rgba::hex(0xE6E2DA),
        size: 48.0,
        sub_size: 44.0,
    };

    pub const C4: Tokens = Tokens {
        color: Rgba::hex(0xF7F5F2),
        confirmed: Rgba::hex(0x42C285),
        ended: Rgba::hex(0xE6E2DA),
        size: 20.0,
        sub_size: 18.0,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }
}

pub mod blindspot {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 하나만 잡음
        pub caution: Rgba,
        /// 차량 센서와 카메라가 함께 잡음
        pub danger: Rgba,
        /// 끝나는 거리 m
        pub far: f32,
        /// 차선 바깥으로 띄우는 폭 m
        pub lane_offset: f32,
        /// 바닥 선 굵기
        pub line: f32,
        /// 시작 거리 m
        pub near: f32,
        /// 차선이 없을 때 길 가운데에서 m
        pub path_offset: f32,
        /// 빛이 올라가는 높이 m
        pub rise: f32,
        /// 올라가며 옅어지는 겹 수
        pub steps: usize,
        pub under: Rgba,
        pub under_alpha: f32,
        pub under_line: f32,
        /// 한 겹의 진하기
        pub veil_alpha: f32,
    }

    pub const C3: Tokens = Tokens {
        caution: Rgba::hex(0xF5C84C),
        danger: Rgba::hex(0xF0384E),
        far: 27.0,
        lane_offset: 0.26,
        line: 10.0,
        near: 2.4,
        path_offset: 1.82,
        rise: 0.78,
        steps: 16,
        under: Rgba::hex(0x050504),
        under_alpha: 0.3,
        under_line: 15.0,
        veil_alpha: 0.062,
    };

    pub const C4: Tokens = Tokens {
        caution: Rgba::hex(0xF5C84C),
        danger: Rgba::hex(0xF0384E),
        far: 27.0,
        lane_offset: 0.26,
        line: 3.6,
        near: 2.4,
        path_offset: 1.82,
        rise: 0.78,
        steps: 16,
        under: Rgba::hex(0x050504),
        under_alpha: 0.3,
        under_line: 5.4,
        veil_alpha: 0.062,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }
}

pub mod camera {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 어두운 영상을 밝게 펴는 정도. 1 보다 작을수록 밝다
        pub gamma: f32,
        /// 영상이 없을 때
        pub ground: Rgba,
        /// 하늘과 땅이 갈리는 높이
        pub horizon: f32,
        /// 영상이 없을 때
        pub sky: Rgba,
    }

    pub const C3: Tokens =
        Tokens { gamma: 0.78125, ground: Rgba::hex(0x0D0C0B), horizon: 0.47, sky: Rgba::hex(0x161513) };

    pub const C4: Tokens =
        Tokens { gamma: 0.78125, ground: Rgba::hex(0x0D0C0B), horizon: 0.47, sky: Rgba::hex(0x161513) };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C4 에만 있는 값
    pub mod c4 {
        /// 주행 중 대비
        pub const CONTRAST: f32 = 1.2;
        /// 대비 뒤 밝기 보정
        pub const CONTRAST_OFFSET: f32 = -0.1;
        /// 꺼져 있을 때 밝기
        pub const IDLE_BRIGHTNESS: f32 = 0.86;
        /// 주행 중 색을 줄이는 정도
        pub const SATURATION: f32 = 0.2;
    }
}

pub mod carrot_mark {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub center_y: f32,
        /// 조향 힘이 한계에 가까움
        pub limit: Rgba,
        pub off: Rgba,
        /// 조향이 켜짐
        pub on: Rgba,
        pub size: f32,
        pub under: Rgba,
        pub under_alpha: f32,
    }

    pub const C3: Tokens = Tokens {
        center_y: 102.0,
        limit: Rgba::hex(0xF0823E),
        off: Rgba::hex(0xE6E2DA),
        on: Rgba::hex(0x42C285),
        size: 114.0,
        under: Rgba::hex(0x050504),
        under_alpha: 0.75,
    };

    pub const C4: Tokens = Tokens {
        center_y: 35.0,
        limit: Rgba::hex(0xF0823E),
        off: Rgba::hex(0xE6E2DA),
        on: Rgba::hex(0x42C285),
        size: 46.0,
        under: Rgba::hex(0x050504),
        under_alpha: 0.75,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C3 에만 있는 값
    pub mod c3 {
        /// 지금 켤 수 없을 때
        pub const DIM_ALPHA: f32 = 0.72;
        /// 공기압이 없을 때 왼쪽 글자까지
        pub const GAP: f32 = 36.0;
        pub const SHADOW_ALPHA: f32 = 0.82;
        pub const SHADOW_BLUR: f32 = 14.0;
        pub const SHADOW_Y: f32 = 3.0;
    }

    /// C4 에만 있는 값
    pub mod c4 {
        pub const CENTER_X: f32 = 47.0;
        /// 차선 그림을 올리는 비율
        pub const LANE_LIFT: f32 = 0.06;
        /// 이 힘부터 한계 표시
        pub const LIMIT_AT: f32 = 0.875;
        /// 밑그림 두께
        pub const UNDER_OFFSET: f32 = 1.196;
    }
}

pub mod clock {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub color: Rgba,
        /// 시각과 폭을 맞출 때 날짜의 가장 큰 크기
        pub date_max: f32,
        /// 시각과 폭을 맞출 때 날짜의 가장 작은 크기
        pub date_min: f32,
        pub date_size: f32,
        pub date_y: f32,
        /// 녹화 점 반지름
        pub dot: f32,
        /// 점과 글자 사이
        pub dot_gap: f32,
        /// 녹화 점 둘레 빛이 가장 진할 때
        pub glow_max: f32,
        /// 녹화 점 둘레 빛이 가장 옅을 때
        pub glow_min: f32,
        /// 녹화 점 둘레 빛이 한 번 숨 쉬는 시간 (초)
        pub glow_period: f32,
        /// 점 반지름 대비 빛의 반지름
        pub glow_scale: f32,
        /// 시각·날짜에서 띄우는 폭
        pub rec_gap: f32,
        /// REC 글자
        pub rec_ink: Rgba,
        /// REC 글자
        pub rec_size: f32,
        /// REC 글자 밑줄
        pub rec_y: f32,
        /// 녹화 표시의 점과 둘레 빛
        pub recording: Rgba,
        pub size: f32,
        pub tracking: f32,
        pub y: f32,
    }

    pub const C3: Tokens = Tokens {
        color: Rgba::hex(0xF7F5F2),
        date_max: 72.0,
        date_min: 48.0,
        date_size: 60.0,
        date_y: 200.0,
        dot: 18.0,
        dot_gap: 14.0,
        glow_max: 0.95,
        glow_min: 0.35,
        glow_period: 2.4,
        glow_scale: 3.2,
        rec_gap: 34.0,
        rec_ink: Rgba::hex(0xF7F5F2),
        rec_size: 60.0,
        rec_y: 182.0,
        recording: Rgba::hex(0xF0384E),
        size: 108.0,
        tracking: -2.0,
        y: 128.0,
    };

    pub const C4: Tokens = Tokens {
        color: Rgba::hex(0xF7F5F2),
        date_max: 24.0,
        date_min: 18.0,
        date_size: 20.0,
        date_y: 58.0,
        dot: 6.0,
        dot_gap: 5.0,
        glow_max: 0.95,
        glow_min: 0.35,
        glow_period: 2.4,
        glow_scale: 3.2,
        rec_gap: 10.0,
        rec_ink: Rgba::hex(0xF7F5F2),
        rec_size: 20.0,
        rec_y: 58.0,
        recording: Rgba::hex(0xF0384E),
        size: 36.0,
        tracking: -1.0,
        y: 35.0,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C3 에만 있는 값
    pub mod c3 {
        pub const DATE_ONLY_Y: f32 = 118.0;
    }

    /// C4 에만 있는 값
    pub mod c4 {
        pub const DATE_SIZE_ALONE: f32 = 28.0;
        pub const DATE_YALONE: f32 = 42.0;
        pub const SIZE_ALONE: f32 = 44.0;
        pub const X: f32 = 94.0;
        pub const Y_ALONE: f32 = 45.0;
    }
}

pub mod compute_badge {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub active: Rgba,
        pub busy: Rgba,
        pub dot: f32,
        pub error: Rgba,
        pub line_height: f32,
        pub ready: Rgba,
        pub size: f32,
        pub under: Rgba,
        pub under_alpha: f32,
        pub y: f32,
    }

    pub const C3: Tokens = Tokens {
        active: Rgba::hex(0xF7F5F2),
        busy: Rgba::hex(0xF5C84C),
        dot: 14.0,
        error: Rgba::hex(0xF0384E),
        line_height: 58.0,
        ready: Rgba::hex(0xE6E2DA),
        size: 48.0,
        under: Rgba::hex(0x050504),
        under_alpha: 0.8,
        y: 221.0,
    };

    pub const C4: Tokens = Tokens {
        active: Rgba::hex(0xF7F5F2),
        busy: Rgba::hex(0xF5C84C),
        dot: 4.6,
        error: Rgba::hex(0xF0384E),
        line_height: 20.0,
        ready: Rgba::hex(0xE6E2DA),
        size: 18.0,
        under: Rgba::hex(0x050504),
        under_alpha: 0.8,
        y: 58.0,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C3 에만 있는 값
    pub mod c3 {
        pub const DOT_GAP: f32 = 16.0;
        pub const MAX_WIDTH: f32 = 660.0;
    }

    /// C4 에만 있는 값
    pub mod c4 {
        pub const DOT_X: f32 = 5.0;
        pub const DOT_Y: f32 = 52.0;
        pub const TEXT_X: f32 = 15.0;
    }
}

pub mod curve_wall {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 꺾는 쪽 화살
        pub arrow: Rgba,
        pub arrow_alpha: f32,
        /// 화살 간격 m
        pub arrow_step: f32,
        /// 벽
        pub color: Rgba,
        /// 바닥 바탕색
        pub floor: Rgba,
        pub floor_alpha: f32,
        /// 바닥에 벽 색을 섞는 양
        pub floor_mix: f32,
        /// 벽이 서기 시작하는 쏠림 m/s²
        pub from: f32,
        /// 가장 높을 때 m
        pub height: f32,
        /// 벽 아래
        pub low_alpha: f32,
        /// 다 설 때까지 더 쏠리는 양 m/s²
        pub over: f32,
        /// 이보다 좁게 돌면 교차로로 보고 옅어진다 1/m
        pub sharpest: f32,
        /// 다 사라질 때까지 1/m
        pub sharpest_over: f32,
        /// 벽 위
        pub top_alpha: f32,
    }

    pub const COMMON: Tokens = Tokens {
        arrow: Rgba::hex(0xF7F5F2),
        arrow_alpha: 0.62,
        arrow_step: 7.0,
        color: Rgba::hex(0xF0384E),
        floor: Rgba::hex(0xF0823E),
        floor_alpha: 0.62,
        floor_mix: 0.75,
        from: 0.9,
        height: 1.15,
        low_alpha: 0.85,
        over: 1.3,
        sharpest: 0.011,
        sharpest_over: 0.006,
        top_alpha: 0.18,
    };
}

pub mod cut_in {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 길 바탕
        pub alpha: f32,
        /// 들어올 차의 길
        pub color: Rgba,
        /// 가장자리로 갈수록 한 겹씩 더하는 진하기
        pub edge_alpha: f32,
        /// 빛이 흐르는 간격 (초)
        pub flow: f32,
        /// 앞으로 흐르는 빛
        pub flow_alpha: f32,
        /// 옆에서 앞으로 자라나는 시간 (초)
        pub grow: f32,
        /// 테두리와 흐르는 빛에 섞는 색
        pub light: Rgba,
        pub light_mix: f32,
        /// 양쪽 선
        pub rail_alpha: f32,
        /// 양쪽 선 반폭. 길 반폭 대비
        pub rail_half: f32,
    }

    pub const COMMON: Tokens = Tokens {
        alpha: 0.34,
        color: Rgba::hex(0xF5C84C),
        edge_alpha: 0.15,
        flow: 1.3,
        flow_alpha: 0.4,
        grow: 0.55,
        light: Rgba::hex(0xF7F5F2),
        light_mix: 0.55,
        rail_alpha: 0.95,
        rail_half: 0.045,
    };
}

pub mod device_status {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 넘으면 빨강 °C
        pub cpu_limit: f32,
        /// 남은 공간이 이보다 적으면 빨강 %
        pub disk_free: f32,
        pub gap: f32,
        /// 넘으면 빨강 %
        pub memory_limit: f32,
        pub name: Rgba,
        /// 값이 먼저 읽히게 이름은 한 단계 낮춘다
        pub name_alpha: f32,
        pub size: f32,
        pub value: Rgba,
        /// 낮으면 빨강 V
        pub voltage_limit: f32,
        pub y: f32,
    }

    pub const C3: Tokens = Tokens {
        cpu_limit: 80.0,
        disk_free: 15.0,
        gap: 24.0,
        memory_limit: 85.0,
        name: Rgba::hex(0xE6E2DA),
        name_alpha: 0.76,
        size: 60.0,
        value: Rgba::hex(0xF7F5F2),
        voltage_limit: 11.8,
        y: 128.0,
    };

    pub const C4: Tokens = Tokens {
        cpu_limit: 80.0,
        disk_free: 15.0,
        gap: 10.0,
        memory_limit: 85.0,
        name: Rgba::hex(0xE6E2DA),
        name_alpha: 0.76,
        size: 18.0,
        value: Rgba::hex(0xF7F5F2),
        voltage_limit: 11.8,
        y: 35.0,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C3 에만 있는 값
    pub mod c3 {
        pub const CARROT_GAP: f32 = 6.0;
        pub const NAME_GAP: f32 = 9.0;
        pub const NAME_SIZE: f32 = 48.0;
    }

    /// C4 에만 있는 값
    pub mod c4 {
        pub const CLOCK_GAP: f32 = 16.0;
        pub const MIN_CPU: f32 = 56.0;
    }
}

pub mod drive_mode {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// CARROT 크루즈
        pub carrot: Rgba,
        pub gap: f32,
        pub gear: Rgba,
        pub mode: Rgba,
        pub size: f32,
    }

    pub const C3: Tokens = Tokens {
        carrot: Rgba::hex(0xF7F5F2),
        gap: 18.0,
        gear: Rgba::hex(0xF7F5F2),
        mode: Rgba::hex(0xE6E2DA),
        size: 60.0,
    };

    pub const C4: Tokens = Tokens {
        carrot: Rgba::hex(0xF7F5F2),
        gap: 7.5,
        gear: Rgba::hex(0xF7F5F2),
        mode: Rgba::hex(0xE6E2DA),
        size: 25.0,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }
}

pub mod driver_monitor {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub caution: Rgba,
        pub color: Rgba,
        pub danger: Rgba,
        /// 살피지 않을 때
        pub off: Rgba,
        pub pupil: Rgba,
        pub radius: f32,
        pub under: Rgba,
        pub under_alpha: f32,
        pub word: Rgba,
    }

    pub const C3: Tokens = Tokens {
        caution: Rgba::hex(0xF5C84C),
        color: Rgba::hex(0xF7F5F2),
        danger: Rgba::hex(0xF0384E),
        off: Rgba::hex(0x6F6A62),
        pupil: Rgba::hex(0x121110),
        radius: 34.0,
        under: Rgba::hex(0x050504),
        under_alpha: 0.86,
        word: Rgba::hex(0xE6E2DA),
    };

    pub const C4: Tokens = Tokens {
        caution: Rgba::hex(0xF5C84C),
        color: Rgba::hex(0xF7F5F2),
        danger: Rgba::hex(0xF0384E),
        off: Rgba::hex(0x6F6A62),
        pupil: Rgba::hex(0x121110),
        radius: 15.0,
        under: Rgba::hex(0x050504),
        under_alpha: 0.86,
        word: Rgba::hex(0xE6E2DA),
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C3 에만 있는 값
    pub mod c3 {
        /// 왼쪽 글자에서 띄우는 폭
        pub const GAP: f32 = 37.2;
        pub const WORD_GAP: f32 = 17.28;
        pub const WORD_SIZE: f32 = 48.0;
    }

    /// C4 에만 있는 값
    pub mod c4 {
        pub const INSET_X: f32 = 39.0;
        pub const Y: f32 = 92.0;
    }
}

pub mod follow_line {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 선 바로 앞 길의 빛
        pub glow_alpha: f32,
        /// 빛이 깔리는 길이. 목표 거리 대비
        pub glow_reach: f32,
        /// 선 반폭 m. 길 양쪽 선에 닿는다
        pub half: f32,
        /// 이만큼 없어야 끈다 (초)
        pub hide_after: f32,
        /// 길 색을 밝은 색으로 섞는 정도
        pub ink_mix: f32,
        /// 숫자를 바꾸는 간격 (초)
        pub interval: f32,
        /// 이보다 크게 바뀌면 바로 m
        pub jump: f32,
        /// 이만큼 이어져야 켠다 (초)
        pub show_after: f32,
        /// 멀 때 선 굵기
        pub stroke_far: f32,
        /// 가까울 때 선 굵기
        pub stroke_near: f32,
        /// 거리로 나누면 선 굵기
        pub stroke_scale: f32,
        /// 선과 숫자에 섞는 밝은 색
        pub text: Rgba,
        /// 숫자와 선 사이
        pub text_gap: f32,
        /// 가까울 때 숫자
        pub text_max: f32,
        /// 멀 때 숫자
        pub text_min: f32,
        /// 선 길이 대비 숫자 크기
        pub text_scale: f32,
        pub under: Rgba,
        pub under_alpha: f32,
        pub under_grow: f32,
    }

    pub const C3: Tokens = Tokens {
        glow_alpha: 0.3,
        glow_reach: 0.2,
        half: 0.89,
        hide_after: 0.8,
        ink_mix: 0.82,
        interval: 0.5,
        jump: 2.0,
        show_after: 0.4,
        stroke_far: 5.0,
        stroke_near: 9.0,
        stroke_scale: 130.0,
        text: Rgba::hex(0xF7F5F2),
        text_gap: 16.0,
        text_max: 40.0,
        text_min: 32.0,
        text_scale: 0.16,
        under: Rgba::hex(0x050504),
        under_alpha: 0.38,
        under_grow: 6.0,
    };
}

pub mod gap_bar {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub count: usize,
        pub empty: Rgba,
        /// 빈 칸
        pub empty_alpha: f32,
        pub grow: f32,
        /// 어두울 때 빈 칸
        pub night_empty_alpha: f32,
        /// 설정속도 칸 오른쪽으로 띄우는 폭
        pub offset: f32,
        pub radius: f32,
        /// 칸 밑 어두운 테두리
        pub under_alpha: f32,
        pub width: f32,
    }

    pub const C3: Tokens = Tokens {
        count: 4,
        empty: Rgba::hex(0xF7F5F2),
        empty_alpha: 0.3,
        grow: 4.0,
        night_empty_alpha: 0.48,
        offset: 20.0,
        radius: 5.4,
        under_alpha: 0.7,
        width: 38.0,
    };

    pub const C4: Tokens = Tokens {
        count: 4,
        empty: Rgba::hex(0xF7F5F2),
        empty_alpha: 0.3,
        grow: 1.4,
        night_empty_alpha: 0.48,
        offset: 15.0,
        radius: 2.4,
        under_alpha: 0.7,
        width: 13.0,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C3 에만 있는 값
    pub mod c3 {
        /// 전체 높이 대비 칸 사이
        pub const GAP_RATIO: f32 = 0.07;
    }

    /// C4 에만 있는 값
    pub mod c4 {
        pub const GAP: f32 = 5.0;
        pub const HEIGHT: f32 = 8.0;
    }
}

pub mod junction_badge {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub color: Rgba,
        pub lift: f32,
        pub max_width: f32,
        pub size: f32,
    }

    pub const C3: Tokens = Tokens { color: Rgba::hex(0xF7F5F2), lift: 276.0, max_width: 420.0, size: 60.0 };
}

pub mod lane_guide {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub arrow: f32,
        pub arrow_picked: f32,
        /// 갈 수 없는 차로
        pub closed_alpha: f32,
        /// 눕히기 전 판 높이
        pub depth: f32,
        /// 위 끝 폭 배율
        pub far: f32,
        /// 눕힌 뒤 판 높이
        pub flat: f32,
        /// 바닥에서 위 끝까지
        pub height: f32,
        /// 차선과 화살표
        pub ink: Rgba,
        /// 판 위아래 여백
        pub inset: f32,
        /// 차선 위 끝
        pub line_far: f32,
        /// 차선 아래 끝
        pub line_near: f32,
        pub max_cell: f32,
        pub max_width: f32,
        /// 아래 끝 폭 배율
        pub near: f32,
        /// 갈 수 있는 차로
        pub open_alpha: f32,
        /// 갈 차로 옆선에 흰색을 섞는 양
        pub pick_edge: f32,
        /// 갈 차로 위 끝
        pub pick_far: f32,
        /// 갈 차로 아래 끝
        pub pick_near: f32,
        /// 화살표 그림자
        pub shade_alpha: f32,
        pub under: Rgba,
        /// 차선 밑
        pub under_alpha: f32,
    }

    pub const C3: Tokens = Tokens {
        arrow: 78.0,
        arrow_picked: 86.0,
        closed_alpha: 0.5,
        depth: 112.0,
        far: 0.72,
        flat: 80.0,
        height: 84.0,
        ink: Rgba::hex(0xF7F5F2),
        inset: 4.0,
        line_far: 0.35,
        line_near: 0.75,
        max_cell: 98.0,
        max_width: 880.0,
        near: 0.84,
        open_alpha: 0.9,
        pick_edge: 0.75,
        pick_far: 0.7,
        pick_near: 0.95,
        shade_alpha: 0.55,
        under: Rgba::hex(0x050504),
        under_alpha: 0.4,
    };
}

pub mod lane_line {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 차선 종류가 바뀔 때 섞는 시간 (초)
        pub blend: f32,
        /// 버스 전용차로
        pub blue: Rgba,
        /// 점선 칠 길이 m
        pub dash: f32,
        /// 첫 칠이 시작하는 거리 m. 화면 바닥이 약 6.5 m 라 칠이 바닥에 걸리게 한다
        pub dash_offset: f32,
        /// 점 표지 칠 길이 m
        pub dot: f32,
        /// 점 표지 빈칸 m
        pub dot_gap: f32,
        /// 겹선 사이 간격 m
        pub double_shift: f32,
        /// 먼 끝 진하기
        pub far: f32,
        /// 점선 빈칸 m
        pub gap: f32,
        /// 내 차로 차선 반폭 m
        pub half_ego: f32,
        /// 내 차로 노란·파란 차선 반폭 m
        pub half_ego_yellow: f32,
        /// 옆 차로 차선 반폭 m
        pub half_side: f32,
        /// lanemode 색 띠 진하기
        pub lock_alpha: f32,
        /// lanemode 색 띠 폭 배율
        pub lock_scale: f32,
        /// 중간 진하기 비율
        pub mid: f32,
        /// 모델 확신이 이보다 낮으면 그리지 않는다
        pub min_probability: f32,
        /// 그리기 시작하는 거리 m
        pub near_distance: f32,
        /// 옆 차로 진하기
        pub side_strength: f32,
        /// 전체 진하기
        pub strength: f32,
        pub under: Rgba,
        /// 밑그림자 진하기
        pub under_alpha: f32,
        /// 옆 차로 밑그림자
        pub under_alpha_side: f32,
        /// 밑그림자 폭 배율
        pub under_scale: f32,
        pub white: Rgba,
        pub yellow: Rgba,
    }

    pub const C3: Tokens = Tokens {
        blend: 0.35,
        blue: Rgba::hex(0x4FA3FF),
        dash: 5.2,
        dash_offset: -3.4,
        dot: 0.5,
        dot_gap: 1.3,
        double_shift: 0.38,
        far: 0.22,
        gap: 4.2,
        half_ego: 0.135,
        half_ego_yellow: 0.145,
        half_side: 0.1,
        lock_alpha: 0.92,
        lock_scale: 1.75,
        mid: 0.88,
        min_probability: 0.25,
        near_distance: 1.6,
        side_strength: 0.88,
        strength: 0.84,
        under: Rgba::hex(0x050504),
        under_alpha: 0.48,
        under_alpha_side: 0.3,
        under_scale: 1.5,
        white: Rgba::hex(0xF7F5F2),
        yellow: Rgba::hex(0xF5C84C),
    };

    pub const C4: Tokens = Tokens {
        blend: 0.35,
        blue: Rgba::hex(0x4FA3FF),
        dash: 5.2,
        dash_offset: 0.0,
        dot: 0.5,
        dot_gap: 1.3,
        double_shift: 0.38,
        far: 0.22,
        gap: 4.2,
        half_ego: 0.135,
        half_ego_yellow: 0.145,
        half_side: 0.1,
        lock_alpha: 0.92,
        lock_scale: 1.75,
        mid: 0.88,
        min_probability: 0.25,
        near_distance: 1.6,
        side_strength: 0.88,
        strength: 0.84,
        under: Rgba::hex(0x050504),
        under_alpha: 0.48,
        under_alpha_side: 0.3,
        under_scale: 1.5,
        white: Rgba::hex(0xF7F5F2),
        yellow: Rgba::hex(0xF5C84C),
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }
}

pub mod lane_mode {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 판 안에서 글자 밑줄
        pub baseline: f32,
        /// 차로 안내가 없을 때 바닥에서
        pub bottom: f32,
        /// 눕히기 전 판 높이
        pub depth: f32,
        /// 위 끝 폭 배율
        pub far: f32,
        /// 차로 안내 위로 띄우는 폭
        pub gap: f32,
        pub glow_alpha: f32,
        /// 번짐 반폭 m
        pub glow_half: f32,
        /// 눕힌 뒤 판 높이
        pub height: f32,
        pub ink: Rgba,
        pub light_alpha: f32,
        /// 막 바뀌었을 때 더 밝게
        pub light_fresh: f32,
        /// 불빛 반폭 m
        pub light_half: f32,
        /// 선 불빛에 흰색을 섞는 양
        pub light_mix: f32,
        /// 아래 끝 폭 배율
        pub near: f32,
        /// 눕히기 전 글자 크기
        pub size: f32,
    }

    pub const C3: Tokens = Tokens {
        baseline: 88.0,
        bottom: 44.0,
        depth: 124.0,
        far: 0.86,
        gap: 12.0,
        glow_alpha: 0.16,
        glow_half: 0.075,
        height: 96.0,
        ink: Rgba::hex(0xF7F5F2),
        light_alpha: 0.55,
        light_fresh: 0.3,
        light_half: 0.04,
        light_mix: 0.6,
        near: 0.96,
        size: 76.0,
    };
}

pub mod lead_box {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub band_w: f32,
        pub band_x: f32,
        pub band_y: f32,
        /// 차 반폭 m
        pub car_half: f32,
        pub caution: Rgba,
        /// 주의 거리 m
        pub caution_distance: f32,
        /// 주의 충돌 예상 시간 s
        pub caution_time: f32,
        pub danger: Rgba,
        /// 위험 거리 m
        pub danger_distance: f32,
        /// 위험 충돌 예상 시간 s
        pub danger_time: f32,
        /// 거리 숫자를 바꾸는 간격 (초)
        pub digit_interval: f32,
        /// 이보다 크게 바뀌면 바로 m
        pub digit_jump: f32,
        pub digit_max: f32,
        /// 아래 변이 내려올 수 있는 끝
        pub floor: f32,
        pub glow_alpha_max: f32,
        /// 둘레 선이 번지는 빛
        pub glow_alpha_min: f32,
        pub glow_blur_max: f32,
        pub glow_blur_min: f32,
        pub glow_line_max: f32,
        /// 둘레 선 진하기
        pub glow_line_min: f32,
        /// 둘레 빛이 한 번 숨쉬는 시간 (초)
        pub glow_period: f32,
        /// 처음 잡을 때 바깥에서 조이는 폭
        pub grip: f32,
        /// 박스 안을 옅게 누르는 색
        pub inner: Rgba,
        pub inner_bottom: f32,
        pub inner_mid: f32,
        pub inner_top: f32,
        /// 카메라 높이 보정 m
        pub lift: f32,
        pub max_half: f32,
        pub min_box_height: f32,
        /// 이보다 가까우면 그리지 않는다 m
        pub min_distance: f32,
        pub min_half: f32,
        pub min_height: f32,
        pub min_top: f32,
        pub min_x: f32,
        pub min_y: f32,
        pub radius: f32,
        /// 반폭 대비 높이
        pub ratio: f32,
        /// 차 레이더가 잡은 차
        pub scc: Rgba,
        pub scc_top: Rgba,
        pub shadow_alpha: f32,
        pub shadow_blur: f32,
        pub shadow_y: f32,
        /// 한 프레임에 따라가는 비율
        pub smoothing: f32,
        pub snap_x: f32,
        pub snap_y: f32,
        /// 색을 바꾸기 전에 이어져야 하는 시간 (초)
        pub source_after: f32,
        /// 색을 섞는 시간 (초)
        pub source_blend: f32,
        /// 테두리 굵기
        pub stroke: f32,
        pub stroke_bottom: f32,
        /// 위험일 때 테두리 굵기
        pub stroke_danger: f32,
        pub stroke_mid: f32,
        pub stroke_top: f32,
        /// 거리 숫자. 가까우면 주의·위험 색이 된다
        pub text: Rgba,
        /// 레이더 트랙이 잡은 차
        pub track: Rgba,
        pub track_top: Rgba,
        pub under: Rgba,
        /// 테두리 밑 어두운 선
        pub under_alpha: f32,
        /// 카메라로만 본 차
        pub vision: Rgba,
        pub vision_top: Rgba,
    }

    pub const C3: Tokens = Tokens {
        band_w: 5.0,
        band_x: 6.0,
        band_y: 9.0,
        car_half: 1.2,
        caution: Rgba::hex(0xF5C84C),
        caution_distance: 11.0,
        caution_time: 6.0,
        danger: Rgba::hex(0xF0384E),
        danger_distance: 6.5,
        danger_time: 3.0,
        digit_interval: 0.2,
        digit_jump: 3.0,
        digit_max: 50.0,
        floor: 975.0,
        glow_alpha_max: 0.5,
        glow_alpha_min: 0.22,
        glow_blur_max: 20.0,
        glow_blur_min: 10.0,
        glow_line_max: 0.16,
        glow_line_min: 0.08,
        glow_period: 3.6,
        grip: 46.0,
        inner: Rgba::hex(0x100F0E),
        inner_bottom: 0.36,
        inner_mid: 0.2,
        inner_top: 0.3,
        lift: 1.22,
        max_half: 400.0,
        min_box_height: 110.0,
        min_distance: 1.2,
        min_half: 60.0,
        min_height: 96.0,
        min_top: 90.0,
        min_x: 350.0,
        min_y: 200.0,
        radius: 20.0,
        ratio: 1.6,
        scc: Rgba::hex(0xF4576D),
        scc_top: Rgba::hex(0xF58A86),
        shadow_alpha: 0.52,
        shadow_blur: 8.0,
        shadow_y: 2.0,
        smoothing: 0.28,
        snap_x: 220.0,
        snap_y: 150.0,
        source_after: 0.3,
        source_blend: 0.3,
        stroke: 4.6,
        stroke_bottom: 1.0,
        stroke_danger: 7.0,
        stroke_mid: 0.92,
        stroke_top: 0.86,
        text: Rgba::hex(0xF7F5F2),
        track: Rgba::hex(0xF5A13C),
        track_top: Rgba::hex(0xF8C577),
        under: Rgba::hex(0x050504),
        under_alpha: 0.42,
        vision: Rgba::hex(0x4F9DF7),
        vision_top: Rgba::hex(0x86C6F7),
    };

    pub const C4: Tokens = Tokens {
        band_w: 1.8,
        band_x: 2.16,
        band_y: 3.24,
        car_half: 1.2,
        caution: Rgba::hex(0xF5C84C),
        caution_distance: 11.0,
        caution_time: 6.0,
        danger: Rgba::hex(0xF0384E),
        danger_distance: 6.5,
        danger_time: 3.0,
        digit_interval: 0.2,
        digit_jump: 3.0,
        digit_max: 34.0,
        floor: 184.0,
        glow_alpha_max: 0.5,
        glow_alpha_min: 0.22,
        glow_blur_max: 8.0,
        glow_blur_min: 4.0,
        glow_line_max: 0.16,
        glow_line_min: 0.08,
        glow_period: 3.6,
        grip: 14.0,
        inner: Rgba::hex(0x100F0E),
        inner_bottom: 0.12,
        inner_mid: 0.06,
        inner_top: 0.1,
        lift: 1.04,
        max_half: 190.0,
        min_box_height: 38.0,
        min_distance: 1.2,
        min_half: 30.0,
        min_height: 38.0,
        min_top: 66.0,
        min_x: 48.0,
        min_y: 50.0,
        radius: 8.0,
        ratio: 1.6,
        scc: Rgba::hex(0xF4576D),
        scc_top: Rgba::hex(0xF58A86),
        shadow_alpha: 0.52,
        shadow_blur: 3.0,
        shadow_y: 1.0,
        smoothing: 0.28,
        snap_x: 79.2,
        snap_y: 54.0,
        source_after: 0.3,
        source_blend: 0.3,
        stroke: 2.8,
        stroke_bottom: 1.0,
        stroke_danger: 4.0,
        stroke_mid: 0.92,
        stroke_top: 0.86,
        text: Rgba::hex(0xF7F5F2),
        track: Rgba::hex(0xF5A13C),
        track_top: Rgba::hex(0xF8C577),
        under: Rgba::hex(0x050504),
        under_alpha: 0.42,
        vision: Rgba::hex(0x4F9DF7),
        vision_top: Rgba::hex(0x86C6F7),
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C3 에만 있는 값
    pub mod c3 {
        /// 숫자 양옆으로 비우는 폭
        pub const DIGIT_GAP: f32 = 36.0;
        /// 박스가 이보다 내려오면 숫자를 안으로 올린다
        pub const DIGIT_INSIDE_AT: f32 = 905.0;
        pub const DIGIT_INSIDE_MAX: f32 = 928.0;
        /// 이보다 올라가야 숫자를 다시 내린다
        pub const DIGIT_INSIDE_OUT: f32 = 885.0;
        /// 안으로 올린 숫자와 아래 변 사이
        pub const DIGIT_INSIDE_RISE: f32 = 26.0;
        pub const DIGIT_MIN: f32 = 38.0;
        /// 박스 반폭 대비 숫자 크기
        pub const DIGIT_SCALE: f32 = 0.432;
        /// 바퀴 아래까지 더 내리는 정도. 반폭 대비
        pub const DROP: f32 = 0.16;
        /// 처음 잡을 때 여유가 이보다 작으면 숫자를 선 아래에 둔다
        pub const DROP_IN: f32 = 60.0;
        /// 선 안에 있던 숫자는 여유가 이보다 작아질 때만 내린다
        pub const DROP_OUT: f32 = 34.0;
        pub const MAX_X: f32 = 1750.0;
        pub const MAX_Y: f32 = 975.0;
        /// 아래 변이 이보다 내려오면 가운데를 비워 주행 방식 글자가 앉는다
        pub const OPEN_AT: f32 = 938.0;
        pub const OPEN_OUT: f32 = 925.0;
        pub const OPEN_WIDTH: f32 = 330.0;
        pub const UNDER_GROW: f32 = 3.6;
    }

    /// C4 에만 있는 값
    pub mod c4 {
        /// 아래 강조 선
        pub const BAR: f32 = 3.64;
        /// 위험일 때 아래 강조 선
        pub const BAR_DANGER: f32 = 5.2;
        /// 박스 아래에서 숫자까지
        pub const DIGIT_DROP: f32 = 34.0;
        pub const MAX_INSET: f32 = 48.0;
        pub const MAX_INSET_Y: f32 = 52.0;
        pub const MIN_WIDTH: f32 = 56.0;
        /// 오른쪽 표지판 자리
        pub const RIGHT_INSET: f32 = 84.0;
    }
}

pub mod link_status {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub gap: f32,
        /// 켜지는 순간
        pub glow_alpha: f32,
        /// 꺼진 항목
        pub off: Rgba,
        pub on: Rgba,
        pub size: f32,
        pub y: f32,
    }

    pub const C3: Tokens = Tokens {
        gap: 42.0,
        glow_alpha: 0.42,
        off: Rgba::hex(0x6F6A62),
        on: Rgba::hex(0xF7F5F2),
        size: 48.0,
        y: 200.0,
    };

    pub const C4: Tokens = Tokens {
        gap: 12.0,
        glow_alpha: 0.42,
        off: Rgba::hex(0x6F6A62),
        on: Rgba::hex(0xF7F5F2),
        size: 18.0,
        y: 58.0,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C3 에만 있는 값
    pub mod c3 {
        pub const GLOW_PAD: f32 = 30.0;
        pub const GLOW_Y: f32 = 62.0;
    }

    /// C4 에만 있는 값
    pub mod c4 {
        pub const RIGHT_INSET: f32 = 84.0;
    }
}

pub mod notice_card {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub body: Rgba,
        pub body_alpha: f32,
        pub center_x: f32,
        /// 위험 단계 바탕
        pub danger: Rgba,
        pub danger_alpha: f32,
        /// 안내가 이보다 오래 가면 한 줄로 접는다. 5초짜리 시작 안내는 접히지 않는다 (초)
        pub fold: f32,
        /// 전체 화면 경고. 테두리에 닿지 않게 내린다
        pub full_top: f32,
        pub full_width: f32,
        /// 카드 사이
        pub gap: f32,
        /// 위로 나가는 시간 (초)
        pub hide: f32,
        /// 경고가 끊겨도 이만큼은 그대로 둔다. 잠깐 끊긴 것이 다시 내려오지 않는다 (초)
        pub hold: f32,
        /// 한 줄 카드의 그림. 첫 줄 글자 크기 대비
        pub icon: f32,
        /// 그림과 글자 사이
        pub icon_gap: f32,
        /// 두 줄 카드의 그림
        pub icon_tall: f32,
        /// 줄 높이. 글자 크기 대비
        pub line: f32,
        /// 둘째 줄을 줄이는 한계
        pub min_sub_size: f32,
        pub night_rim_alpha: f32,
        /// 좌우 여백. 첫 줄 글자 크기 대비
        pub pad_x: f32,
        /// 위아래 여백. 첫 줄 글자 크기 대비
        pub pad_y: f32,
        /// 신호등 모서리와 같다
        pub radius: f32,
        /// 접힌 안내가 다른 경고에 밀렸다가 이 안에 돌아오면 접힌 채로 뜬다 (초)
        pub remember: f32,
        pub rim: Rgba,
        pub rim_alpha: f32,
        pub rim_width: f32,
        pub shadow_alpha: f32,
        pub shadow_blur: f32,
        pub shadow_y: f32,
        /// 제자리까지 내려오는 시간. 위험은 그 절반 (초)
        pub show: f32,
        /// 첫 줄을 줄이는 한계. 더 길면 두 줄로 나눈다
        pub shrink: f32,
        /// 작은 카드 자리. 상태 줄 아래, 신호등과 같은 높이
        pub slot: f32,
        /// 설정속도와 DM 사이
        pub slot_width: f32,
        pub slot_x: f32,
        pub top: f32,
        /// 떠 있는 동안 내용이나 자리가 바뀌는 시간 (초)
        pub turn: f32,
        /// 카드가 넓어지는 한계. 시각과 당근을 가리지 않는다
        pub width: f32,
    }

    pub const C3: Tokens = Tokens {
        body: Rgba::hex(0x0A0A09),
        body_alpha: 0.62,
        center_x: 1080.0,
        danger: Rgba::hex(0xC9253B),
        danger_alpha: 0.92,
        fold: 8.0,
        full_top: 40.0,
        full_width: 1800.0,
        gap: 14.0,
        hide: 0.3,
        hold: 0.5,
        icon: 0.96,
        icon_gap: 0.32,
        icon_tall: 1.16,
        line: 1.16,
        min_sub_size: 44.0,
        night_rim_alpha: 0.5,
        pad_x: 0.52,
        pad_y: 0.32,
        radius: 41.0,
        remember: 10.0,
        rim: Rgba::hex(0xF7F5F2),
        rim_alpha: 0.22,
        rim_width: 3.0,
        shadow_alpha: 0.82,
        shadow_blur: 14.0,
        shadow_y: 3.0,
        show: 0.4,
        shrink: 0.75,
        slot: 224.0,
        slot_width: 1200.0,
        slot_x: 1080.0,
        top: 22.0,
        turn: 0.3,
        width: 1340.0,
    };

    pub const C4: Tokens = Tokens {
        body: Rgba::hex(0x0A0A09),
        body_alpha: 0.62,
        center_x: 238.0,
        danger: Rgba::hex(0xC9253B),
        danger_alpha: 0.92,
        fold: 8.0,
        full_top: 12.0,
        full_width: 440.0,
        gap: 6.0,
        hide: 0.3,
        hold: 0.5,
        icon: 0.96,
        icon_gap: 0.32,
        icon_tall: 1.16,
        line: 1.16,
        min_sub_size: 18.0,
        night_rim_alpha: 0.5,
        pad_x: 0.52,
        pad_y: 0.32,
        radius: 18.0,
        remember: 10.0,
        rim: Rgba::hex(0xF7F5F2),
        rim_alpha: 0.22,
        rim_width: 1.5,
        shadow_alpha: 0.82,
        shadow_blur: 5.0,
        shadow_y: 1.0,
        show: 0.4,
        shrink: 0.75,
        slot: 64.0,
        slot_width: 324.0,
        slot_x: 253.0,
        top: 8.0,
        turn: 0.3,
        width: 420.0,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C4 에만 있는 값
    pub mod c4 {
        /// 카드가 이보다 내려오면 현재속도도 비킨다
        pub const DEEP: f32 = 124.0;
    }
}

pub mod path {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 브레이크등이 켜지면 가장자리만
        pub brake: Rgba,
        /// 한 겹이 더하는 진하기 비율
        pub edge_alpha: f32,
        /// 한 겹의 폭 비율 (laneless)
        pub edge_step: f32,
        /// 가장자리로 갈수록 진해지는 겹 수
        pub edge_steps: usize,
        /// 개입 · 먼 곳
        pub fill_hold_far: f32,
        /// 개입 · 중간
        pub fill_hold_mid: f32,
        /// 개입 · 가까운 곳
        pub fill_hold_near: f32,
        /// 꺼짐 · 먼 곳
        pub fill_off_far: f32,
        /// 꺼짐 · 중간
        pub fill_off_mid: f32,
        /// 꺼짐 · 가까운 곳
        pub fill_off_near: f32,
        /// 켜짐 · 먼 곳
        pub fill_on_far: f32,
        /// 켜짐 · 중간
        pub fill_on_mid: f32,
        /// 켜짐 · 가까운 곳
        pub fill_on_near: f32,
        /// 차선에서 안쪽으로 띄우는 거리 m (lanemode)
        pub lane_inset: f32,
        /// 한 겹의 폭 m (lanemode)
        pub lane_step: f32,
        /// 앞차 앞에서 멈추는 거리 m
        pub lead_gap: f32,
        /// 카메라 높이 m
        pub lift: f32,
        pub off: Rgba,
        pub on: Rgba,
        /// 색이 흐르는 범위 폭 배율
        pub outer_width: f32,
        pub override_: Rgba,
        /// 가장자리 선 굵기
        pub rail: f32,
        /// 가장자리 선 · 먼 끝
        pub rail_far: f32,
        /// 가장자리 선 · 중간
        pub rail_mid: f32,
        /// 멀리서 가장 가는 굵기
        pub rail_min: f32,
        /// 가장자리 선 · 꺼졌을 때
        pub rail_off: f32,
        /// 가장자리 선 굵기 · 양쪽 선 사이 대비
        pub rail_slope: f32,
        /// 먼 끝에서 사라지는 길이. 화면에서 잰다
        pub rail_vanish: f32,
        /// 개입하면 당근색이 물러나는 시간 (초)
        pub retake_drain: f32,
        /// 개입을 놓으면 당근색이 앞으로 차오르는 시간 (초)
        pub retake_fill: f32,
        /// 차오르는 색의 앞머리가 번지는 길이 비율
        pub retake_soft: f32,
        /// 핸들을 이보다 짧게 스치면 길 색을 바꾸지 않는다 (초)
        pub retake_touch: f32,
        /// 물러나는 빠르기. 시간 상수 (초)
        pub slow_fall: f32,
        /// 붉은 채움 · 먼 곳
        pub slow_far: f32,
        /// 가장 가까이 내려오는 감속 km/h
        pub slow_full: f32,
        /// 물러나기 전에 이어져야 하는 시간 (초)
        pub slow_hold: f32,
        /// 가장 적게 줄일 때 붉은 부분의 몫
        pub slow_least: f32,
        /// 가장 많이 줄일 때 붉은 부분의 몫
        pub slow_most: f32,
        /// 붉은 채움 · 가까운 곳
        pub slow_near: f32,
        /// 이보다 작아지면 물러난다 km/h
        pub slow_off: f32,
        /// 2.5초 안에 줄일 속도가 이보다 크면 붉어진다 km/h
        pub slow_on: f32,
        /// 내려오는 빠르기. 시간 상수 (초)
        pub slow_rise: f32,
        /// 붉은색의 앞머리가 번지는 길이 비율
        pub slow_soft: f32,
        /// 붉어지기 전에 이어져야 하는 시간 (초)
        pub slow_wait: f32,
        /// 켜질 때 앞으로 나아가는 빛
        pub sweep: Rgba,
        /// 지나가는 빛
        pub sweep_alpha: f32,
        /// 꺼질 때 돌아오는 빛
        pub sweep_off: Rgba,
        pub sweep_pad: f32,
        /// 빛 덩어리 길이 비율
        pub sweep_reach: f32,
        /// 길 폭 배율
        pub width: f32,
    }

    pub const C3: Tokens = Tokens {
        brake: Rgba::hex(0xF0384E),
        edge_alpha: 0.15,
        edge_step: 0.021,
        edge_steps: 14,
        fill_hold_far: 0.06,
        fill_hold_mid: 0.15,
        fill_hold_near: 0.2,
        fill_off_far: 0.03,
        fill_off_mid: 0.09,
        fill_off_near: 0.12,
        fill_on_far: 0.07,
        fill_on_mid: 0.18,
        fill_on_near: 0.24,
        lane_inset: 0.16,
        lane_step: 0.047,
        lead_gap: 0.35,
        lift: 1.22,
        off: Rgba::hex(0xD4CFC5),
        on: Rgba::hex(0xF58A45),
        outer_width: 1.14,
        override_: Rgba::hex(0xF3B285),
        rail: 12.825,
        rail_far: 0.34,
        rail_mid: 0.84,
        rail_min: 3.2,
        rail_off: 0.72,
        rail_slope: 0.055,
        rail_vanish: 90.0,
        retake_drain: 0.3,
        retake_fill: 0.75,
        retake_soft: 0.22,
        retake_touch: 0.2,
        slow_fall: 0.45,
        slow_far: 0.22,
        slow_full: 18.0,
        slow_hold: 0.3,
        slow_least: 0.3,
        slow_most: 0.78,
        slow_near: 0.2,
        slow_off: 1.2,
        slow_on: 3.0,
        slow_rise: 0.35,
        slow_soft: 0.5,
        slow_wait: 0.15,
        sweep: Rgba::hex(0xF3B285),
        sweep_alpha: 0.72,
        sweep_off: Rgba::hex(0xE6E2DA),
        sweep_pad: 34.0,
        sweep_reach: 0.34,
        width: 0.98,
    };

    pub const C4: Tokens = Tokens {
        brake: Rgba::hex(0xF0384E),
        edge_alpha: 0.15,
        edge_step: 0.021,
        edge_steps: 14,
        fill_hold_far: 0.06,
        fill_hold_mid: 0.15,
        fill_hold_near: 0.2,
        fill_off_far: 0.03,
        fill_off_mid: 0.09,
        fill_off_near: 0.12,
        fill_on_far: 0.07,
        fill_on_mid: 0.18,
        fill_on_near: 0.24,
        lane_inset: 0.16,
        lane_step: 0.047,
        lead_gap: 0.35,
        lift: 1.22,
        off: Rgba::hex(0xD4CFC5),
        on: Rgba::hex(0xF58A45),
        outer_width: 1.14,
        override_: Rgba::hex(0xF3B285),
        rail: 4.86,
        rail_far: 0.34,
        rail_mid: 0.84,
        rail_min: 1.2,
        rail_off: 0.72,
        rail_slope: 0.055,
        rail_vanish: 34.0,
        retake_drain: 0.3,
        retake_fill: 0.75,
        retake_soft: 0.22,
        retake_touch: 0.2,
        slow_fall: 0.45,
        slow_far: 0.22,
        slow_full: 18.0,
        slow_hold: 0.3,
        slow_least: 0.3,
        slow_most: 0.78,
        slow_near: 0.2,
        slow_off: 1.2,
        slow_on: 3.0,
        slow_rise: 0.35,
        slow_soft: 0.5,
        slow_wait: 0.15,
        sweep: Rgba::hex(0xF3B285),
        sweep_alpha: 0.72,
        sweep_off: Rgba::hex(0xE6E2DA),
        sweep_pad: 10.0,
        sweep_reach: 0.34,
        width: 0.98,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }
}

pub mod phase_label {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub caution: Rgba,
        pub color: Rgba,
        pub size: f32,
    }

    pub const C3: Tokens = Tokens { caution: Rgba::hex(0xF5C84C), color: Rgba::hex(0xF7F5F2), size: 60.0 };

    pub const C4: Tokens = Tokens { caution: Rgba::hex(0xF5C84C), color: Rgba::hex(0xF7F5F2), size: 30.0 };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C3 에만 있는 값
    pub mod c3 {
        /// 문구를 바꾸는 시간 (초)
        pub const BLEND: f32 = 0.25;
        /// 이만큼 없어야 끈다 (초)
        pub const HIDE_AFTER: f32 = 0.8;
        /// 앞차가 없을 때 글자 자리
        pub const REST_Y: f32 = 760.0;
        /// 이만큼 이어져야 켠다 (초)
        pub const SHOW_AFTER: f32 = 0.4;
    }

    /// C4 에만 있는 값
    pub mod c4 {
        pub const Y: f32 = 130.0;
    }
}

pub mod radar_target {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 차 지붕과의 사이
        pub above: f32,
        pub bar: f32,
        pub bar_alpha: f32,
        pub bar_mid: f32,
        pub bar_min: f32,
        /// 숫자를 놓는 높이 m
        pub car_height: f32,
        /// 내 차보다 느린 차
        pub caution: Rgba,
        /// 내 차보다 이만큼 느리면 주의 m/s
        pub closing: f32,
        pub color: Rgba,
        pub halo_alpha: f32,
        /// 마주 오는 차
        pub oncoming: Rgba,
        pub row_height: f32,
        /// 다른 글자보다 작게 두어 도로를 덜 가린다
        pub size: f32,
        /// 멈춘 물체 높이 m
        pub still_height: f32,
        /// 이보다 느리면 멈춘 물체 m/s
        pub still_speed: f32,
    }

    pub const C3: Tokens = Tokens {
        above: 6.0,
        bar: 3.0,
        bar_alpha: 0.78,
        bar_mid: 0.55,
        bar_min: 16.0,
        car_height: 1.75,
        caution: Rgba::hex(0xF5C84C),
        closing: 2.5,
        color: Rgba::hex(0xF7F5F2),
        halo_alpha: 0.36,
        oncoming: Rgba::hex(0xF0384E),
        row_height: 38.0,
        size: 36.0,
        still_height: 0.6,
        still_speed: 3.0,
    };

    pub const C4: Tokens = Tokens {
        above: 2.0,
        bar: 1.5,
        bar_alpha: 0.78,
        bar_mid: 0.55,
        bar_min: 7.0,
        car_height: 1.75,
        caution: Rgba::hex(0xF5C84C),
        closing: 2.5,
        color: Rgba::hex(0xF7F5F2),
        halo_alpha: 0.36,
        oncoming: Rgba::hex(0xF0384E),
        row_height: 15.0,
        size: 18.0,
        still_height: 0.6,
        still_speed: 3.0,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }
}

pub mod road_edge {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub color: Rgba,
        /// 모델 확신이 가장 높을 때
        pub confidence_base: f32,
        /// 가장 옅을 때
        pub confidence_min: f32,
        /// 표준편차 1 마다 옅어지는 정도
        pub confidence_slope: f32,
        /// 경계선 진하기
        pub core_alpha: f32,
        /// 번짐 한 겹의 진하기
        pub fade_alpha: f32,
        /// 바깥으로 번지는 폭 m
        pub reach: f32,
        /// 밝은 결 굵기
        pub rim: f32,
        /// 밝은 결 진하기
        pub rim_alpha: f32,
        /// 진하기가 따라가는 시간 (초)
        pub settle: f32,
        /// 번짐을 나누는 수
        pub steps: usize,
        pub under: Rgba,
        /// 경계선 밑 어두운 띠
        pub under_alpha: f32,
    }

    pub const C3: Tokens = Tokens {
        color: Rgba::hex(0xB8B2A7),
        confidence_base: 1.15,
        confidence_min: 0.25,
        confidence_slope: 0.42,
        core_alpha: 0.92,
        fade_alpha: 0.052,
        reach: 1.1,
        rim: 3.4,
        rim_alpha: 0.8,
        settle: 0.5,
        steps: 14,
        under: Rgba::hex(0x050504),
        under_alpha: 0.3,
    };

    pub const C4: Tokens = Tokens {
        color: Rgba::hex(0xB8B2A7),
        confidence_base: 1.15,
        confidence_min: 0.25,
        confidence_slope: 0.42,
        core_alpha: 0.92,
        fade_alpha: 0.052,
        reach: 1.1,
        rim: 1.3,
        rim_alpha: 0.8,
        settle: 0.5,
        steps: 14,
        under: Rgba::hex(0x050504),
        under_alpha: 0.3,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }
}

pub mod road_layer {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// BSD 를 덜어내는 정도. 안전 정보라 일부를 남긴다
        pub blindspot: f32,
        /// 앞차 박스 안을 비우는 정도
        pub hole_strength: f32,
        /// 앞차 테두리를 덜어내는 정도
        pub lead: f32,
        pub mask_blur: f32,
        pub mask_radius: f32,
        /// 흐린 마스크를 굽는 배율
        pub mask_scale: f32,
        /// 차선 · 경로를 덜어내는 정도
        pub road: f32,
        /// 글자 둘레로 더 비우는 폭
        pub text_pad: f32,
    }

    pub const C3: Tokens = Tokens {
        blindspot: 0.72,
        hole_strength: 0.94,
        lead: 0.9,
        mask_blur: 5.5,
        mask_radius: 9.0,
        mask_scale: 0.25,
        road: 0.5,
        text_pad: 12.0,
    };

    pub const C4: Tokens = Tokens {
        blindspot: 0.6,
        hole_strength: 0.94,
        lead: 0.9,
        mask_blur: 6.0,
        mask_radius: 10.0,
        mask_scale: 1.0,
        road: 0.84,
        text_pad: 3.0,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }
}

pub mod scrim {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 아래에서 올라오는 높이 비율
        pub bottom_reach: f32,
        pub color: Rgba,
        /// 밖이 눈부실 때 위쪽
        pub glare: f32,
        /// 어두울 때 위아래
        pub night: f32,
        /// 부드러운 곡선을 나누는 수
        pub steps: usize,
        /// 화면 끝에서 가장 진한 정도
        pub strength: f32,
        /// 위에서 내려오는 높이 비율
        pub top_reach: f32,
    }

    pub const COMMON: Tokens = Tokens {
        bottom_reach: 0.3,
        color: Rgba::hex(0x050504),
        glare: 0.52,
        night: 0.28,
        steps: 6,
        strength: 0.4,
        top_reach: 0.34,
    };
}

pub mod second_lead {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 차 반폭 m
        pub car_half: f32,
        pub color: Rgba,
        pub max_height: f32,
        /// 앞차보다 이만큼 멀어야 그린다 m
        pub min_gap: f32,
        pub min_half: f32,
        pub min_height: f32,
        pub radius: f32,
        pub size: f32,
        /// 테두리 굵기
        pub stroke: f32,
        pub stroke_bottom: f32,
        pub stroke_mid: f32,
        pub stroke_top: f32,
        pub tint_mid: f32,
        pub tint_near: f32,
    }

    pub const C3: Tokens = Tokens {
        car_half: 1.04,
        color: Rgba::hex(0xF7F5F2),
        max_height: 250.0,
        min_gap: 3.0,
        min_half: 46.0,
        min_height: 86.0,
        radius: 14.0,
        size: 60.0,
        stroke: 5.88,
        stroke_bottom: 0.72,
        stroke_mid: 0.52,
        stroke_top: 0.36,
        tint_mid: 0.02,
        tint_near: 0.06,
    };
}

pub mod set_speed {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 값이 바뀐 순간
        pub flash: Rgba,
        /// 값이 바뀐 순간 번지는 빛
        pub glow_alpha: f32,
        /// 값이 없으면 --
        pub off: Rgba,
        pub on: Rgba,
        pub override_: Rgba,
        pub size: f32,
    }

    pub const C3: Tokens = Tokens {
        flash: Rgba::hex(0xF7F5F2),
        glow_alpha: 0.7,
        off: Rgba::hex(0x9A948A),
        on: Rgba::hex(0xF0823E),
        override_: Rgba::hex(0xF7F5F2),
        size: 92.0,
    };

    pub const C4: Tokens = Tokens {
        flash: Rgba::hex(0xF7F5F2),
        glow_alpha: 0.7,
        off: Rgba::hex(0x9A948A),
        on: Rgba::hex(0xF0823E),
        override_: Rgba::hex(0xF7F5F2),
        size: 50.0,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }
}

pub mod side_column {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 원본 그대로
        pub background: Rgba,
        /// 배터리 값
        pub battery: Rgba,
        pub center_x: f32,
        /// 카메라 모서리 둥글기
        pub corner: f32,
        pub dot_under: Rgba,
        /// 초록불 아래
        pub green_bottom: Rgba,
        /// 초록불 위
        pub green_top: Rgba,
        pub high_at: f32,
        pub high_bottom: Rgba,
        /// 신뢰도 높음
        pub high_top: Rgba,
        pub low_bottom: Rgba,
        /// 신뢰도 낮음
        pub low_top: Rgba,
        pub mid_at: f32,
        pub mid_bottom: Rgba,
        /// 신뢰도 보통
        pub mid_top: Rgba,
        pub off_bottom: Rgba,
        /// 꺼짐
        pub off_top: Rgba,
        pub override_bottom: Rgba,
        /// 운전자 개입
        pub override_top: Rgba,
        pub paused_bar: Rgba,
        /// 신호 감지 멈춤
        pub paused_fill: Rgba,
        pub paused_ring: Rgba,
        pub radius: f32,
        /// 빨간불 아래
        pub red_bottom: Rgba,
        /// 빨간불 위
        pub red_top: Rgba,
        /// 회생 제동
        pub regen: Rgba,
        pub ring_amber: Rgba,
        pub ring_green: Rgba,
        pub ring_none: Rgba,
        pub ring_red: Rgba,
        /// 타이어 값
        pub tire: Rgba,
        /// 공기압 낮음
        pub tire_low: Rgba,
        /// 단위
        pub unit: Rgba,
    }

    pub const C4: Tokens = Tokens {
        background: Rgba::hex(0x000000),
        battery: Rgba::hex(0xC8FFD7),
        center_x: 512.0,
        corner: 24.48,
        dot_under: Rgba::hex(0x14191E),
        green_bottom: Rgba::hex(0x00FF00),
        green_top: Rgba::hex(0x78FF78),
        high_at: 0.5,
        high_bottom: Rgba::hex(0x00FF26),
        high_top: Rgba::hex(0x00FFCC),
        low_bottom: Rgba::hex(0xFF0059),
        low_top: Rgba::hex(0xFF0015),
        mid_at: 0.2,
        mid_bottom: Rgba::hex(0xFF7300),
        mid_top: Rgba::hex(0xFFC800),
        off_bottom: Rgba::hex(0x0D0D0D),
        off_top: Rgba::hex(0x323232),
        override_bottom: Rgba::hex(0x525252),
        override_top: Rgba::hex(0xFFFFFF),
        paused_bar: Rgba::hex(0xEBEBEB),
        paused_fill: Rgba::hex(0x4B5055),
        paused_ring: Rgba::hex(0xD7DCE1),
        radius: 24.0,
        red_bottom: Rgba::hex(0xFF0000),
        red_top: Rgba::hex(0xFF5050),
        regen: Rgba::hex(0xFFA03C),
        ring_amber: Rgba::hex(0xFFB928),
        ring_green: Rgba::hex(0x3CFF78),
        ring_none: Rgba::hex(0xA0A5AA),
        ring_red: Rgba::hex(0xFF4B4B),
        tire: Rgba::hex(0xFFFFFF),
        tire_low: Rgba::hex(0xFF4646),
        unit: Rgba::hex(0xAAAAAA),
    };
}

pub mod side_light {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub blindspot_alpha: f32,
        pub blinker: Rgba,
        pub blinker_alpha: f32,
        pub caution: Rgba,
        pub danger: Rgba,
        /// BSD 가 켜지고 꺼질 때 지나가는 빛
        pub pass_alpha: f32,
        pub reach: f32,
        /// 화면 끝의 밝은 결
        pub rim: f32,
        /// 방향지시등이 바깥으로 흐르는 빛
        pub sweep_alpha: f32,
    }

    pub const C3: Tokens = Tokens {
        blindspot_alpha: 0.5,
        blinker: Rgba::hex(0x42C285),
        blinker_alpha: 0.62,
        caution: Rgba::hex(0xF5C84C),
        danger: Rgba::hex(0xF0384E),
        pass_alpha: 0.85,
        reach: 330.0,
        rim: 10.0,
        sweep_alpha: 0.42,
    };

    pub const C4: Tokens = Tokens {
        blindspot_alpha: 0.5,
        blinker: Rgba::hex(0x42C285),
        blinker_alpha: 0.62,
        caution: Rgba::hex(0xF5C84C),
        danger: Rgba::hex(0xF0384E),
        pass_alpha: 0.85,
        reach: 78.0,
        rim: 4.0,
        sweep_alpha: 0.42,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }
}

pub mod speed_block {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 글자 크기 대비 숫자가 차지하는 높이
        pub cap: f32,
        /// 맨 아랫줄에서 현재속도까지
        pub row: f32,
    }

    pub const C3: Tokens = Tokens { cap: 0.727, row: 80.0 };

    pub const C4: Tokens = Tokens { cap: 0.727, row: 33.0 };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C3 에만 있는 값
    pub mod c3 {
        /// 현재속도에서 설정속도까지 옆으로 띄우는 폭
        pub const SIDE: f32 = 22.0;
        /// 설정속도와 이유가 함께 쓰는 칸의 폭. 설정속도 숫자 칸 수
        pub const SIDE_DIGITS: f32 = 3.4;
        /// 설정속도와 바로 위 속도 이유 사이
        pub const STACK: f32 = 18.0;
    }

    /// C4 에만 있는 값
    pub mod c4 {
        pub const BOTTOM: f32 = 14.0;
        /// 현재속도에서 설정속도까지
        pub const LIFT: f32 = 12.0;
        /// 설정속도 높이를 정하는 기준 크기
        pub const LIFT_BASE: f32 = 100.0;
        pub const X: f32 = 14.0;
    }
}

pub mod speed_limit {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 반지름 대비
        pub digit_width: f32,
        /// 세 자리일 때
        pub digit_width3: f32,
        pub face: Rgba,
        pub ink: Rgba,
        pub label: Rgba,
        /// 글자를 표지판 가운데에서 위로 띄우는 거리. 반지름 대비
        pub label_lift: f32,
        pub label_over: Rgba,
        /// 이만큼 넘으면 켜진다 km/h
        pub over: f32,
        /// 넘은 만큼은 이 간격으로만 바꾼다 (초)
        pub over_interval: f32,
        /// 이보다 크게 바뀌면 바로 바꾼다
        pub over_jump: f32,
        pub radius: f32,
        pub ring: Rgba,
        /// 반지름 대비
        pub ring_inner: f32,
        /// 반지름 대비
        pub ring_outer: f32,
        pub shadow_alpha: f32,
    }

    pub const C3: Tokens = Tokens {
        digit_width: 1.02,
        digit_width3: 1.2,
        face: Rgba::hex(0xF6F4EF),
        ink: Rgba::hex(0x121110),
        label: Rgba::hex(0xF7F5F2),
        label_lift: 1.2,
        label_over: Rgba::hex(0xF5C84C),
        over: 2.0,
        over_interval: 0.5,
        over_jump: 5.0,
        radius: 88.0,
        ring: Rgba::hex(0xA3211E),
        ring_inner: 0.735,
        ring_outer: 0.955,
        shadow_alpha: 0.5,
    };

    pub const C4: Tokens = Tokens {
        digit_width: 1.02,
        digit_width3: 1.2,
        face: Rgba::hex(0xF6F4EF),
        ink: Rgba::hex(0x121110),
        label: Rgba::hex(0xF7F5F2),
        label_lift: 1.2,
        label_over: Rgba::hex(0xF5C84C),
        over: 2.0,
        over_interval: 0.5,
        over_jump: 5.0,
        radius: 29.0,
        ring: Rgba::hex(0xA3211E),
        ring_inner: 0.735,
        ring_outer: 0.955,
        shadow_alpha: 0.5,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C3 에만 있는 값
    pub mod c3 {
        pub const GAP: f32 = 24.0;
        pub const LABEL_SIZE: f32 = 60.0;
        pub const LIFT: f32 = 96.0;
        /// 카메라 앞에서 넘은 만큼을 CAM 위로 올리는 높이
        pub const OVER_RISE: f32 = 68.0;
    }

    /// C4 에만 있는 값
    pub mod c4 {
        pub const INSET_X: f32 = 39.0;
        pub const Y: f32 = 40.0;
    }
}

pub mod speed_reason {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 감속 중
        pub caution: Rgba,
        pub color: Rgba,
        pub size: f32,
    }

    pub const C3: Tokens = Tokens { caution: Rgba::hex(0xF5C84C), color: Rgba::hex(0xE6E2DA), size: 60.0 };

    pub const C4: Tokens = Tokens { caution: Rgba::hex(0xF5C84C), color: Rgba::hex(0xE6E2DA), size: 28.0 };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C4 에만 있는 값
    pub mod c4 {
        /// 설정속도에서 띄우는 폭
        pub const GAP: f32 = 12.5;
    }
}

pub mod speed {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub color: Rgba,
        pub size: f32,
        /// 숫자 사이
        pub tracking: f32,
    }

    pub const C3: Tokens = Tokens { color: Rgba::hex(0xF7F5F2), size: 216.0, tracking: -6.0 };

    pub const C4: Tokens = Tokens { color: Rgba::hex(0xF7F5F2), size: 100.0, tracking: -3.0 };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C4 에만 있는 값
    pub mod c4 {
        /// 세 자리일 때
        pub const SIZE_WIDE: f32 = 88.0;
    }
}

pub mod standby {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub color: Rgba,
        pub size: f32,
    }

    pub const C3: Tokens = Tokens { color: Rgba::hex(0xF7F5F2), size: 76.0 };

    pub const C4: Tokens = Tokens { color: Rgba::hex(0xF7F5F2), size: 42.0 };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C4 에만 있는 값
    pub mod c4 {
        pub const LINE_HEIGHT: f32 = 48.0;
        /// 녹화 표시를 모서리에서 띄우는 폭
        pub const REC_INSET: f32 = 14.0;
    }
}

pub mod state_glow {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 흐르는 빛의 심
        pub core: Rgba,
        pub core_alpha: f32,
        pub core_x: f32,
        pub core_y: f32,
        /// 어두워지는 빠르기 (초)
        pub fall: f32,
        pub on: Rgba,
        pub override_: Rgba,
        pub override_strength: f32,
        /// 가장자리의 밝은 결
        pub rim_alpha: f32,
        /// 화면 폭 대비
        pub rim_x: f32,
        pub rim_y: f32,
        /// 밝아지는 빠르기 (초)
        pub rise: f32,
        /// 켜질 때 흐르는 빛
        pub sweep: Rgba,
        pub sweep_alpha: f32,
        pub sweep_x: f32,
        pub sweep_y: f32,
        /// 흐르는 거리. 화면 폭 대비
        pub travel: f32,
        /// 넓은 번짐
        pub wide_alpha: f32,
        /// 화면 폭 대비
        pub wide_x: f32,
        pub wide_y: f32,
    }

    pub const C3: Tokens = Tokens {
        core: Rgba::hex(0xF7F5F2),
        core_alpha: 0.75,
        core_x: 210.0,
        core_y: 30.0,
        fall: 0.28,
        on: Rgba::hex(0xF0823E),
        override_: Rgba::hex(0xF7F5F2),
        override_strength: 0.72,
        rim_alpha: 0.8,
        rim_x: 0.44,
        rim_y: 46.0,
        rise: 0.12,
        sweep: Rgba::hex(0xF3B285),
        sweep_alpha: 0.85,
        sweep_x: 330.0,
        sweep_y: 120.0,
        travel: 0.46,
        wide_alpha: 0.46,
        wide_x: 0.56,
        wide_y: 190.0,
    };
}

pub mod stop_cone {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub color: Rgba,
        /// 바닥 그림자
        pub contact_alpha: f32,
        /// 가장 작아지는 거리 m
        pub far_at: f32,
        /// 가장 커지는 거리 m
        pub near_at: f32,
        /// 폭 대비 높이
        pub ratio: f32,
        /// 그늘과 바닥 그림자
        pub shade: Rgba,
        /// 오른쪽 그늘
        pub shade_alpha: f32,
        /// 왼쪽 밝은 면
        pub shine: f32,
        pub stripe: Rgba,
        /// 가까울 때 받침 폭
        pub width: f32,
        /// 멀 때 받침 폭
        pub width_far: f32,
    }

    pub const C3: Tokens = Tokens {
        color: Rgba::hex(0xF5C84C),
        contact_alpha: 0.45,
        far_at: 30.0,
        near_at: 6.0,
        ratio: 0.92,
        shade: Rgba::hex(0x050504),
        shade_alpha: 0.42,
        shine: 0.3,
        stripe: Rgba::hex(0xF7F5F2),
        width: 124.0,
        width_far: 92.0,
    };

    pub const C4: Tokens = Tokens {
        color: Rgba::hex(0xF5C84C),
        contact_alpha: 0.45,
        far_at: 30.0,
        near_at: 6.0,
        ratio: 0.92,
        shade: Rgba::hex(0x050504),
        shade_alpha: 0.42,
        shine: 0.3,
        stripe: Rgba::hex(0xF7F5F2),
        width: 42.0,
        width_far: 32.0,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }
}

pub mod tire_pressure {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub bottom_offset: f32,
        pub color: Rgba,
        pub empty: Rgba,
        /// 당근에서 띄우는 폭
        pub gap: f32,
        /// 왼쪽 숫자 자리
        pub left_reserve: f32,
        /// 이보다 낮으면 빨강 psi
        pub low_limit: f32,
        /// 이보다 높으면 값 없음
        pub max: f32,
        /// 이보다 낮으면 값 없음
        pub min: f32,
        /// 오른쪽 숫자 자리
        pub reserve: f32,
        pub size: f32,
        pub top_offset: f32,
    }

    pub const C3: Tokens = Tokens {
        bottom_offset: 52.0,
        color: Rgba::hex(0xF7F5F2),
        empty: Rgba::hex(0x6F6A62),
        gap: 26.0,
        left_reserve: 128.0,
        low_limit: 31.0,
        max: 60.0,
        min: 5.0,
        reserve: 108.0,
        size: 60.0,
        top_offset: -12.0,
    };
}

pub mod tire_trajectory {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 차 반폭 m
        pub car_half: f32,
        pub caution: Rgba,
        /// 차선까지 남은 폭 대비 쏠림 · 주의
        pub caution_at: f32,
        pub color: Rgba,
        pub danger: Rgba,
        /// 차선까지 남은 폭 대비 쏠림 · 위험
        pub danger_at: f32,
        /// 양옆으로 번지는 폭 m
        pub feather: f32,
        /// 자국 반폭 m
        pub half: f32,
        /// 한쪽 차선만 보일 때 쓰는 차로 폭 m
        pub lane_width: f32,
        /// 차선에 가까운 쪽 진하기 배수
        pub lean_boost: f32,
        /// 중간 진하기
        pub mid: f32,
        /// 색을 바꾸기 시작하는 쏠림 m
        pub min_drift: f32,
        /// 가까운 곳 진하기
        pub near: f32,
        /// 길 가운데에서 바퀴까지 m
        pub offset: f32,
        /// 자국이 사라지는 거리 m
        pub reach: f32,
    }

    pub const C3: Tokens = Tokens {
        car_half: 0.9,
        caution: Rgba::hex(0xF5C84C),
        caution_at: 0.38,
        color: Rgba::hex(0xF7F5F2),
        danger: Rgba::hex(0xF0384E),
        danger_at: 0.85,
        feather: 0.035,
        half: 0.065,
        lane_width: 3.0,
        lean_boost: 1.9,
        mid: 0.28,
        min_drift: 0.06,
        near: 0.4,
        offset: 0.76,
        reach: 32.0,
    };

    pub const C4: Tokens = Tokens {
        car_half: 0.9,
        caution: Rgba::hex(0xF5C84C),
        caution_at: 0.38,
        color: Rgba::hex(0xF7F5F2),
        danger: Rgba::hex(0xF0384E),
        danger_at: 0.85,
        feather: 0.035,
        half: 0.065,
        lane_width: 3.0,
        lean_boost: 1.9,
        mid: 0.36,
        min_drift: 0.06,
        near: 0.5,
        offset: 0.76,
        reach: 32.0,
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C3 에만 있는 값
    pub mod c3 {
        pub const GAUGE_ALPHA: f32 = 0.6;
        pub const GAUGE_CENTER_ALPHA: f32 = 0.9;
        pub const GAUGE_DOT: f32 = 7.0;
        pub const GAUGE_HEIGHT: f32 = 4.0;
        /// 쏠림 눈금 폭
        pub const GAUGE_WIDTH: f32 = 124.0;
        /// 쏠림 글자와 눈금의 진하기. 길에 스며들게 옅다
        pub const LABEL_ALPHA: f32 = 0.5;
        /// 판 안에서 글자 밑줄
        pub const LABEL_BASE: f32 = 50.0;
        /// 눕히기 전 판 높이
        pub const LABEL_DEPTH: f32 = 84.0;
        /// 눕힌 뒤 판 높이
        pub const LABEL_HEIGHT: f32 = 58.0;
        /// 눕히기 전 글자 크기
        pub const LABEL_SIZE: f32 = 56.0;
    }
}

pub mod traffic_light {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub amber: Rgba,
        pub body: Rgba,
        pub body_alpha: f32,
        /// 꺼진 렌즈
        pub dim_alpha: f32,
        /// 색이 바뀌는 시간 (초)
        pub fade: f32,
        /// 위쪽 글자가 끝나는 자리와의 사이
        pub gap: f32,
        pub glow: f32,
        /// 켜져 있는 동안 은은한 빛
        pub glow_alpha: f32,
        pub green: Rgba,
        pub height: f32,
        pub lens: f32,
        /// 켜진 렌즈 크기
        pub lit_scale: f32,
        /// 어두울 때 바탕
        pub night_body: Rgba,
        /// 어두울 때 바탕 진하기
        pub night_body_alpha: f32,
        /// 어두울 때 꺼진 렌즈
        pub night_dim_alpha: f32,
        /// 어두울 때 켜진 렌즈에 흰색을 섞는 양
        pub night_lit_mix: f32,
        pub night_rim_alpha: f32,
        pub pause: Rgba,
        pub paused_alpha: f32,
        pub red: Rgba,
        pub rim: Rgba,
        pub rim_alpha: f32,
        pub rim_width: f32,
        pub shadow_blur: f32,
        pub shadow_y: f32,
        pub shine: Rgba,
        pub shine_alpha: f32,
        /// 초록과 노랑을 받아들이기까지 (초)
        pub wait_color: f32,
        /// 색을 놓친 것을 받아들이기까지 (초)
        pub wait_lost: f32,
        /// 쉬는 상태를 받아들이기까지 (초)
        pub wait_pause: f32,
        /// 빨강을 받아들이기까지 (초)
        pub wait_red: f32,
        pub width: f32,
    }

    pub const C3: Tokens = Tokens {
        amber: Rgba::hex(0xF5C84C),
        body: Rgba::hex(0x0A0A09),
        body_alpha: 0.62,
        dim_alpha: 0.18,
        fade: 0.3,
        gap: 10.0,
        glow: 150.0,
        glow_alpha: 0.4,
        green: Rgba::hex(0x42C285),
        height: 98.0,
        lens: 26.0,
        lit_scale: 1.1,
        night_body: Rgba::hex(0x262420),
        night_body_alpha: 0.92,
        night_dim_alpha: 0.34,
        night_lit_mix: 0.08,
        night_rim_alpha: 0.5,
        pause: Rgba::hex(0xF7F5F2),
        paused_alpha: 0.68,
        red: Rgba::hex(0xF0384E),
        rim: Rgba::hex(0xF7F5F2),
        rim_alpha: 0.22,
        rim_width: 3.0,
        shadow_blur: 14.0,
        shadow_y: 3.0,
        shine: Rgba::hex(0xFFFFFF),
        shine_alpha: 0.45,
        wait_color: 0.4,
        wait_lost: 2.0,
        wait_pause: 0.5,
        wait_red: 0.15,
        width: 232.0,
    };
}

pub mod turn_guide {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        /// 화살표 대신 적는 도착
        pub arrive_size: f32,
        /// ATC 취소
        pub caution: Rgba,
        pub color: Rgba,
        pub distance_size: f32,
        pub glyph: f32,
        pub max_width: f32,
        pub sub: Rgba,
    }

    pub const C3: Tokens = Tokens {
        arrive_size: 60.0,
        caution: Rgba::hex(0xF5C84C),
        color: Rgba::hex(0xF7F5F2),
        distance_size: 108.0,
        glyph: 132.0,
        max_width: 620.0,
        sub: Rgba::hex(0xE6E2DA),
    };

    pub const C4: Tokens = Tokens {
        arrive_size: 28.0,
        caution: Rgba::hex(0xF5C84C),
        color: Rgba::hex(0xF7F5F2),
        distance_size: 44.0,
        glyph: 50.0,
        max_width: 170.0,
        sub: Rgba::hex(0xE6E2DA),
    };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C3 에만 있는 값
    pub mod c3 {
        pub const DISTANCE_LIFT: f32 = 140.0;
        pub const ETA_MIN: f32 = 48.0;
        pub const ETA_SIZE: f32 = 60.0;
        /// 왼쪽 표지판까지
        pub const GAP: f32 = 32.0;
        /// 그림이 차지하는 폭
        pub const GLYPH_GAP: f32 = 156.0;
        pub const GLYPH_LIFT: f32 = 198.0;
        pub const MIN_WIDTH: f32 = 300.0;
        pub const ROAD_LIFT: f32 = 64.0;
        pub const ROAD_SIZE: f32 = 76.0;
    }

    /// C4 에만 있는 값
    pub mod c4 {
        pub const DISTANCE_Y: f32 = 226.0;
        pub const GLYPH_Y: f32 = 156.0;
        pub const INSET_X: f32 = 39.0;
        pub const TEXT_INSET: f32 = 14.0;
    }
}
