//! Localized relay confirmation text. Never forward filenames, tickets or command output.
use super::{AssistantLocale, Block, Effect, PowerAction, Summary};

pub(super) fn describe(
    locale: AssistantLocale,
    action: &str,
    effect: &Effect,
) -> Result<Summary, Block> {
    let index = match locale {
        AssistantLocale::Ko => 0,
        AssistantLocale::En => 1,
        AssistantLocale::Zh => 2,
    };
    let (title, effect) = match effect {
        Effect::Recording(true) => [
            ("화면 녹화 시작", "기기에 화면 녹화 시작을 요청합니다."),
            (
                "Start screen recording",
                "Ask the device to start recording the screen.",
            ),
            ("开始录屏", "请求设备开始录制屏幕。"),
        ][index],
        Effect::Recording(false) => [
            ("화면 녹화 중지", "기기에 화면 녹화 중지를 요청합니다."),
            (
                "Stop screen recording",
                "Ask the device to stop recording the screen.",
            ),
            ("停止录屏", "请求设备停止录制屏幕。"),
        ][index],
        Effect::Backup => [
            (
                "설정 백업",
                "기기에 설정을 저장하고 이전 백업을 덮어씁니다.",
            ),
            (
                "Back up settings",
                "Save settings on this device, replacing the previous backup.",
            ),
            ("备份设置", "将设置保存到设备并替换之前的备份。"),
        ][index],
        Effect::Power(p) => match p.action {
            PowerAction::Reboot => [
                ("기기 재부팅", "기기에 재부팅을 요청합니다."),
                ("Restart device", "Request a device restart."),
                ("重启设备", "请求设备重启。"),
            ][index],
            PowerAction::RebuildAll => [
                ("전체 재빌드", "기기에 전체 재빌드와 재부팅을 요청합니다."),
                ("Rebuild", "Request a full rebuild and restart."),
                ("重新构建", "请求完整重建并重启。"),
            ][index],
            PowerAction::ResetCameraCalibration => [
                (
                    "카메라 보정 초기화",
                    "카메라 보정값만 지우고 재부팅을 요청합니다.",
                ),
                (
                    "Reset camera calibration",
                    "Clear only camera calibration data and request a restart.",
                ),
                ("重置摄像头校准", "仅清除摄像头校准数据并请求重启。"),
            ][index],
            PowerAction::DeleteVideos | PowerAction::DeleteLogs => {
                let title = if p.action == PowerAction::DeleteVideos {
                    ["화면 녹화 삭제", "Delete screen recordings", "删除录屏"]
                } else {
                    ["주행 로그 삭제", "Delete driving logs", "删除行驶日志"]
                }[index];
                let (n, s) = (p.count, p.skipped);
                let effect = match locale {
                    AssistantLocale::Ko => format!("{n}개를 영구 삭제하고 {s}개를 건너뜁니다."),
                    AssistantLocale::En => format!("Permanently delete {n} items and skip {s}."),
                    AssistantLocale::Zh => format!("将永久删除 {n} 项，跳过 {s} 项。"),
                };
                return Ok(Summary::Tool {
                    action: action.to_owned(),
                    title: title.to_owned(),
                    effect,
                });
            }
            _ => return Err(Block::Unsupported),
        },
        Effect::Setting(_) => return Err(Block::Unsupported),
    };
    Ok(Summary::Tool {
        action: action.to_owned(),
        title: title.to_owned(),
        effect: effect.to_owned(),
    })
}
