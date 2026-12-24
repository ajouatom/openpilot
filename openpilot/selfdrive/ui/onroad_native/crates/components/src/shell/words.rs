//! 겉에 적는 문구. `translations/app_*.po`를 옮긴 것이고 시험이 원본과 견준다.

use model::SystemAlert;

const COUNT: usize = 12;
const CODES: [&str; COUNT] =
    ["en", "de", "fr", "pt-BR", "es", "tr", "uk", "th", "zh-CHT", "zh-CHS", "ko", "ja"];

/// 기존 UI 가 아는 언어 하나.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Language(usize);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Word {
    Temp,
    Good,
    Ok,
    High,
    Vehicle,
    Online,
    No,
    Panda,
    Connect,
    Offline,
    Error,
    NoNetwork,
    Wifi,
    Ethernet,
    Cell2G,
    Cell3G,
    Cell4G,
    Cell5G,
    Unknown,
    Unavailable,
    WaitingToStart,
    TakeControl,
    Unresponsive,
    Reboot,
    Blindspot,
}

/// 줄은 [`Word`], 칸은 [`CODES`]의 순서다. 첫 칸이 번역 전의 말이다.
#[rustfmt::skip]
const WORDS: [[&str; COUNT]; 25] = [
    ["TEMP", "TEMP.", "TEMPÉRATURE", "TEMP.", "TEMP.", "SIC.", "ТЕМП", "อุณหภูมิ", "溫度", "温度", "온도", "温度"],
    ["GOOD", "GUT", "BON", "BOM", "BUENO", "İYİ", "ДОБРА", "ดี", "良好", "良好", "양호", "良好"],
    ["OK", "OK", "OK", "OK", "OK", "OK", "OK", "ตกลง", "確定", "确定", "확인", "OK"],
    ["HIGH", "HOCH", "ÉLEVÉ", "ALTO", "ALTO", "YÜKSEK", "ВИСОКА", "สูง", "高", "高", "높음", "高温"],
    ["VEHICLE", "FAHRZEUG", "VÉHICULE", "VEÍCULO", "VEHÍCULO", "ARAÇ", "АВТО", "ยานพาหนะ", "車輛", "车辆", "차량", "車両"],
    ["ONLINE", "VERBUNDEN", "EN LIGNE", "ON-LINE", "EN LÍNEA", "ÇEVRİMİÇİ", "ОНЛАЙН", "ออนไลน์", "線上", "在线", "온라인", "オンライン"],
    ["NO", "KEIN", "NON", "NÃO", "SIN", "HAYIR", "НЕМАЄ", "เลขที่", "否", "否", "아니오", "いいえ"],
    ["PANDA", "PANDA", "PANDA", "PANDA", "PANDA", "PANDA", "PANDA", "แพนด้า", "PANDA", "PANDA", "PANDA", "PANDA"],
    ["CONNECT", "VERBINDUNG", "CONNECTER", "CONECTAR", "CONECTAR", "BAĞLAN", "ПІДКЛЮЧИТИ", "เชื่อมต่อ", "連線", "连接", "연결", "接続"],
    ["OFFLINE", "GETRENNT", "HORS LIGNE", "OFF-LINE", "SIN CONEXIÓN", "ÇEVRİMDIŞI", "ОФЛАЙН", "ออฟไลน์", "離線", "离线", "오프라인", "オフライン"],
    ["ERROR", "FEHLER", "ERREUR", "ERRO", "FALLO", "HATA", "ПОМИЛКА", "ข้อผิดพลาด", "錯誤", "错误", "오류", "エラー"],
    ["--", "--", "--", "--", "--", "--", "--", "--", "--", "--", "--", "--"],
    ["Wi-Fi", "WLAN", "Wi‑Fi", "Wi‑Fi", "Wi‑Fi", "Wi‑Fi", "Wi-Fi", "อินเตอร์เน็ตไร้สาย", "Wi‑Fi", "Wi‑Fi", "Wi‑Fi", "Wi‑Fi"],
    ["ETH", "ETH", "ETH", "ETH", "ETH", "ETH", "ETH", "ผลประโยชน์ทับซ้อน", "ETH", "ETH", "ETH", "ETH"],
    ["2G", "2G", "2G", "2G", "2G", "2G", "2G", "2จี", "2G", "2G", "2G", "2G"],
    ["3G", "3G", "3G", "3G", "3G", "3G", "3G", "3จี", "3G", "3G", "3G", "3G"],
    ["LTE", "LTE", "LTE", "LTE", "LTE", "LTE", "LTE", "แอลทีที", "LTE", "LTE", "LTE", "LTE"],
    ["5G", "5G", "5G", "5G", "5G", "5G", "5G", "5จี", "5G", "5G", "5G", "5G"],
    ["Unknown", "Unbekannt", "Inconnu", "Desconhecido", "Desconocido", "Bilinmiyor", "Невідомо", "ไม่ทราบ", "未知", "未知", "알수없음", "不明"],
    ["openpilot Unavailable", "openpilot nicht verfügbar", "openpilot indisponible", "openpilot Indisponível", "openpilot no disponible", "openpilot Kullanılamıyor", "openpilot Недоступний", "openpilot ไม่พร้อมใช้งาน", "openpilot 無法使用", "openpilot 无法使用", "openpilot 사용 불가", "openpilotは利用できません"],
    ["Waiting to start", "Warten auf Start", "En attente de démarrage", "Aguardando para iniciar", "Esperando para iniciar", "Başlatma bekleniyor", "Очікування початку", "กำลังรอที่จะเริ่ม", "等待開始", "等待开始", "시작 대기 중", "開始待機中"],
    ["TAKE CONTROL IMMEDIATELY", "SOFORT DIE KONTROLLE ÜBERNEHMEN", "REPRENEZ IMMÉDIATEMENT LE CONTRÔLE", "ASSUMA O CONTROLE IMEDIATAMENTE", "TOME EL CONTROL INMEDIATAMENTE", "HEMEN KONTROLÜ DEVRALIN", "КЕРМУЙТЕ НЕГАЙНО", "เข้าควบคุมทันที", "請立刻接手控制", "请立即接管控制", "즉시 수동 조작하세요", "すぐに手動介入してください"],
    ["System Unresponsive", "System reagiert nicht", "Système non réactif", "Sistema sem resposta", "Sistema sin respuesta", "Sistem Yanıt Vermiyor", "Система не реагує", "ระบบไม่ตอบสนอง", "系統無回應", "系统无响应", "시스템 응답 없음", "システムが応答しません"],
    ["Reboot Device", "Gerät neu starten", "Redémarrer l'appareil", "Reiniciar Dispositivo", "Reiniciar dispositivo", "Cihazı Yeniden Başlat", "Перезавантажте пристрій", "รีบูตอุปกรณ์", "重新啟動裝置", "重启设备", "장치 재시작", "デバイスを再起動"],
    ["Car in Blindspot", "Car in Blindspot", "Car in Blindspot", "Car in Blindspot", "Car in Blindspot", "Car in Blindspot", "Car in Blindspot", "Car in Blindspot", "Car in Blindspot", "盲区检测到车辆", "사각지대에 차량이 감지되니 대기하세요", "Car in Blindspot"],
];

/// 충격 안내. 한국어 말고는 아직 번역이 없어 영어로 나온다.
#[derive(Debug, PartialEq, Eq)]
pub(super) struct ImpactWords {
    pub title: &'static str,
    /// 남은 초의 앞과 뒤
    pub countdown: (&'static str, &'static str),
    pub cancel: &'static str,
    pub rebooting: &'static str,
    pub disabled: &'static str,
}

const IMPACT_EN: ImpactWords = ImpactWords {
    title: "Impact suspected",
    countdown: ("Dashcam mode: reboot in ", "s"),
    cancel: "Touch anywhere to cancel",
    rebooting: "Rebooting into Dashcam Mode",
    disabled: "openpilot disabled",
};

const IMPACT_KO: ImpactWords = ImpactWords {
    title: "충격 의심 감지",
    countdown: ("Dashcam 모드: ", "초 후 재부팅"),
    cancel: "화면 어디든 터치하면 취소",
    rebooting: "Dashcam 모드로 재부팅 중",
    disabled: "openpilot 사용 꺼짐",
};

impl Language {
    /// 기기 언어 값(`main_ko`, `zh-CHS` …). 모르는 값은 영어다.
    pub fn from_code(code: &str) -> Self {
        let code = code.strip_prefix("main_").unwrap_or(code);
        Self(CODES.iter().position(|known| *known == code).unwrap_or(0))
    }

    fn code(self) -> &'static str {
        CODES[self.0]
    }

    pub(super) fn say(self, word: Word) -> &'static str {
        WORDS[word as usize][self.0]
    }

    /// 화면이 스스로 띄우는 경고의 첫 줄과 둘째 줄.
    pub(crate) fn alert(self, alert: SystemAlert) -> (&'static str, &'static str) {
        let (first, second) = match alert {
            SystemAlert::StartupPending => (Word::Unavailable, Word::WaitingToStart),
            SystemAlert::TakeControl => (Word::TakeControl, Word::Unresponsive),
            SystemAlert::Unresponsive => (Word::Unresponsive, Word::Reboot),
            SystemAlert::Blindspot => return (self.say(Word::Blindspot), ""),
        };
        (self.say(first), self.say(second))
    }

    pub(super) fn impact(self) -> &'static ImpactWords {
        if self.code() == "ko" { &IMPACT_KO } else { &IMPACT_EN }
    }

    /// 기존 UI 가 로마자까지 모두 굵은 한글 글꼴로 적는 언어. `system/ui/lib/multilang.py`
    pub(super) fn uses_wide_font(self) -> bool {
        matches!(self.code(), "th" | "zh-CHT" | "zh-CHS" | "ko" | "ja")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    /// 한 줄짜리 문구만 읽는다. 겉에 적는 말은 모두 한 줄이다.
    fn translations(code: &str) -> HashMap<String, String> {
        let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/../../../translations");
        let file = std::fs::read_to_string(format!("{folder}/app_{code}.po")).unwrap();
        let lines: Vec<&str> = file.lines().collect();
        let quoted = |line: &str, key: &str| {
            Some(line.strip_prefix(key)?.strip_prefix(" \"")?.strip_suffix('"')?.to_owned())
        };
        let pair = |pair: &[&str]| Some((quoted(pair[0], "msgid")?, quoted(pair[1], "msgstr")?));
        lines.windows(2).filter_map(pair).filter(|(_, text)| !text.is_empty()).collect()
    }

    #[test]
    fn the_words_match_the_translation_files() {
        for code in CODES {
            let (language, known) = (Language::from_code(code), translations(code));
            assert_eq!(language.code(), code);
            let expect = |english: &str| known.get(english).cloned().unwrap_or(english.to_owned());
            for row in &WORDS {
                assert_eq!(row[language.0], expect(row[0]), "{code}");
            }
            let words = language.impact();
            let countdown = format!("{}{{seconds}}{}", words.countdown.0, words.countdown.1);
            assert_eq!(countdown, expect("Dashcam mode: reboot in {seconds}s"), "{code}");
            for (text, english) in [
                (words.title, IMPACT_EN.title),
                (words.cancel, IMPACT_EN.cancel),
                (words.rebooting, IMPACT_EN.rebooting),
                (words.disabled, IMPACT_EN.disabled),
            ] {
                assert_eq!(text, expect(english), "{code}");
            }
        }
    }

    #[test]
    fn unknown_languages_are_english() {
        assert_eq!(Language::from_code("main_ko").say(Word::Temp), "온도");
        assert_eq!(Language::from_code("xx").say(Word::Unknown), "Unknown");
        assert_eq!(Language::from_code("").impact(), &IMPACT_EN);
    }
}
