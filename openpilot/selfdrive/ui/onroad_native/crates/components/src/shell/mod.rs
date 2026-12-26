//! 주행 화면의 겉. 디자인 시스템에 없고 기존 UI 의 모습과 동작을 그대로 따른다.
//! 토큰이 없으므로 기존 UI 의 값을 각 파일의 상수로 둔다. 경로는 `openpilot/selfdrive/ui` 기준이다.

pub mod bridge_badge;
pub mod impact;
pub mod sidebar;
mod type_match;
mod words;

pub use words::Language;
