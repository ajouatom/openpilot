use core::fmt;
use std::io;

/// 화면을 쓰지 못한 까닭. 기록에 남길 글이다.
#[derive(Debug)]
pub struct Error(String);

impl Error {
    pub(crate) fn new(why: impl Into<String>) -> Self {
        Self(why.into())
    }

    /// 방금 실패한 시스템 호출의 오류를 붙인다.
    pub(crate) fn last_os(what: &str) -> Self {
        Self::os(what)(io::Error::last_os_error())
    }

    pub(crate) fn os(what: &str) -> impl Fn(io::Error) -> Self + '_ {
        move |error| Self(format!("{what}: {error}"))
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Error {}
