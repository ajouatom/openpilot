//! 카메라 버퍼와, 버퍼마다 한 번만 만드는 것을 두는 곳.

use std::os::fd::BorrowedFd;

use crate::Error;

/// NV12 dmabuf 한 장. 카메라가 돌려쓰는 버퍼를 빌린 것이다.
#[derive(Clone, Copy, Debug)]
pub struct CameraBuffer<'a> {
    pub fd: BorrowedFd<'a>,
    pub key: BufferKey,
    pub width: u32,
    pub height: u32,
    /// 한 줄의 바이트 수. 밝기와 색이 같다
    pub stride: u32,
    /// 색 평면이 시작하는 바이트
    pub uv_offset: u32,
}

/// 같은 버퍼인지 알아보는 이름. 4.9 커널의 dmabuf 는 inode 가 모두 같아 fd 로는 알 수 없다.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BufferKey {
    /// 어느 카메라인지
    pub stream: u32,
    /// 카메라에 새로 이어질 때마다 달라지는 번호. 연결을 새로 만들어도 앞의 것과 겹치지 않아야 한다
    pub session: u32,
    pub index: usize,
}

/// 버퍼마다 만든 것. 카메라가 새로 이어지면 그 카메라의 옛것을 모두 버린다.
pub(crate) struct BufferCache<T>(Vec<(BufferKey, T)>);

impl<T> BufferCache<T> {
    pub fn new() -> Self {
        Self(Vec::new())
    }

    pub fn get(&mut self, key: BufferKey, make: impl FnOnce() -> Result<T, Error>) -> Result<&T, Error> {
        let at = match self.0.iter().position(|(known, _)| *known == key) {
            Some(at) => at,
            None => {
                self.0.retain(|(known, _)| known.stream != key.stream || known.session == key.session);
                self.0.push((key, make()?));
                self.0.len() - 1
            }
        };
        Ok(&self.0[at].1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::rc::Rc;

    fn key(stream: u32, session: u32, index: usize) -> BufferKey {
        BufferKey { stream, session, index }
    }

    #[test]
    fn a_new_session_drops_only_its_own_stream() {
        let live = Rc::new(());
        let mut cache = BufferCache::new();
        for index in 0..3 {
            cache.get(key(0, 1, index), || Ok(live.clone())).unwrap();
        }
        cache.get(key(2, 1, 0), || Ok(live.clone())).unwrap();
        cache.get(key(0, 1, 1), || panic!("이미 만들었다")).unwrap();
        assert_eq!(Rc::strong_count(&live), 1 + 4);
        cache.get(key(0, 2, 0), || Ok(live.clone())).unwrap();
        assert_eq!(Rc::strong_count(&live), 1 + 2);
    }

    #[test]
    fn a_failure_is_tried_again() {
        let mut cache = BufferCache::new();
        assert!(cache.get(key(0, 1, 0), || Err(Error::new("아직"))).is_err());
        assert_eq!(*cache.get(key(0, 1, 0), || Ok(7)).unwrap(), 7);
    }
}
