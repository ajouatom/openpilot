use std::collections::VecDeque;
use std::fs::File;
use std::io::{Read, Write};
use std::os::fd::{BorrowedFd, FromRawFd};
use std::os::unix::fs::FileExt;
use std::sync::mpsc::{Sender, channel};
use std::thread;

use super::*;
use crate::testing::{Folder, SIZE, describe, stream, times};
use crate::{Layout, Link};

const LAYOUT: Layout =
    Layout { width: SIZE[0], height: SIZE[1], stride: 384, uv_offset: 384 * 160, len: 100_000 };

/// 받은 그림 대신 미리 압축해 둔 장을 차례로 내놓는다.
struct Fake {
    buffers: Vec<File>,
    frames: VecDeque<Vec<u8>>,
    /// 넣은 버퍼의 번호와 시각
    queue: VecDeque<(usize, u64)>,
    freed: Option<usize>,
    unit: Vec<u8>,
    waker: (std::io::PipeReader, std::io::PipeWriter),
    finished: bool,
    /// 이만큼 받은 뒤로는 아무것도 내놓지 않는다
    hangs_after: usize,
    /// 버퍼에 적혀 있던 첫 바이트
    seen: Sender<u8>,
}

impl Fake {
    fn new(frames: Vec<Vec<u8>>, seen: Sender<u8>) -> Self {
        let buffer = |_| {
            // SAFETY: 이름은 0 으로 끝나고, 받은 fd 는 File 하나만 갖는다.
            let file = unsafe { File::from_raw_fd(libc::memfd_create(c"input".as_ptr(), 0)) };
            file.set_len(LAYOUT.len.into()).unwrap();
            file
        };
        Self {
            buffers: (0..3).map(buffer).collect(),
            frames: frames.into(),
            queue: VecDeque::new(),
            freed: None,
            unit: Vec::new(),
            waker: std::io::pipe().unwrap(),
            finished: false,
            hangs_after: usize::MAX,
            seen,
        }
    }

    fn wake(&mut self) {
        self.waker.1.write_all(&[1]).unwrap();
    }
}

impl Encoder for Fake {
    fn layout(&self) -> Layout {
        LAYOUT
    }

    fn inputs(&self) -> Vec<BorrowedFd<'_>> {
        self.buffers.iter().map(File::as_fd).collect()
    }

    fn waker(&self) -> BorrowedFd<'_> {
        self.waker.0.as_fd()
    }

    fn submit(&mut self, index: usize, at_us: u64) -> io::Result<()> {
        if self.hangs_after == 0 {
            return Ok(());
        }
        self.hangs_after -= 1;
        self.queue.push_back((index, at_us));
        self.wake();
        Ok(())
    }

    fn finish(&mut self) -> io::Result<()> {
        self.finished = true;
        self.wake();
        Ok(())
    }

    fn event(&mut self) -> io::Result<Option<Event<'_>>> {
        if let Some(index) = self.freed.take() {
            return Ok(Some(Event::Freed(index)));
        }
        let Some((index, at_us)) = self.queue.pop_front() else {
            return Ok(self.finished.then_some(Event::End));
        };
        self.waker.0.read_exact(&mut [0]).unwrap();
        let mut first = [0];
        self.buffers[index].read_at(&mut first, 0).unwrap();
        self.seen.send(first[0]).unwrap();
        self.freed = Some(index);
        self.unit = self.frames.pop_front().unwrap();
        Ok(Some(Event::Unit(&self.unit, at_us)))
    }
}

fn plan(folder: &Folder) -> Plan {
    Plan { width: SIZE[0], height: SIZE[1], fps: 20, bitrate: 1_000_000, folder: folder.0.clone() }
}

fn wait(what: &str, mut done: impl FnMut() -> bool) {
    let limit = Instant::now() + Duration::from_secs(20);
    while !done() {
        assert!(Instant::now() < limit, "{what}");
        thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn pictures_travel_to_the_other_side_and_become_a_video() {
    let folder = Folder::new("travel");
    let (seen, pictures) = channel();
    let encoder = Fake::new(stream(&folder.0, 45), seen);
    let (near, far) = wire::pair();
    let plan = plan(&folder);
    let recorder = thread::spawn(move || record(far, encoder, &plan));
    let mut link = Link::new(near);
    assert!(!link.ready() && !link.has_room());
    link.send(&[9; 8], 0).unwrap();
    wait("준비", || link.poll().unwrap() == Some(LAYOUT));
    for i in 0..45_u64 {
        wait("빈 버퍼", || link.poll().unwrap().is_some() && link.has_room());
        link.send(&vec![i as u8; LAYOUT.len as usize], 1_000_000 + i * 50_000_000).unwrap();
    }
    drop(link);
    recorder.join().unwrap().unwrap();
    assert_eq!(pictures.iter().collect::<Vec<_>>(), (0..45).collect::<Vec<_>>());
    let path = &folder.videos()[0];
    assert!(describe(path).ends_with(" 45"));
    let [at, stayed] = times(path)[44];
    assert!((at + stayed - 45.0 * 0.05).abs() < 1e-3);
}

#[test]
fn pictures_are_skipped_when_every_buffer_is_busy() {
    let folder = Folder::new("busy");
    let (seen, pictures) = channel();
    let mut encoder = Fake::new(stream(&folder.0, 45), seen);
    encoder.hangs_after = 0;
    let (near, far) = wire::pair();
    let plan = plan(&folder);
    let recorder = thread::spawn(move || record(far, encoder, &plan));
    let mut link = Link::new(near);
    wait("준비", || link.poll().unwrap().is_some());
    for _ in 0..10 {
        link.send(&[1; 8], 0).unwrap();
    }
    assert!(!link.has_room() && link.ready());
    // 멈춘 압축기는 버리고 끝낸다. 화면 쪽은 다음에 볼 때 안다.
    let error = recorder.join().unwrap().unwrap_err();
    assert_eq!(error.kind(), io::ErrorKind::TimedOut);
    wait("끝난 것을 앎", || link.poll().is_err());
    assert_eq!(pictures.iter().count(), 0);
}

#[test]
fn an_encoder_that_hangs_halfway_leaves_a_file_that_plays() {
    let folder = Folder::new("halfway");
    let (seen, _pictures) = channel();
    let mut encoder = Fake::new(stream(&folder.0, 45), seen);
    encoder.hangs_after = 30;
    let (near, far) = wire::pair();
    let plan = plan(&folder);
    let recorder = thread::spawn(move || record(far, encoder, &plan));
    let mut link = Link::new(near);
    let mut sent = 0;
    wait("멈춤", || {
        let Ok(ready) = link.poll() else { return true };
        if ready.is_some() && link.has_room() && link.send(&[1; 8], sent * 50_000_000).is_ok() {
            sent += 1;
        }
        false
    });
    assert_eq!(recorder.join().unwrap().unwrap_err().kind(), io::ErrorKind::TimedOut);
    assert!(describe(&folder.videos()[0]).ends_with(" 30"));
}

#[test]
fn turning_it_off_at_once_leaves_no_file_and_no_error() {
    let folder = Folder::new("at-once");
    for ready_first in [false, true] {
        let (near, far) = wire::pair();
        let mut link = Link::new(near);
        let encoder = Fake::new(Vec::new(), channel().0);
        let plan = plan(&folder);
        if ready_first {
            let recorder = thread::spawn(move || record(far, encoder, &plan));
            wait("준비", || link.poll().unwrap().is_some());
            drop(link);
            recorder.join().unwrap().unwrap();
        } else {
            drop(link);
            record(far, encoder, &plan).unwrap();
        }
    }
    assert!(folder.videos().is_empty());
}
