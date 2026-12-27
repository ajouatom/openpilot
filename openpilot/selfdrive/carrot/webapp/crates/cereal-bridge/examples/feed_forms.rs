//! Reads events as `u8 name length, name, u32 size, bytes` and answers each with its
//! compact and JSON form behind their sizes. For `integration-tests/feeds.py`.
use cereal_bridge::Feed;
use std::io::{self, Read, Write};

fn block(from: &mut impl Read, size: usize) -> io::Result<Vec<u8>> {
    let mut bytes = vec![0; size];
    from.read_exact(&mut bytes)?;
    Ok(bytes)
}

fn main() -> io::Result<()> {
    let (mut from, mut to) = (io::stdin().lock(), io::stdout().lock());
    let mut sequence = 0;
    while let Ok(length) = block(&mut from, 1) {
        let name = block(&mut from, length[0].into())?;
        let size = block(&mut from, 4)?.try_into().expect("four bytes");
        let event = block(&mut from, u32::from_le_bytes(size) as usize)?;
        let (_, feed) = Feed::readings()
            .find(|(_, feed)| feed.name.as_bytes() == name)
            .ok_or(io::ErrorKind::InvalidInput)?;
        sequence += 1;
        let compact = feed.compact(&event, sequence).unwrap_or_default();
        let json = feed.json(&event).unwrap_or_default();
        for form in [&compact[..], json.as_bytes()] {
            to.write_all(&(form.len() as u32).to_le_bytes())?;
            to.write_all(form)?;
        }
        to.flush()?;
    }
    Ok(())
}
