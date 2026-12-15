//! Road polylines from Protomaps or Mapbox Streets v8 MVT tiles without a
//! protobuf runtime (carrot `vector_tile.py`).
use crate::{pmtiles::read_varint, Error};
use std::borrow::Cow;

#[derive(Clone, Debug, PartialEq)]
pub struct Road {
    /// Tile coordinates, x right / y down.
    pub points: Vec<[f64; 2]>,
    pub kind: String,
    pub extent: u32,
    pub detail: String,
    pub tunnel: bool,
    pub bridge: bool,
    pub oneway: bool,
}

#[derive(Clone, Debug, PartialEq)]
enum Value<'a> {
    Text(&'a [u8]),
    Bool(bool),
    Other,
}

struct Fields<'a> {
    data: &'a [u8],
    offset: usize,
}

enum Field<'a> {
    Varint(u64),
    Bytes(&'a [u8]),
    Fixed,
}

impl<'a> Iterator for Fields<'a> {
    type Item = Result<(u64, Field<'a>), Error>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.offset >= self.data.len() {
            return None;
        }
        Some((|| {
            let (tag, offset) = read_varint(self.data, self.offset)?;
            self.offset = offset;
            let (number, wire) = (tag >> 3, tag & 7);
            if number == 0 || tag > u64::from(u32::MAX) {
                return Err(Error::Format("invalid protobuf field"));
            }
            let field = match wire {
                0 => {
                    let (value, offset) = read_varint(self.data, self.offset)?;
                    self.offset = offset;
                    Field::Varint(value)
                }
                1 | 2 | 5 => {
                    let length = if wire == 2 {
                        let (length, offset) = read_varint(self.data, self.offset)?;
                        self.offset = offset;
                        usize::try_from(length)
                            .map_err(|_| Error::Format("invalid protobuf length"))?
                    } else if wire == 1 {
                        8
                    } else {
                        4
                    };
                    let end = self
                        .offset
                        .checked_add(length)
                        .filter(|&e| e <= self.data.len())
                        .ok_or(Error::Format("truncated protobuf field"))?;
                    let bytes = &self.data[self.offset..end];
                    self.offset = end;
                    if wire == 2 {
                        Field::Bytes(bytes)
                    } else {
                        Field::Fixed
                    }
                }
                _ => return Err(Error::Format("unsupported protobuf wire type")),
            };
            Ok((number, field))
        })())
    }
}

fn fields(data: &[u8]) -> Fields<'_> {
    Fields { data, offset: 0 }
}

// MVT tags and geometry are repeated uint32, whether packed or unpacked.
fn integer(value: u64) -> Result<u32, Error> {
    u32::try_from(value).map_err(|_| Error::Format("MVT integer exceeds 32 bits"))
}

fn integers(data: &[u8], out: &mut Vec<u32>) -> Result<(), Error> {
    let mut offset = 0;
    while offset < data.len() {
        let (value, next) = read_varint(data, offset)?;
        out.push(integer(value)?);
        offset = next;
    }
    Ok(())
}

fn unzigzag(value: u32) -> i64 {
    i64::from(value >> 1) ^ -i64::from(value & 1)
}

fn decode_value(data: &[u8]) -> Result<Value<'_>, Error> {
    for field in fields(data) {
        match field? {
            (1, Field::Bytes(text)) => return Ok(Value::Text(text)),
            (7, Field::Varint(v)) => return Ok(Value::Bool(v != 0)),
            _ => {}
        }
    }
    Ok(Value::Other)
}

fn string<'a>(value: Option<&Value<'a>>) -> Cow<'a, str> {
    match value {
        Some(Value::Text(t)) => String::from_utf8_lossy(*t),
        _ => Cow::Borrowed(""),
    }
}

fn decode_lines(commands: &[u32]) -> Result<Vec<Vec<[f64; 2]>>, Error> {
    let mut lines = Vec::new();
    let mut line: Vec<[f64; 2]> = Vec::new();
    let (mut x, mut y, mut offset) = (0i64, 0i64, 0usize);
    while offset < commands.len() {
        let command = commands[offset];
        offset += 1;
        let (kind, count) = (command & 7, (command >> 3) as usize);
        if !matches!(kind, 1 | 2) || count == 0 || count > (commands.len() - offset) / 2 {
            return Err(Error::Format("invalid MVT line geometry"));
        }
        if kind == 1 {
            if count != 1 || line.len() == 1 {
                return Err(Error::Format("invalid LineString MoveTo"));
            }
            if !line.is_empty() {
                lines.push(std::mem::take(&mut line));
            }
        } else if line.is_empty() {
            return Err(Error::Format("LineTo before MoveTo"));
        }
        line.reserve(count);
        for _ in 0..count {
            x = x
                .checked_add(unzigzag(commands[offset]))
                .ok_or(Error::Format("MVT x coordinate overflow"))?;
            y = y
                .checked_add(unzigzag(commands[offset + 1]))
                .ok_or(Error::Format("MVT y coordinate overflow"))?;
            offset += 2;
            line.push([x as f64, y as f64]);
        }
    }
    if line.len() == 1 {
        return Err(Error::Format("LineString ends with MoveTo"));
    }
    if !line.is_empty() {
        lines.push(line);
    }
    Ok(lines)
}

pub fn decode_roads(data: &[u8]) -> Result<Vec<Road>, Error> {
    let mut roads = Vec::new();
    for field in fields(data) {
        let (3, Field::Bytes(layer)) = field? else {
            continue;
        };
        let mut name: &[u8] = b"";
        let (mut version, mut extent) = (1u64, 4096u64);
        let (mut keys, mut values, mut features) = (Vec::new(), Vec::new(), Vec::new());
        for f in fields(layer) {
            match f? {
                (1, Field::Bytes(v)) => name = v,
                (15, Field::Varint(v)) => version = v,
                (5, Field::Varint(v)) => extent = v,
                (3, Field::Bytes(v)) => keys.push(v),
                (4, Field::Bytes(v)) => values.push(decode_value(v)?),
                (2, Field::Bytes(v)) => features.push(v),
                _ => {}
            }
        }
        if name != b"roads" && name != b"road" {
            continue;
        }
        if !(1..=2).contains(&version) || extent == 0 || extent > u64::from(u32::MAX) {
            return Err(Error::Format("unsupported MVT roads layer"));
        }
        let (mut tags, mut geometry) = (Vec::new(), Vec::new());
        for feature in features {
            tags.clear();
            geometry.clear();
            let mut geometry_type = 0;
            for f in fields(feature) {
                match f? {
                    (2, Field::Bytes(v)) => integers(v, &mut tags)?,
                    (2, Field::Varint(v)) => tags.push(integer(v)?),
                    (4, Field::Bytes(v)) => integers(v, &mut geometry)?,
                    (4, Field::Varint(v)) => geometry.push(integer(v)?),
                    (3, Field::Varint(v)) => geometry_type = v,
                    _ => {}
                }
            }
            if geometry_type != 2 {
                continue;
            }
            if tags.len() % 2 != 0 {
                return Err(Error::Format("unpaired MVT tags"));
            }
            for pair in tags.chunks_exact(2) {
                if pair[0] as usize >= keys.len() || pair[1] as usize >= values.len() {
                    return Err(Error::Format("MVT tag index out of bounds"));
                }
            }
            let text = |key: &str| {
                tags.chunks_exact(2).find_map(|pair| {
                    let (k, v) = (pair[0] as usize, pair[1] as usize);
                    (keys[k] == key.as_bytes()).then(|| &values[v])
                })
            };
            let (kind, detail, tunnel, bridge) = if name == b"road" {
                // Mapbox Streets v8: class/structure instead of Protomaps kind.
                let detail = string(text("class"));
                let kind = match detail.as_ref() {
                    "motorway" | "trunk" | "primary" | "motorway_link" | "trunk_link"
                    | "primary_link" => "highway",
                    "secondary" | "tertiary" | "secondary_link" | "tertiary_link" => "major_road",
                    "street" | "street_limited" | "service" | "track" => "minor_road",
                    // rail, pedestrian, path, ferry, construction: not driveable
                    _ => continue,
                };
                let structure = string(text("structure"));
                (
                    Cow::Borrowed(kind),
                    detail,
                    structure == "tunnel",
                    structure == "bridge",
                )
            } else {
                let kind = string(text("kind"));
                if !matches!(
                    kind.as_ref(),
                    "highway" | "major_road" | "minor_road" | "other"
                ) {
                    continue;
                }
                let detail = string(text("kind_detail"));
                let tunnel = text("is_tunnel") == Some(&Value::Bool(true));
                let bridge = text("is_bridge") == Some(&Value::Bool(true));
                (kind, detail, tunnel, bridge)
            };
            // Mapbox `oneway`, Protomaps also `is_oneway` (carrot vector_tile.py).
            let yes =
                text("oneway") == Some(&Value::Bool(true)) || string(text("oneway")) == "true";
            let oneway = yes || (name != b"road" && text("is_oneway") == Some(&Value::Bool(true)));
            for points in decode_lines(&geometry)? {
                roads.push(Road {
                    points,
                    kind: kind.to_string(),
                    extent: extent as u32,
                    detail: detail.to_string(),
                    tunnel,
                    bridge,
                    oneway,
                });
            }
        }
    }
    Ok(roads)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn varint(mut v: u64, out: &mut Vec<u8>) {
        loop {
            let byte = (v & 127) as u8;
            v >>= 7;
            if v == 0 {
                out.push(byte);
                return;
            }
            out.push(byte | 128);
        }
    }
    fn bytes(tag: u64, data: &[u8], out: &mut Vec<u8>) {
        varint(tag << 3 | 2, out);
        varint(data.len() as u64, out);
        out.extend_from_slice(data);
    }

    #[test]
    fn geometry_has_a_checked_word_size_and_preserves_the_cursor_across_lines() {
        let mut invalid = Vec::new();
        varint(u64::from(u32::MAX) + 1, &mut invalid);
        assert!(integers(&invalid, &mut Vec::new()).is_err());
        assert_eq!(unzigzag(u32::MAX), i64::from(i32::MIN));
        assert!(decode_lines(&[9, 4, 6]).is_err());
        assert!(decode_lines(&[9, 4, 6, 9, 4, 6, 10, 8, 0]).is_err());
        assert!(decode_lines(&[9, 4, 6, 18, 8, 0]).is_err());
        let lines = decode_lines(&[9, 4, 6, 10, 8, 0, 9, 1, 3, 10, 0, 6]).unwrap();
        assert_eq!(lines[0], [[2., 3.], [6., 3.]]);
        assert_eq!(lines[1], [[5., 1.], [5., 4.]]);
    }

    #[test]
    fn a_new_feature_cannot_inherit_the_previous_tags_or_coordinates() {
        let mut layer = Vec::new();
        bytes(1, b"road", &mut layer);
        bytes(3, b"class", &mut layer);
        for name in [b"street".as_slice(), b"trunk".as_slice()] {
            let mut value = Vec::new();
            bytes(1, name, &mut value);
            bytes(4, &value, &mut layer);
        }
        for index in [0u8, 1] {
            let mut feature = Vec::new();
            bytes(2, &[0, index], &mut feature);
            feature.extend_from_slice(&[3 << 3, 2]);
            // A packed MoveTo followed by unpacked LineTo words.
            bytes(4, &[9, index * 2, 0], &mut feature);
            for word in [10, 2, 0] {
                feature.extend_from_slice(&[4 << 3, word]);
            }
            bytes(2, &feature, &mut layer);
        }
        let mut tile = Vec::new();
        bytes(3, &layer, &mut tile);
        let roads = decode_roads(&tile).unwrap();
        assert_eq!(roads.len(), 2);
        assert_eq!(roads[0].kind, "minor_road");
        assert_eq!(roads[1].kind, "highway");
        assert_eq!(roads[1].points, [[1., 0.], [2., 0.]]);
    }

    #[test]
    fn decodes_a_protomaps_bridge_road() {
        let mut kind = Vec::new();
        bytes(1, b"highway", &mut kind);
        let mut yes = Vec::new();
        varint(7 << 3, &mut yes);
        yes.push(1);
        let mut tags = Vec::new();
        for v in [0, 0, 1, 1] {
            varint(v, &mut tags);
        }
        // MoveTo(1) (2,3), LineTo(1) (+4,+0)
        let mut geometry = Vec::new();
        for v in [9, 4, 6, 10, 8, 0] {
            varint(v, &mut geometry);
        }
        let mut feature = Vec::new();
        bytes(2, &tags, &mut feature);
        varint(3 << 3, &mut feature);
        feature.push(2);
        bytes(4, &geometry, &mut feature);
        let mut layer = Vec::new();
        bytes(1, b"roads", &mut layer);
        bytes(3, b"kind", &mut layer);
        bytes(3, b"is_bridge", &mut layer);
        bytes(4, &kind, &mut layer);
        bytes(4, &yes, &mut layer);
        bytes(2, &feature, &mut layer);
        let mut tile = Vec::new();
        bytes(3, &layer, &mut tile);
        let roads = decode_roads(&tile).unwrap();
        assert_eq!(roads.len(), 1);
        assert_eq!(roads[0].points, vec![[2., 3.], [6., 3.]]);
        assert_eq!(roads[0].kind, "highway");
        assert!(roads[0].bridge && !roads[0].tunnel);
        assert_eq!(roads[0].extent, 4096);
    }

    /// carrot vector_tile.py: Protomaps `is_oneway` or `oneway`, Mapbox
    /// `oneway` only; a number decodes to nothing there (`decode_value`).
    #[test]
    fn oneway_reads_as_carrot() {
        fn value(field: u64, data: &[u8]) -> Vec<u8> {
            let mut out = Vec::new();
            if field == 1 {
                bytes(1, data, &mut out);
            } else {
                varint(field << 3, &mut out);
                out.extend_from_slice(data);
            }
            out
        }
        fn oneway(
            name: &[u8],
            keys: &[&[u8]],
            values: &[Vec<u8>],
            features: &[&[u64]],
        ) -> Vec<bool> {
            let mut layer = Vec::new();
            bytes(1, name, &mut layer);
            for key in keys {
                bytes(3, key, &mut layer);
            }
            for value in values {
                bytes(4, value, &mut layer);
            }
            for tags in features {
                let mut packed = Vec::new();
                for &tag in *tags {
                    varint(tag, &mut packed);
                }
                let mut feature = Vec::new();
                bytes(2, &packed, &mut feature);
                varint(3 << 3, &mut feature);
                feature.push(2);
                bytes(4, &[9, 4, 6, 10, 8, 0], &mut feature);
                bytes(2, &feature, &mut layer);
            }
            let mut tile = Vec::new();
            bytes(3, &layer, &mut tile);
            decode_roads(&tile)
                .unwrap()
                .iter()
                .map(|r| r.oneway)
                .collect()
        }
        let protomaps = [value(1, b"highway"), value(7, &[1]), value(1, b"true")];
        let keys: [&[u8]; 3] = [b"kind", b"is_oneway", b"oneway"];
        let features: [&[u64]; 3] = [&[0, 0], &[0, 0, 1, 1], &[0, 0, 2, 2]];
        assert_eq!(
            oneway(b"roads", &keys, &protomaps, &features),
            [false, true, true]
        );
        let mapbox = [
            value(1, b"street"),
            value(1, b"true"),
            value(7, &[1]),
            value(5, &[1]),
        ];
        let keys: [&[u8]; 3] = [b"class", b"oneway", b"is_oneway"];
        let features: [&[u64]; 4] = [&[0, 0, 1, 1], &[0, 0, 2, 2], &[0, 0, 1, 2], &[0, 0, 1, 3]];
        assert_eq!(
            oneway(b"road", &keys, &mapbox, &features),
            [true, false, true, false]
        );
    }
}
