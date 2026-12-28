use super::*;

// Fixtures produced by the original Python services/params.py encoders, with
// the three supplied keys as the catalog. V1 is the original JSON envelope.
const NAMES: &[&str] = &["Foo", "Bar", "Z"];
const V1: &str = "CQR1.eJyrVipLLSrOzM9TslIw1FFQKqksSAUylQoSixJzi-OTEpOzSwuUgBJliTmlqcVAqWolt_x8kBJdEyOQhFNiEYhnYAjiRIGYMaUppqbJMaWJqQYGSrW1AM8MHEc.638b622e4f28f979";
const V2: &str =
    "CQR2.eNqLNtKJjlbKSYnyVdJRMjBUitWJVvLwMfcA8nRNjMDcUl0zSyD37dQ5r3Y0KMXGxgIAY1QPOg.4138c09c7631";
const V3: &str = "CQR3:2QHB8GLE076JZNDI.I M0746NS3-I05YN+M0Q1UU$JREN300:9178ED70D928";
const V4: &str = "CQR4:NCFGPCWTT22KP.PG:U%K1KHG- PJ8TP2SJABU4SP/JRJD6H0230LBMB5:CD9D6F41B107";

fn sample() -> BTreeMap<String, String> {
    BTreeMap::from([
        ("Foo".into(), "-42".into()),
        ("Bar".into(), "01".into()),
        ("Z".into(), "한글".into()),
    ])
}

#[test]
fn legacy_payloads_and_emitted_binary_agree() {
    let values = sample();
    let expected: Values = values
        .iter()
        .map(|(k, v)| (k.clone(), v.clone().into()))
        .collect();
    let encoded = encode(&values, NAMES).unwrap();
    assert!(encoded.starts_with("CQR4:"));
    for payload in [V1, V2, V3, V4, &encoded] {
        assert_eq!(decode(payload, NAMES).unwrap(), expected);
        let mut damaged = payload.to_owned();
        damaged.replace_range(payload.len() - 1.., "X");
        assert!(decode(&damaged, NAMES).is_err());
    }
    assert_eq!(binary::encode(&values, NAMES).unwrap(),
        b"\x04\x02\x8b\x97\x60\x6b\x03\x95\xd6\x04\x0201\x1c\xbe\x03S\xbb\xee\x04\x06\xed\x95\x9c\xea\xb8\x80\x00");
}

#[test]
fn unresolved_codes_remain_visible_and_collisions_use_names() {
    assert_eq!(decode(V2, &[]).unwrap()["#HL7H"], "-42");
    assert_eq!(decode(V3, &["Bar"]).unwrap()["#1CBE"], "-42");
    let names = ["Param127", "Param301", "Foo", "Foo"];
    let values = BTreeMap::from([
        ("Foo".into(), "1".into()),
        ("Param127".into(), "0".into()),
        ("Param301".into(), "".into()),
        ("Other".into(), "123.0".into()),
    ]);
    let result = decode(&encode(&values, &names).unwrap(), &[]).unwrap();
    assert_eq!(result["#1CBE"], "1");
    assert_eq!(result["Param127"], "0");
    assert_eq!(result["Param301"], "");
    assert_eq!(result["Other"], "123.0");
}

#[test]
fn json_and_v2_keep_types_and_reject_repeated_keys() {
    let expected = Values::from([("Foo".into(), true.into()), ("Bar".into(), 42.into())]);
    assert_eq!(decode(r#"{"Foo":true,"Bar":42}"#, NAMES).unwrap(), expected);
    assert_eq!(
        decode(r#"{"values":{"Foo":true,"Bar":42}}"#, NAMES).unwrap(),
        expected
    );
    assert_eq!(
        json::v2(br#"{"v":2,"d":[["HL7H",true]],"n":{"Bar":42}}"#, NAMES).unwrap(),
        expected
    );
    for bad in [
        r#"{"Foo":0,"\u0046oo":1}"#,
        r#"{"values":{"Foo":0,"Foo":1}}"#,
        r#"{"values":{},"values":{}}"#,
        r#"{"Foo":1,"values":{"Foo":2}}"#,
        r#"{"values":null}"#,
        r#"{"Foo":"\uD800"}"#,
        "{}[]",
    ] {
        assert!(decode(bad, NAMES).is_err());
    }
    for bad in [
        r#"[2,[["HL7H",1],["HL7H",2]]]"#,
        r#"[2,[["HL7H",1]],{"Foo":2}]"#,
        r#"[2,[["HL7H"]]]"#,
        r#"[2,[],{},0]"#,
        r#"{"v":2,"d":[],"d":[]}"#,
    ] {
        assert!(json::v2(bad.as_bytes(), NAMES).is_err());
    }
}

#[test]
fn rejects_malformed_binary_and_base45() {
    for bad in ["0", "::", ":::", "€"] {
        assert!(unbase45(bad).is_err());
    }
    let mut raw = binary::encode(&sample(), NAMES).unwrap();
    assert!(binary::decode(&raw, 3, NAMES).is_err());
    for end in 0..raw.len() {
        assert!(binary::decode(&raw[..end], 4, NAMES).is_err());
    }
    raw.push(0);
    assert!(binary::decode(&raw, 4, NAMES).is_err());
    for tail in [
        &b"\x01\x1c\xbe\x01\x01\x03Foo\x02"[..], // pair and named duplicate
        b"\x01\x1c\xbe\x04\x01\xff\x00",         // invalid UTF-8
        b"\x01\x1c\xbe\x05\x00",                 // unknown type
        b"\x80\x00\x00",                         // nonminimal count
        b"\xff\xff\xff\xff\xff\xff\xff\xff\xff\x02\x00", // overflow
    ] {
        raw.truncate(6);
        raw.extend(tail);
        assert!(binary::decode(&raw, 4, NAMES).is_err());
    }
}

#[test]
fn stream_boundaries_and_size_limits() {
    for payload in [V3, V4] {
        let mut stream = unbase45(payload[5..].rsplit_once(':').unwrap().0).unwrap();
        assert!(inflate(&stream[..stream.len() - 1], payload == V3).is_err());
        stream.push(0);
        assert!(inflate(&stream, payload == V3).is_err());
    }
    // Brotli and zlib streams representing MAX_BYTES + 1 zeros.
    assert!(
        inflate(
            b"\x9b\x00\x00\x10\xf8\x27\x00\xe2\xb1\x40\x40\xf7\xfe\x01",
            true
        )
        .is_err()
    );
    let mut encoder = ZlibEncoder::new(Vec::new(), Compression::best());
    encoder.write_all(&vec![0; MAX_BYTES + 1]).unwrap();
    assert!(inflate(&encoder.finish().unwrap(), false).is_err());
    assert!(decode(&format!("{V4:MAX_QR$} "), NAMES).is_err());
    // This fits a legacy text import but exceeds one version 40-L QR symbol.
    let data: Vec<_> = (0u8..125).flat_map(|n| Sha256::digest([n])).collect();
    let values = BTreeMap::from([("Foo".into(), URL_SAFE_NO_PAD.encode(data))]);
    assert!(encode(&values, NAMES).is_err());
    let mut encoder = ZlibEncoder::new(Vec::new(), Compression::best());
    encoder
        .write_all(&binary::encode(&values, NAMES).unwrap())
        .unwrap();
    let compressed = encoder.finish().unwrap();
    let digest = format!("{:X}", Sha256::digest(&compressed));
    let legacy = format!("CQR4:{}:{}", base45(&compressed), &digest[..12]);
    assert!(legacy.len() > QR_V40_L_ALPHANUMERIC);
    assert_eq!(decode(&legacy, NAMES).unwrap()["Foo"], values["Foo"]);
    let mut values = BTreeMap::from([("Foo".into(), "x".repeat(MAX_BYTES))]);
    assert!(encode(&values, NAMES).is_err());
    assert!(decode(&serde_json::to_string(&values).unwrap(), NAMES).is_err());
    values = (0..=MAX_VALUES)
        .map(|i| (i.to_string(), "".into()))
        .collect();
    assert!(encode(&values, NAMES).is_err());
    assert!(decode(&serde_json::to_string(&values).unwrap(), NAMES).is_err());
}
