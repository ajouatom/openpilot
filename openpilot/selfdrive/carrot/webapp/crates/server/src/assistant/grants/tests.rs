use super::*;
use std::fs;
use std::os::unix::fs::MetadataExt;

const OLD: &str = "http://10.225.84.19:7000";
const NEW: &str = "http://192.168.0.178:7000";
const OTHER: &str = "http://172.16.1.1:7000";
const SETTINGS: &str = "state/assistant_grants.json";
const DRIVE: &str = "state/assistant_drive_grants.json";
const TOOLS: &str = "state/assistant_tools_grants.json";

// Shared with ConnectionPolicyTest.java and test_assistant_connection.py.
const ID: &str = "eb64db39233b0ababf39976672ee3877bde4d18a79cbb8ae1dd2c0da96659bfb";
const PROOF: &str = "264dade8666d5ded33e96a4260559b1519824b4768e6a1ac230321fc4c62e682";

fn with_root(test: impl FnOnce(&Path)) {
    let root = std::env::temp_dir().join(format!("cw-grants-{}", getrandom::u64().unwrap()));
    fs::create_dir(&root).unwrap();
    fs::create_dir(root.join("state")).unwrap();
    test(&root);
    fs::remove_dir_all(root).unwrap();
}

fn save(root: &Path, name: &str, entries: &[(&str, &str)]) {
    let grants: BTreeMap<_, _> = entries
        .iter()
        .map(|(c, origin)| (digest(&c.repeat(43)), origin))
        .collect();
    let saved = serde_json::json!({"version": 1, "grants": grants});
    fs::write(root.join(name), saved.to_string()).unwrap();
}

fn read(root: &Path, name: &str) -> Grants {
    let saved: serde_json::Value =
        serde_json::from_slice(&fs::read(root.join(name)).unwrap()).unwrap();
    assert_eq!(saved["version"], 1);
    serde_json::from_value(saved["grants"].clone()).unwrap()
}

fn challenge() -> ProofRequest {
    ProofRequest {
        previous_origin: OLD.into(),
        nonce: "n".repeat(43),
        identifiers: BTreeMap::from([("settings".into(), ID.into())]),
    }
}

fn request() -> MoveRequest {
    MoveRequest {
        previous_origin: OLD.into(),
        credentials: BTreeMap::from([
            ("settings".into(), "a".repeat(43)),
            ("drive".into(), "b".repeat(43)),
            ("tools".into(), "c".repeat(43)),
        ]),
    }
}

#[test]
fn android_proof_is_bound_to_a_known_owner_and_the_entire_challenge() {
    with_root(|root| {
        assert!(proof(root, NEW, challenge()).unwrap().proofs.is_empty());
        assert!(!root.join(SETTINGS).exists());
        save(root, SETTINGS, &[("a", OLD)]);
        let mut input = challenge();
        input.identifiers.insert("unknown".into(), ID.into());
        input.identifiers.insert("drive".into(), "bad".into());
        let reply = proof(root, NEW, input).unwrap();
        assert_eq!(reply.proofs.len(), 1);
        assert_eq!(reply.proofs["settings"], PROOF);
        let changed = ProofRequest {
            nonce: "_".repeat(43),
            ..challenge()
        };
        assert_ne!(proof(root, NEW, changed).unwrap().proofs["settings"], PROOF);
        let unknown = ProofRequest {
            previous_origin: OTHER.into(),
            ..challenge()
        };
        assert!(proof(root, NEW, unknown).unwrap().proofs.is_empty());
        save(root, SETTINGS, &[("z", OLD)]);
        assert!(proof(root, NEW, challenge()).unwrap().proofs.is_empty());
    });
}

#[test]
fn move_preflights_every_role_and_retries_partial_and_completed_moves() {
    with_root(|root| {
        save(root, DRIVE, &[("b", OLD)]);
        save(root, SETTINGS, &[("a", OLD), ("z", OTHER)]);
        for entries in [vec![], vec![("x", OLD)], vec![("c", OTHER)]] {
            save(root, TOOLS, &entries);
            assert!(matches!(move_grants(root, NEW, request()), Err(Forbidden)));
            assert_eq!(read(root, DRIVE)[&digest(&"b".repeat(43))], OLD);
            assert_eq!(read(root, SETTINGS)[&digest(&"a".repeat(43))], OLD);
        }
        save(root, TOOLS, &[("c", OLD)]);
        save(root, DRIVE, &[("b", NEW)]);
        let inode = |name: &str| fs::metadata(root.join(name)).unwrap().ino();
        let drive = inode(DRIVE);
        let reply = move_grants(root, NEW, request()).unwrap();
        assert_eq!(reply.moved, ["drive", "settings", "tools"]);
        assert_eq!(inode(DRIVE), drive);
        let settings = read(root, SETTINGS);
        assert_eq!(settings.len(), 2);
        assert_eq!(settings[&digest(&"a".repeat(43))], NEW);
        assert_eq!(settings[&digest(&"z".repeat(43))], OTHER);
        assert_eq!(read(root, TOOLS)[&digest(&"c".repeat(43))], NEW);
        assert_eq!(
            proof(root, NEW, challenge()).unwrap().proofs["settings"],
            PROOF
        );
        let before = [DRIVE, SETTINGS, TOOLS].map(inode);
        move_grants(root, NEW, request()).unwrap();
        assert_eq!([DRIVE, SETTINGS, TOOLS].map(inode), before);
    });
}

#[test]
fn disconnect_only_revokes_the_matching_origin_and_owner() {
    with_root(|root| {
        let host = "http://127.0.0.1:7000";
        save(root, SETTINGS, &[("a", host), ("z", host)]);
        save(root, DRIVE, &[("b", OLD)]);
        revoke(root, host, &BTreeMap::new()).unwrap();
        assert_eq!(read(root, SETTINGS).len(), 2);
        for _ in 0..2 {
            revoke(root, host, &request().credentials).unwrap();
            let settings = read(root, SETTINGS);
            assert_eq!(settings.len(), 1);
            assert_eq!(settings[&digest(&"z".repeat(43))], host);
            assert_eq!(read(root, DRIVE)[&digest(&"b".repeat(43))], OLD);
            assert!(!root.join(TOOLS).exists());
        }
    });
}

#[test]
fn reject_invalid_origins_and_request_bounds() {
    assert!(local_origin("http://169.254.1.1:7000"));
    assert!(local_origin(OTHER));
    with_root(|root| {
        for bad in [
            "http://127.0.0.1:7000",
            "http://8.8.8.8:7000",
            "http://10.0.0.01:7000",
            "http://10.0.0.1:07000",
            "http://10.0.0.1:7000/",
            "http://10.0.0.1:7000?x",
            "http://user@10.0.0.1:7000",
            "https://10.0.0.1:7000",
            "http://[::1]:7000",
        ] {
            assert!(matches!(proof(root, bad, challenge()), Err(InvalidRequest)));
            let input = MoveRequest {
                previous_origin: bad.into(),
                ..request()
            };
            assert!(matches!(move_grants(root, NEW, input), Err(InvalidRequest)));
        }
        let invalid = ProofRequest {
            nonce: "+".repeat(43),
            ..challenge()
        };
        assert!(matches!(proof(root, NEW, invalid), Err(InvalidRequest)));
        let empty = MoveRequest {
            credentials: BTreeMap::new(),
            ..request()
        };
        assert!(matches!(move_grants(root, NEW, empty), Err(InvalidRequest)));
        let mut invalid = challenge();
        invalid.identifiers = (0..5).map(|i| (i.to_string(), ID.into())).collect();
        assert!(matches!(proof(root, NEW, invalid), Err(InvalidRequest)));
    });
}

#[test]
fn corrupt_or_ambiguous_last_store_aborts_all_writes() {
    with_root(|root| {
        save(root, DRIVE, &[("b", OLD)]);
        save(root, SETTINGS, &[("a", OLD)]);
        let owner = digest(&"c".repeat(43));
        let entry = format!("\"{owner}\":\"{OLD}\"");
        let many: Grants = (0..101)
            .map(|i| (format!("{i:064x}"), OLD.into()))
            .collect();
        for invalid in [
            format!("{{\"version\":2,\"grants\":{{{entry}}}}}"),
            format!("{{\"version\":1,\"version\":1,\"grants\":{{{entry}}}}}"),
            format!("{{\"version\":1,\"grants\":{{{entry},{entry}}}}}"),
            serde_json::json!({"version": 1, "grants": many}).to_string(),
            serde_json::json!({"version": 1, "grants": {"bad": OLD}}).to_string(),
            serde_json::json!({"version": 1, "grants": {(owner): false}}).to_string(),
        ] {
            fs::write(root.join(TOOLS), &invalid).unwrap();
            assert!(matches!(
                move_grants(root, NEW, request()),
                Err(Unavailable)
            ));
            assert_eq!(revoke(root, OLD, &request().credentials), Err(Unavailable));
            assert_eq!(read(root, DRIVE)[&digest(&"b".repeat(43))], OLD);
            assert_eq!(read(root, SETTINGS)[&digest(&"a".repeat(43))], OLD);
            assert_eq!(fs::read_to_string(root.join(TOOLS)).unwrap(), invalid);
        }
    });
}
