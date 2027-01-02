//! Wire dictionaries from the five exported ONNX graphs, with the App-only
//! intent/perception outputs removed, exactly as on HELLO_RESP.
use crate::{
    adapter::Adapter,
    contract::Identity,
    model_spec::{ModelSpec, WorldViewMode},
    owner::{self, Backend},
    rpc,
    runtime::WorldViewSlices,
    session_contract::SessionContract,
    shared_input,
    wire::Version,
    Deadline, Error,
};
use std::{io::Write, os::unix::net::UnixStream, time::Duration};

pub(crate) const SPECS: [(&[u8], WorldViewMode, usize); 5] = [
    (
        include_bytes!("../data/dream_v2_4_1_xl.json"),
        WorldViewMode::UnifiedV1,
        393_216,
    ),
    (
        include_bytes!("../data/dream_v3_0_dual_widefov.json"),
        WorldViewMode::DualWideV2,
        983_044,
    ),
    (
        include_bytes!("../data/native_v4_ultra_e2e_v2.json"),
        WorldViewMode::NativeRgbV3 {
            height: 518,
            width: 1036,
        },
        3_219_888,
    ),
    (
        include_bytes!("../data/native_v4_v2_3.json"),
        WorldViewMode::NativeRgbV3 {
            height: 392,
            width: 784,
        },
        1_843_968,
    ),
    (
        include_bytes!("../data/native_v3_xl_e2e_v2.json"),
        WorldViewMode::NativeRgbV3 {
            height: 384,
            width: 768,
        },
        1_769_472,
    ),
];

struct Peer(SessionContract);
impl Backend for Peer {
    fn session_contract(&self) -> &SessionContract {
        &self.0
    }
    fn connect(&mut self) -> Result<Identity, Error> {
        Ok(Identity::new())
    }
    fn infer(
        &mut self,
        frame: u32,
        warped: &[u8],
        packed: &[f32],
        _: Deadline,
        reset: bool,
    ) -> Result<Vec<f32>, Error> {
        assert_eq!(frame, 71);
        assert!(reset);
        assert_eq!(warped.len(), self.0.warped_bytes());
        assert_eq!(warped[0], 17);
        assert_eq!(warped[warped.len() - 1], 99);
        assert_eq!(packed, &[0., 1., 0., 0., 0., 0., 0., 0., 1., 0., 0.25, 0.5]);
        let mut response = vec![0.; 20_257];
        response[20_256] = 1.;
        Ok(response)
    }
    fn dead(&self) -> bool {
        false
    }
    fn close(&mut self) {}
}

fn round_trip(
    session: SessionContract,
    shared: bool,
    camera: &[u8],
    packed: &[f32],
) -> Result<(), Error> {
    let (mut server, client) = UnixStream::pair()?;
    let generation = [7; 16];
    let worker = std::thread::spawn(move || -> Result<(), Error> {
        let deadline = Deadline::after(Duration::from_secs(2))?;
        assert_eq!(rpc::recv_packet(&mut server, deadline)?, b"H");
        let hello = rpc::Hello {
            ready: true,
            generation: rpc::encode_generation(generation),
            spec: session.raw().clone(),
            identity: Identity::new(),
            protocol: 3,
            shared_input: shared,
            host_parallax: None,
        };
        let mut reply = vec![b'J'];
        serde_json::to_writer(&mut reply, &hello)?;
        rpc::send_packet(&mut server, &reply, deadline)?;
        let request = if shared {
            assert_eq!(
                rpc::recv_packet(&mut server, deadline)?,
                shared_input::SETUP
            );
            let mut reader = shared_input::Reader::offer(
                &mut server,
                session.warped_bytes(),
                session.packed_count(),
                deadline,
            )?;
            let token = rpc::recv_packet(&mut server, deadline)?;
            reader.read(&token)?
        } else {
            rpc::recv_packet(&mut server, deadline)?
        };
        let mut peer = Peer(session);
        assert!(
            owner::infer_request(&mut peer, generation, &request[..request.len() - 1]).is_err()
        );
        let (reply, deadline, _) = owner::infer_request(&mut peer, generation, &request)?;
        rpc::send_packet(&mut server, &reply, deadline)
    });
    let mut proxy = rpc::ProxyClient::from_stream(client)?;
    proxy.set_source_sof(123456);
    let values = proxy.infer(
        71,
        camera,
        packed,
        Deadline::after(Duration::from_millis(150))?,
        true,
    )?;
    assert_eq!(values.len(), 20_257);
    assert_eq!(values[20_256], 1.);
    worker.join().unwrap()
}

#[test]
fn exported_graphs_use_their_camera_layout_over_both_ipc_paths() -> Result<(), Error> {
    for (bytes, mode, len) in SPECS {
        let spec = ModelSpec::parse(bytes)?;
        assert_eq!(spec.worldview_mode(), mode);
        assert!(spec.worldview() && spec.uses_state_loop());
        assert_eq!(spec.warped_bytes(), len);
        assert_eq!(
            WorldViewSlices::from_spec(&spec).unwrap().ctrl,
            [19_849, 20_257]
        );
        assert!(spec.packed_count(Version::V2).is_err());
        let session = SessionContract::parse(serde_json::from_slice(bytes)?, Version::V3)?;
        assert_eq!(session.warped_bytes(), len);
        assert_eq!(session.packed_count(), 12);
        assert_eq!(session.resting_packed()?, [0.; 12]);
        let mut adapter = Adapter::for_session(&session)?;
        let mut camera = vec![17; len];
        camera[len - 1] = 99;
        let desire = [0., 1., 0., 0., 0., 0., 0., 0.];
        assert!(adapter
            .prepare(&camera[1..], desire, [1., 0.], [0.25, 0.5], false)
            .is_err());
        let packed =
            adapter.prepare_session(&camera, desire, [1., 0.], [0.25, 0.5], &[0.; 47], 12)?;
        session.check_input(&camera, &packed)?;
        assert!(session.check_input(&camera[1..], &packed).is_err());
        assert!(session.check_input(&camera, &[f32::NAN; 12]).is_err());
        for shared in [false, true] {
            round_trip(session.clone(), shared, &camera, &packed)?;
        }
        let mut values = vec![0.; session.output_count()?];
        let deadline = Deadline::after(Duration::from_secs(1))?;
        adapter.parse(&values, deadline)?;
        values[20_256] = f32::NAN;
        assert!(adapter.parse(&values, deadline).is_err());
        assert!(session.check_output(&values).is_err());
    }
    Ok(())
}

#[test]
fn existing_graphs_keep_their_camera_and_scalar_layouts() -> Result<(), Error> {
    for (bytes, version, packed) in [
        (crate::contract::CONTRACT_JSON.as_bytes(), Version::V3, 12),
        (
            include_bytes!("../data/cinque_v2.json"),
            Version::V2,
            12 + 16_384,
        ),
        (include_bytes!("../data/parallax.json"), Version::V3, 12),
        (include_bytes!("../data/n16.json"), Version::V3, 59),
        (
            include_bytes!("../data/ls2_nav_v2_a0.json"),
            Version::V3,
            59,
        ),
        (
            include_bytes!("../data/behavior_conditioning.json"),
            Version::V3,
            13,
        ),
    ] {
        let session = SessionContract::parse(serde_json::from_slice(bytes)?, version)?;
        assert_eq!(session.spec.worldview_mode(), WorldViewMode::None);
        assert_eq!(session.spec.stateful(), session.spec.uses_state_loop());
        assert_eq!(session.warped_bytes(), 393_216);
        assert_eq!(session.packed_count(), packed);
        assert!(WorldViewSlices::from_spec(&session.spec).is_none());
    }
    Ok(())
}

#[test]
fn malformed_extensions_never_downgrade_to_unified_or_queued() -> Result<(), Error> {
    for (bytes, mode, _) in &SPECS[1..] {
        let spec = ModelSpec::parse(bytes)?;
        for name in spec.input_shapes.keys() {
            let mut partial = spec.clone();
            partial.input_shapes.remove(name);
            assert!(partial.validate().is_err(), "{mode:?} missing {name}");
        }
        for name in [
            "wv_traj",
            "wv_mode_logits",
            "wv_costs",
            "wv_ctrl",
            "wv_stop_reason",
            "wv_intent",
            "noo_aux",
        ] {
            let mut bad = spec.clone();
            bad.output_slices.remove(name);
            assert!(bad.validate().is_err());
        }
        for state in spec
            .output_shapes
            .keys()
            .filter(|s| s.starts_with("next_state_"))
        {
            let mut mismatched = spec.clone();
            mismatched.output_shapes.insert(state.clone(), vec![1]);
            assert!(mismatched.validate().is_err());
        }
        let mut extra = spec.clone();
        extra.input_shapes.insert("behavior_cond".into(), vec![1]);
        extra.extra_inputs.push("behavior_cond".into());
        assert!(extra.validate().is_err());
        let mut extra = spec.clone();
        extra
            .output_shapes
            .insert("v4_perception".into(), vec![1, 12]);
        assert!(extra.validate().is_err());
        let mut wrong = spec.clone();
        wrong
            .output_shapes
            .insert("outputs".into(), vec![1, 20_258]);
        assert!(wrong.validate().is_err());
    }
    for (h, w, ok) in [
        (254, 508, false),
        (256, 512, true),
        (257, 514, false),
        (640, 1280, true),
        (642, 1284, false),
        (384, 766, false),
        (usize::MAX, 1, false),
    ] {
        let mut spec = ModelSpec::parse(SPECS[2].0)?;
        for camera in ["road_img", "wide_img"] {
            spec.input_shapes.insert(camera.into(), vec![1, 3, h, w]);
        }
        assert_eq!(spec.validate().is_ok(), ok);
        assert_eq!(spec.worldview(), ok);
    }
    Ok(())
}

#[test]
fn reject_unaligned_overflow_and_oversize_before_allocating() -> Result<(), Error> {
    assert_eq!(rpc::MAX_PACKET, 8 << 20);
    assert_eq!(shared_input::size_for((8 << 20) - 48, 12)?, 8 << 20);
    for (n, p) in [
        (0, 12),
        (3, 12),
        (8 << 20, 1),
        (usize::MAX, 12),
        (4, usize::MAX),
    ] {
        assert!(shared_input::size_for(n, p).is_err());
    }
    let (mut left, mut right) = UnixStream::pair()?;
    left.write_all(&((8u32 << 20) + 1).to_le_bytes())?;
    assert!(rpc::recv_packet(&mut right, Deadline::after(Duration::from_secs(1))?).is_err());
    Ok(())
}
