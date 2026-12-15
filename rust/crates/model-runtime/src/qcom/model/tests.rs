use super::super::{device::Memory, QcomGraph};
use super::*;
use std::{cell::Cell, io, rc::Rc};

struct HostMemory(Vec<u8>);
impl Memory for HostMemory {
    fn address(&self) -> u64 {
        0x1000000
    }
    fn bytes(&self) -> &[u8] {
        &self.0
    }
    fn bytes_mut(&mut self) -> &mut [u8] {
        &mut self.0
    }
}

struct HostDriver(Rc<Cell<u32>>, Rc<Cell<usize>>);
impl Driver for HostDriver {
    type Memory = HostMemory;
    fn allocate(&mut self, size: usize) -> io::Result<HostMemory> {
        self.1.set(self.1.get() + 1);
        Ok(HostMemory(vec![0xa5; size]))
    }
    fn map_user(&mut self, address: u64, _size: usize) -> io::Result<u64> {
        Ok(address)
    }
    fn submit(&mut self, _address: u64, _size: usize) -> io::Result<u32> {
        self.0.set(self.0.get() + 1);
        Ok(self.0.get())
    }
    fn wait(&mut self, timestamp: u32) -> io::Result<()> {
        assert_eq!(timestamp, self.0.get());
        Ok(())
    }
    fn close(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn pair_program() -> ProgramImage {
    ProgramImage {
        image_size: 128,
        prg_offset: 0,
        brnchstck: 0,
        pvtmem: 0,
        shmem: 0,
        samp_cnt: 0,
        samplers: vec![],
        buf_offs: vec![0, 8],
        tex_cnt: 0,
        ibo_cnt: 0,
        ibo_off: 0,
        tex_off: 0,
        samp_off: 0,
        consts_info: vec![],
        fregs: 0,
        hregs: 0,
        pvtmem_size_per_item: 0,
        pvtmem_size_total: 0,
        hw_stack_offset: 1024,
        shared_size: 0,
        max_threads: 1,
        kernargs_alloc_size: 16,
        image: vec![0; 128],
    }
}

#[test]
fn mixed_arguments_keep_buffer_and_scalar_offsets_separate_from_images() -> Result<(), Error> {
    use super::super::Argument;
    let mut program = pair_program();
    program.tex_cnt = 1;
    program.ibo_off = 64;
    program.tex_off = 64;
    program.kernargs_alloc_size = 128;
    program.buf_offs.push(16);
    let image = 0x1_0000_5000u64;
    let args = [
        Argument::Buffer { address: 0x2000 },
        Argument::Image {
            address: image,
            width: 1,
            height: 1,
            pitch: 64,
            element_bytes: 4,
        },
        Argument::Buffer { address: 0x3000 },
    ];
    let bytes = program.arguments(&args, &[17])?;
    assert_eq!(&bytes[..8], &0x2000u64.to_le_bytes());
    assert_eq!(&bytes[8..16], &0x3000u64.to_le_bytes());
    assert_eq!(&bytes[16..20], &17u32.to_le_bytes());
    assert_eq!(&bytes[80..88], &image.to_le_bytes());
    assert!(program.arguments(&args, &[]).is_err());
    Ok(())
}

#[test]
fn rebinding_one_input_keeps_the_other_address_in_the_same_kernel() -> Result<(), Error> {
    let graph = serde_json::json!({
        "version": 1, "backend": "qcom-cl", "arch": "a630", "weights_sha256": "0".repeat(64),
        "allocations": [{"bytes": 16}, {"bytes": 16}],
        "views": [
            {"allocation": 0, "offset": 0, "bytes": 16},
            {"allocation": 1, "offset": 0, "bytes": 16},
            {"allocation": 0, "offset": 4, "bytes": 8}
        ],
        "inputs": [{"name": "left", "view": 0}, {"name": "right", "view": 1}],
        "outputs": [],
        "kernels": [{
            "name": "pair", "binary_sha256": "0".repeat(64), "binary_bytes": 128,
            "arguments": [[{"kind": "buffer"}], [{"kind": "buffer"}]]
        }],
        "calls": [{
            "op": "kernel", "kernel": 0, "views": [2, 1], "scalars": [],
            "global": [1, 1, 1], "local": [1, 1, 1]
        }]
    });
    let program = pair_program();
    let bundle = QcomBundle {
        graph: QcomGraph::parse(&serde_json::to_vec(&graph)?)?,
        programs: vec![program],
        weights: vec![],
    };
    let driver = HostDriver(Rc::new(Cell::new(0)), Rc::new(Cell::new(0)));
    let mut model = Model::new(bundle, driver)?;
    let arguments = |model: &Model<HostDriver>| {
        let buffer = model.input_kernels[&0][0].buffer;
        let bytes = model.device.read(buffer, 0, 16).unwrap();
        [0usize, 8].map(|i| u64::from_le_bytes(bytes[i..i + 8].try_into().unwrap()))
    };
    let internal = arguments(&model);
    model.bind_input("left", 0x2000, 16)?;
    model.bind_input("right", 0x3000, 16)?;
    assert_eq!(arguments(&model), [0x2004, 0x3000]);
    assert!(model.write_input("left", &[0; 4]).is_err());
    assert_eq!(arguments(&model), [0x2004, 0x3000]);
    model.bind_input("left", 0x4000, 16)?;
    assert_eq!(arguments(&model), [0x4004, 0x3000]);
    model.write_input("right", &[1; 16])?;
    assert_eq!(arguments(&model), [0x4004, internal[1]]);
    model.write_input("left", &[2; 16])?;
    assert_eq!(arguments(&model), internal);
    Ok(())
}

#[test]
fn model_preserves_aliases_copies_and_state_between_runs() {
    let graph = QcomGraph::parse(br#"{"version":1,"backend":"qcom-cl","arch":"a630",
        "weights_sha256":"0000000000000000000000000000000000000000000000000000000000000000",
        "allocations":[{"bytes":16,"weight_offset":0},{"bytes":8,"weight_offset":null}],
        "views":[{"allocation":0,"offset":0,"bytes":8},{"allocation":0,"offset":4,"bytes":8},{"allocation":1,"offset":0,"bytes":8}],
        "inputs":[{"name":"state","view":0}],"outputs":[{"name":"state","view":1},{"name":"copy","view":2}],
        "kernels":[],"calls":[{"op":"copy","source":0,"destination":1},{"op":"copy","source":1,"destination":2}]}"#).unwrap();
    let bundle = QcomBundle {
        graph,
        programs: vec![],
        weights: (1..=16).collect(),
    };
    let submissions = Rc::new(Cell::new(0));
    let mut model = Model::new(
        bundle,
        HostDriver(submissions.clone(), Rc::new(Cell::new(0))),
    )
    .unwrap();
    assert_eq!(model.read_output("copy").unwrap(), &[0; 8]);
    model.run().unwrap();
    assert_eq!(
        model.read_output("state").unwrap(),
        &[1, 2, 3, 4, 5, 6, 7, 8]
    );
    assert_eq!(
        model.read_output("copy").unwrap(),
        &[1, 2, 3, 4, 5, 6, 7, 8]
    );
    model.run().unwrap();
    assert_eq!(
        model.read_output("state").unwrap(),
        &[1, 2, 3, 4, 1, 2, 3, 4]
    );
    model.write_input("state", &[42; 8]).unwrap();
    model.run().unwrap();
    assert_eq!(model.read_output("copy").unwrap(), &[42; 8]);
    assert!(model.write_input("state", &[0]).is_err());
    assert!(model.write_input("missing", &[0; 8]).is_err());
    assert!(model.read_output("missing").is_err());
    model.reset_mutable().unwrap();
    assert_eq!(model.read_output("copy").unwrap(), &[0; 8]);
    assert_eq!(
        model.read_output("state").unwrap(),
        &[5, 6, 7, 8, 9, 10, 11, 12]
    );
    assert_eq!(submissions.get(), 0);
}

#[test]
fn zeroed_resident_states_feed_back_and_reset_as_a_group() -> Result<(), Error> {
    let states = [
        "image",
        "desire",
        "feature",
        "map_feature",
        "navigation_feature",
    ];
    let expected = states.map(|name| (name, 4));
    let mut inputs = Vec::new();
    let mut outputs = Vec::new();
    let mut calls = Vec::new();
    for (i, name) in states.into_iter().enumerate() {
        let start = 3 * i;
        inputs.push(serde_json::json!({"name": name, "view": start}));
        inputs.push(serde_json::json!({"name": format!("next_{name}"), "view": start + 1}));
        outputs.push(serde_json::json!({"name": name, "view": start}));
        outputs.push(serde_json::json!({"name": format!("observed_{name}"), "view": start + 2}));
        calls.push(serde_json::json!({"op": "copy", "source": start, "destination": start + 2}));
        calls.push(serde_json::json!({"op": "copy", "source": start + 1, "destination": start}));
    }
    let graph = serde_json::json!({
        "version": 1, "backend": "qcom-cl", "arch": "a630", "weights_sha256": "0".repeat(64),
        "allocations": vec![serde_json::json!({"bytes": 4}); states.len() * 3],
        "views": (0..states.len() * 3).map(|id| serde_json::json!({"allocation": id, "offset": 0, "bytes": 4})).collect::<Vec<_>>(),
        "inputs": inputs, "outputs": outputs, "kernels": [], "calls": calls,
    });
    let mut bundle = QcomBundle {
        graph: QcomGraph::parse(&serde_json::to_vec(&graph)?)?,
        programs: vec![],
        weights: vec![],
    };
    bundle.validate_zeroed_states(&expected)?;
    bundle.graph.outputs[0].view = 1;
    assert!(bundle.validate_zeroed_states(&expected).is_err());
    bundle.graph.outputs[0].view = 0;
    bundle.graph.inputs[1].view = 0;
    assert!(bundle.validate_zeroed_states(&expected).is_err());
    bundle.graph.inputs[1].view = 1;
    bundle.graph.allocations[0].weight_offset = Some(0);
    assert!(bundle.validate_zeroed_states(&expected).is_err());
    bundle.graph.allocations[0].weight_offset = None;

    let mut model = Model::new(bundle, HostDriver(Rc::default(), Rc::default()))?;
    for (i, name) in states.into_iter().enumerate() {
        model.write_input(&format!("next_{name}"), &[i as u8 + 1; 4])?;
    }
    model.run()?;
    for name in states {
        assert_eq!(model.read_output(&format!("observed_{name}"))?, &[0; 4]);
    }
    model.run()?;
    for (i, name) in states.into_iter().enumerate() {
        assert_eq!(
            model.read_output(&format!("observed_{name}"))?,
            &[i as u8 + 1; 4]
        );
    }
    model.reset_mutable()?;
    for name in states {
        assert_eq!(model.read_output(name)?, &[0; 4]);
    }
    Ok(())
}
