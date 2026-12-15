use super::{graph::Call, Argument, Dispatch, ProgramImage, QcomGraph};
use crate::{assets::read_verified, Error};
use std::{fs, io::Read, path::Path};

pub struct QcomBundle {
    pub(super) graph: QcomGraph,
    pub(super) programs: Vec<ProgramImage>,
    pub(super) weights: Vec<u8>,
}

impl QcomBundle {
    pub fn load(directory: &Path) -> Result<Self, Error> {
        let mut manifest = Vec::new();
        fs::File::open(directory.join("graph.json"))?
            .take(64 * 1024 * 1024 + 1)
            .read_to_end(&mut manifest)?;
        Self::from_manifest(directory, &manifest)
    }

    /// Bind the exact graph snapshot to a digest supplied by an authenticated
    /// package. The graph recursively binds weights and all kernel binaries.
    /// This checks content identity, not the authority of the supplied digest.
    pub fn load_verified(directory: &Path, expected_graph_sha256: &str) -> Result<Self, Error> {
        let manifest = read_verified(
            &directory.join("graph.json"),
            expected_graph_sha256,
            64 * 1024 * 1024,
        )?;
        Self::from_manifest(directory, &manifest)
    }

    fn from_manifest(directory: &Path, manifest: &[u8]) -> Result<Self, Error> {
        let graph = QcomGraph::parse(manifest)?;
        let weight_bytes = graph
            .allocations
            .iter()
            .filter_map(|allocation| {
                allocation
                    .weight_offset
                    .map(|offset| offset + allocation.bytes)
            })
            .max()
            .unwrap_or(0);
        let weights = read_verified(
            &directory.join("weights.bin"),
            &graph.weights_sha256,
            weight_bytes,
        )?;
        if weights.len() != weight_bytes {
            return Err(Error::Contract("QCOM weight length"));
        }
        let mut programs = Vec::with_capacity(graph.kernels.len());
        for (index, kernel) in graph.kernels.iter().enumerate() {
            let binary = read_verified(
                &directory.join(format!("kernel-{index}.bin")),
                &kernel.binary_sha256,
                kernel.binary_bytes,
            )?;
            if binary.len() != kernel.binary_bytes {
                return Err(Error::Contract("QCOM kernel length"));
            }
            programs.push(ProgramImage::parse(&kernel.name, &binary)?);
        }
        for call in &graph.calls {
            if let Call::Kernel {
                kernel,
                scalars,
                global,
                local,
                ..
            } = call
            {
                let arguments = graph.kernels[*kernel]
                    .arguments
                    .iter()
                    .flatten()
                    .map(|spec| spec.bind(0))
                    .collect::<Vec<_>>();
                programs[*kernel].arguments(&arguments, scalars)?;
                programs[*kernel].dispatch(&Dispatch {
                    program: 0,
                    stack: 0,
                    border: 0,
                    dummy: 0,
                    args: 0,
                    global: *global,
                    local: *local,
                })?;
            }
        }
        Ok(Self {
            graph,
            programs,
            weights,
        })
    }

    pub fn allocation_bytes(&self) -> usize {
        self.graph.allocation_bytes()
    }
    pub fn call_count(&self) -> usize {
        self.graph.call_count()
    }
    pub fn kernel_count(&self) -> usize {
        self.programs.len()
    }
    pub fn input_size(&self, name: &str) -> Option<usize> {
        self.graph
            .inputs
            .iter()
            .find(|binding| binding.name == name)
            .map(|binding| self.graph.views[binding.view].bytes)
    }
    pub fn output_size(&self, name: &str) -> Option<usize> {
        self.graph
            .outputs
            .iter()
            .find(|binding| binding.name == name)
            .map(|binding| self.graph.views[binding.view].bytes)
    }
    pub fn entrypoints(&self) -> impl Iterator<Item = &str> {
        self.graph
            .entrypoints
            .iter()
            .map(|entry| entry.name.as_str())
    }

    /// Require each named state to be a zero-initialized buffer shared by its
    /// input and output. Device allocation and reset both clear unweighted buffers.
    pub fn validate_zeroed_states(&self, states: &[(&str, usize)]) -> Result<(), Error> {
        for &(name, bytes) in states {
            let view_for = |bindings: &[crate::graph::Binding]| {
                bindings
                    .iter()
                    .find(|binding| binding.name == name)
                    .map(|binding| &self.graph.views[binding.view])
            };
            let (Some(input), Some(output)) =
                (view_for(&self.graph.inputs), view_for(&self.graph.outputs))
            else {
                return Err(Error::Contract("missing QCOM resident state binding"));
            };
            let allocation = &self.graph.allocations[input.allocation];
            let shared = self
                .graph
                .inputs
                .iter()
                .chain(&self.graph.outputs)
                .any(|binding| {
                    binding.name != name
                        && self.graph.views[binding.view].allocation == input.allocation
                });
            if input.allocation != output.allocation
                || input.offset != 0
                || output.offset != 0
                || input.bytes != bytes
                || output.bytes != bytes
                || allocation.bytes != bytes
                || allocation.weight_offset.is_some()
                || shared
            {
                return Err(Error::Contract("invalid QCOM resident state storage"));
            }
        }
        Ok(())
    }
}

impl super::graph::ArgumentSpec {
    pub(super) fn bind(&self, address: u64) -> Argument {
        match *self {
            Self::Buffer => Argument::Buffer { address },
            Self::Image {
                width,
                height,
                pitch,
                element_bytes,
            } => Argument::Image {
                address,
                width,
                height,
                pitch,
                element_bytes,
            },
        }
    }
}
