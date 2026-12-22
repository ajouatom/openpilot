//! Writes every preset's test run as a WAV file: `listen <folder> [small]`.
use openpilot_engine_sound::{Demo, PRESETS, RATE};
fn main() -> std::io::Result<()> {
    let mut args = std::env::args().skip(1);
    let folder = args.next().unwrap_or_else(|| ".".into());
    let small = args.next().is_some();
    for preset in PRESETS {
        let (mut demo, mut pcm, mut block) = (Demo::new(preset.id), Vec::new(), [0_f32; 480]);
        while demo.render(&mut block, small) {
            pcm.extend(
                block
                    .iter()
                    .flat_map(|x| ((x * 32767.) as i16).to_le_bytes()),
            );
        }
        let n = pcm.len() as u32;
        let mut wav = Vec::new();
        for part in [
            &b"RIFF"[..],
            &(36 + n).to_le_bytes(),
            b"WAVEfmt ",
            &16_u32.to_le_bytes(),
            &1_u16.to_le_bytes(),
            &1_u16.to_le_bytes(),
            &RATE.to_le_bytes(),
            &(RATE * 2).to_le_bytes(),
            &2_u16.to_le_bytes(),
            &16_u16.to_le_bytes(),
            b"data",
            &n.to_le_bytes(),
            &pcm,
        ] {
            wav.extend_from_slice(part);
        }
        std::fs::write(format!("{folder}/{}.wav", preset.id), wav)?;
    }
    Ok(())
}
