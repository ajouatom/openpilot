# Runtime libraries the OS may lack

`rust/tools/device_build.sh` copies every `*.so.*` here into `rust/bin/lib`,
which the launcher puts first on `LD_LIBRARY_PATH`.

| File | Why | Source | SHA-256 |
| --- | --- | --- | --- |
| `libx264.so.164` | The bundled FFmpeg 6.1 `libavcodec.so.60` needs it. AGNOS 19.8 ships it; AGNOS 20.8 does not, and the manager, loggerd, encoderd and webrtc binaries then fail to load. | Ubuntu 24.04 (noble) package `libx264-164` `0.164.3108+git31e19f9-1`, arm64, from ports.ubuntu.com; byte-identical to the file in the `19.8-carrot-bt1` system image | `86f6821f969333395981f782145b102821462f635d9913903b4c7bd27850b491` |

x264 is GPL-2.0-or-later; the package's copyright file is `libx264.copyright`.
