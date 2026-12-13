# oxideav-aac

[![CI](https://github.com/OxideAV/oxideav-aac/actions/workflows/ci.yml/badge.svg)](https://github.com/OxideAV/oxideav-aac/actions/workflows/ci.yml) [![crates.io](https://img.shields.io/crates/v/oxideav-aac.svg)](https://crates.io/crates/oxideav-aac) [![docs.rs](https://docs.rs/oxideav-aac/badge.svg)](https://docs.rs/oxideav-aac) [![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

A pure-Rust **AAC** (Advanced Audio Coding) codec for the
[oxideav](https://github.com/OxideAV/oxideav-workspace) framework.

Every numeric constant, bit layout, and clause reference is sourced from
the staged ISO/IEC 13818-7 and ISO/IEC 14496-3 specifications under
`docs/audio/aac/`.

[Engineering notes](ENGINEERING.md) cover ADTS and LATM parsing, reconstruction, profile-specific tools, conformance tests and remaining gaps.

## Getting started

Use AAC-LC for ADTS or raw access units. The HE-AAC encoders add SBR and
parametric stereo. ER AAC ELD with low-delay SBR produces core-rate
audio only. ER BSAC still lacks PCM output. See the
[profile limits](ENGINEERING.md#not-yet-supported) for other tools.

```toml
[dependencies]
oxideav-core = "0.1"
oxideav-aac = "0.1.7"
```

### Through the registry: sample formats, options, carriage

`register()` installs the decoder and the encoders under id `"aac"`;
`make_decoder` / `make_encoder` / `make_he_aac_encoder` /
`make_he_aac_v2_encoder` are the same factories called directly.

**Encoder input.** `CodecParameters::sample_format` names the layout of
the frames handed to `send_frame`; every `SampleFormat` is accepted,
interleaved (`U8`, `S8`, `S16`, `S24`, `S32`, `F32`, `F64`) or planar
with one plane per channel (`U8P`, `S16P`, `S32P`, `F32P`, `F64P`), by
every encoder (AAC LC at 1024 and 960 lines, HE-AAC v1 and v2, every
channel layout). Unset means interleaved `S16`. Float and 24- / 32-bit
samples reach the filterbank at their own resolution; a NaN is coded as
silence and values beyond full scale clip to it. A named
`channel_layout` fixes the channel order of the frames.

```rust
fn main() -> Result<(), Box<dyn std::error::Error>> {
    use oxideav_core::{AudioFrame, CodecId, CodecParameters, Frame, SampleFormat};

    let mut p = CodecParameters::audio(CodecId::new("aac"));
    p.sample_rate = Some(48_000);
    p.channels = Some(2);
    p.sample_format = Some(SampleFormat::F32P); // one f32 plane per channel
    p.bit_rate = Some(128_000);
    p.options = p.options.set("transport", "raw"); // bare access units for MP4 / Matroska
    let mut enc = oxideav_aac::codec_encoder::make_encoder(&p)?;
    let asc = enc.output_params().extradata.clone(); // the AudioSpecificConfig (esds / CodecPrivate)
    let (left, right) = (vec![0.0f32; 4096], vec![0.0f32; 4096]);
    let plane = |x: &[f32]| x.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>();
    enc.send_frame(&Frame::Audio(AudioFrame {
        samples: 4096,
        pts: None,
        data: vec![plane(&left), plane(&right)],
    }))?;
    enc.flush()?;
    while let Ok(packet) = enc.receive_packet() {
        // packet.pts / dts / duration count samples; every packet is a key frame
    }
    Ok(())
}
```

**Encoder options** (`params.options`, bare or `aac.`-prefixed):

| key | values | meaning |
|-----|--------|---------|
| `profile` | `lc` (default), `he`, `he_v2` | AAC LC, HE-AAC v1 (SBR), HE-AAC v2 (SBR + PS); an SBR / PS-signalling extradata ASC selects the same |
| `frame_length` | `1024` (default), `960` | §4.5.1.1 frame length (AAC LC; 960 implies `transport=raw`) |
| `transport` | `adts` (default), `raw` | ADTS frames, or bare access units configured by `output_params().extradata` |
| `sbr_signalling` | `backward_compatible` (default), `hierarchical`, `implicit` | the form of an HE-AAC stream's advertised ASC (§1.6.5) |
| `tns`, `pns`, `intensity_stereo` | bool | tool switches (TNS on, the others off by default) |
| `bandwidth` | Hz | coded bandwidth of the AAC LC encoder |
| `ps_phase` | `off` (default), `auto`, `on` | HE-AAC v2: whether the IPD / OPD phase extension may be sent (decoders render it differently; without it they agree to the LSB) |

A key in another component's namespace (`mp4.*`, `mkv.*`, `avi.*`, … —
a pipeline forwards container track records) is ignored; an unknown
bare or `aac.` key, or a malformed value, is an error.

**Packets and gapless data.** `pts` / `dts` / `duration` count samples
in a `1 / sample_rate` time base (1024 or 960 per packet for AAC LC,
2048 output-rate samples for HE-AAC); every packet is a key frame. The
decoded stream is the input delayed by the encoder's priming —
`StreamEncoder::priming_samples()` (one frame: 1024 / 960) or
`HeAacEncoder::priming_samples()` (3042 for HE-AAC v1, 3650 for v2) —
and `flush` emits as many trailing packets as it takes to carry the
last input sample out, so samples `priming .. priming + n` of the
decode are the `n` samples that went in (`tests/registry_formats.rs`
pins the lag to the sample).

**Decoder.** Packets are ADTS frames, LOAS sync frames, or — with an
`AudioSpecificConfig` in `extradata`, as MP4 and Matroska carry it —
bare access units, for every object type the crate decodes (AAC LC /
Main / LTP / SSR, HE-AAC v1 / v2 with explicit or implicit signalling,
ER AAC LC / LTP / LD / ELD, scalable). Options: `sample_format` (`s16`
default, `s16p`, `s32`, `s32p`, `f32`, `f32p`, `f64`, `f64p` — the float
formats carry the synthesis output before 16-bit rounding, unclipped),
`sbr_downsampled`, `sbr_low_power`, `sine_before_first_block`.
`output_params().channel_layout` names the speaker layout whenever the
Table 1.19 configuration or the `program_config_element()` describes a
named one, and the channels are delivered in that layout's order.

### Runtime decoder output shape

`Decoder::output_params()` answers the sample rate / channel count of
the frame most recently returned (resolved from the first decoded
frame before any is returned); a later shape change — a spliced ADTS
stream switching rate or channel configuration, SBR appearing under
implicit signalling — is announced by exactly one
`Frame::StreamParams` event right before its first frame, with
`output_params_generation()` bumped. A new block configuration
restarts the per-stream state, so an HE-AAC segment's SBR / PS latch
does not leak into the segments after it (`tests/stream_params_concat.rs`;
on a black-box-encoded six-segment splice — AAC-LC 44.1 kHz stereo,
48 kHz mono, HE-AAC 32 kHz, AAC-LC 44.1 kHz, HE-AAC v2 44.1 kHz, 48 kHz
mono — four events for the four real changes).

## License

MIT — see [LICENSE](./LICENSE).
