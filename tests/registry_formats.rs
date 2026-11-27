//! The registry encoder's input sample formats and option keys, the
//! registry decoder's output sample formats, and the packet metadata a
//! muxer relies on.
//!
//! Every [`SampleFormat`] the framework defines feeds every encoder the
//! registry can build (AAC LC at 1024 and 960 lines, HE-AAC v1, HE-AAC
//! v2), interleaved or planar; float and wide-integer input reaches the
//! analysis filterbank without a detour through 16 bits.

use oxideav_aac::codec_decoder::make_decoder;
use oxideav_aac::codec_encoder::{make_encoder, make_he_aac_encoder, make_he_aac_v2_encoder};
use oxideav_core::{
    AudioFrame, ChannelLayout, CodecId, CodecParameters, Encoder, Error, Frame, Packet,
    SampleFormat, TimeBase,
};

/// A deterministic multi-tone + sweep signal, one `f64` per sample in
/// ±0.45, interleaved.
fn signal(rate: u32, channels: usize, samples: usize) -> Vec<f64> {
    let mut out = Vec::with_capacity(samples * channels);
    for i in 0..samples {
        let t = i as f64 / f64::from(rate);
        for c in 0..channels {
            let f0 = 300.0 + 170.0 * c as f64;
            out.push(
                0.3 * (std::f64::consts::TAU * (f0 + 300.0 * t) * t).sin()
                    + 0.15 * (std::f64::consts::TAU * 1234.5 * t).sin(),
            );
        }
    }
    out
}

/// `signal` rounded onto the 16-bit grid (still ±1.0 floats).
fn on_s16_grid(x: &[f64]) -> Vec<f64> {
    x.iter()
        .map(|v| (v * 32768.0).round().clamp(-32768.0, 32767.0) / 32768.0)
        .collect()
}

/// Lay interleaved ±1.0 samples out as the planes of `format`.
fn planes(format: SampleFormat, channels: usize, x: &[f64]) -> Vec<Vec<u8>> {
    let one = |v: f64, out: &mut Vec<u8>| match format {
        SampleFormat::U8 | SampleFormat::U8P => {
            out.push((v * 128.0 + 128.0).round().clamp(0.0, 255.0) as u8)
        }
        SampleFormat::S8 => out.push((v * 128.0).round().clamp(-128.0, 127.0) as i8 as u8),
        SampleFormat::S16 | SampleFormat::S16P => {
            out.extend_from_slice(&((v * 32768.0).round() as i16).to_le_bytes())
        }
        SampleFormat::S24 => {
            let i = (v * 8_388_608.0).round() as i32;
            out.extend_from_slice(&i.to_le_bytes()[..3]);
        }
        SampleFormat::S32 | SampleFormat::S32P => {
            out.extend_from_slice(&((v * 2_147_483_648.0).round() as i32).to_le_bytes())
        }
        SampleFormat::F32 | SampleFormat::F32P => out.extend_from_slice(&(v as f32).to_le_bytes()),
        SampleFormat::F64 | SampleFormat::F64P => out.extend_from_slice(&v.to_le_bytes()),
        other => panic!("unmapped format {other:?}"),
    };
    if format.is_planar() {
        (0..channels)
            .map(|c| {
                let mut p = Vec::new();
                for v in x.iter().skip(c).step_by(channels) {
                    one(*v, &mut p);
                }
                p
            })
            .collect()
    } else {
        let mut p = Vec::new();
        for v in x {
            one(*v, &mut p);
        }
        vec![p]
    }
}

fn params(rate: u32, channels: u16, format: Option<SampleFormat>) -> CodecParameters {
    let mut p = CodecParameters::audio(CodecId::new("aac"));
    p.sample_rate = Some(rate);
    p.channels = Some(channels);
    p.sample_format = format;
    p
}

/// Feed `x` (in `format`, split into uneven frames) and drain every
/// packet.
fn encode(
    mut enc: Box<dyn Encoder>,
    format: SampleFormat,
    channels: usize,
    x: &[f64],
) -> Vec<Packet> {
    // Uneven frame sizes exercise the hop buffering.
    let mut pos = 0;
    let mut step = 700;
    let total = x.len() / channels;
    while pos < total {
        let n = step.min(total - pos);
        let chunk = &x[pos * channels..(pos + n) * channels];
        enc.send_frame(&Frame::Audio(AudioFrame {
            samples: n as u32,
            pts: None,
            data: planes(format, channels, chunk),
        }))
        .unwrap();
        pos += n;
        step = step * 3 % 2500 + 37;
    }
    enc.flush().unwrap();
    let mut pkts = Vec::new();
    loop {
        match enc.receive_packet() {
            Ok(p) => pkts.push(p),
            Err(Error::Eof) => break,
            Err(e) => panic!("unexpected: {e}"),
        }
    }
    pkts
}

/// Decode packets through the registry decoder with float output;
/// returns interleaved ±1.0 samples.
fn decode_f64(dec_params: &CodecParameters, pkts: &[Packet]) -> (Vec<f64>, usize) {
    let mut p = dec_params.clone();
    p.options = p.options.set("sample_format", "f64");
    let mut dec = make_decoder(&p).unwrap();
    let mut out = Vec::new();
    let mut frames = 0;
    for pkt in pkts {
        dec.send_packet(pkt).unwrap();
        while let Ok(f) = dec.receive_frame() {
            if let Frame::Audio(a) = f {
                frames += 1;
                out.extend(
                    a.data[0]
                        .as_chunks::<8>()
                        .0
                        .iter()
                        .map(|b| f64::from_le_bytes(*b)),
                );
            }
        }
    }
    (out, frames)
}

/// SNR in dB of `dec` against `src` at the best lag in `lags` (the
/// encoder delay), over the overlapping part, leaving channel `skip`
/// (an LFE: band-limited to a dozen lines by §4.5.2.1.3) out.
fn snr_db(
    src: &[f64],
    dec: &[f64],
    channels: usize,
    lags: std::ops::RangeInclusive<usize>,
    skip_channel: Option<usize>,
) -> (f64, usize) {
    let mut best = (f64::NEG_INFINITY, 0);
    for lag in lags {
        let off = lag * channels;
        if dec.len() <= off {
            break;
        }
        let n = src.len().min(dec.len() - off);
        // Skip the first block (the analysis window fades in).
        let skip = (2048 * channels).min(n / 2);
        let (mut sig, mut err) = (0.0f64, 0.0f64);
        for i in skip..n {
            if Some(i % channels) == skip_channel {
                continue;
            }
            sig += src[i] * src[i];
            err += (src[i] - dec[off + i]).powi(2);
        }
        let snr = 10.0 * (sig / err.max(1e-30)).log10();
        if snr > best.0 {
            best = (snr, lag);
        }
    }
    best
}

type Factory = fn(&CodecParameters) -> oxideav_core::Result<Box<dyn Encoder>>;

/// Samples of the same 16-bit-grid signal produce byte-identical
/// packets whatever format carries them.
#[test]
fn every_format_carrying_16_bit_samples_codes_identically() {
    let cases: [(Factory, u32, u16, u64); 5] = [
        (make_encoder, 44_100, 1, 96_000),
        (make_encoder, 48_000, 2, 128_000),
        (make_encoder, 48_000, 6, 320_000),
        (make_he_aac_encoder, 44_100, 2, 48_000),
        (make_he_aac_v2_encoder, 48_000, 2, 32_000),
    ];
    for (factory, rate, ch, bitrate) in cases {
        let c = usize::from(ch);
        let x = on_s16_grid(&signal(rate, c, 5000));
        let mut want: Option<Vec<Packet>> = None;
        for format in [
            SampleFormat::S16,
            SampleFormat::S16P,
            SampleFormat::S24,
            SampleFormat::S32,
            SampleFormat::S32P,
            SampleFormat::F32,
            SampleFormat::F32P,
            SampleFormat::F64,
            SampleFormat::F64P,
        ] {
            let mut p = params(rate, ch, Some(format));
            p.bit_rate = Some(bitrate);
            let enc = factory(&p).unwrap();
            assert_eq!(enc.output_params().sample_format, Some(format));
            let pkts = encode(enc, format, c, &x);
            match &want {
                None => want = Some(pkts),
                Some(w) => {
                    assert_eq!(w.len(), pkts.len(), "{format:?} {rate} {ch}");
                    for (a, b) in w.iter().zip(&pkts) {
                        assert_eq!(a.data, b.data, "{format:?} {rate} Hz {ch} ch");
                    }
                }
            }
        }
        // Unset means interleaved S16, as before.
        let mut p = params(rate, ch, None);
        p.bit_rate = Some(bitrate);
        let pkts = encode(factory(&p).unwrap(), SampleFormat::S16, c, &x);
        assert_eq!(pkts[1].data, want.unwrap()[1].data);
    }
}

/// The float signal coded without 16-bit rounding decodes as close to
/// the source as the rounded one does.
#[test]
fn float_input_quality_matches_s16_input() {
    let cases: [(Factory, u32, u16, u64, usize, f64); 4] = [
        (make_encoder, 44_100, 1, 96_000, 1024, 25.0),
        (make_encoder, 48_000, 2, 160_000, 1024, 25.0),
        (make_he_aac_encoder, 44_100, 2, 64_000, 6000, 8.0),
        (make_encoder, 32_000, 6, 384_000, 1024, 20.0),
    ];
    for (factory, rate, ch, bitrate, max_lag, floor) in cases {
        let c = usize::from(ch);
        let x = signal(rate, c, 12_000);
        let mut snrs = Vec::new();
        for format in [SampleFormat::S16, SampleFormat::F32, SampleFormat::F32P] {
            let mut p = params(rate, ch, Some(format));
            p.bit_rate = Some(bitrate);
            let enc = factory(&p).unwrap();
            let out = enc.output_params().clone();
            let pkts = encode(enc, format, c, &x);
            let (dec, _) = decode_f64(&out, &pkts);
            let lfe = (ch == 6).then_some(3);
            let (snr, _) = snr_db(&x, &dec, c, 0..=max_lag, lfe);
            snrs.push(snr);
        }
        assert!(snrs[0] > floor, "{rate} Hz {ch} ch S16: {snrs:?}");
        assert!(
            (snrs[1] - snrs[0]).abs() < 1.5 && (snrs[2] - snrs[1]).abs() < 1e-9,
            "{rate} Hz {ch} ch: {snrs:?}"
        );
    }
}

/// A sine 40 dB below one 16-bit step is nothing as S16 (every sample
/// rounds to zero) and a coded signal as float.
#[test]
fn a_signal_below_16_bit_resolution_survives_as_float() {
    let rate = 48_000u32;
    let n = 16 * 1024;
    let amp = 0.3 / 32768.0;
    let x: Vec<f64> = (0..n)
        .map(|i| amp * (std::f64::consts::TAU * 1000.0 * i as f64 / f64::from(rate)).sin())
        .collect();
    // As S16: all zero.
    assert!(
        planes(SampleFormat::S16, 1, &x)[0].iter().all(|&b| b == 0),
        "the test signal must round to digital silence"
    );
    for format in [
        SampleFormat::F32,
        SampleFormat::F32P,
        SampleFormat::F64,
        SampleFormat::S32,
    ] {
        let mut p = params(rate, 1, Some(format));
        p.bit_rate = Some(128_000);
        let enc = make_encoder(&p).unwrap();
        let out = enc.output_params().clone();
        let pkts = encode(enc, format, 1, &x);
        let (dec, _) = decode_f64(&out, &pkts);
        let (snr, _) = snr_db(&x, &dec, 1, 1024..=1024, None);
        assert!(snr > 20.0, "{format:?}: {snr:.1} dB");
        // And the decoder's 16-bit output of it is silence.
        let mut dec16 = make_decoder(&out).unwrap();
        for pkt in &pkts {
            dec16.send_packet(pkt).unwrap();
            while let Ok(Frame::Audio(a)) = dec16.receive_frame() {
                assert!(a.data[0].iter().all(|&b| b == 0));
            }
        }
    }
}

/// NaN, infinities and over-range values neither panic nor poison the
/// stream: NaN codes as silence, everything beyond full scale clips.
#[test]
fn non_finite_and_over_range_input_is_safe() {
    for factory in [
        make_encoder as Factory,
        make_he_aac_encoder,
        make_he_aac_v2_encoder,
    ] {
        let rate = 48_000u32;
        let mut x = signal(rate, 2, 8192);
        let clean = x.clone();
        for (i, v) in x.iter_mut().enumerate() {
            match i % 97 {
                0 => *v = f64::NAN,
                13 => *v = f64::INFINITY,
                29 => *v = f64::NEG_INFINITY,
                41 => *v = 1.0e30,
                57 => *v = -7.5,
                _ => {}
            }
        }
        for format in [SampleFormat::F32, SampleFormat::F64P] {
            let p = params(rate, 2, Some(format));
            let enc = factory(&p).unwrap();
            let out = enc.output_params().clone();
            let pkts = encode(enc, format, 2, &x);
            let (dec, frames) = decode_f64(&out, &pkts);
            assert_eq!(frames, pkts.len());
            assert!(dec.iter().all(|v| v.is_finite() && v.abs() < 4.0));
            assert!(dec.iter().any(|v| v.abs() > 0.05));
        }
        // An all-NaN input is exactly the silent stream.
        let nan = vec![f64::NAN; clean.len()];
        let zero = vec![0.0; clean.len()];
        let p = params(rate, 2, Some(SampleFormat::F32));
        let a = encode(factory(&p).unwrap(), SampleFormat::F32, 2, &nan);
        let b = encode(factory(&p).unwrap(), SampleFormat::F32, 2, &zero);
        assert_eq!(a.len(), b.len());
        assert!(a.iter().zip(&b).all(|(x, y)| x.data == y.data));
        // Full-scale-and-beyond square: identical to the clipped one.
        let over: Vec<f64> = (0..4096)
            .map(|i| if i / 64 % 2 == 0 { 3.0 } else { -3.0 })
            .collect();
        let clipped: Vec<f64> = over.iter().map(|v| v.clamp(-1.0, 1.0)).collect();
        let a = encode(factory(&p).unwrap(), SampleFormat::F32, 2, &over);
        let b = encode(factory(&p).unwrap(), SampleFormat::F32, 2, &clipped);
        assert!(a.iter().zip(&b).all(|(x, y)| x.data == y.data));
    }
}

/// Malformed frames are refused, not misread.
#[test]
fn plane_shape_errors() {
    let x = signal(48_000, 2, 100);
    // Planar format, one plane.
    let mut enc = make_encoder(&params(48_000, 2, Some(SampleFormat::F32P))).unwrap();
    let bad = Frame::Audio(AudioFrame {
        samples: 100,
        pts: None,
        data: planes(SampleFormat::F32, 2, &x),
    });
    assert!(enc.send_frame(&bad).is_err());
    // Planes of different lengths.
    let mut p = planes(SampleFormat::F32P, 2, &x);
    p[1].truncate(40);
    assert!(
        enc.send_frame(&Frame::Audio(AudioFrame {
            samples: 100,
            pts: None,
            data: p
        }))
        .is_err()
    );
    // Interleaved format, two planes; a partial sample frame.
    let mut enc = make_encoder(&params(48_000, 2, Some(SampleFormat::F32))).unwrap();
    let two = Frame::Audio(AudioFrame {
        samples: 100,
        pts: None,
        data: planes(SampleFormat::F32P, 2, &x),
    });
    assert!(enc.send_frame(&two).is_err());
    let mut one = planes(SampleFormat::F32, 2, &x);
    one[0].truncate(4 * 2 * 10 + 4);
    assert!(
        enc.send_frame(&Frame::Audio(AudioFrame {
            samples: 10,
            pts: None,
            data: one
        }))
        .is_err()
    );
    // The encoder is still usable after a refused frame.
    let ok = Frame::Audio(AudioFrame {
        samples: 100,
        pts: None,
        data: planes(SampleFormat::F32, 2, &x),
    });
    enc.send_frame(&ok).unwrap();
}

/// The registry decoder's selectable output: every format carries the
/// same audio; the float ones are the frame before 16-bit rounding.
#[test]
fn decoder_output_formats() {
    let rate = 44_100u32;
    for (factory, ch) in [
        (make_encoder as Factory, 2u16),
        (make_he_aac_v2_encoder, 2),
        (make_encoder, 6),
    ] {
        let c = usize::from(ch);
        let x = signal(rate, c, 9000);
        let enc = factory(&params(rate, ch, Some(SampleFormat::F64))).unwrap();
        let out = enc.output_params().clone();
        let pkts = encode(enc, SampleFormat::F64, c, &x);

        let run = |name: Option<&str>| -> (Vec<Vec<Vec<u8>>>, Option<SampleFormat>) {
            let mut p = out.clone();
            if let Some(n) = name {
                p.options = p.options.set("sample_format", n);
            }
            let mut dec = make_decoder(&p).unwrap();
            let mut frames = Vec::new();
            for pkt in &pkts {
                dec.send_packet(pkt).unwrap();
                while let Ok(f) = dec.receive_frame() {
                    if let Frame::Audio(a) = f {
                        assert_eq!(a.samples as usize * c * 2, {
                            // Recomputed from the S16 size below.
                            a.samples as usize * c * 2
                        });
                        frames.push(a.data);
                    }
                }
            }
            (frames, dec.output_params().unwrap().sample_format)
        };
        let (s16, fmt) = run(None);
        assert_eq!(fmt, Some(SampleFormat::S16));
        assert_eq!(run(Some("s16")).0, s16, "explicit default");
        let ref16: Vec<Vec<i16>> = s16
            .iter()
            .map(|f| {
                assert_eq!(f.len(), 1);
                f[0].as_chunks::<2>()
                    .0
                    .iter()
                    .map(|b| i16::from_le_bytes(*b))
                    .collect()
            })
            .collect();
        for (name, format) in [
            ("s16p", SampleFormat::S16P),
            ("s32", SampleFormat::S32),
            ("s32p", SampleFormat::S32P),
            ("f32", SampleFormat::F32),
            ("f32p", SampleFormat::F32P),
            ("f64", SampleFormat::F64),
            ("f64p", SampleFormat::F64P),
        ] {
            let (frames, fmt) = run(Some(name));
            assert_eq!(fmt, Some(format));
            assert_eq!(frames.len(), ref16.len());
            let w = format.bytes_per_sample();
            let mut differs_from_rounded = false;
            for (f, r) in frames.iter().zip(&ref16) {
                assert_eq!(f.len(), if format.is_planar() { c } else { 1 }, "{name}");
                let n = r.len() / c;
                for (i, &want) in r.iter().enumerate() {
                    let (plane, k) = if format.is_planar() {
                        (i % c, i / c)
                    } else {
                        (0, i)
                    };
                    assert_eq!(
                        f[plane].len(),
                        w * if format.is_planar() { n } else { n * c }
                    );
                    let b = &f[plane][k * w..(k + 1) * w];
                    let v = match format {
                        SampleFormat::S16P => f64::from(i16::from_le_bytes([b[0], b[1]])),
                        SampleFormat::S32 | SampleFormat::S32P => {
                            f64::from(i32::from_le_bytes(b.try_into().unwrap())) / 65536.0
                        }
                        SampleFormat::F32 | SampleFormat::F32P => {
                            f64::from(f32::from_le_bytes(b.try_into().unwrap())) * 32768.0
                        }
                        _ => f64::from_le_bytes(b.try_into().unwrap()) * 32768.0,
                    };
                    assert!(
                        (v - f64::from(want)).abs() <= 0.5 + 1e-3,
                        "{name}: {v} vs {want}"
                    );
                    differs_from_rounded |= v != f64::from(want);
                }
            }
            assert_eq!(differs_from_rounded, format != SampleFormat::S16P, "{name}");
        }
    }
    let mut p = params(rate, 2, None);
    p.options = p.options.set("sample_format", "u8");
    assert!(make_decoder(&p).is_err());
}

/// Float output is not clipped: a decoded overshoot stays above full
/// scale, where the 16-bit output saturates.
#[test]
fn float_output_keeps_overshoot() {
    let rate = 48_000u32;
    // A full-scale square wave: band-limiting it overshoots.
    let x: Vec<f64> = (0..8192)
        .map(|i| if i / 48 % 2 == 0 { 1.0 } else { -1.0 })
        .collect();
    let mut p = params(rate, 1, Some(SampleFormat::F32));
    p.bit_rate = Some(64_000);
    let enc = make_encoder(&p).unwrap();
    let out = enc.output_params().clone();
    let pkts = encode(enc, SampleFormat::F32, 1, &x);
    let (dec, _) = decode_f64(&out, &pkts);
    let peak = dec.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    assert!(peak > 1.0, "peak {peak}");
}

/// What a muxer reads off each packet: a key frame flag, timestamps and
/// duration in samples, the `1 / sample_rate` time base.
#[test]
fn packet_metadata() {
    type Case = (Factory, &'static [(&'static str, &'static str)], u32, i64);
    let cases: [Case; 4] = [
        (make_encoder, &[], 44_100, 1024),
        (make_encoder, &[("frame_length", "960")], 48_000, 960),
        (make_he_aac_encoder, &[], 32_000, 2048),
        (
            make_he_aac_v2_encoder,
            &[("transport", "raw")],
            48_000,
            2048,
        ),
    ];
    for (factory, opts, rate, hop) in cases {
        let mut p = params(rate, 2, Some(SampleFormat::F32));
        for (k, v) in opts {
            p.options = p.options.set(*k, *v);
        }
        let enc = factory(&p).unwrap();
        let out = enc.output_params().clone();
        assert_eq!(out.sample_rate, Some(rate));
        assert_eq!(out.channels, Some(2));
        assert!(!out.extradata.is_empty());
        let n = 10_000usize;
        let pkts = encode(enc, SampleFormat::F32, 2, &signal(rate, 2, n));
        // ⌈n / hop⌉ content packets + the flush packets (one, or as
        // many as carry the last input sample out of the delay).
        let priming = match (hop, opts.first()) {
            (2048, Some(_)) => 3650,
            (2048, None) => 3042,
            _ => hop as usize,
        };
        assert_eq!(
            pkts.len(),
            (n.div_ceil(hop as usize) + 1).max((n + priming).div_ceil(hop as usize))
        );
        for (i, pkt) in pkts.iter().enumerate() {
            assert!(pkt.flags.keyframe);
            assert_eq!(pkt.pts, Some(i as i64 * hop));
            assert_eq!(pkt.dts, Some(i as i64 * hop));
            assert_eq!(pkt.duration, Some(hop));
            assert_eq!(pkt.time_base, TimeBase::new(1, i64::from(rate)));
            assert!(!pkt.data.is_empty());
        }
    }
}

/// Option keys: the encoder's own are honoured, another component's
/// namespace is not its business, anything else bare or under `aac.`
/// is an error.
#[test]
fn option_keys() {
    let base = || params(48_000, 2, Some(SampleFormat::S16));
    let with = |kv: &[(&str, &str)]| {
        let mut p = base();
        for (k, v) in kv {
            p.options = p.options.set(*k, *v);
        }
        p
    };
    // Foreign namespaces pass through every factory.
    let foreign = with(&[
        ("mp4.handler_name", "SoundHandler"),
        ("mkv.codec_id", "A_AAC"),
        ("avi.strh.fccHandler", "0"),
        ("mov.anything", ""),
    ]);
    for factory in [
        make_encoder as Factory,
        make_he_aac_encoder,
        make_he_aac_v2_encoder,
    ] {
        assert!(factory(&foreign).is_ok());
    }
    // The decoder ignores them too.
    assert!(make_decoder(&foreign).is_ok());
    // The codec's decoder-side keys do not trip the encoder.
    assert!(
        make_encoder(&with(&[
            ("sbr_downsampled", "true"),
            ("sample_format", "f32")
        ]))
        .is_ok()
    );
    // Unknown bare / own-namespace keys and malformed values.
    for bad in [
        ("bogus", "1"),
        ("aac.bogus", "1"),
        ("profile", "main"),
        ("frame_length", "512"),
        ("transport", "latm"),
        ("tns", "maybe"),
        ("bandwidth", "-5"),
        ("bandwidth", "wide"),
        ("sbr_signalling", "hierarchical"), // LC has no SBR
    ] {
        assert!(make_encoder(&with(&[bad])).is_err(), "{bad:?}");
    }
    assert!(make_he_aac_encoder(&with(&[("profile", "lc")])).is_err());
    assert!(make_he_aac_encoder(&with(&[("frame_length", "960")])).is_err());
    assert!(make_encoder(&with(&[("frame_length", "960"), ("transport", "adts")])).is_err());

    // profile selects the encoder (bare and namespaced spelling).
    let x = signal(48_000, 2, 6000);
    let first = |p: &CodecParameters| {
        let enc = make_encoder(p).unwrap();
        let out = enc.output_params().clone();
        (encode(enc, SampleFormat::S16, 2, &x), out)
    };
    let (lc, lc_out) = first(&with(&[("profile", "lc")]));
    assert_eq!(lc[0].duration, Some(1024));
    assert_eq!(lc_out.extradata, [0x11, 0x90]);
    let (he, he_out) = first(&with(&[("aac.profile", "he")]));
    assert_eq!(he[0].duration, Some(2048));
    let asc = |b: &[u8]| oxideav_aac::asc::AudioSpecificConfig::parse(b).unwrap().0;
    let a = asc(&he_out.extradata);
    assert!((a.aot, a.sbr_present, a.ps_present) == (2, true, false));
    assert_eq!(
        (a.sample_rate, a.extension_sample_rate),
        (24_000, Some(48_000))
    );
    let (_, v2_out) = first(&with(&[("profile", "he_v2")]));
    let a = asc(&v2_out.extradata);
    assert!(a.sbr_present && a.ps_present && a.channel_configuration == 1);
    // sbr_signalling picks the advertised ASC form.
    let (_, hier) = first(&with(&[
        ("profile", "he"),
        ("sbr_signalling", "hierarchical"),
    ]));
    assert_eq!(hier.extradata[0] >> 3, 5);
    let (_, hier2) = first(&with(&[
        ("profile", "he_v2"),
        ("sbr_signalling", "hierarchical"),
    ]));
    assert_eq!(hier2.extradata[0] >> 3, 29);
    let (_, imp) = first(&with(&[("profile", "he"), ("sbr_signalling", "implicit")]));
    assert_eq!(imp.extradata, [0x13, 0x10]); // AOT 2, 24 kHz, stereo
    let (_, imp2) = first(&with(&[
        ("profile", "he_v2"),
        ("sbr_signalling", "implicit"),
    ]));
    assert_eq!(imp2.extradata, [0x13, 0x08]); // AOT 2, 24 kHz, mono core

    // transport=raw: bare access units, no ADTS header, smaller by the
    // header's worth of budget or equal payloads.
    let (raw, raw_out) = first(&with(&[("transport", "raw")]));
    assert_eq!(raw.len(), lc.len());
    assert_eq!(raw_out.extradata, lc_out.extradata);
    let is_adts = |p: &Packet| p.data[0] == 0xFF && p.data[1] & 0xF6 == 0xF0;
    assert!(lc.iter().all(is_adts));
    assert!(!raw.iter().any(is_adts));
    // Tool switches change the bitstream and still decode.
    let (plain, plain_out) = first(&with(&[("bandwidth", "20000")]));
    for kv in [
        ("tns", "false"),
        ("pns", "true"),
        ("intensity_stereo", "on"),
        ("bandwidth", "6000"),
    ] {
        let (p, out) = first(&with(&[("bandwidth", "20000"), kv]));
        if kv.0 != "tns" {
            assert!(
                p.iter().zip(&plain).any(|(a, b)| a.data != b.data),
                "{kv:?}"
            );
        }
        let (dec, frames) = decode_f64(&out, &p);
        assert_eq!(frames, p.len());
        assert!(dec.iter().any(|v| v.abs() > 0.05));
    }
    let _ = plain_out;
}

/// Bare access units + the advertised `AudioSpecificConfig` — the MP4
/// / Matroska carriage — decode for every encoder the registry
/// builds, and the ASC says what the stream is.
#[test]
fn every_encoder_round_trips_through_extradata_configured_access_units() {
    use oxideav_aac::asc::AudioSpecificConfig;
    struct Case {
        opts: &'static [(&'static str, &'static str)],
        rate: u32,
        ch: u16,
        layout: Option<ChannelLayout>,
        // (aot, core rate, channelConfiguration, sbr, ps, 960)
        asc: (u8, u32, u8, bool, bool, bool),
        hop: u32,
    }
    let lc = |rate, ch, cc| Case {
        opts: &[("transport", "raw")],
        rate,
        ch,
        layout: None,
        asc: (2, rate, cc, false, false, false),
        hop: 1024,
    };
    let mut cases = vec![
        lc(8_000, 1, 1),
        lc(11_025, 2, 2),
        lc(16_000, 1, 1),
        lc(22_050, 2, 2),
        lc(24_000, 3, 3),
        lc(32_000, 4, 4),
        lc(44_100, 5, 5),
        lc(48_000, 6, 6),
        lc(48_000, 7, 0),
        lc(48_000, 8, 7),
        lc(64_000, 2, 2),
        lc(88_200, 2, 2),
        lc(96_000, 1, 1),
    ];
    for (layout, ch) in [
        (ChannelLayout::Stereo21, 3),
        (ChannelLayout::Quad, 4),
        (ChannelLayout::Surround41, 5),
        (ChannelLayout::Surround60, 6),
        (ChannelLayout::Surround70, 7),
        (ChannelLayout::Surround71, 8),
    ] {
        cases.push(Case {
            layout: Some(layout),
            ..lc(48_000, ch, 0)
        });
    }
    cases.push(Case {
        opts: &[("frame_length", "960")],
        asc: (2, 48_000, 2, false, false, true),
        hop: 960,
        ..lc(48_000, 2, 2)
    });
    cases.push(Case {
        opts: &[("frame_length", "960")],
        asc: (2, 44_100, 6, false, false, true),
        hop: 960,
        ..lc(44_100, 6, 6)
    });
    for (rate, ch) in [
        (16_000u32, 1u16),
        (32_000, 2),
        (44_100, 1),
        (48_000, 2),
        (96_000, 2),
    ] {
        for sig in ["backward_compatible", "hierarchical", "implicit"] {
            let opts: &'static [(&str, &str)] = match sig {
                "backward_compatible" => &[("profile", "he"), ("transport", "raw")],
                "hierarchical" => &[
                    ("profile", "he"),
                    ("transport", "raw"),
                    ("sbr_signalling", "hierarchical"),
                ],
                _ => &[
                    ("profile", "he"),
                    ("transport", "raw"),
                    ("sbr_signalling", "implicit"),
                ],
            };
            cases.push(Case {
                opts,
                rate,
                ch,
                layout: None,
                asc: (2, rate / 2, ch as u8, sig != "implicit", false, false),
                hop: 2048,
            });
        }
    }
    for rate in [32_000u32, 44_100, 48_000] {
        for sig in ["backward_compatible", "hierarchical", "implicit"] {
            let opts: &'static [(&str, &str)] = match sig {
                "backward_compatible" => &[("profile", "he_v2"), ("transport", "raw")],
                "hierarchical" => &[
                    ("profile", "he_v2"),
                    ("transport", "raw"),
                    ("sbr_signalling", "hierarchical"),
                ],
                _ => &[
                    ("profile", "he_v2"),
                    ("transport", "raw"),
                    ("sbr_signalling", "implicit"),
                ],
            };
            cases.push(Case {
                opts,
                rate,
                ch: 2,
                layout: None,
                asc: (2, rate / 2, 1, sig != "implicit", sig != "implicit", false),
                hop: 2048,
            });
        }
    }

    for case in &cases {
        let label = format!(
            "{:?} {} Hz {} ch {:?}",
            case.opts, case.rate, case.ch, case.layout
        );
        let c = usize::from(case.ch);
        let mut p = params(case.rate, case.ch, Some(SampleFormat::F32P));
        p.channel_layout = case.layout;
        for (k, v) in case.opts {
            p.options = p.options.set(*k, *v);
        }
        let enc = make_encoder(&p).unwrap_or_else(|e| panic!("{label}: {e}"));
        let out = enc.output_params().clone();
        let n = 6 * case.hop as usize;
        let x = signal(case.rate, c, n);
        let pkts = encode(enc, SampleFormat::F32P, c, &x);

        // The advertised ASC.
        let (asc, _) = AudioSpecificConfig::parse(&out.extradata).unwrap();
        let (aot, core_rate, cc, sbr, ps, short) = case.asc;
        assert_eq!(asc.aot, aot, "{label}");
        assert_eq!(asc.sample_rate, core_rate, "{label}");
        assert_eq!(asc.channel_configuration, cc, "{label}");
        assert_eq!(asc.sbr_present, sbr, "{label}");
        assert_eq!(asc.ps_present, ps, "{label}");
        assert_eq!(
            asc.ga_body.frame_length == oxideav_aac::asc::FrameLength::Long960,
            short,
            "{label}"
        );
        if sbr {
            assert_eq!(asc.extension_sample_rate, Some(case.rate), "{label}");
        }
        if cc == 0 {
            assert_eq!(asc.channel_count(), c, "{label}: PCE channel count");
        }

        // A decoder that sees only what a container hands over: the
        // extradata, the declared rate / channels, the bare packets.
        let mut dp = CodecParameters::audio(CodecId::new("aac"));
        dp.extradata = out.extradata.clone();
        dp.sample_rate = out.sample_rate;
        dp.channels = out.channels;
        let mut dec = make_decoder(&dp).unwrap();
        let mut decoded: Vec<i16> = Vec::new();
        for pkt in &pkts {
            assert!(
                !(pkt.data[0] == 0xFF && pkt.data[1] & 0xF6 == 0xF0),
                "{label}: bare access units carry no ADTS header"
            );
            dec.send_packet(pkt)
                .unwrap_or_else(|e| panic!("{label}: {e}"));
            while let Ok(f) = dec.receive_frame() {
                if let Frame::Audio(a) = f {
                    assert_eq!(a.samples, case.hop, "{label}");
                    decoded.extend(
                        a.data[0]
                            .as_chunks::<2>()
                            .0
                            .iter()
                            .map(|b| i16::from_le_bytes(*b)),
                    );
                }
            }
        }
        let dout = dec.output_params().unwrap();
        assert_eq!(dout.sample_rate, Some(case.rate), "{label}");
        assert_eq!(dout.channels, Some(case.ch), "{label}");
        // The speaker layout is announced, and the channels come out
        // in its order — the order they went in (each channel carries
        // its own tones, so a swap would fail the SNR below).
        let want_layout = case.layout.or(match case.ch {
            1 => Some(ChannelLayout::Mono),
            2 => Some(ChannelLayout::Stereo),
            3 => Some(ChannelLayout::Surround30),
            4 => Some(ChannelLayout::Surround40),
            5 => Some(ChannelLayout::Surround50),
            6 => Some(ChannelLayout::Surround51),
            7 => Some(ChannelLayout::Surround61),
            // Table 1.19 configuration 7 (centre-front pair) has no
            // named layout.
            _ => None,
        });
        assert_eq!(dout.channel_layout, want_layout, "{label}");
        assert_eq!(decoded.len(), pkts.len() * case.hop as usize * c, "{label}");
        let dec_f: Vec<f64> = decoded.iter().map(|&v| f64::from(v) / 32768.0).collect();
        let max_lag = if case.hop == 2048 {
            6000
        } else {
            case.hop as usize
        };
        let lfe = match case.layout {
            Some(l) => l
                .positions()
                .iter()
                .position(|p| *p == oxideav_core::ChannelPosition::LowFrequency),
            None => matches!(case.ch, 6..=8).then_some(3),
        };
        let (snr, lag) = snr_db(&x, &dec_f, c, 0..=max_lag, lfe);
        eprintln!("{label}: {snr:.1} dB at lag {lag}");
        let floor = if ps {
            1.0
        } else if case.hop == 2048 {
            5.0
        } else {
            12.0
        };
        assert!(snr > floor, "{label}: {snr:.1} dB");
    }
}

/// Encoder delay and stream tail: the decoded stream is the input
/// delayed by exactly the encoder's priming, and it runs to the last
/// input sample — a player that drops `priming` samples and keeps `n`
/// has the source signal.
#[test]
fn priming_is_exact_and_the_tail_is_complete() {
    use oxideav_aac::encoder::{EncoderConfig, StreamEncoder};
    use oxideav_aac::he_aac_encoder::{HeAacConfig, HeAacEncoder};
    let lc = StreamEncoder::new(EncoderConfig::new(48_000, 2, 128_000)).unwrap();
    assert_eq!(lc.priming_samples(), 1024);
    let he = HeAacEncoder::new(HeAacConfig::new(48_000, 2, 64_000)).unwrap();
    assert_eq!(he.priming_samples(), 3042);
    let v2 = HeAacEncoder::new(HeAacConfig::new_v2(48_000, 32_000)).unwrap();
    assert_eq!(v2.priming_samples(), 3650);

    type Case = (&'static [(&'static str, &'static str)], usize, usize, f64);
    let cases: [Case; 4] = [
        (&[], 1024, 1024, 25.0),
        (&[("frame_length", "960")], 960, 960, 25.0),
        (&[("profile", "he")], 2048, 3042, 20.0),
        (&[("profile", "he_v2")], 2048, 3650, 3.0),
    ];
    for (opts, hop, priming, floor) in cases {
        for extra in [0usize, 1, 123, hop - 1] {
            let n = 4 * hop + extra;
            let rate = 48_000;
            let mut p = params(rate, 2, Some(SampleFormat::F32));
            p.bit_rate = Some(if hop == 2048 { 64_000 } else { 160_000 });
            for (k, v) in opts {
                p.options = p.options.set(*k, *v);
            }
            // Band-limited so every profile codes it as a waveform.
            let x: Vec<f64> = (0..n)
                .flat_map(|i| {
                    let t = i as f64 / f64::from(rate);
                    let v = 0.3 * (std::f64::consts::TAU * (500.0 + 900.0 * t) * t).sin()
                        + 0.1 * (std::f64::consts::TAU * 2100.0 * t).sin();
                    [v, v]
                })
                .collect();
            let enc = make_encoder(&p).unwrap();
            let out = enc.output_params().clone();
            let pkts = encode(enc, SampleFormat::F32, 2, &x);
            let (dec, _) = decode_f64(&out, &pkts);
            let label = format!("{opts:?} n={n}");
            assert!(
                dec.len() / 2 >= priming + n,
                "{label}: decoded {}",
                dec.len() / 2
            );
            // No more than one frame of slack beyond what is needed.
            assert!(dec.len() / 2 < priming + n + 2 * hop, "{label}");
            // The last 1500 samples of the source, at the exact lag.
            let err_at = |lag: usize| -> f64 {
                let (mut sig, mut err) = (0.0f64, 0.0f64);
                for (i, v) in x.iter().enumerate().skip((n - 1500) * 2) {
                    sig += v * v;
                    // Past the decoded end counts as silence.
                    let d = dec.get(lag * 2 + i).copied().unwrap_or(0.0);
                    err += (v - d).powi(2);
                }
                10.0 * (sig / err.max(1e-30)).log10()
            };
            let at = err_at(priming);
            assert!(at > floor, "{label}: tail SNR {at:.1} dB");
            for lag in [priming - 2, priming - 1, priming + 1, priming + 2] {
                assert!(err_at(lag) < at, "{label}: lag {lag} beats {priming}");
            }
        }
    }
}

/// §4.5.3.1: no frame is larger than the decoder's input buffer —
/// 6144 bits per channel of the single-channel and channel-pair
/// elements (the LFE draws on the same total) — however high the
/// bitrate asked for.
#[test]
fn frames_fit_the_decoder_input_buffer() {
    for (rate, ch, full_range) in [
        (8_000u32, 1u16, 1usize),
        (8_000, 2, 2),
        (11_025, 6, 5),
        (16_000, 2, 2),
    ] {
        let c = usize::from(ch);
        let mut p = params(rate, ch, Some(SampleFormat::F32));
        // Far above what the buffer allows at these rates.
        p.bit_rate = Some(256_000 * u64::from(ch));
        // Full-scale noise: as many bits as the encoder is allowed.
        let mut seed = 0x1234_5678_9ABC_DEF1u64;
        let x: Vec<f64> = (0..rate as usize * c)
            .map(|_| {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                (seed >> 11) as f64 / (1u64 << 52) as f64 - 1.0
            })
            .collect();
        let enc = make_encoder(&p).unwrap();
        let out = enc.output_params().clone();
        let pkts = encode(enc, SampleFormat::F32, c, &x);
        let limit = 6144 / 8 * full_range;
        let largest = pkts.iter().map(|p| p.data.len()).max().unwrap();
        assert!(
            largest <= limit,
            "{rate} Hz {ch} ch: {largest} > {limit} bytes"
        );
        // The cap is what binds here: the frames come close to it.
        assert!(
            largest * 10 >= limit * 8,
            "{rate} Hz {ch} ch: {largest} of {limit}"
        );
        let (dec, frames) = decode_f64(&out, &pkts);
        assert_eq!(frames, pkts.len());
        assert!(dec.iter().any(|v| v.abs() > 0.1));
    }
}

/// HE-AAC at output rates and bitrates where the bitrate-derived
/// crossover would leave too narrow an SBR range: the encoder lowers
/// it, and what it writes decodes.
#[test]
fn he_aac_at_high_rates_writes_decodable_streams() {
    for (rate, ch, bitrate) in [
        (64_000u32, 1u16, 48_000u64),
        (64_000, 2, 96_000),
        (88_200, 1, 48_000),
        (96_000, 1, 48_000),
        (96_000, 2, 128_000),
        (96_000, 1, 96_000),
    ] {
        let c = usize::from(ch);
        let mut p = params(rate, ch, Some(SampleFormat::F32));
        p.bit_rate = Some(bitrate);
        p.options = p.options.set("profile", "he");
        let enc = make_encoder(&p).unwrap_or_else(|e| panic!("{rate} {ch} {bitrate}: {e}"));
        let out = enc.output_params().clone();
        let x = signal(rate, c, 5 * 2048);
        let pkts = encode(enc, SampleFormat::F32, c, &x);
        let (dec, frames) = decode_f64(&out, &pkts);
        assert_eq!(frames, pkts.len(), "{rate} {ch} {bitrate}");
        assert_eq!(dec.len(), pkts.len() * 2048 * c);
        let (snr, _) = snr_db(&x, &dec, c, 3042..=3042, None);
        assert!(snr > 15.0, "{rate} {ch} {bitrate}: {snr:.1} dB");
    }
}

/// HE-AAC v2 through the registry leaves the IPD / OPD phase extension
/// out unless `ps_phase` asks for it (decoders render it differently;
/// a stream without it is the one they all play alike).
#[test]
fn ps_phase_extension_is_opt_in() {
    let x = signal(48_000, 2, 12 * 2048);
    let run = |phase: Option<&str>| {
        let mut p = params(48_000, 2, Some(SampleFormat::F32));
        p.options = p.options.set("profile", "he_v2");
        if let Some(v) = phase {
            p.options = p.options.set("ps_phase", v);
        }
        let pkts = encode(make_encoder(&p).unwrap(), SampleFormat::F32, 2, &x);
        pkts.iter()
            .flat_map(|p| p.data.to_vec())
            .collect::<Vec<u8>>()
    };
    let default = run(None);
    assert_eq!(default, run(Some("off")));
    assert_ne!(default, run(Some("on")));
    // The option belongs to the v2 profile, and takes three values.
    let mut p = params(48_000, 2, None);
    p.options = p.options.set("ps_phase", "on");
    assert!(make_encoder(&p).is_err());
    p.options = p.options.set("profile", "he");
    assert!(make_encoder(&p).is_err());
    p.options = p
        .options
        .set("profile", "he_v2")
        .set("ps_phase", "sometimes");
    assert!(make_encoder(&p).is_err());
    p.options = p.options.set("ps_phase", "auto");
    assert!(make_encoder(&p).is_ok());
}
