//! Throughput of the encoders and the decoder per object type and
//! channel layout: seconds of audio coded per second of one core.
//!
//! ```text
//! cargo bench --bench codec                 # every row
//! cargo bench --bench codec -- he_v2 dec    # rows whose name has both words
//! ```
//!
//! Each row encodes a deterministic music-like signal, then decodes
//! the stream it produced; the best of three passes is reported, with
//! a hash of the encoded stream / of the decoded PCM so a speed change
//! can be checked to leave the output alone.

use std::time::Instant;

use oxideav_aac::decode::StreamDecoder;
use oxideav_aac::encoder::{EncoderConfig, StreamEncoder};
use oxideav_aac::he_aac_encoder::{HeAacConfig, HeAacEncoder};

const SECONDS: usize = 10;

/// Decaying harmonic notes re-struck every 0.4 s over a noise floor,
/// each channel detuned and delayed.
fn music(rate: u32, channels: usize) -> Vec<i16> {
    let n = rate as usize * SECONDS;
    let mut seed = 0x9E37_79B9_7F4A_7C15u64;
    let mut out = Vec::with_capacity(n * channels);
    for i in 0..n {
        let t = i as f64 / f64::from(rate);
        for c in 0..channels {
            let cf = c as f64;
            let beat = ((t + 0.03 * cf) / 0.4).floor();
            let tb = (t + 0.03 * cf) - beat * 0.4;
            let root = [220.0, 261.6, 196.0, 293.7][(beat as usize) % 4] * (1.0 + 0.002 * cf);
            let mut s = 0.0;
            for (k, ratio) in [1.0, 1.25, 1.5, 2.0].iter().enumerate() {
                for h in 1..=6 {
                    let f = root * ratio * f64::from(h);
                    if f < f64::from(rate) * 0.45 {
                        s += (std::f64::consts::TAU * f * t + k as f64).sin()
                            / f64::from(h).powf(1.3)
                            * (-tb * (2.0 + f64::from(h))).exp();
                    }
                }
            }
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            let noise = (seed >> 11) as f64 / (1u64 << 52) as f64 - 1.0;
            let v = 0.12 * s + 0.004 * noise;
            out.push((v * 32767.0).round().clamp(-32768.0, 32767.0) as i16);
        }
    }
    out
}

/// FNV-1a over a byte stream.
fn hash(bytes: impl Iterator<Item = u8>) -> u64 {
    bytes.fold(0xcbf2_9ce4_8422_2325, |h, b| {
        (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3)
    })
}

fn best_of<T>(mut f: impl FnMut() -> T) -> (f64, T) {
    let mut best = f64::INFINITY;
    let mut last = None;
    for _ in 0..3 {
        let t = Instant::now();
        let v = f();
        best = best.min(t.elapsed().as_secs_f64());
        last = Some(v);
    }
    (best, last.expect("three passes ran"))
}

fn main() {
    let words: Vec<String> = std::env::args()
        .skip(1)
        .filter(|a| !a.starts_with('-'))
        .collect();
    let wanted = |name: &str| words.iter().all(|w| name.contains(w.as_str()));
    // (name, profile, rate, channels, bitrate)
    let rows: [(&str, u8, u32, u8, u32); 8] = [
        ("lc_mono", 0, 48_000, 1, 96_000),
        ("lc_stereo", 0, 48_000, 2, 128_000),
        ("lc_5.1", 0, 48_000, 6, 384_000),
        ("lc_stereo_low", 0, 44_100, 2, 48_000),
        ("he_mono", 1, 48_000, 1, 32_000),
        ("he_stereo", 1, 48_000, 2, 48_000),
        ("he_v2_stereo", 2, 48_000, 2, 32_000),
        ("he_v2_stereo_24k", 2, 44_100, 2, 24_000),
    ];
    println!(
        "{:<24} {:>12} {:>12}  {:>16}",
        "row", "x realtime", "ms / s", "output hash"
    );
    for (name, profile, rate, channels, bitrate) in rows {
        let enc_name = format!("{name}_enc");
        let dec_name = format!("{name}_dec");
        if !wanted(&enc_name) && !wanted(&dec_name) {
            continue;
        }
        let pcm = music(rate, usize::from(channels));
        let (enc_time, stream) = best_of(|| match profile {
            0 => StreamEncoder::new(EncoderConfig::new(rate, channels, bitrate))
                .unwrap()
                .encode_all(&pcm)
                .unwrap(),
            1 => HeAacEncoder::new(HeAacConfig::new(rate, channels, bitrate))
                .unwrap()
                .encode_all(&pcm)
                .unwrap(),
            _ => HeAacEncoder::new(HeAacConfig::new_v2(rate, bitrate))
                .unwrap()
                .encode_all(&pcm)
                .unwrap(),
        });
        let report = |name: &str, secs: f64, h: u64| {
            println!(
                "{name:<24} {:>12.1} {:>12.2}  {h:016x}",
                SECONDS as f64 / secs,
                1000.0 * secs / SECONDS as f64
            );
        };
        if wanted(&enc_name) {
            report(&enc_name, enc_time, hash(stream.iter().copied()));
        }
        if wanted(&dec_name) {
            let (dec_time, frames) = best_of(|| StreamDecoder::new().decode_all(&stream).unwrap());
            let samples: usize = frames.iter().map(|f| f.pcm.len()).sum();
            assert!(samples >= pcm.len());
            let h = hash(
                frames
                    .iter()
                    .flat_map(|f| f.pcm.iter().flat_map(|s| s.to_le_bytes())),
            );
            report(&dec_name, dec_time, h);
        }
    }
}
