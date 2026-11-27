//! Command-line harness around the registry codec, for interoperability
//! measurements against other tools (the README's matrix method).
//!
//! ```text
//! aac_tool gen <kind> <rate> <channels> <samples> <out.s16le>
//! aac_tool dec [--raw] [--f32] [--opt=key=value] <in.aac|in.loas|in.aus> <out.s16le>
//! aac_tool enc <in.s16le> <rate> <channels> <out> [loas] [key=value ...]
//! aac_tool cmp <a.s16le> <b.s16le> <channels> [max_lag [perm]]
//! ```
//!
//! * `gen` writes a deterministic test signal (`sine`, `sweep`, `music`,
//!   `speech`, `noise`, `silence`, `transient`, `mix`).
//! * `dec` decodes an ADTS or LOAS file through the registry decoder,
//!   one frame per packet, and prints `rate channels samples frames
//!   errors`. `--raw` strips the ADTS headers first and configures the
//!   decoder with an `AudioSpecificConfig` built from the first header
//!   (the MP4 carriage). A frame that fails to decode is counted and
//!   replaced by silence.
//! * `enc` encodes interleaved 16-bit PCM through the registry encoder.
//!   `bitrate=`, `format=` (`s16`, `f32`, `f32p`, …) and `layout=` are
//!   the harness's own keys; every other `key=value` is an encoder
//!   option. With `loas` the packets (bare access units) are wrapped in
//!   a LOAS `AudioSyncStream`, otherwise they are written as they come
//!   (ADTS frames).
//! * A `.aus` file is the harness's container for bare access units:
//!   `[u32 asc_len][AudioSpecificConfig]([u32 len][access unit])*`,
//!   little-endian lengths. `dec` reads one by its extension; `enc`
//!   writes one with `aus`.
//! * `cmp` aligns two PCM files (lag search) and prints the lag, the RMS
//!   and peak difference in 16-bit steps, the reference RMS, both
//!   lengths, the channel pairing and the first file's RMS. With
//!   `perm`, each channel of the first file is paired with the channel
//!   of the second that fits it best (decoders order the channels of
//!   a `program_config_element()` layout differently).

use std::process::ExitCode;

use oxideav_aac::adts::AdtsHeader;
use oxideav_aac::codec_decoder::make_decoder;
use oxideav_aac::codec_encoder::make_encoder;
use oxideav_aac::latm_writer::LoasWriter;
use oxideav_core::{
    AudioFrame, ChannelLayout, CodecId, CodecParameters, Error, Frame, Packet, SampleFormat,
    TimeBase,
};

type Res<T> = Result<T, Box<dyn std::error::Error>>;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let r = match args.first().map(String::as_str) {
        Some("gen") => generate(&args[1..]),
        Some("dec") => decode(&args[1..]),
        Some("enc") => encode(&args[1..]),
        Some("cmp") => compare(&args[1..]),
        _ => Err("usage: aac_tool gen|dec|enc|cmp ... (see the source header)".into()),
    };
    match r {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("aac_tool: {e}");
            ExitCode::FAILURE
        }
    }
}

fn read_s16(path: &str) -> Res<Vec<i16>> {
    let bytes = std::fs::read(path)?;
    Ok(bytes
        .as_chunks::<2>()
        .0
        .iter()
        .map(|b| i16::from_le_bytes(*b))
        .collect())
}

fn write_s16(path: &str, pcm: &[i16]) -> Res<()> {
    let bytes: Vec<u8> = pcm.iter().flat_map(|s| s.to_le_bytes()).collect();
    std::fs::write(path, bytes)?;
    Ok(())
}

/// A small deterministic generator (xorshift), uniform in ±1.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 52) as f64 - 1.0
    }
}

fn generate(args: &[String]) -> Res<()> {
    let [kind, rate, channels, samples, out] = args else {
        return Err("gen <kind> <rate> <channels> <samples> <out>".into());
    };
    let rate: f64 = rate.parse()?;
    let channels: usize = channels.parse()?;
    let n: usize = samples.parse()?;
    let tau = std::f64::consts::TAU;
    let mut pcm = Vec::with_capacity(n * channels);
    let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
    // Two-pole resonator state per channel (speech formants).
    let mut res = vec![[0.0f64; 6]; channels];
    for i in 0..n {
        let t = i as f64 / rate;
        for (c, state) in res.iter_mut().enumerate() {
            let cf = c as f64;
            let v = match kind.as_str() {
                "silence" => 0.0,
                "sine" => 0.5 * (tau * (440.0 + 220.0 * cf) * t).sin(),
                "sweep" => {
                    let top = (rate * 0.45).min(18_000.0);
                    let dur = n as f64 / rate;
                    0.4 * (tau * (50.0 + (top - 50.0) * t / (2.0 * dur).max(1e-9)) * t + cf).sin()
                }
                "noise" => 0.98 * rng.next(),
                "music" => {
                    // Notes of a chord with decaying partials, re-struck
                    // every 0.4 s; channels detuned and delayed.
                    let beat = ((t + 0.03 * cf) / 0.4).floor();
                    let tb = (t + 0.03 * cf) - beat * 0.4;
                    let root =
                        [220.0, 261.6, 196.0, 293.7][(beat as usize) % 4] * (1.0 + 0.002 * cf);
                    let mut s = 0.0;
                    for (k, ratio) in [1.0, 1.25, 1.5, 2.0].iter().enumerate() {
                        for h in 1..=6 {
                            let f = root * ratio * h as f64;
                            if f < rate * 0.45 {
                                s += (tau * f * t + k as f64).sin() / (h as f64).powf(1.3)
                                    * (-tb * (2.0 + h as f64)).exp();
                            }
                        }
                    }
                    0.12 * s + 0.004 * rng.next()
                }
                "speech" => {
                    // Glottal pulse train (pitch glide, pauses) through
                    // three formant resonators, plus fricative noise.
                    let syll = (t / 0.25).floor() as usize;
                    let ts = t - syll as f64 * 0.25;
                    let voiced = syll % 5 != 3;
                    let pitch = 110.0 + 30.0 * (tau * 0.7 * t).sin() + 15.0 * cf;
                    let phase = (t * pitch).fract();
                    let env = (ts / 0.02).min(1.0) * ((0.25 - ts) / 0.05).clamp(0.0, 1.0);
                    let src = if syll % 5 == 4 {
                        0.0
                    } else if voiced {
                        if phase < 0.08 { 1.0 } else { -0.08 }
                    } else {
                        0.5 * rng.next()
                    };
                    let formants: [f64; 3] = [
                        [700.0, 1200.0, 2600.0],
                        [300.0, 2300.0, 3000.0],
                        [500.0, 900.0, 2400.0],
                        [4500.0, 6000.0, 7500.0],
                    ][syll % 4];
                    let mut out = 0.0;
                    for (k, f) in formants.iter().enumerate() {
                        let f = f64::min(*f, rate * 0.4);
                        let r = 0.97f64;
                        let a1 = 2.0 * r * (tau * f / rate).cos();
                        let a2 = -r * r;
                        let y = src * env + a1 * state[2 * k] + a2 * state[2 * k + 1];
                        state[2 * k + 1] = state[2 * k];
                        state[2 * k] = y;
                        out += y / (1.0 + k as f64);
                    }
                    0.03 * out
                }
                "transient" => {
                    // Sharp decaying noise bursts over a quiet tone.
                    let period = 0.31 + 0.02 * cf;
                    let tb = t - (t / period).floor() * period;
                    0.9 * rng.next() * (-tb * 400.0).exp() + 0.02 * (tau * 330.0 * t).sin()
                }
                "mix" => {
                    0.25 * (tau * (300.0 + 150.0 * cf + 400.0 * t) * t).sin()
                        + 0.15 * (tau * 1234.5 * t).sin()
                        + 0.05 * rng.next()
                }
                other => return Err(format!("unknown signal kind {other}").into()),
            };
            pcm.push((v * 32767.0).round().clamp(-32768.0, 32767.0) as i16);
        }
    }
    write_s16(out, &pcm)
}

/// Split an ADTS stream into frames (stopping at the first byte that is
/// not a complete frame).
fn adts_frames(data: &[u8]) -> Vec<(AdtsHeader, &[u8], usize)> {
    let mut out = Vec::new();
    let mut pos = 0;
    while pos + 7 <= data.len() {
        let Ok((h, off)) = AdtsHeader::parse(&data[pos..]) else {
            break;
        };
        let len = h.aac_frame_length as usize;
        if len <= off || pos + len > data.len() {
            break;
        }
        out.push((h, &data[pos..pos + len], off));
        pos += len;
    }
    out
}

fn decode(args: &[String]) -> Res<()> {
    let mut raw = false;
    let mut float = false;
    let mut rest = Vec::new();
    let mut options = Vec::new();
    for a in args {
        match a.as_str() {
            "--raw" => raw = true,
            "--f32" => float = true,
            _ if a.starts_with("--opt=") => options.push(&a[6..]),
            _ => rest.push(a.as_str()),
        }
    }
    let [input, output] = rest.as_slice() else {
        return Err("dec [--raw] [--f32] <in> <out>".into());
    };
    let data = std::fs::read(input)?;
    let mut params = CodecParameters::audio(CodecId::new("aac"));
    if float {
        params.options = params.options.set("sample_format", "f32");
    }
    for o in options {
        let (k, v) = o.split_once('=').ok_or("--opt=key=value")?;
        params.options = params.options.set(k, v);
    }
    let is_adts = data.len() > 2 && data[0] == 0xFF && data[1] & 0xF0 == 0xF0;
    let mut packets: Vec<Vec<u8>> = Vec::new();
    if input.ends_with(".aus") {
        // [u32 asc_len][asc]([u32 len][access unit])*
        let mut records = Vec::new();
        let mut pos = 0;
        while pos + 4 <= data.len() {
            let n = u32::from_le_bytes([data[pos], data[pos + 1], data[pos + 2], data[pos + 3]])
                as usize;
            pos += 4;
            if pos + n > data.len() {
                break;
            }
            records.push(data[pos..pos + n].to_vec());
            pos += n;
        }
        let mut records = records.into_iter();
        params.extradata = records.next().ok_or("empty .aus file")?;
        packets.extend(records);
    } else if is_adts {
        let frames = adts_frames(&data);
        if raw {
            let (h, _, _) = frames.first().ok_or("no ADTS frame")?;
            params.extradata = oxideav_aac::asc_writer::ga_asc(
                h.audio_object_type(),
                h.sample_rate(),
                h.channel_configuration,
            );
            // The container-declared rate is the core rate here.
            params.channels = None;
        }
        for (_, frame, off) in &frames {
            packets.push(if raw {
                frame[*off..].to_vec()
            } else {
                frame.to_vec()
            });
        }
    } else {
        // LOAS: split at sync frames (0x2B7 + 13-bit length).
        let mut pos = 0;
        while pos + 3 <= data.len() && data[pos] == 0x56 && data[pos + 1] & 0xE0 == 0xE0 {
            let len = 3 + ((usize::from(data[pos + 1] & 0x1F) << 8) | usize::from(data[pos + 2]));
            if pos + len > data.len() {
                break;
            }
            packets.push(data[pos..pos + len].to_vec());
            pos += len;
        }
    }
    let mut dec = make_decoder(&params)?;
    let mut pcm: Vec<i16> = Vec::new();
    let (mut frames, mut errors) = (0usize, 0usize);
    let mut last_len = 0usize;
    let mut first_error = None;
    for p in &packets {
        let pkt = Packet::new(0, TimeBase::new(1, 48_000), p.clone());
        if let Err(e) = dec.send_packet(&pkt) {
            errors += 1;
            first_error.get_or_insert_with(|| e.to_string());
            pcm.extend(std::iter::repeat_n(0i16, last_len));
            continue;
        }
        loop {
            match dec.receive_frame() {
                Ok(Frame::Audio(a)) => {
                    frames += 1;
                    let before = pcm.len();
                    if float {
                        pcm.extend(a.data[0].as_chunks::<4>().0.iter().map(|b| {
                            (f32::from_le_bytes(*b) * 32768.0)
                                .round()
                                .clamp(-32768.0, 32767.0) as i16
                        }));
                    } else {
                        pcm.extend(
                            a.data[0]
                                .as_chunks::<2>()
                                .0
                                .iter()
                                .map(|b| i16::from_le_bytes(*b)),
                        );
                    }
                    last_len = pcm.len() - before;
                }
                Ok(_) => {}
                Err(Error::NeedMore) | Err(Error::Eof) => break,
                Err(e) => {
                    errors += 1;
                    first_error.get_or_insert_with(|| e.to_string());
                    break;
                }
            }
        }
    }
    let out = dec.output_params().ok_or("no output params")?;
    let channels = usize::from(out.channels.unwrap_or(1)).max(1);
    write_s16(output, &pcm)?;
    println!(
        "{} {} {} {} {} {}",
        out.sample_rate.unwrap_or(0),
        channels,
        pcm.len() / channels,
        frames,
        errors,
        first_error.unwrap_or_default().replace(' ', "_")
    );
    Ok(())
}

fn encode(args: &[String]) -> Res<()> {
    if args.len() < 4 {
        return Err("enc <in.s16le> <rate> <channels> <out> [loas] [key=value ...]".into());
    }
    let pcm = read_s16(&args[0])?;
    let rate: u32 = args[1].parse()?;
    let channels: u16 = args[2].parse()?;
    let ch = usize::from(channels);
    let mut params = CodecParameters::audio(CodecId::new("aac"));
    params.sample_rate = Some(rate);
    params.channels = Some(channels);
    let mut loas = false;
    let mut aus = false;
    let mut format = SampleFormat::S16;
    for a in &args[4..] {
        if a == "loas" {
            loas = true;
            continue;
        }
        if a == "aus" {
            aus = true;
            continue;
        }
        let (k, v) = a.split_once('=').ok_or("options are key=value")?;
        match k {
            "bitrate" => params.bit_rate = Some(v.parse()?),
            "format" => {
                format = match v {
                    "s16" => SampleFormat::S16,
                    "s16p" => SampleFormat::S16P,
                    "s32" => SampleFormat::S32,
                    "f32" => SampleFormat::F32,
                    "f32p" => SampleFormat::F32P,
                    "f64" => SampleFormat::F64,
                    _ => return Err("format: s16 s16p s32 f32 f32p f64".into()),
                }
            }
            "layout" => {
                params.channel_layout = Some(match v {
                    "2.1" => ChannelLayout::Stereo21,
                    "quad" => ChannelLayout::Quad,
                    "4.1" => ChannelLayout::Surround41,
                    "6.0" => ChannelLayout::Surround60,
                    "6.1" => ChannelLayout::Surround61,
                    "7.0" => ChannelLayout::Surround70,
                    "7.1" => ChannelLayout::Surround71,
                    _ => return Err("layout: 2.1 quad 4.1 6.0 6.1 7.0 7.1".into()),
                })
            }
            _ => params.options = params.options.set(k, v),
        }
    }
    params.sample_format = Some(format);
    if loas || aus {
        params.options = params.options.set("transport", "raw");
    }
    let mut enc = make_encoder(&params)?;
    let width = format.bytes_per_sample();
    let one = |s: i16, out: &mut Vec<u8>| match format {
        SampleFormat::S16 | SampleFormat::S16P => out.extend_from_slice(&s.to_le_bytes()),
        SampleFormat::S32 => out.extend_from_slice(&(i32::from(s) << 16).to_le_bytes()),
        SampleFormat::F64 => out.extend_from_slice(&(f64::from(s) / 32768.0).to_le_bytes()),
        _ => out.extend_from_slice(&(f32::from(s) / 32768.0).to_le_bytes()),
    };
    // Feed in uneven chunks.
    let total = pcm.len() / ch;
    let (mut pos, mut step) = (0usize, 1500usize);
    while pos < total {
        let n = step.min(total - pos);
        let chunk = &pcm[pos * ch..(pos + n) * ch];
        let data = if format.is_planar() {
            (0..ch)
                .map(|c| {
                    let mut p = Vec::with_capacity(n * width);
                    for s in chunk.iter().skip(c).step_by(ch) {
                        one(*s, &mut p);
                    }
                    p
                })
                .collect()
        } else {
            let mut p = Vec::with_capacity(n * ch * width);
            for s in chunk {
                one(*s, &mut p);
            }
            vec![p]
        };
        enc.send_frame(&Frame::Audio(AudioFrame {
            samples: n as u32,
            pts: None,
            data,
        }))?;
        pos += n;
        step = step * 5 % 4000 + 111;
    }
    enc.flush()?;
    let extradata = enc.output_params().extradata.clone();
    let mut writer = if loas {
        // Find the ASC's exact bit length: the trailing zero bits of
        // the last byte are padding only for the plain forms; the
        // parser reports what it consumed.
        let (_, bits) = oxideav_aac::asc::AudioSpecificConfig::parse(&extradata)?;
        Some(LoasWriter::new(extradata.clone(), bits as u32, 8)?)
    } else {
        None
    };
    let mut out = Vec::new();
    if aus {
        out.extend_from_slice(&(extradata.len() as u32).to_le_bytes());
        out.extend_from_slice(&extradata);
    }
    let mut packets = 0usize;
    loop {
        match enc.receive_packet() {
            Ok(p) => {
                packets += 1;
                match &mut writer {
                    Some(w) => out.extend_from_slice(&w.write_frame(&p.data)?),
                    None => {
                        if aus {
                            out.extend_from_slice(&(p.data.len() as u32).to_le_bytes());
                        }
                        out.extend_from_slice(&p.data);
                    }
                }
            }
            Err(Error::Eof) => break,
            Err(e) => return Err(e.into()),
        }
    }
    std::fs::write(&args[3], &out)?;
    let hex: String = extradata.iter().map(|b| format!("{b:02x}")).collect();
    println!("{packets} {} {hex}", out.len());
    Ok(())
}

fn compare(args: &[String]) -> Res<()> {
    if args.len() < 3 {
        return Err("cmp <a.s16le> <b.s16le> <channels> [max_lag]".into());
    }
    let a = read_s16(&args[0])?;
    let b = read_s16(&args[1])?;
    let ch: usize = args[2].parse()?;
    let max_lag: i64 = args.get(3).map(|s| s.parse()).transpose()?.unwrap_or(8192);
    let (na, nb) = (a.len() / ch, b.len() / ch);
    // Lag search on channel 0 over a window in the middle of the
    // shorter file: b[i + lag] ~ a[i].
    let n = na.min(nb);
    if n == 0 {
        println!("0 nan nan 0 {na} {nb}");
        return Ok(());
    }
    let win = n.min(16_384);
    let start = (n - win) / 2;
    let perm = args.get(4).is_some_and(|s| s == "perm");
    let mut best = (f64::INFINITY, 0i64);
    // Nearest lag first, so a periodic or silent signal aligns at the
    // smallest shift that explains it. Channel 0 of `a` is matched
    // against channel 0 of `b` — or, with `perm`, against whichever
    // channel of `b` fits best.
    let candidates = if perm { ch } else { 1 };
    let lags = (0..=max_lag).flat_map(|l| if l == 0 { vec![0] } else { vec![-l, l] });
    for lag in lags {
        for k in 0..candidates {
            let mut err = 0.0f64;
            let mut cnt = 0usize;
            for i in (start..start + win).step_by(3) {
                let j = i as i64 + lag;
                if j < 0 || j as usize >= nb {
                    continue;
                }
                let d = f64::from(a[i * ch]) - f64::from(b[j as usize * ch + k]);
                err += d * d;
                cnt += 1;
            }
            if cnt * 3 >= win / 2 {
                let e = err / cnt as f64;
                if e < best.0 * 0.999 - 1e-9 {
                    best = (e, lag);
                }
            }
        }
    }
    let lag = best.1;
    // Channel `c` of `a` against channel `map[c]` of `b`: identity,
    // or (with a fifth argument `perm`) the best match per channel.
    let mut map: Vec<usize> = (0..ch).collect();
    if perm {
        for (c, slot) in map.iter_mut().enumerate() {
            let mut best_c = (f64::INFINITY, c);
            for k in 0..ch {
                let mut e = 0.0f64;
                for i in (start..start + win).step_by(3) {
                    let j = i as i64 + lag;
                    if j < 0 || j as usize >= nb {
                        continue;
                    }
                    let d = f64::from(a[i * ch + c]) - f64::from(b[j as usize * ch + k]);
                    e += d * d;
                }
                if e < best_c.0 {
                    best_c = (e, k);
                }
            }
            *slot = best_c.1;
        }
    }
    let (mut err, mut sig, mut peak, mut cnt) = (0.0f64, 0.0f64, 0i32, 0usize);
    let mut own = 0.0f64;
    for i in 0..na {
        let j = i as i64 + lag;
        if j < 0 || j as usize >= nb {
            continue;
        }
        for c in 0..ch {
            let x = i32::from(a[i * ch + c]);
            let y = i32::from(b[j as usize * ch + map[c]]);
            let d = x - y;
            err += f64::from(d) * f64::from(d);
            sig += f64::from(y) * f64::from(y);
            own += f64::from(x) * f64::from(x);
            peak = peak.max(d.abs());
            cnt += 1;
        }
    }
    let cnt = cnt.max(1) as f64;
    let map: Vec<String> = map.iter().map(usize::to_string).collect();
    println!(
        "{lag} {:.4} {peak} {:.2} {na} {nb} {} {:.2}",
        (err / cnt).sqrt(),
        (sig / cnt).sqrt(),
        map.join(","),
        (own / cnt).sqrt()
    );
    Ok(())
}
