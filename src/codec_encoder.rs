//! `oxideav_core::Encoder` wiring for the AAC LC and HE-AAC encoders.
//!
//! Adapts [`crate::encoder::StreamEncoder`] (see the `encoder` module
//! for the §4.5/§4.6 analysis chain) and
//! [`crate::he_aac_encoder::HeAacEncoder`] into the
//! framework's frame-in / packet-out [`oxideav_core::Encoder`] trait so
//! pipelines and muxers can drive AAC encoding via the registry.
//!
//! ## Trait-API adaptation
//!
//! * [`send_frame`](Encoder::send_frame) accepts [`Frame::Audio`]
//!   frames in the `sample_format` the encoder was built with
//!   (interleaved little-endian `i16` when unset), at any per-frame
//!   sample count: every [`SampleFormat`] is taken, interleaved in one
//!   plane or planar in one plane per channel. Integer formats are
//!   scaled by their full-scale value and float formats are taken as
//!   ±1.0, so 24- / 32-bit and float audio reach the §4.5/§4.6
//!   analysis chain at their own resolution. Samples buffer
//!   internally; every completed hop becomes one packet.
//! * A named `channel_layout` fixes the order of the channels in each
//!   frame ([`oxideav_core::ChannelLayout::positions`]); without one
//!   the order is the canonical interleave of [`crate::channel_map`].
//! * [`receive_packet`](Encoder::receive_packet) returns one
//!   [`Packet`] per access unit ([`Error::NeedMore`] while the buffer
//!   holds less than a hop): an ADTS frame, or with the `transport =
//!   raw` option (and always for the 960-line family) a bare access
//!   unit configured by `output_params().extradata`. `pts` / `dts`
//!   count input samples (time base `1/sample_rate`); `duration` is
//!   the hop — 1024 or 960 samples for AAC LC, 2048 output-rate
//!   samples for HE-AAC. Every packet is flagged as a key frame (each
//!   access unit decodes after the previous one's overlap).
//! * [`flush`](Encoder::flush) zero-pads the pending partial hop (if
//!   any) into a final content frame and appends as many trailing
//!   frames as it takes for a decoder to reach the last input sample:
//!   the decoded stream is the input delayed by the encoder's priming
//!   ([`StreamEncoder::priming_samples`] — one frame for AAC LC;
//!   [`HeAacEncoder::priming_samples`] — 3042 samples for HE-AAC v1,
//!   3650 for v2), so samples `priming .. priming + n` of the decode
//!   are the `n` samples that went in. Subsequent `receive_packet`
//!   calls drain the queue, then return [`Error::Eof`].
//!
//! ## HE-AAC v1 / v2 profiles
//!
//! The `profile` option (`he`, `he_v2`) selects them, and so does a
//! `params.extradata` `AudioSpecificConfig` that signals SBR
//! (hierarchical `audioObjectType = 5`, or the backward-compatible
//! `syncExtensionType 0x2b7` trailer): `sample_rate` is then the SBR
//! *output* rate (its half becomes the core rate) and the hop is 2048
//! samples. An ASC that also signals parametric stereo
//! (`audioObjectType = 29`, or the `0x548` `psPresentFlag` trailer)
//! selects HE-AAC v2: a stereo input coded as one SCE plus
//! `ps_data()`. [`make_he_aac_encoder`] and
//! [`make_he_aac_v2_encoder`] select the profiles directly. The
//! advertised extradata declares SBR / PS explicitly
//! (backward-compatible form by default; see the `sbr_signalling`
//! option of [`make_encoder`]).
//!
//! ## Registration
//!
//! [`crate::codec_decoder::register_codecs`] installs
//! [`make_encoder`] alongside the decoder under codec id `"aac"`.
//! The historical direct factory path is also re-exported as
//! [`crate::encoder::make_encoder`].

use std::collections::VecDeque;

use oxideav_core::{
    ChannelLayout, CodecId, CodecParameters, Encoder, Error, Frame, Packet, Result, SampleFormat,
    TimeBase,
};

use crate::codec_decoder::CODEC_ID_STR;
use crate::encoder::{EncoderConfig, StreamEncoder};
use crate::he_aac_encoder::{HE_FRAME_LEN, HeAacConfig, HeAacEncoder};
use crate::swb_offset::FrameFamily;

/// Default target bitrate (bits/second) when `params.bit_rate` is
/// absent: 64 kbps per channel, the conventional "good quality"
/// AAC-LC operating point.
pub const DEFAULT_BITRATE_PER_CHANNEL: u32 = 64_000;

/// Default HE-AAC target bitrate per channel (bits/second): 32 kbps —
/// the operating point the SBR tool is built for.
pub const DEFAULT_HE_BITRATE_PER_CHANNEL: u32 = 32_000;

/// Default HE-AAC v2 total bitrate (bits/second): 32 kbps for the
/// stereo pair — the mono core + SBR + PS operating point the
/// parametric stereo tool is built for.
pub const DEFAULT_HE_V2_BITRATE: u32 = 32_000;

/// Which encoder a set of parameters selects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Profile {
    Lc,
    He,
    HeV2,
}

/// How an HE-AAC stream's SBR / PS tools are declared in the
/// advertised `AudioSpecificConfig` (§1.6.5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SbrSignalling {
    /// Backward-compatible explicit signalling: an AAC LC config with
    /// the `syncExtensionType 0x2b7` trailer.
    BackwardCompatible,
    /// Hierarchical explicit signalling: `audioObjectType` 5 / 29 up
    /// front.
    Hierarchical,
    /// Implicit signalling: a plain AAC LC config at the core rate;
    /// the decoder finds the SBR data in the fill elements.
    Implicit,
}

/// The encoder's own option keys (see [`make_encoder`]).
#[derive(Debug, Clone, Default)]
struct EncoderOptions {
    profile: Option<Profile>,
    frame_length: Option<u32>,
    raw: Option<bool>,
    sbr_signalling: Option<SbrSignalling>,
    tns: Option<bool>,
    pns: Option<bool>,
    intensity_stereo: Option<bool>,
    bandwidth: Option<f64>,
    ps_phase: Option<crate::ps_encoder::Election>,
}

impl EncoderOptions {
    /// Read the option bag. A key in another component's namespace
    /// (`mp4.*`, `mkv.*`, … — a pipeline forwards container track
    /// records to the encoder) is not ours to judge and is skipped; a
    /// bare key or an `aac.`-prefixed one must be a known option with
    /// a well-formed value. The decoder's own keys are known to the
    /// codec and skipped, so one parameter set can configure both
    /// ends of a transcode.
    fn parse(options: &oxideav_core::CodecOptions) -> Result<Self> {
        let mut out = Self::default();
        for (key, value) in options.iter() {
            let name = match key.split_once('.') {
                Some(("aac", rest)) => rest,
                Some(_) => continue,
                None => key,
            };
            let bad = || {
                Error::invalid(format!(
                    "oxideav-aac encoder: option {key}={value:?} is not valid"
                ))
            };
            let flag = || match value {
                "true" | "1" | "on" => Ok(true),
                "false" | "0" | "off" => Ok(false),
                _ => Err(bad()),
            };
            match name {
                "profile" => {
                    out.profile = Some(match value {
                        "lc" | "aac_lc" => Profile::Lc,
                        "he" | "he_aac" | "he_aac_v1" => Profile::He,
                        "he_v2" | "he_aac_v2" => Profile::HeV2,
                        _ => return Err(bad()),
                    });
                }
                "frame_length" => {
                    out.frame_length = Some(match value {
                        "1024" => 1024,
                        "960" => 960,
                        _ => return Err(bad()),
                    });
                }
                "transport" => {
                    out.raw = Some(match value {
                        "adts" => false,
                        "raw" => true,
                        _ => return Err(bad()),
                    });
                }
                "sbr_signalling" => {
                    out.sbr_signalling = Some(match value {
                        "backward_compatible" | "explicit" => SbrSignalling::BackwardCompatible,
                        "hierarchical" => SbrSignalling::Hierarchical,
                        "implicit" => SbrSignalling::Implicit,
                        _ => return Err(bad()),
                    });
                }
                "ps_phase" => {
                    out.ps_phase = Some(match value {
                        "auto" => crate::ps_encoder::Election::Auto,
                        "on" => crate::ps_encoder::Election::On,
                        "off" => crate::ps_encoder::Election::Off,
                        _ => return Err(bad()),
                    });
                }
                "tns" => out.tns = Some(flag()?),
                "pns" => out.pns = Some(flag()?),
                "intensity_stereo" => out.intensity_stereo = Some(flag()?),
                "bandwidth" => {
                    let hz: f64 = value.parse().map_err(|_| bad())?;
                    if !hz.is_finite() || hz <= 0.0 {
                        return Err(bad());
                    }
                    out.bandwidth = Some(hz);
                }
                // Decoder-side keys of this codec.
                "sbr_downsampled"
                | "sbr_low_power"
                | "sample_format"
                | "sine_before_first_block" => {}
                _ => {
                    return Err(Error::invalid(format!(
                        "oxideav-aac encoder: unknown option {key:?}"
                    )));
                }
            }
        }
        Ok(out)
    }
}

/// The input sample layout `params` asks for (interleaved `i16` when
/// unset — the historical contract).
fn pcm_input(params: &CodecParameters, channels: u16) -> Result<PcmInput> {
    let format = params.sample_format.unwrap_or(SampleFormat::S16);
    if !matches!(
        format,
        SampleFormat::U8
            | SampleFormat::U8P
            | SampleFormat::S8
            | SampleFormat::S16
            | SampleFormat::S16P
            | SampleFormat::S24
            | SampleFormat::S32
            | SampleFormat::S32P
            | SampleFormat::F32
            | SampleFormat::F32P
            | SampleFormat::F64
            | SampleFormat::F64P
    ) {
        return Err(Error::unsupported(format!(
            "oxideav-aac encoder: no input mapping for sample format {format:?}"
        )));
    }
    let mut order = [0u8; MAX_CHANNELS];
    for (i, o) in order.iter_mut().enumerate() {
        *o = i as u8;
    }
    // Frames arrive in the named layout's speaker order; the encoder
    // reads its canonical (rank) order.
    if let Some(layout) = params.channel_layout {
        let positions = layout.positions();
        if positions.len() == usize::from(channels) && positions.len() <= MAX_CHANNELS {
            let mut ranked: Vec<(usize, usize)> = positions
                .iter()
                .enumerate()
                .filter_map(|(i, &p)| crate::channel_map::canonical_rank(p).map(|r| (r, i)))
                .collect();
            if ranked.len() == positions.len() {
                ranked.sort_unstable();
                for (slot, (_, i)) in order.iter_mut().zip(ranked) {
                    *slot = i as u8;
                }
            }
        }
    }
    Ok(PcmInput {
        format,
        channels: usize::from(channels),
        order,
    })
}

/// Build a boxed AAC [`Encoder`] from `params`.
///
/// Honoured parameters:
///
/// * `sample_rate` (default 44 100) — must be an ISO/IEC 14496-3
///   Table 1.18 rate with a §4.5.4 long-window band table
///   (96 000 … 8 000 Hz).
/// * `channels` (default 2) — any count with a Table 1.19 default
///   `channelConfiguration`: 1, 2, 3, 4, 5, 6 (5.1) or 8 (7.1);
///   input interleaved in the canonical [`crate::channel_map`]
///   order the decoder emits. 7 channels default to the core 6.1
///   layout through a PCE.
/// * `channel_layout` — a named [`oxideav_core::ChannelLayout`]
///   whose speaker set is not a Table 1.19 default (2.1, quad, 4.1,
///   6.x, 7.0, side+back 7.1, …) selects the PCE-described
///   (`channelConfiguration = 0`) encoder
///   ([`StreamEncoder::with_layout`]); a default set keeps its
///   Table 1.19 configuration. `DiscreteN` carries no speakers and
///   falls back to the count rule.
/// * `bit_rate` (default 64 kbps × channels) — the rate-loop target.
/// * `sample_format` (default [`SampleFormat::S16`]) — the layout of
///   the [`Frame::Audio`] planes fed to
///   [`send_frame`](Encoder::send_frame); every
///   [`SampleFormat`] is accepted. Interleaved formats arrive in one
///   plane, planar ones (`S16P`, `S32P`, `F32P`, `F64P`, `U8P`) in
///   one plane per channel. Float samples are normalised to ±1.0 and
///   reach the analysis filterbank without being rounded to 16 bits;
///   24- and 32-bit integers keep their full resolution the same way.
///   A NaN is coded as silence and values beyond full scale clip to
///   it.
/// * `extradata` — an `AudioSpecificConfig` selecting the profile
///   (see the module documentation).
///
/// Options (`params.options`; bare or `aac.`-prefixed, unknown ones
/// are an error, keys in another namespace such as `mp4.*` are
/// ignored):
///
/// | key | values | meaning |
/// |-----|--------|---------|
/// | `profile` | `lc` (default), `he`, `he_v2` | AAC LC, HE-AAC v1 (SBR), HE-AAC v2 (SBR + PS) |
/// | `frame_length` | `1024` (default), `960` | §4.5.1.1 frame length (AAC LC; 960 implies `transport=raw`) |
/// | `transport` | `adts` (default), `raw` | packets are ADTS frames, or bare access units configured by `output_params().extradata` (MP4 / Matroska carriage) |
/// | `sbr_signalling` | `backward_compatible` (default), `hierarchical`, `implicit` | how the advertised ASC of an HE-AAC stream declares SBR / PS (§1.6.5) |
/// | `tns` | bool (default `true`) | §4.6.9 temporal noise shaping |
/// | `pns` | bool (default `false`) | §4.6.13 perceptual noise substitution |
/// | `intensity_stereo` | bool (default `false`) | §4.6.8.2 intensity stereo |
/// | `bandwidth` | Hz | coded bandwidth of the AAC LC encoder (default from the bitrate) |
/// | `ps_phase` | `off` (default), `auto`, `on` | HE-AAC v2: whether the IPD / OPD phase parameters (`ps_extension()`) may be sent — `auto` elects them per header from the signal. Off by default: decoders render them differently (a baseline parametric stereo decoder ignores them), so a stream without them is the one every decoder plays alike |
///
/// Anything unsupported surfaces as [`Error::Unsupported`] /
/// [`Error::invalid`] at construction time, per the registry's
/// init-time-fallback contract.
pub fn make_encoder(params: &CodecParameters) -> Result<Box<dyn Encoder>> {
    let options = EncoderOptions::parse(&params.options)?;
    let mut frame_family = FrameFamily::Lc1024;
    let mut params = std::borrow::Cow::Borrowed(params);
    let mut profile = options.profile;
    // An SBR-signalling AudioSpecificConfig in extradata selects the
    // HE-AAC profiles.
    if !params.extradata.is_empty() {
        let asc = crate::asc::AudioSpecificConfig::parse_bits_bounded(
            &mut oxideav_core::bits::BitReader::new(&params.extradata),
            0,
            params.extradata.len() as u64 * 8,
        )
        .map_err(|e| Error::invalid(format!("oxideav-aac encoder extradata ASC: {e}")))?;
        let probe_sbr = asc
            .trailing_sbr_probe
            .as_ref()
            .is_some_and(|p| p.sbr_present_flag);
        let probe_ps = asc
            .trailing_sbr_probe
            .as_ref()
            .is_some_and(|p| p.ps_present_flag == Some(true));
        if asc.sbr_present || probe_sbr {
            let out_rate = asc
                .extension_sample_rate
                .or_else(|| {
                    asc.trailing_sbr_probe
                        .as_ref()
                        .and_then(|p| p.extension_sample_rate)
                })
                .unwrap_or(asc.sample_rate * 2);
            if params.sample_rate.is_some_and(|r| r != out_rate) {
                return Err(Error::invalid(
                    "oxideav-aac encoder: extradata ASC extension rate disagrees \
                     with params.sample_rate",
                ));
            }
            let ps = asc.ps_present || probe_ps;
            let from_asc = if ps { Profile::HeV2 } else { Profile::He };
            if profile.is_some_and(|p| p != from_asc) {
                return Err(Error::invalid(
                    "oxideav-aac encoder: profile option disagrees with the extradata ASC",
                ));
            }
            profile = Some(from_asc);
            let p = params.to_mut();
            p.sample_rate = Some(out_rate);
            if p.channels.is_none() {
                // HE-AAC v2: the ASC's channelConfiguration (1) is the
                // core; the input is stereo.
                p.channels = Some(if ps {
                    2
                } else {
                    asc.channel_configuration.max(1).into()
                });
            }
        } else {
            // A plain AAC ASC: the LC encoder, under the ASC's
            // §4.5.1.1 frame-length family (frameLengthFlag).
            frame_family = asc.ga_body.frame_length.family(asc.aot);
        }
    }
    match profile {
        Some(Profile::He) => return build_he(&params, &options, false),
        Some(Profile::HeV2) => return build_he(&params, &options, true),
        Some(Profile::Lc) | None => {}
    }
    let params: &CodecParameters = &params;
    match options.frame_length {
        Some(960) => frame_family = FrameFamily::Lc960,
        Some(_) if frame_family != FrameFamily::Lc1024 => {
            return Err(Error::invalid(
                "oxideav-aac encoder: frame_length option disagrees with the extradata ASC",
            ));
        }
        _ => {}
    }
    if options.sbr_signalling.is_some() || options.ps_phase.is_some() {
        return Err(Error::invalid(
            "oxideav-aac encoder: sbr_signalling / ps_phase apply to the HE-AAC profiles",
        ));
    }
    let sample_rate = params.sample_rate.unwrap_or(44_100);
    let channels = params.channels.unwrap_or(2);
    // A named non-default speaker set (or the 7-channel count with no
    // Table 1.19 default) goes through a PCE-described layout.
    let positions: Option<Vec<oxideav_core::ChannelPosition>> = match params.channel_layout {
        Some(l) if !l.positions().is_empty() => {
            if usize::from(channels) != l.positions().len() {
                return Err(Error::invalid(
                    "oxideav-aac encoder: channel_layout disagrees with channels",
                ));
            }
            (!is_default_speaker_set(l.positions())).then(|| l.positions_owned())
        }
        _ if channels == 7 => Some(ChannelLayout::Surround61.positions_owned()),
        _ => None,
    };
    if positions.is_none() && !(1..=6).contains(&channels) && channels != 8 {
        return Err(Error::unsupported(
            "oxideav-aac encoder supports the Table 1.19 default channel \
             configurations (1-6, 8 channels) or a named channel_layout",
        ));
    }
    let bitrate = params
        .bit_rate
        .map(|b| b.min(u64::from(u32::MAX)) as u32)
        .unwrap_or(DEFAULT_BITRATE_PER_CHANNEL * u32::from(channels));
    let config = EncoderConfig::new(sample_rate, channels as u8, bitrate);
    let mut stream = match &positions {
        Some(p) => StreamEncoder::with_layout(config, p),
        None => StreamEncoder::new(config),
    }
    .map_err(|e| Error::invalid(format!("oxideav-aac encoder config: {e}")))?;
    if frame_family != FrameFamily::Lc1024 {
        stream
            .set_frame_family(frame_family)
            .map_err(|e| Error::unsupported(format!("oxideav-aac encoder frame length: {e}")))?;
    }
    // The 960-line family has no ADTS signalling: bare access units.
    let raw = frame_family != FrameFamily::Lc1024;
    if options.raw == Some(false) && raw {
        return Err(Error::unsupported(
            "oxideav-aac encoder: ADTS cannot signal the 960-line frame length",
        ));
    }
    stream.set_raw(raw || options.raw == Some(true));
    if let Some(on) = options.tns {
        stream.set_tns(on);
    }
    if let Some(on) = options.pns {
        stream.set_pns(on);
    }
    if let Some(on) = options.intensity_stereo {
        stream.set_intensity_stereo(on);
    }
    if let Some(hz) = options.bandwidth {
        stream.set_bandwidth(Some(hz));
    }

    let input = pcm_input(params, channels)?;
    let mut out_params = CodecParameters::audio(CodecId::new(CODEC_ID_STR));
    out_params.sample_rate = Some(sample_rate);
    out_params.channels = Some(channels);
    out_params.sample_format = Some(input.format);
    out_params.bit_rate = Some(u64::from(bitrate));
    // The out-of-band AudioSpecificConfig (§1.6.2.1) every
    // non-ADTS carrier needs up front: the MP4 `esds`
    // DecoderSpecificInfo, the Matroska `CodecPrivate`.
    out_params.extradata = stream
        .audio_specific_config()
        .map_err(|e| Error::invalid(format!("oxideav-aac encoder ASC: {e}")))?;
    // Advertise the speaker set: the caller's named layout, or the
    // 6.1 default a bare 7-channel count was mapped onto.
    out_params.channel_layout = params
        .channel_layout
        .or_else(|| (channels == 7 && positions.is_some()).then_some(ChannelLayout::Surround61));

    let hop = stream.frame_len();
    let priming = stream.priming_samples();
    Ok(Box::new(PacketEncoder {
        priming,
        codec_id: CodecId::new(CODEC_ID_STR),
        out_params,
        core: Core::Lc(Box::new(stream)),
        time_base: TimeBase::new(1, i64::from(sample_rate)),
        input,
        hop,
        pending: Vec::new(),
        packets: VecDeque::new(),
        samples_emitted: 0,
        samples_in: 0,
        flushed: false,
    }))
}

/// Whether a speaker set is one of the Table 1.19 default
/// configurations this crate encodes with a plain
/// `channelConfiguration` (1–6 and the 7.1 value 7).
fn is_default_speaker_set(positions: &[oxideav_core::ChannelPosition]) -> bool {
    use oxideav_core::ChannelPosition::*;
    let defaults: [&[oxideav_core::ChannelPosition]; 7] = [
        &[FrontCenter],
        &[FrontLeft, FrontRight],
        &[FrontLeft, FrontRight, FrontCenter],
        &[FrontLeft, FrontRight, FrontCenter, BackCenter],
        &[FrontLeft, FrontRight, FrontCenter, SideLeft, SideRight],
        &[
            FrontLeft,
            FrontRight,
            FrontCenter,
            LowFrequency,
            SideLeft,
            SideRight,
        ],
        &[
            FrontLeft,
            FrontRight,
            FrontCenter,
            LowFrequency,
            FrontLeftOfCenter,
            FrontRightOfCenter,
            SideLeft,
            SideRight,
        ],
    ];
    defaults
        .iter()
        .any(|d| d.len() == positions.len() && d.iter().all(|p| positions.contains(p)))
}

/// Build a boxed HE-AAC v1 [`Encoder`]: AAC-LC core at half rate plus
/// the SBR tool, emitting implicit-SBR ADTS packets.
///
/// Honoured parameters:
///
/// * `sample_rate` (default 44 100) — the SBR **output** rate; its
///   half must be a Table 1.18 ADTS rate (so 16 000 … 96 000 Hz).
/// * `channels` (default 2) — 1 (SCE) or 2 (CPE).
/// * `bit_rate` (default 32 kbps × channels) — the total target; the
///   SBR side info is charged inside it.
/// * `sample_format` and the `transport` / `sbr_signalling` / `tns` /
///   `pns` / `intensity_stereo` options — as for [`make_encoder`].
///
/// Packets carry 2048 samples of the output rate each (`duration`
/// 2048 in a `1/sample_rate` time base).
pub fn make_he_aac_encoder(params: &CodecParameters) -> Result<Box<dyn Encoder>> {
    let options = EncoderOptions::parse(&params.options)?;
    if options.profile.is_some_and(|p| p != Profile::He) {
        return Err(Error::invalid(
            "oxideav-aac HE-AAC encoder: profile option selects another encoder",
        ));
    }
    build_he(params, &options, false)
}

/// Build a boxed HE-AAC v2 [`Encoder`]: a stereo input coded as one
/// half-rate AAC-LC SCE plus the SBR tool plus the Annex 8.A
/// parametric stereo tool, emitting implicit-signalling ADTS packets
/// (`channel_configuration = 1` with `EXTENSION_ID_PS` in the SBR
/// payload).
///
/// Honoured parameters:
///
/// * `sample_rate` (default 44 100) — the SBR **output** rate; its
///   half must be a Table 1.18 ADTS rate (so 16 000 … 96 000 Hz).
/// * `channels` — must be 2 (or unset).
/// * `bit_rate` (default 32 kbps) — the total target for the pair.
/// * `sample_format` and the `transport` / `sbr_signalling` / `tns` /
///   `pns` options — as for [`make_encoder`].
///
/// Packets carry 2048 stereo samples of the output rate each; the
/// advertised extradata is the backward-compatible HE-AAC v2 ASC
/// (`sbrPresentFlag` + `psPresentFlag`).
pub fn make_he_aac_v2_encoder(params: &CodecParameters) -> Result<Box<dyn Encoder>> {
    let options = EncoderOptions::parse(&params.options)?;
    if options.profile.is_some_and(|p| p != Profile::HeV2) {
        return Err(Error::invalid(
            "oxideav-aac HE-AAC v2 encoder: profile option selects another encoder",
        ));
    }
    build_he(params, &options, true)
}

/// The HE-AAC v1 (`ps == false`) / v2 (`ps == true`) encoder behind
/// [`make_he_aac_encoder`] / [`make_he_aac_v2_encoder`].
fn build_he(
    params: &CodecParameters,
    options: &EncoderOptions,
    ps: bool,
) -> Result<Box<dyn Encoder>> {
    let sample_rate = params.sample_rate.unwrap_or(44_100);
    let channels = params.channels.unwrap_or(2);
    if ps && channels != 2 {
        return Err(Error::unsupported(
            "oxideav-aac HE-AAC v2 encoder codes a stereo input",
        ));
    }
    if !(1..=2).contains(&channels) {
        return Err(Error::unsupported(
            "oxideav-aac HE-AAC encoder supports 1 or 2 channels",
        ));
    }
    if options.frame_length.is_some_and(|n| n != 1024) {
        return Err(Error::unsupported(
            "oxideav-aac HE-AAC encoder codes 1024-line core frames",
        ));
    }
    if options.bandwidth.is_some() || (ps && options.intensity_stereo.is_some()) {
        return Err(Error::invalid(
            "oxideav-aac HE-AAC encoder: option does not apply to this profile",
        ));
    }
    let default_rate = if ps {
        DEFAULT_HE_V2_BITRATE
    } else {
        DEFAULT_HE_BITRATE_PER_CHANNEL * u32::from(channels)
    };
    let bitrate = params
        .bit_rate
        .map(|b| b.min(u64::from(u32::MAX)) as u32)
        .unwrap_or(default_rate);
    if !ps && options.ps_phase.is_some() {
        return Err(Error::invalid(
            "oxideav-aac HE-AAC encoder: ps_phase applies to the HE-AAC v2 profile",
        ));
    }
    let config = if ps {
        let config = HeAacConfig::new_v2(sample_rate, bitrate);
        // The IPD / OPD phase parameters (the `ps_extension()` of
        // Annex 8.A) are left out unless asked for: see `make_encoder`.
        let phase = options.ps_phase.unwrap_or(crate::ps_encoder::Election::Off);
        config.with_ps(config.ps.with_phase(phase))
    } else {
        HeAacConfig::new(sample_rate, channels as u8, bitrate)
    };
    let mut stream = HeAacEncoder::new(config)
        .map_err(|e| Error::invalid(format!("oxideav-aac HE-AAC encoder config: {e}")))?;
    stream.set_raw(options.raw == Some(true));
    if let Some(on) = options.tns {
        stream.set_tns(on);
    }
    if let Some(on) = options.pns {
        stream.set_pns(on);
    }
    if let Some(on) = options.intensity_stereo {
        stream.set_intensity_stereo(on);
    }

    let input = pcm_input(params, channels)?;
    let mut out_params = CodecParameters::audio(CodecId::new(CODEC_ID_STR));
    out_params.sample_rate = Some(sample_rate);
    out_params.channels = Some(channels);
    out_params.sample_format = Some(input.format);
    out_params.bit_rate = Some(u64::from(bitrate));
    // The advertised ASC: explicit backward-compatible signalling
    // unless the caller asks otherwise.
    out_params.extradata = match options
        .sbr_signalling
        .unwrap_or(SbrSignalling::BackwardCompatible)
    {
        SbrSignalling::BackwardCompatible => stream.audio_specific_config(false),
        SbrSignalling::Hierarchical => stream.audio_specific_config(true),
        SbrSignalling::Implicit => crate::asc_writer::aac_lc_asc(
            stream.core_sample_rate(),
            if ps { 1 } else { channels as u8 },
        ),
    };

    let priming = stream.priming_samples();
    Ok(Box::new(PacketEncoder {
        priming,
        codec_id: CodecId::new(CODEC_ID_STR),
        out_params,
        core: Core::He(Box::new(stream)),
        time_base: TimeBase::new(1, i64::from(sample_rate)),
        input,
        hop: HE_FRAME_LEN,
        pending: Vec::new(),
        packets: VecDeque::new(),
        samples_emitted: 0,
        samples_in: 0,
        flushed: false,
    }))
}

/// How one [`SampleFormat`] lays its samples out in an
/// [`oxideav_core::AudioFrame`]: bytes per sample, planar or
/// interleaved, and the byte-to-amplitude rule.
#[derive(Debug, Clone, Copy)]
struct PcmInput {
    format: SampleFormat,
    channels: usize,
    /// Encoder channel `i` (the canonical interleave of
    /// [`crate::channel_map`]) is input channel `order[i]`; identity
    /// unless a named `channel_layout` lists its speakers in another
    /// order.
    order: [u8; MAX_CHANNELS],
}

/// Most channels a registry encoder takes (7.1).
const MAX_CHANNELS: usize = 8;

impl PcmInput {
    /// One sample at the head of `b`, normalised to ±1.0 (full scale
    /// of every integer format is its most negative code).
    fn sample(format: SampleFormat, b: &[u8]) -> f64 {
        let v = match format {
            SampleFormat::U8 | SampleFormat::U8P => (f64::from(b[0]) - 128.0) / 128.0,
            SampleFormat::S8 => f64::from(b[0] as i8) / 128.0,
            SampleFormat::S16 | SampleFormat::S16P => {
                f64::from(i16::from_le_bytes([b[0], b[1]])) / 32_768.0
            }
            SampleFormat::S24 => {
                f64::from(i32::from_le_bytes([0, b[0], b[1], b[2]]) >> 8) / 8_388_608.0
            }
            SampleFormat::S32 | SampleFormat::S32P => {
                f64::from(i32::from_le_bytes([b[0], b[1], b[2], b[3]])) / 2_147_483_648.0
            }
            SampleFormat::F32 | SampleFormat::F32P => {
                f64::from(f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
            }
            SampleFormat::F64 | SampleFormat::F64P => {
                f64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]])
            }
            // Rejected at construction (`pcm_input`).
            _ => 0.0,
        };
        // Float input is taken as it comes, except for what the
        // analysis chain cannot represent: a NaN is silence, and
        // anything beyond full scale (infinities included) clips to
        // it — the level every integer output stage saturates at.
        if v.is_nan() { 0.0 } else { v.clamp(-1.0, 1.0) }
    }

    /// Append one frame's samples to `out`, interleaved in the
    /// canonical channel order.
    fn append(&self, audio: &oxideav_core::AudioFrame, out: &mut Vec<f64>) -> Result<()> {
        let width = self.format.bytes_per_sample();
        if self.format.is_planar() {
            if audio.data.len() != self.channels {
                return Err(Error::invalid(format!(
                    "oxideav-aac encoder expects {} planes of {:?} (one per channel), got {}",
                    self.channels,
                    self.format,
                    audio.data.len()
                )));
            }
            let len = audio.data[0].len();
            if !len.is_multiple_of(width) || audio.data.iter().any(|p| p.len() != len) {
                return Err(Error::invalid(
                    "oxideav-aac encoder: planes differ in length or hold a partial sample",
                ));
            }
            let n = len / width;
            out.reserve(n * self.channels);
            for k in 0..n {
                for &src in &self.order[..self.channels] {
                    let plane = &audio.data[usize::from(src)];
                    out.push(Self::sample(self.format, &plane[k * width..]));
                }
            }
        } else {
            let plane = match audio.data.as_slice() {
                [p] => p,
                _ => {
                    return Err(Error::invalid(format!(
                        "oxideav-aac encoder expects one interleaved {:?} plane",
                        self.format
                    )));
                }
            };
            if !plane.len().is_multiple_of(width * self.channels) {
                return Err(Error::invalid(
                    "oxideav-aac encoder: plane holds a partial sample frame",
                ));
            }
            let frame = width * self.channels;
            out.reserve(plane.len() / width);
            for samples in plane.chunks_exact(frame) {
                for &src in &self.order[..self.channels] {
                    out.push(Self::sample(
                        self.format,
                        &samples[usize::from(src) * width..],
                    ));
                }
            }
        }
        Ok(())
    }
}

/// The stream encoder behind a [`PacketEncoder`].
enum Core {
    /// AAC LC (1024- or 960-line), ADTS frames or bare access units.
    Lc(Box<StreamEncoder>),
    /// HE-AAC v1 / v2.
    He(Box<HeAacEncoder>),
}

/// Frame-to-packet adaptor wrapping [`StreamEncoder`] /
/// [`HeAacEncoder`] in the framework [`Encoder`] trait.
struct PacketEncoder {
    codec_id: CodecId,
    out_params: CodecParameters,
    core: Core,
    time_base: TimeBase,
    input: PcmInput,
    /// Samples per channel per packet (1024 / 960 for LC, 2048 at the
    /// output rate for HE-AAC).
    hop: usize,
    /// Interleaved samples (normalised to ±1.0) not yet forming a
    /// whole hop.
    pending: Vec<f64>,
    /// Encoded packets awaiting `receive_packet`.
    packets: VecDeque<Packet>,
    /// Per-channel input samples consumed into emitted packets —
    /// drives `pts`.
    samples_emitted: i64,
    /// Per-channel input samples received so far.
    samples_in: u64,
    /// Decoded-stream lag behind the input, in samples per channel.
    priming: usize,
    flushed: bool,
}

impl PacketEncoder {
    fn encode_hop(&mut self, chunk: &[f64]) -> Result<Vec<u8>> {
        match &mut self.core {
            Core::Lc(s) => s.encode_frame_f64(chunk),
            Core::He(s) => s.encode_frame_f64(chunk),
        }
        .map_err(|e| Error::invalid(format!("oxideav-aac encode: {e}")))
    }

    /// Encode every complete hop sitting in `pending`.
    fn drain_hops(&mut self) -> Result<()> {
        let hop = self.hop * self.input.channels;
        let mut pos = 0;
        while self.pending.len() - pos >= hop {
            let chunk: Vec<f64> = self.pending[pos..pos + hop].to_vec();
            pos += hop;
            let bytes = self.encode_hop(&chunk)?;
            self.push_packet(bytes);
        }
        self.pending.drain(..pos);
        Ok(())
    }

    fn push_packet(&mut self, bytes: Vec<u8>) {
        let n = self.hop as i64;
        let pkt = Packet::new(0, self.time_base, bytes)
            .with_pts(self.samples_emitted)
            .with_dts(self.samples_emitted)
            .with_duration(n)
            .with_keyframe(true);
        self.samples_emitted += n;
        self.packets.push_back(pkt);
    }
}

impl Encoder for PacketEncoder {
    fn codec_id(&self) -> &CodecId {
        &self.codec_id
    }

    fn output_params(&self) -> &CodecParameters {
        &self.out_params
    }

    fn send_frame(&mut self, frame: &Frame) -> Result<()> {
        if self.flushed {
            return Err(Error::invalid("send_frame after flush"));
        }
        let audio = match frame {
            Frame::Audio(a) => a,
            // A mid-stream input shape change: the rate loop, band
            // tables and element plan are fixed at construction.
            Frame::StreamParams(_) => {
                return Err(Error::unsupported(
                    "oxideav-aac encoder cannot re-configure mid-stream",
                ));
            }
            _ => return Err(Error::invalid("oxideav-aac encoder accepts audio frames")),
        };
        let before = self.pending.len();
        self.input.append(audio, &mut self.pending)?;
        self.samples_in += ((self.pending.len() - before) / self.input.channels) as u64;
        self.drain_hops()
    }

    fn receive_packet(&mut self) -> Result<Packet> {
        if let Some(pkt) = self.packets.pop_front() {
            return Ok(pkt);
        }
        if self.flushed {
            Err(Error::Eof)
        } else {
            Err(Error::NeedMore)
        }
    }

    fn flush(&mut self) -> Result<()> {
        if self.flushed {
            return Ok(());
        }
        // Zero-pad any partial hop into a final content frame…
        if !self.pending.is_empty() {
            let chunk: Vec<f64> = std::mem::take(&mut self.pending);
            let bytes = self.encode_hop(&chunk)?;
            self.push_packet(bytes);
        }
        // …then emit the frames that carry the tail of the signal out
        // of the encoder delay: at least one, and as many as it takes
        // for the decoded stream to reach the last input sample.
        let end = self.samples_in + self.priming as u64;
        loop {
            let tail = match &mut self.core {
                Core::Lc(s) => s.finish(),
                Core::He(s) => s.finish(),
            }
            .map_err(|e| Error::invalid(format!("oxideav-aac flush: {e}")))?;
            self.push_packet(tail);
            if self.samples_emitted as u64 >= end {
                break;
            }
        }
        self.flushed = true;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::encoder::FRAME_LEN;
    use oxideav_core::AudioFrame;

    fn params(rate: u32, channels: u16, bitrate: Option<u64>) -> CodecParameters {
        let mut p = CodecParameters::audio(CodecId::new(CODEC_ID_STR));
        p.sample_rate = Some(rate);
        p.channels = Some(channels);
        p.sample_format = Some(SampleFormat::S16);
        p.bit_rate = bitrate;
        p
    }

    fn tone_frame(samples: usize, channels: usize) -> Frame {
        let mut bytes = Vec::with_capacity(samples * channels * 2);
        for i in 0..samples {
            let v = (8000.0 * (0.05 * i as f64).sin()) as i16;
            for _ in 0..channels {
                bytes.extend_from_slice(&v.to_le_bytes());
            }
        }
        Frame::Audio(AudioFrame {
            samples: samples as u32,
            pts: None,
            data: vec![bytes],
        })
    }

    #[test]
    fn encoder_builds_and_reports_output_params() {
        let enc = make_encoder(&params(44_100, 2, Some(128_000))).expect("builds");
        assert_eq!(enc.codec_id().as_str(), "aac");
        let out = enc.output_params();
        assert_eq!(out.sample_rate, Some(44_100));
        assert_eq!(out.channels, Some(2));
        assert_eq!(out.bit_rate, Some(128_000));
    }

    #[test]
    fn encoder_rejects_unsupported_shapes() {
        // 7 channels has no Table 1.19 default configuration and
        // builds as a PCE-described 6.1 layout; 6 (5.1) and 8 (7.1)
        // build on their defaults; 9 without a layout has nothing.
        assert!(make_encoder(&params(44_100, 7, None)).is_ok());
        assert!(make_encoder(&params(44_100, 9, None)).is_err());
        assert!(make_encoder(&params(44_100, 6, None)).is_ok());
        assert!(make_encoder(&params(44_100, 8, None)).is_ok());
        assert!(make_encoder(&params(44_055, 1, None)).is_err());
    }

    /// A named non-default layout (and the bare 7-channel count)
    /// selects the PCE-described encoder; a default set keeps its
    /// Table 1.19 configuration; a disagreeing count is rejected.
    #[test]
    fn channel_layout_selects_pce_layouts() {
        let stream_of = |mut enc: Box<dyn Encoder>, ch: usize| -> Vec<u8> {
            enc.send_frame(&tone_frame(2 * FRAME_LEN, ch)).unwrap();
            enc.flush().unwrap();
            let mut out = Vec::new();
            while let Ok(p) = enc.receive_packet() {
                out.extend_from_slice(&p.data);
            }
            out
        };
        let mut p = params(48_000, 7, None);
        let enc7 = make_encoder(&p).unwrap();
        assert_eq!(
            enc7.output_params().channel_layout,
            Some(ChannelLayout::Surround61)
        );
        let bytes = stream_of(enc7, 7);
        let (h, _) = crate::adts::AdtsHeader::parse(&bytes).unwrap();
        assert_eq!(h.channel_configuration, 0);
        let frames = crate::decode::StreamDecoder::new()
            .decode_all(&bytes)
            .unwrap();
        assert!(frames.iter().all(|f| f.channels == 7));

        p.channel_layout = Some(ChannelLayout::Surround71);
        p.channels = Some(8);
        let enc8 = make_encoder(&p).unwrap();
        assert_eq!(
            enc8.output_params().channel_layout,
            Some(ChannelLayout::Surround71)
        );
        let bytes = stream_of(enc8, 8);
        let (h, _) = crate::adts::AdtsHeader::parse(&bytes).unwrap();
        assert_eq!(h.channel_configuration, 0);
        // The Table 1.19 5.1 set keeps channelConfiguration 6.
        p.channel_layout = Some(ChannelLayout::Surround51);
        p.channels = Some(6);
        let bytes = stream_of(make_encoder(&p).unwrap(), 6);
        let (h, _) = crate::adts::AdtsHeader::parse(&bytes).unwrap();
        assert_eq!(h.channel_configuration, 6);
        // Count / layout disagreement.
        p.channels = Some(5);
        assert!(make_encoder(&p).is_err());
        // DiscreteN falls back to the count rule (9 → unsupported).
        let mut d = params(48_000, 9, None);
        d.channel_layout = Some(ChannelLayout::DiscreteN(9));
        assert!(make_encoder(&d).is_err());
    }

    #[test]
    fn frames_in_packets_out_with_flush() {
        let mut enc = make_encoder(&params(44_100, 1, Some(96_000))).unwrap();
        // 2.5 hops of input.
        enc.send_frame(&tone_frame(2_560, 1)).unwrap();
        // Two whole hops → two packets.
        let p0 = enc.receive_packet().unwrap();
        assert_eq!(p0.pts, Some(0));
        assert_eq!(p0.duration, Some(1024));
        assert!(p0.flags.keyframe);
        assert!(p0.data.starts_with(&[0xFF]));
        let p1 = enc.receive_packet().unwrap();
        assert_eq!(p1.pts, Some(1024));
        assert!(matches!(enc.receive_packet(), Err(Error::NeedMore)));
        // Flush: the padded half hop + the overlap-flush frame.
        enc.flush().unwrap();
        let p2 = enc.receive_packet().unwrap();
        assert_eq!(p2.pts, Some(2048));
        let p3 = enc.receive_packet().unwrap();
        assert_eq!(p3.pts, Some(3072));
        assert!(matches!(enc.receive_packet(), Err(Error::Eof)));
    }

    #[test]
    fn he_profile_via_extradata_and_direct_factory() {
        // Direct factory: output rate 44.1 kHz, mono.
        let mut p = params(44_100, 1, Some(40_000));
        let mut enc = make_he_aac_encoder(&p).unwrap();
        assert_eq!(enc.output_params().sample_rate, Some(44_100));
        // The advertised extradata is a backward-compatible HE ASC.
        let extradata = enc.output_params().extradata.clone();
        let (asc, _) = crate::asc::AudioSpecificConfig::parse(&extradata).unwrap();
        assert!(asc.trailing_sbr_probe.unwrap().sbr_present_flag);
        enc.send_frame(&tone_frame(2 * crate::he_aac_encoder::HE_FRAME_LEN, 1))
            .unwrap();
        enc.flush().unwrap();
        let mut stream_bytes = Vec::new();
        loop {
            match enc.receive_packet() {
                Ok(pkt) => {
                    assert_eq!(pkt.duration, Some(2048));
                    stream_bytes.extend_from_slice(&pkt.data);
                }
                Err(Error::Eof) => break,
                Err(e) => panic!("unexpected: {e}"),
            }
        }
        // ADTS at the half rate; decodes SBR-active at the full rate.
        let (h, _) = crate::adts::AdtsHeader::parse(&stream_bytes).unwrap();
        assert_eq!(h.sample_rate(), 22_050);
        let mut dec = crate::decode::StreamDecoder::new();
        let frames = dec.decode_all(&stream_bytes).unwrap();
        assert!(frames.iter().all(|f| f.sample_rate == 44_100));

        // The generic factory dispatches on the extradata ASC.
        p.extradata = extradata;
        let enc2 = make_encoder(&p).unwrap();
        assert_eq!(enc2.output_params().sample_rate, Some(44_100));
        // A conflicting sample_rate is rejected.
        let mut bad = p.clone();
        bad.sample_rate = Some(48_000);
        assert!(make_encoder(&bad).is_err());
        // A plain LC ASC falls through to the LC encoder.
        let mut lc = params(44_100, 1, None);
        lc.extradata = crate::asc_writer::aac_lc_asc(44_100, 1);
        assert!(make_encoder(&lc).is_ok());
        // HE rejects >2 channels and rates whose half is not an ADTS
        // core rate (16 kHz output — 8 kHz core — is the lowest valid).
        assert!(make_he_aac_encoder(&params(44_100, 3, None)).is_err());
        assert!(make_he_aac_encoder(&params(12_000, 1, None)).is_err());
        assert!(make_he_aac_encoder(&params(16_000, 1, None)).is_ok());
    }

    #[test]
    fn he_v2_profile_via_extradata_and_direct_factory() {
        let mut p = params(48_000, 2, Some(40_000));
        let mut enc = make_he_aac_v2_encoder(&p).unwrap();
        assert_eq!(enc.output_params().channels, Some(2));
        let extradata = enc.output_params().extradata.clone();
        let (asc, _) = crate::asc::AudioSpecificConfig::parse(&extradata).unwrap();
        assert!(asc.ps_present);
        assert_eq!(asc.channel_configuration, 1);
        enc.send_frame(&tone_frame(2 * crate::he_aac_encoder::HE_FRAME_LEN, 2))
            .unwrap();
        enc.flush().unwrap();
        let mut stream_bytes = Vec::new();
        loop {
            match enc.receive_packet() {
                Ok(pkt) => {
                    assert_eq!(pkt.duration, Some(2048));
                    stream_bytes.extend_from_slice(&pkt.data);
                }
                Err(Error::Eof) => break,
                Err(e) => panic!("unexpected: {e}"),
            }
        }
        let (h, _) = crate::adts::AdtsHeader::parse(&stream_bytes).unwrap();
        assert_eq!(h.sample_rate(), 24_000);
        assert_eq!(h.channel_configuration, 1);
        let mut dec = crate::decode::StreamDecoder::new();
        let frames = dec.decode_all(&stream_bytes).unwrap();
        assert!(
            frames
                .iter()
                .all(|f| f.sample_rate == 48_000 && f.channels == 2)
        );

        // The generic factory dispatches on the PS-signalling ASC
        // (both forms).
        p.extradata = extradata;
        let enc2 = make_encoder(&p).unwrap();
        assert_eq!(enc2.output_params().channels, Some(2));
        let mut hier = params(48_000, 2, None);
        hier.extradata = crate::asc_writer::he_aac_v2_asc(24_000, 48_000, true);
        assert!(make_encoder(&hier).is_ok());
        // Unset channels default to the stereo pair.
        let mut unset = params(48_000, 2, None);
        unset.channels = None;
        unset.extradata = crate::asc_writer::he_aac_v2_asc(24_000, 48_000, false);
        assert_eq!(
            make_encoder(&unset).unwrap().output_params().channels,
            Some(2)
        );
        // Mono input has nothing to pan.
        assert!(make_he_aac_v2_encoder(&params(48_000, 1, None)).is_err());
    }

    #[test]
    fn registry_round_trip_decodes_encoder_output() {
        let mut enc = make_encoder(&params(44_100, 1, Some(128_000))).unwrap();
        let n = 4 * FRAME_LEN;
        enc.send_frame(&tone_frame(n, 1)).unwrap();
        enc.flush().unwrap();
        let mut stream_bytes = Vec::new();
        loop {
            match enc.receive_packet() {
                Ok(p) => stream_bytes.extend_from_slice(&p.data),
                Err(Error::Eof) => break,
                Err(e) => panic!("unexpected: {e}"),
            }
        }

        // Feed the whole ADTS stream to the registered decoder.
        let mut dec = crate::codec_decoder::make_decoder(&params(44_100, 1, None)).unwrap();
        let pkt = Packet::new(0, TimeBase::new(1, 44_100), stream_bytes);
        dec.send_packet(&pkt).unwrap();
        let mut decoded_samples = 0usize;
        loop {
            match dec.receive_frame() {
                Ok(Frame::Audio(a)) => decoded_samples += a.samples as usize,
                Ok(_) => panic!("non-audio frame"),
                Err(_) => break,
            }
        }
        // n/1024 content frames + 1 flush frame, 1024 samples each.
        assert_eq!(decoded_samples, n + FRAME_LEN);
    }

    #[test]
    fn frame_length_flag_extradata_selects_the_960_line_core() {
        // AOT 2, 48 kHz, mono, frameLengthFlag = 1.
        let mut p = params(48_000, 1, Some(64_000));
        let mut asc = crate::asc_writer::aac_lc_asc(48_000, 1);
        asc[1] |= 0x04;
        p.extradata = asc.clone();
        let mut enc = make_encoder(&p).unwrap();
        assert_eq!(enc.output_params().extradata, asc);
        enc.send_frame(&tone_frame(3 * 960, 1)).unwrap();
        enc.flush().unwrap();
        let mut dec = crate::codec_decoder::make_decoder(&p).unwrap();
        let mut decoded = 0usize;
        let mut packets = 0;
        loop {
            match enc.receive_packet() {
                Ok(pkt) => {
                    assert_eq!(pkt.duration, Some(960));
                    // A bare access unit, not an ADTS frame.
                    assert!(!(pkt.data[0] == 0xFF && pkt.data[1] & 0xF0 == 0xF0));
                    packets += 1;
                    dec.send_packet(&pkt).unwrap();
                    while let Ok(f) = dec.receive_frame() {
                        if let Frame::Audio(a) = f {
                            assert_eq!(a.samples, 960);
                            decoded += 960;
                        }
                    }
                }
                Err(Error::Eof) => break,
                Err(e) => panic!("unexpected: {e}"),
            }
        }
        assert_eq!(packets, 4);
        assert_eq!(decoded, 4 * 960);
    }

    #[test]
    fn stream_params_event_is_unsupported() {
        let mut enc = make_encoder(&params(48_000, 1, None)).unwrap();
        let ev = Frame::StreamParams(Box::new(params(44_100, 2, None)));
        assert!(matches!(enc.send_frame(&ev), Err(Error::Unsupported(_))));
        let mut he = make_he_aac_encoder(&params(48_000, 1, None)).unwrap();
        assert!(matches!(he.send_frame(&ev), Err(Error::Unsupported(_))));
    }
}
