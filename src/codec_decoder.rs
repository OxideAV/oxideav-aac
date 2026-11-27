//! `oxideav_core::Decoder` wiring for AAC carried in ADTS, LOAS, or as
//! bare access units configured by an out-of-band `AudioSpecificConfig`
//! (MP4 `esds`, Matroska `A_AAC` `CodecPrivate`).
//!
//! The crate's [`decode::StreamDecoder`](crate::decode::StreamDecoder)
//! already walks one ADTS frame's §4.4.2.1 `raw_data_block()` to
//! interleaved 16-bit PCM end-to-end, carrying every channel element's
//! §4.6.11 overlap-add / §4.6.7 LTP / §4.6.6 predictor state across
//! frames. This module adapts that path into the framework's packet-in /
//! frame-out [`oxideav_core::Decoder`] trait so containers (the MP4
//! `mp4a` object-type, the AVI / WAVEFORMATEX `0x00FF` raw-AAC tag, the
//! Matroska `A_AAC` CodecID, …) can route ADTS-framed AAC streams via the
//! registry.
//!
//! ## Trait-API adaptation
//!
//! The framework trait is *packet-in, frame-out*:
//!
//! * [`send_packet`](Decoder::send_packet) accepts one [`Packet`] whose
//!   `data` is one bare access unit when `extradata` carries an ASC (see
//!   [`make_decoder`]), otherwise **one or more complete ADTS frames** — each an ADTS
//!   fixed/variable header (+ optional 16-bit CRC) followed by its
//!   `aac_frame_length`-delimited `raw_data_block()`. A leading ID3v2 tag
//!   (the streaming-mux convention) is skipped. Every ADTS frame in the
//!   packet is decoded in order against the persistent
//!   [`StreamDecoder`](crate::decode::StreamDecoder), so the per-element
//!   filterbank / LTP / predictor state threads across packet boundaries
//!   exactly as it does across the frames of a contiguous stream.
//! * [`receive_frame`](Decoder::receive_frame) returns one
//!   [`AudioFrame`] per decoded access unit: [`FRAME_LEN`] = 1024
//!   samples per channel for the default frame family (960 / 512 /
//!   480 under the §4.5.1.1 families a LATM-carried ASC can select,
//!   2048 for a dual-rate SBR frame), in the selected sample format
//!   (interleaved little-endian `i16`, [`SampleFormat::S16`], unless
//!   asked otherwise — see *Output format*).
//! * [`flush`](Decoder::flush) marks end-of-stream so subsequent
//!   `receive_frame` calls return [`Error::Eof`] once the pending queue
//!   drains.
//! * [`reset`](Decoder::reset) drops the persistent
//!   [`StreamDecoder`](crate::decode::StreamDecoder) (and with it all
//!   §4.6.11 overlap / §4.6.7 LTP / §4.6.6 predictor memory) so the next
//!   `send_packet` decodes as if it were the first — the trait contract
//!   for a stateful, overlap-add codec after a container seek.
//!
//! ## Output format
//!
//! By default the decoder emits **interleaved** S16 PCM in
//! `Frame::Audio`: `data.len() == 1`, the single plane holding
//! `samples_per_channel * channels * 2` little-endian `i16` bytes. The
//! §4.6.11 [`pcm`](crate::pcm) output stage has already applied the
//! §1.3 `NINT()` round-half-away-from-zero and the 16-bit saturation.
//! The `sample_format` option ([`make_decoder`],
//! [`AacDecoder::set_output_format`]) selects planar 16-bit, 32-bit
//! integer, or `f32` / `f64` output; the float formats carry the
//! synthesis filterbank's output before any rounding or clipping.
//!
//! Channel order: when the stream's speakers (Table 1.19, or the
//! §8.5.2.2 `program_config_element()` assignment) form a named
//! [`oxideav_core::ChannelLayout`], `output_params().channel_layout`
//! names it and the channels are delivered in that layout's order;
//! otherwise (the Table 1.19 configuration 7 centre-front 7.1, a PCE
//! without a speaker assignment, a LOAS-carried stream) no layout is
//! announced and the order is the canonical interleave of
//! [`crate::channel_map`].
//!
//! ## Registration
//!
//! [`register_codecs`] installs the codec under id `"aac"` and claims the
//! container tags an AAC stream is looked up under: the MP4 object-type
//! `0x40` (`Audio ISO/IEC 14496-3`), the WAVEFORMATEX `0x00FF`
//! (raw AAC) and `0x1601` (MPEG-4 ADTS AAC), the `mp4a` / `aac ` FourCCs,
//! and the Matroska `A_AAC` CodecID. A probe scores the ADTS syncword on
//! the first packet so a genuine ADTS stream out-ranks a non-ADTS
//! claimant on a shared tag.
//!
//! ## Provenance
//!
//! Every byte-layout and clause reference is from ISO/IEC 13818-7 /
//! 14496-3 staged under `docs/audio/aac/`; the trait adaptation composes
//! the crate's own [`decode::StreamDecoder`](crate::decode::StreamDecoder)
//! with the framework surface and reads no external decoder.

use std::collections::VecDeque;

use oxideav_core::{
    AudioFrame, CodecCapabilities, CodecId, CodecInfo, CodecParameters, CodecRegistry, CodecTag,
    Confidence, Decoder, Error, Frame, Packet, ProbeContext, Result, SampleFormat,
};

use crate::adts::{ADTS_HEADER_BYTES_NO_CRC, AdtsHeader};
use crate::asc::AudioSpecificConfig;
use crate::decode::{DecodedFrame, StreamDecoder};
use crate::latm::{AUDIO_SYNC_STREAM_SYNCWORD, LoasDecoder};

/// Codec id under which [`register_codecs`] installs this decoder.
pub const CODEC_ID_STR: &str = "aac";

/// MP4 object-type indicator for `Audio ISO/IEC 14496-3` (AAC). The OTI
/// every MP4 / ISO-BMFF `esds` AudioObject descriptor carries for an AAC
/// elementary stream.
pub const MP4_OBJECT_TYPE_AAC: u8 = 0x40;

/// WAVEFORMATEX `wFormatTag` for raw AAC (`WAVE_FORMAT_RAW_AAC1`).
pub const WAVE_FORMAT_RAW_AAC1: u16 = 0x00FF;

/// WAVEFORMATEX `wFormatTag` for MPEG-4 ADTS AAC (`WAVE_FORMAT_MPEG_ADTS_AAC`).
pub const WAVE_FORMAT_MPEG_ADTS_AAC: u16 = 0x1601;

/// Build a boxed AAC [`Decoder`] from `params`.
///
/// Two carriages are accepted:
///
/// * **Out-of-band configuration** — `params.extradata` holds the
///   §1.6.2.1 `AudioSpecificConfig` (the MP4 `esds` DecoderSpecificInfo,
///   the Matroska `A_AAC` `CodecPrivate`, the WAVEFORMATEX `0x00FF`
///   trailer, …) and every packet is one bare access unit
///   (ISO/IEC 14496-14 §3.1.2 / §5.6: a sample is one AU, no ADTS
///   header). A packet that is nevertheless a complete ADTS frame is
///   still decoded as ADTS.
/// * **In-band configuration** — ADTS frames or a LOAS
///   `AudioSyncStream`, auto-detected from the first packet's syncword.
///   When neither syncword is present and no extradata was supplied,
///   an AAC-LC configuration is synthesised from `params.sample_rate` /
///   `params.channels` (the legacy Matroska `A_AAC/MPEG4/LC` CodecIDs
///   and WAVEFORMATEX carriage without a trailer).
///
/// `params.sample_rate` and `params.channels` otherwise only seed the
/// advertised output description; the real per-frame sample rate and
/// channel count come from the configuration actually decoded.
///
/// Options (`params.options`): `sbr_downsampled`, `sbr_low_power`,
/// `sine_before_first_block` (booleans, see
/// [`AacDecoder::set_sbr_downsampled`] /
/// [`AacDecoder::set_sbr_low_power`] /
/// [`AacDecoder::set_sine_before_first_block`]) and `sample_format` — `s16`
/// (default), `s16p`, `s32`, `s32p`, `f32`, `f32p`, `f64` or `f64p`
/// (see [`AacDecoder::set_output_format`]). Other keys are ignored.
pub fn make_decoder(params: &CodecParameters) -> Result<Box<dyn Decoder>> {
    let mut sample_rate = params.sample_rate.unwrap_or(44_100);
    let mut channels = params.channels.unwrap_or(2);

    // An extradata ASC is authoritative for the stream geometry. A
    // malformed one is kept as an error and only surfaces if the
    // packets do not carry their own (ADTS / LOAS) configuration.
    let asc = if params.extradata.is_empty() {
        None
    } else {
        Some(
            AudioSpecificConfig::parse(&params.extradata)
                .map(|(asc, _)| asc)
                .map_err(|e| format!("oxideav-aac: extradata AudioSpecificConfig: {e}")),
        )
    };
    let sbr_downsampled_opt = params
        .options
        .get("sbr_downsampled")
        .is_some_and(|v| matches!(v, "true" | "1"));
    if let Some(Ok(asc)) = &asc {
        let (rate, ch) = asc_output_geometry(asc, sbr_downsampled_opt);
        sample_rate = rate;
        if ch > 0 {
            channels = ch;
        }
    }

    // `{"sample_format": "f32"}` (or `s16p`, `s32`, `s32p`, `f32p`,
    // `f64`, `f64p`) selects the layout of the delivered frames; the
    // default stays interleaved S16.
    let format = match params.options.get("sample_format") {
        None | Some("s16") => SampleFormat::S16,
        Some("s16p") => SampleFormat::S16P,
        Some("s32") => SampleFormat::S32,
        Some("s32p") => SampleFormat::S32P,
        Some("f32") => SampleFormat::F32,
        Some("f32p") => SampleFormat::F32P,
        Some("f64") => SampleFormat::F64,
        Some("f64p") => SampleFormat::F64P,
        Some(other) => {
            return Err(Error::invalid(format!(
                "oxideav-aac decoder: option sample_format={other:?} is not one of                  s16, s16p, s32, s32p, f32, f32p, f64, f64p"
            )));
        }
    };

    let mut out_params = CodecParameters::audio(CodecId::new(CODEC_ID_STR));
    out_params.sample_rate = Some(sample_rate);
    out_params.channels = Some(channels);
    out_params.sample_format = Some(format);

    let mut dec = AacDecoder::new(CodecId::new(CODEC_ID_STR), out_params);
    dec.set_output_format(format)?;
    dec.asc = asc;
    dec.param_hint = (params.sample_rate, params.channels);
    // `{"sbr_downsampled": "true"}` selects the §4.6.18.4.3
    // downsampled SBR output mode: HE-AAC streams are emitted at the
    // core sampling rate instead of the doubled SBR rate.
    if let Some(v) = params.options.get("sbr_downsampled") {
        dec.set_sbr_downsampled(matches!(v, "true" | "1"));
    }
    // `{"sbr_low_power": "true"}` selects the §4.6.18.8 low-power SBR
    // tool (real-valued filterbanks; HE-AAC v2 PS streams are
    // rejected in this mode).
    if let Some(v) = params.options.get("sbr_low_power") {
        dec.set_sbr_low_power(matches!(v, "true" | "1"));
    }
    // `{"sine_before_first_block": "true"}`: the first block's left
    // window half takes the sine shape instead of the block's own
    // (see [`AacDecoder::set_sine_before_first_block`]).
    if let Some(v) = params.options.get("sine_before_first_block") {
        dec.set_sine_before_first_block(matches!(v, "true" | "1"));
    }
    Ok(Box::new(dec))
}

/// The output `(sample_rate, channels)` an `AudioSpecificConfig`
/// declares: the SBR output rate when SBR is signalled (explicitly or
/// via the §1.6.5 backward-compatible trailer) unless the downsampled
/// mode is selected, and two channels for a PS-signalled mono core
/// (§8.6.4: parametric stereo renders a stereo pair).
pub fn asc_output_geometry(asc: &AudioSpecificConfig, sbr_downsampled: bool) -> (u32, u16) {
    let rate = if asc.sbr_present && !sbr_downsampled {
        asc.extension_sample_rate
            .unwrap_or_else(|| asc.sample_rate.saturating_mul(2))
    } else {
        asc.sample_rate
    };
    let channels = if asc.ps_present {
        2
    } else {
        asc.channel_count() as u16
    };
    (rate, channels)
}

/// Packet-to-frame adaptor wrapping [`StreamDecoder`] in the framework
/// [`Decoder`] trait.
///
/// State carried across packets:
///
/// * `stream` — the persistent [`StreamDecoder`] whose per-element slots
///   thread the §4.6.11 overlap-add tail / §4.6.7 LTP history / §4.6.6
///   predictor state across the frames of the stream.
/// * `pending` queues the [`AudioFrame`]s produced by the last
///   `send_packet` (one per decoded ADTS frame); `receive_frame` pops the
///   front.
/// * `eof` — set by [`Decoder::flush`]; once `pending` drains and `eof`
///   is set, `receive_frame` returns [`Error::Eof`].
///
/// Output shape: [`Decoder::output_params`] answers the
/// `(sample_rate, channels)` of the frame most recently returned (the
/// first decoded frame's before any is returned). A later frame of a
/// different shape — a concatenated stream switching sampling rate or
/// channel configuration, SBR appearing under implicit signalling — is
/// preceded by exactly one [`Frame::StreamParams`] event, with
/// [`Decoder::output_params_generation`] bumped when it is returned.
pub struct AacDecoder {
    codec_id: CodecId,
    output: CodecParameters,
    stream: StreamDecoder,
    loas: LoasDecoder,
    /// The transport syntax detected from the first non-empty packet:
    /// raw ADTS (`0xFFF` syncword) or LOAS `AudioSyncStream` (`0x2B7`
    /// syncword). `None` until the first packet picks one; once set, every
    /// later packet is routed the same way.
    transport: Option<Transport>,
    /// Decoded frames with their `(sample_rate, channels)` shape and
    /// the named speaker layout their channels are laid out in.
    pending: VecDeque<(AudioFrame, (u32, u16), Option<oxideav_core::ChannelLayout>)>,
    eof: bool,
    /// Shape of the last frame `receive_frame` returned (kept across
    /// [`Decoder::reset`]: the event rule is relative to it).
    returned_shape: Option<(u32, u16)>,
    /// The advertised output was refined from a decoded frame before
    /// any frame was returned.
    shape_resolved: bool,
    /// [`Decoder::output_params_generation`].
    generation: u64,
    /// The out-of-band `AudioSpecificConfig` from `params.extradata`
    /// (`None` without extradata; `Some(Err)` when the extradata did
    /// not parse — reported only if the packets carry no in-band
    /// configuration either).
    asc: Option<std::result::Result<AudioSpecificConfig, String>>,
    /// The at-construction `(sample_rate, channels)` hints, used to
    /// synthesise an AAC-LC configuration for bare access units that
    /// arrive without any extradata.
    param_hint: (Option<u32>, Option<u16>),
    /// §4.5.2.2 decoder for a raw-carried scalable (AOT 6 / 20)
    /// single-layer stream.
    scalable: Option<crate::scalable::ScalableDecoder>,
    /// The caller-selected §4.6.18.4.3 downsampled SBR output mode,
    /// kept so [`Decoder::reset`] re-applies it to the fresh backends.
    sbr_downsampled: bool,
    /// The caller-selected §4.6.18.8 low-power SBR mode, kept so
    /// [`Decoder::reset`] re-applies it to the fresh backends.
    sbr_low_power: bool,
    /// The sample layout of the delivered frames
    /// ([`Self::set_output_format`]).
    format: SampleFormat,
    /// [`Self::set_sine_before_first_block`], kept for
    /// [`Decoder::reset`].
    sine_before_first_block: bool,
    /// MPEG-4 ADTS frames of a `channel_configuration == 0` stream
    /// received before its first `program_config_element()`, with
    /// their timestamps: nothing is output for them until the element
    /// says which speaker each channel feeds.
    held_adts: VecDeque<(Vec<u8>, Option<i64>)>,
}

/// Most ADTS frames held while waiting for the first
/// `program_config_element()` of a `channel_configuration == 0`
/// stream; older ones are dropped beyond it.
const HELD_ADTS_FRAMES_MAX: usize = 256;

/// The carrier syntax an [`AacDecoder`] auto-detects on its first packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Transport {
    /// Raw ADTS frames (`0xFFF` 12-bit syncword), routed through
    /// [`StreamDecoder::decode_frame`].
    Adts,
    /// LOAS `AudioSyncStream` (`0x2B7` 11-bit syncword), routed through
    /// [`LoasDecoder::decode_all`].
    Loas,
    /// Bare access units (one `raw_data_block()` per packet) configured
    /// by an out-of-band `AudioSpecificConfig` — the MP4 / Matroska /
    /// WAVEFORMATEX carriage — routed through
    /// [`crate::latm::decode_access_unit`].
    Raw,
}

impl std::fmt::Debug for AacDecoder {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AacDecoder")
            .field("codec_id", &self.codec_id)
            .field("transport", &self.transport)
            .field("pending", &self.pending.len())
            .field("eof", &self.eof)
            .finish()
    }
}

impl AacDecoder {
    fn new(codec_id: CodecId, output: CodecParameters) -> Self {
        Self {
            codec_id,
            output,
            stream: StreamDecoder::new(),
            loas: LoasDecoder::new(),
            transport: None,
            pending: VecDeque::new(),
            eof: false,
            returned_shape: None,
            shape_resolved: false,
            generation: 0,
            asc: None,
            param_hint: (None, None),
            scalable: None,
            sbr_downsampled: false,
            sbr_low_power: false,
            format: SampleFormat::S16,
            sine_before_first_block: false,
            held_adts: VecDeque::new(),
        }
    }

    /// A stream decoder with this decoder's settings and no state.
    fn fresh_stream(&self) -> StreamDecoder {
        let mut stream = StreamDecoder::new();
        stream.set_sbr_downsampled(self.sbr_downsampled);
        stream.set_sbr_low_power(self.sbr_low_power);
        stream.set_float_pcm_capture(
            self.format != SampleFormat::S16 && self.format != SampleFormat::S16P,
        );
        stream.set_sine_before_first_block(self.sine_before_first_block);
        stream
    }

    /// Decode as if a sine-shaped block preceded the stream's first
    /// (off by default; ADTS and bare-access-unit carriage).
    /// §4.6.11.3.2 gives the first block's left window half the
    /// block's own `window_shape`; decoders that give it the sine
    /// shape produce a different first frame from a stream whose first
    /// block is KBD-shaped, and this selects their result. Select
    /// before the first packet; also the `sine_before_first_block`
    /// codec option ([`make_decoder`]).
    pub fn set_sine_before_first_block(&mut self, enabled: bool) {
        self.sine_before_first_block = enabled;
        self.stream.set_sine_before_first_block(enabled);
    }

    /// Select the sample layout of the delivered [`AudioFrame`]s
    /// (default [`SampleFormat::S16`]): `S16` / `S16P` carry the
    /// §4.6.11 output rounded and saturated to 16 bits; `F32` /
    /// `F32P` / `F64` / `F64P` carry the synthesis filterbank's output
    /// normalised to ±1.0 **before** that rounding (not clipped — a
    /// decoded overshoot stays above 1.0); `S32` / `S32P` carry it
    /// rounded and saturated to 32 bits. Planar layouts deliver one
    /// plane per channel. Select before the first packet; also
    /// reachable at construction via the `sample_format` codec option
    /// ([`make_decoder`]). A LOAS-carried stream and the scalable
    /// object types are synthesised to 16 bits first, so the wider
    /// formats hold the 16-bit values there. Any other format is
    /// [`Error::Unsupported`].
    pub fn set_output_format(&mut self, format: SampleFormat) -> Result<()> {
        if !matches!(
            format,
            SampleFormat::S16
                | SampleFormat::S16P
                | SampleFormat::S32
                | SampleFormat::S32P
                | SampleFormat::F32
                | SampleFormat::F32P
                | SampleFormat::F64
                | SampleFormat::F64P
        ) {
            return Err(Error::unsupported(format!(
                "oxideav-aac decoder: no output mapping for sample format {format:?}"
            )));
        }
        self.format = format;
        self.output.sample_format = Some(format);
        self.stream
            .set_float_pcm_capture(format != SampleFormat::S16 && format != SampleFormat::S16P);
        Ok(())
    }

    /// Select the §4.6.18.4.3 downsampled SBR output mode on both
    /// transport backends: HE-AAC (SBR-active) streams are synthesized
    /// through the 32-channel QMF bank and emitted at the *core*
    /// sampling rate (1024 samples per channel per block) instead of
    /// the doubled SBR rate. Select before the first packet. Also
    /// reachable at construction via the `sbr_downsampled` codec
    /// option ([`make_decoder`]).
    pub fn set_sbr_downsampled(&mut self, downsampled: bool) {
        self.sbr_downsampled = downsampled;
        self.stream.set_sbr_downsampled(downsampled);
        self.loas.set_sbr_downsampled(downsampled);
    }

    /// Select the §4.6.18.8 low-power SBR mode on both transport
    /// backends (real-valued filterbanks + LP adjustment chain;
    /// HE-AAC v2 PS streams are rejected in this mode). Select before
    /// the first packet. Also reachable at construction via the
    /// `sbr_low_power` codec option ([`make_decoder`]).
    pub fn set_sbr_low_power(&mut self, low_power: bool) {
        self.sbr_low_power = low_power;
        self.stream.set_sbr_low_power(low_power);
        self.loas.set_sbr_low_power(low_power);
    }

    /// The parameter set this decoder advertises for its output stream.
    /// Updated from each decoded ADTS frame header so a caller reading it
    /// after the first packet sees the on-the-wire sample rate / channel
    /// count rather than the at-construction hints.
    pub fn output_params(&self) -> &CodecParameters {
        &self.output
    }

    fn set_output_shape(&mut self, (rate, channels): (u32, u16)) {
        self.output.sample_rate = Some(rate);
        self.output.channels = Some(channels);
    }

    /// Lay one [`DecodedFrame`] out as an [`AudioFrame`] in the
    /// selected sample format. `float` is the frame before the 16-bit
    /// rounding (normalised to ±1.0), when the decode path captured it.
    fn decoded_to_audio(
        format: SampleFormat,
        decoded: &DecodedFrame,
        float: Option<&[f64]>,
        order: Option<&[usize]>,
        pts: Option<i64>,
    ) -> AudioFrame {
        let channels = decoded.channels.max(1);
        let total = decoded.pcm.len();
        // Output sample `i` (time-major, channel-minor) in the decoded
        // frame: output channel `c` is decoded channel `order[c]`.
        let source = |i: usize| match order {
            Some(order) => i - i % channels + order[i % channels],
            None => i,
        };
        // A sample of the interleaved frame as a ±1.0 float.
        let value = |i: usize| -> f64 {
            match float {
                Some(f) if f.len() == total => f[i],
                _ => f64::from(decoded.pcm[i]) / 32_768.0,
            }
        };
        let width = format.bytes_per_sample();
        let put = |out: &mut Vec<u8>, i: usize| {
            let i = source(i);
            Self::put_sample(format, out, decoded.pcm[i], || value(i));
        };
        let data = if format.is_planar() {
            (0..channels)
                .map(|c| {
                    let mut plane = Vec::with_capacity(total / channels * width);
                    for i in (c..total).step_by(channels) {
                        put(&mut plane, i);
                    }
                    plane
                })
                .collect()
        } else {
            let mut bytes = Vec::with_capacity(total * width);
            for i in 0..total {
                put(&mut bytes, i);
            }
            vec![bytes]
        };
        AudioFrame {
            // Per-channel sample count from the interleaved buffer:
            // 1024 for the plain AAC path, 2048 for an SBR (HE-AAC)
            // dual-rate frame (1024 again in the downsampled SBR
            // mode). A fill-only frame (`channels == 0`) carries no
            // samples.
            samples: decoded.pcm.len().checked_div(decoded.channels).unwrap_or(0) as u32,
            pts,
            data,
        }
    }

    /// One sample in `format`: `rounded` is the 16-bit value, `value`
    /// the ±1.0 float before rounding.
    fn put_sample(format: SampleFormat, out: &mut Vec<u8>, rounded: i16, value: impl Fn() -> f64) {
        match format {
            SampleFormat::S16 | SampleFormat::S16P => {
                out.extend_from_slice(&rounded.to_le_bytes());
            }
            SampleFormat::S32 | SampleFormat::S32P => {
                // NINT() then saturation, as the 16-bit stage does.
                let v = (value() * 2_147_483_648.0).round();
                out.extend_from_slice(&(v as i32).to_le_bytes());
            }
            SampleFormat::F32 | SampleFormat::F32P => {
                out.extend_from_slice(&(value() as f32).to_le_bytes());
            }
            _ => out.extend_from_slice(&value().to_le_bytes()),
        }
    }

    /// Queue a decoded frame's PCM and refresh the advertised output
    /// params; a fill-only frame (`channels == 0`) produces no audio.
    /// `from_stream` says the frame came out of `self.stream`, whose
    /// float view (when capture is on) is this frame's.
    fn queue_decoded(
        &mut self,
        decoded: &DecodedFrame,
        pts: Option<i64>,
        from_stream: bool,
    ) -> bool {
        if decoded.channels > 0 {
            let shape = (decoded.sample_rate, decoded.channels as u16);
            // Up to the first returned frame the answer may be refined
            // from what the stream actually carries (no event); later
            // shapes are announced at receive time.
            if self.returned_shape.is_none() && !self.shape_resolved {
                self.set_output_shape(shape);
                self.shape_resolved = true;
            }
            let float = if from_stream {
                self.stream.last_pcm_f64()
            } else {
                None
            };
            // A speaker set with a name is delivered in that layout's
            // channel order and announced; anything else keeps the
            // decoder's own order and announces no layout.
            let named = if from_stream {
                self.stream
                    .speaker_positions()
                    .filter(|p| p.len() == decoded.channels)
                    .and_then(crate::channel_map::named_layout)
            } else {
                None
            };
            let (layout, order) = match &named {
                Some((layout, order)) => (Some(*layout), Some(order.as_slice())),
                None => (None, None),
            };
            if self.returned_shape.is_none() {
                self.output.channel_layout = layout;
            }
            self.pending.push_back((
                Self::decoded_to_audio(self.format, decoded, float, order, pts),
                shape,
                layout,
            ));
            true
        } else {
            false
        }
    }

    /// Route an ADTS-framed packet (`data` already ID3-stripped) through
    /// the [`StreamDecoder`], queuing one [`AudioFrame`] per ADTS frame.
    fn send_adts(&mut self, data: &[u8], pts: Option<i64>) -> Result<()> {
        let mut pos = 0usize;
        let mut produced_any = false;
        while pos + ADTS_HEADER_BYTES_NO_CRC <= data.len() {
            let (header, payload_offset) = AdtsHeader::parse(&data[pos..])
                .map_err(|e| Error::other(format!("oxideav-aac: adts header: {e}")))?;
            let frame_len = header.aac_frame_length as usize;
            if frame_len < payload_offset || pos + frame_len > data.len() {
                return Err(Error::other(
                    "oxideav-aac: ADTS frame length overruns packet",
                ));
            }
            // decode_adts_frame re-parses the header and verifies the
            // §8.1.1 error_check() CRC layer when protection is
            // present (payload_offset only bounds the frame here).
            let frame = &data[pos..pos + frame_len];
            pos += frame_len;
            let decode = |stream: &mut StreamDecoder, frame: &[u8]| {
                stream
                    .decode_adts_frame(frame)
                    .map_err(|e| Error::other(format!("oxideav-aac: decode_adts_frame: {e}")))
            };
            let decoded = decode(&mut self.stream, frame)?;
            // `channel_configuration == 0`: the speakers are described
            // by a program_config_element(), which need not be in
            // every frame — and "an MPEG-4 ADTS decoder should not
            // generate any output until it received" one (ISO/IEC
            // 14496-3 §1.A.3.2.1). Frames ahead of it are held, then
            // decoded again from the start under the element so they
            // come out in the same channel order as the rest. (An
            // MPEG-2 ADTS stream may rely on the implicit mapping and
            // is passed through.)
            if header.channel_configuration == 0 && !header.mpeg_version_mpeg2 {
                if self.stream.program_config().is_none() {
                    if self.held_adts.len() == HELD_ADTS_FRAMES_MAX {
                        self.held_adts.pop_front();
                    }
                    self.held_adts.push_back((frame.to_vec(), pts));
                    produced_any = true;
                    continue;
                }
                if !self.held_adts.is_empty() {
                    let pce = self.stream.program_config().cloned();
                    self.stream = self.fresh_stream();
                    if let Some(pce) = pce {
                        self.stream.set_program_config(pce);
                    }
                    for (held, held_pts) in std::mem::take(&mut self.held_adts) {
                        let early = decode(&mut self.stream, &held)?;
                        self.queue_decoded(&early, held_pts, true);
                    }
                    let decoded = decode(&mut self.stream, frame)?;
                    produced_any |= self.queue_decoded(&decoded, pts, true);
                    continue;
                }
            }
            produced_any |= self.queue_decoded(&decoded, pts, true);
        }

        if !produced_any && pos == 0 {
            return Err(Error::other(
                "oxideav-aac: packet held no complete ADTS frame",
            ));
        }
        Ok(())
    }

    /// Decode one bare access unit against the out-of-band
    /// [`AudioSpecificConfig`].
    fn send_raw(&mut self, data: &[u8], pts: Option<i64>) -> Result<()> {
        let asc = match &self.asc {
            Some(Ok(asc)) => asc,
            Some(Err(e)) => return Err(Error::invalid(e.clone())),
            None => {
                return Err(Error::invalid(
                    "oxideav-aac: raw access unit without config",
                ));
            }
        };
        let scalable = asc.aot == 6 || asc.aot == 20;
        let decoded = if scalable {
            if self.scalable.is_none() {
                let cfg = crate::scalable::ScalableConfig::from_layer_ascs(&[asc])
                    .map_err(|e| Error::invalid(format!("oxideav-aac: scalable config: {e}")))?;
                self.scalable = Some(
                    crate::scalable::ScalableDecoder::new(cfg)
                        .map_err(|e| Error::invalid(format!("oxideav-aac: scalable: {e}")))?,
                );
            }
            let dec = self.scalable.as_mut().expect("just installed");
            dec.decode_frame(&[data])
        } else {
            crate::latm::decode_access_unit(&mut self.stream, asc, data)
        }
        .map_err(|e| Error::invalid(format!("oxideav-aac: decode access unit: {e}")))?;
        self.queue_decoded(&decoded, pts, !scalable);
        Ok(())
    }

    /// Pick the carrier for the first non-empty packet: a complete
    /// ADTS frame or a LOAS sync frame carries its own configuration
    /// and wins; anything else is a bare access unit configured by
    /// the extradata ASC (or, lacking one, by an AAC-LC ASC
    /// synthesised from the parameter hints).
    fn select_transport(&mut self, data: &[u8]) -> Result<Transport> {
        match detect_transport(data) {
            Some(Transport::Adts) if is_complete_adts_frame(data) => return Ok(Transport::Adts),
            // A syncword without extradata: trust it. With extradata, a
            // LOAS-looking first byte pair is just as likely the start of
            // a bare `raw_data_block()`, so the ASC wins.
            Some(t) if self.asc.is_none() => return Ok(t),
            _ => {}
        }
        if self.asc.is_none() {
            let (Some(rate), Some(channels)) = self.param_hint else {
                return Err(Error::invalid(
                    "oxideav-aac: packet has neither an ADTS nor a LOAS syncword, and no \
                     AudioSpecificConfig was supplied in extradata",
                ));
            };
            let chan_cfg = match channels {
                1..=6 => channels as u8,
                8 => 7,
                _ => {
                    return Err(Error::invalid(format!(
                        "oxideav-aac: bare access units without AudioSpecificConfig and \
                         {channels} channels (no Table 1.19 default layout)"
                    )));
                }
            };
            if !crate::adts::ADTS_SAMPLE_RATES_HZ.contains(&rate) {
                return Err(Error::invalid(format!(
                    "oxideav-aac: bare access units without AudioSpecificConfig at {rate} Hz"
                )));
            }
            let bytes = crate::asc_writer::aac_lc_asc(rate, chan_cfg);
            self.asc = Some(
                AudioSpecificConfig::parse(&bytes)
                    .map(|(a, _)| a)
                    .map_err(|e| format!("oxideav-aac: synthesised ASC: {e}")),
            );
        }
        if let Some(Ok(asc)) = &self.asc {
            self.stream
                .set_frame_family(crate::latm::asc_frame_family(asc));
            // Implicitly signalled HE-AAC (§1.6.5: the ASC says nothing
            // about SBR, the payload carries EXT_SBR_DATA) in a container
            // that declares the *core* rate: downstream consumers (a WAV
            // muxer, an audio device) are configured from that declared
            // rate before the first frame decodes, so emit at it through
            // the §4.6.18.4.3 downsampled SBR mode rather than switching
            // to the doubled rate mid-stream. A container declaring the
            // SBR rate (the usual MP4 `mp4a` sample entry) keeps the
            // dual-rate output.
            if !asc.sbr_present && self.param_hint.0 == Some(asc.sample_rate) {
                self.stream.set_sbr_downsampled(true);
            }
        }
        Ok(Transport::Raw)
    }

    /// Route a LOAS `AudioSyncStream` packet (`data` already ID3-stripped)
    /// through the [`LoasDecoder`], queuing one [`AudioFrame`] per
    /// recovered access unit. A packet may carry one or several LOAS sync
    /// frames; the persistent [`LoasDecoder`] threads the
    /// `StreamMuxConfig` (and per-stream decode state) across packets.
    fn send_loas(&mut self, data: &[u8], pts: Option<i64>) -> Result<()> {
        let decoded_frames = self
            .loas
            .decode_all(data)
            .map_err(|e| Error::other(format!("oxideav-aac: loas decode: {e}")))?;
        let mut produced_any = false;
        for decoded in &decoded_frames {
            produced_any |= self.queue_decoded(decoded, pts, false);
        }
        // No frame at all: either the packet held no sync frame, or
        // the stream was joined before its first StreamMuxConfig() and
        // these frames cannot be interpreted yet (skipped, no error).
        if !produced_any
            && decoded_frames.is_empty()
            && detect_transport(data) != Some(Transport::Loas)
        {
            return Err(Error::other(
                "oxideav-aac: packet held no complete LOAS sync frame",
            ));
        }
        Ok(())
    }
}

impl Decoder for AacDecoder {
    fn codec_id(&self) -> &CodecId {
        &self.codec_id
    }

    fn send_packet(&mut self, packet: &Packet) -> Result<()> {
        if self.eof {
            return Err(Error::other("oxideav-aac: cannot send_packet after flush"));
        }

        let data = skip_id3v2(&packet.data);

        // Pick the carrier from the first non-empty packet, then route
        // every later packet the same way.
        if data.is_empty() {
            // An empty sample carries no access unit.
            return Ok(());
        }
        let transport = match self.transport {
            Some(t) => t,
            None => {
                let t = self.select_transport(data)?;
                self.transport = Some(t);
                t
            }
        };

        match transport {
            Transport::Adts => self.send_adts(data, packet.pts),
            Transport::Loas => self.send_loas(data, packet.pts),
            Transport::Raw => self.send_raw(&packet.data, packet.pts),
        }
    }

    fn receive_frame(&mut self) -> Result<Frame> {
        if let Some(&(_, shape, layout)) = self.pending.front() {
            if let Some(prev) = self.returned_shape
                && prev != shape
            {
                // One event per change, immediately before the first
                // frame of the new shape; the answer and the counter
                // move with it.
                self.set_output_shape(shape);
                self.output.channel_layout = layout;
                self.generation = self.generation.wrapping_add(1);
                self.returned_shape = Some(shape);
                return Ok(Frame::StreamParams(Box::new(self.output.clone())));
            }
            self.set_output_shape(shape);
            self.output.channel_layout = layout;
            self.returned_shape = Some(shape);
            let (audio, _, _) = self.pending.pop_front().expect("front checked");
            return Ok(Frame::Audio(audio));
        }
        if self.eof {
            return Err(Error::Eof);
        }
        Err(Error::NeedMore)
    }

    fn flush(&mut self) -> Result<()> {
        self.eof = true;
        Ok(())
    }

    fn reset(&mut self) -> Result<()> {
        // Drop every per-element overlap / LTP / predictor slot (for both
        // carriers) so the next send_packet decodes from a clean state,
        // and re-arm transport auto-detection.
        self.stream = self.fresh_stream();
        self.loas = LoasDecoder::new();
        self.loas.set_sbr_downsampled(self.sbr_downsampled);
        self.loas.set_sbr_low_power(self.sbr_low_power);
        self.held_adts.clear();
        self.transport = None;
        self.scalable = None;
        self.pending.clear();
        self.eof = false;
        self.shape_resolved = false;
        Ok(())
    }

    fn output_params(&self) -> Option<CodecParameters> {
        Some(self.output.clone())
    }

    fn output_params_generation(&self) -> u64 {
        self.generation
    }
}

/// Detect the AAC carrier syntax from the first bytes of a packet
/// (already ID3v2-stripped).
///
/// * ADTS — 12-bit `0xFFF` syncword: `byte0 == 0xFF` and the top four
///   bits of `byte1` are set.
/// * LOAS `AudioSyncStream` — 11-bit `0x2B7` syncword: the first 11 bits
///   equal `0x2B7` (`byte0 == 0x56`, top three bits of `byte1` set).
///
/// Returns `None` when neither syncword matches.
fn detect_transport(data: &[u8]) -> Option<Transport> {
    if data.len() < 2 {
        return None;
    }
    if data[0] == 0xFF && (data[1] & 0xF0) == 0xF0 {
        return Some(Transport::Adts);
    }
    // 0x2B7 = 0b010_1011_0111: byte0 = 0b0101_0110 = 0x56, byte1 top 3 =
    // 0b111. Confirm via the 11-bit syncword constant.
    let first11 = (u32::from(data[0]) << 3) | (u32::from(data[1]) >> 5);
    if first11 == AUDIO_SYNC_STREAM_SYNCWORD {
        return Some(Transport::Loas);
    }
    None
}

/// Whether `data` starts with a structurally valid ADTS header whose
/// `aac_frame_length` fits in the buffer — the test that separates a
/// genuine ADTS frame from a bare access unit that merely begins with
/// `0xFFF` bits.
pub(crate) fn is_complete_adts_frame(data: &[u8]) -> bool {
    match AdtsHeader::parse(data) {
        Ok((h, off)) => {
            let len = h.aac_frame_length as usize;
            len > off && len <= data.len()
        }
        Err(_) => false,
    }
}

/// Skip a leading ID3v2 tag (`"ID3"` + 6-byte header + syncsafe size +
/// optional footer) if present; otherwise return the input unchanged.
/// Mirrors [`crate::decode`]'s stream-level skip so a packet that carries
/// a leading tag (the streaming-mux convention) decodes cleanly.
fn skip_id3v2(data: &[u8]) -> &[u8] {
    if data.len() < 10 || &data[..3] != b"ID3" {
        return data;
    }
    let size = data[6..10]
        .iter()
        .fold(0usize, |acc, &b| (acc << 7) | usize::from(b & 0x7f));
    let footer = if data[5] & 0x10 != 0 { 10 } else { 0 };
    let total = 10 + size + footer;
    if total >= data.len() {
        data
    } else {
        &data[total..]
    }
}

/// Probe the [`ADTS syncword`](crate::adts::ADTS_SYNCWORD) on the first
/// packet to disambiguate the shared container tags.
///
/// * Sync OK (and a parseable fixed header) → `1.0` (definitive ADTS AAC).
/// * Leading ID3v2 then sync OK             → `1.0` (streaming-mux ADTS).
/// * Packet present but no ADTS sync        → `0.2` (not us, but the same
///   tag also covers non-ADTS — raw `raw_data_block()` / LATM — carriage
///   we can still attempt, so don't refuse outright).
/// * No packet hint                         → `0.5`.
fn probe_aac(ctx: &ProbeContext) -> Confidence {
    let Some(pkt) = ctx.packet else {
        return 0.5;
    };
    let pkt = skip_id3v2(pkt);
    if pkt.len() < 2 {
        return 0.2;
    }
    // 12-bit ADTS syncword 0xFFF: byte 0 == 0xFF and the top 4 bits of
    // byte 1 are 1. `AdtsHeader::parse` confirms the rest of the fixed
    // header is structurally valid before we commit to the definitive
    // score.
    if pkt[0] == 0xFF && (pkt[1] & 0xF0) == 0xF0 && AdtsHeader::parse(pkt).is_ok() {
        return 1.0;
    }
    // 11-bit LOAS AudioSyncStream syncword 0x2B7. A bare syncword match
    // is a strong-but-not-definitive AAC signal (the AudioMuxElement
    // body is validated on the first decode), so score it just below the
    // structurally-confirmed ADTS hit.
    if detect_transport(pkt) == Some(Transport::Loas) {
        return 0.9;
    }
    0.2
}

/// Install the AAC decoder factory into `reg`.
///
/// Claims the container tags an AAC elementary stream is routed under:
///
/// * **MP4 object-type `0x40`** — the `esds` AudioObject descriptor OTI
///   for `Audio ISO/IEC 14496-3`.
/// * **WAVEFORMATEX `0x00FF`** (`WAVE_FORMAT_RAW_AAC1`) and **`0x1601`**
///   (`WAVE_FORMAT_MPEG_ADTS_AAC`) — the Win32 `mmreg.h` raw-AAC and
///   ADTS-AAC format tags used by AVI / WAVE carriage.
/// * **FourCCs `mp4a` / `aac `** and the **Matroska `A_AAC`** CodecID.
///
/// The encoder factory is
/// [`crate::codec_encoder::make_encoder`] — the frame-in /
/// packet-out adaptor over the `encoder` module's PCM→ADTS
/// [`crate::encoder::StreamEncoder`].
///
/// The probe ([`probe_aac`]) scores the ADTS syncword so a genuine ADTS
/// stream out-ranks a non-ADTS claimant on any shared tag.
pub fn register_codecs(reg: &mut CodecRegistry) {
    let info = CodecInfo::new(CodecId::new(CODEC_ID_STR))
        .capabilities(
            CodecCapabilities::audio("aac")
                .with_decode()
                .with_encode()
                .with_lossy(true),
        )
        .decoder(make_decoder)
        .encoder(crate::codec_encoder::make_encoder)
        .probe(probe_aac)
        .tags([
            CodecTag::mp4_object_type(MP4_OBJECT_TYPE_AAC),
            CodecTag::wave_format(WAVE_FORMAT_RAW_AAC1),
            CodecTag::wave_format(WAVE_FORMAT_MPEG_ADTS_AAC),
            CodecTag::fourcc(b"mp4a"),
            CodecTag::fourcc(b"aac "),
            CodecTag::matroska("A_AAC"),
        ]);
    reg.register(info);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::decode::FRAME_LEN;
    use oxideav_core::TimeBase;

    fn build_params(sample_rate: u32, channels: u16) -> CodecParameters {
        let mut p = CodecParameters::audio(CodecId::new(CODEC_ID_STR));
        p.sample_rate = Some(sample_rate);
        p.channels = Some(channels);
        p.sample_format = Some(SampleFormat::S16);
        p
    }

    /// Read a fixture's whole `input.aac` byte buffer, or `None` when the
    /// workspace `docs/` tree is absent (standalone-crate CI checkouts).
    fn fixture_bytes(name: &str) -> Option<Vec<u8>> {
        let path = format!(
            "{}/../../docs/audio/aac/fixtures/{name}/input.aac",
            env!("CARGO_MANIFEST_DIR")
        );
        if !std::path::Path::new(&path).exists() {
            eprintln!("skip: staged ADTS fixture not present at {path}");
            return None;
        }
        Some(std::fs::read(&path).expect("read staged ADTS fixture"))
    }

    /// Slice a raw-ADTS byte buffer into one packet per ADTS frame, the
    /// way a demuxer would emit them on the wire.
    fn split_into_packets(bytes: &[u8]) -> Vec<Packet> {
        let bytes = skip_id3v2(bytes);
        let tb = TimeBase::new(1, 44_100);
        let mut packets = Vec::new();
        let mut pos = 0usize;
        let mut pts: i64 = 0;
        while pos + ADTS_HEADER_BYTES_NO_CRC <= bytes.len() {
            let Ok((header, _)) = AdtsHeader::parse(&bytes[pos..]) else {
                break;
            };
            let fl = header.aac_frame_length as usize;
            if fl == 0 || pos + fl > bytes.len() {
                break;
            }
            let mut pkt = Packet::new(0, tb, bytes[pos..pos + fl].to_vec());
            pkt.pts = Some(pts);
            packets.push(pkt);
            pts += FRAME_LEN as i64;
            pos += fl;
        }
        packets
    }

    /// Read a fixture's whole `input.<ext>` byte buffer, or `None` when
    /// the workspace `docs/` tree is absent.
    fn fixture_bytes_ext(name: &str, ext: &str) -> Option<Vec<u8>> {
        let path = format!(
            "{}/../../docs/audio/aac/fixtures/{name}/input.{ext}",
            env!("CARGO_MANIFEST_DIR")
        );
        if !std::path::Path::new(&path).exists() {
            eprintln!("skip: staged fixture not present at {path}");
            return None;
        }
        Some(std::fs::read(&path).expect("read staged fixture"))
    }

    #[test]
    fn detect_transport_recognises_adts_and_loas() {
        // ADTS: 0xFFF syncword.
        assert_eq!(detect_transport(&[0xFF, 0xF1, 0x00]), Some(Transport::Adts));
        // LOAS AudioSyncStream: 0x2B7 in the first 11 bits → 0x56, top 3
        // bits of byte 1 set.
        assert_eq!(detect_transport(&[0x56, 0xE0, 0x00]), Some(Transport::Loas));
        // Neither.
        assert_eq!(detect_transport(&[0x00, 0x00]), None);
        assert_eq!(detect_transport(&[0xFF]), None);
    }

    #[test]
    fn loas_packet_decodes_through_trait() {
        let Some(buf) = fixture_bytes_ext("aac-latm-stream", "latm") else {
            return;
        };
        // Feed the whole LOAS buffer as one packet (a demuxer that hands
        // the elementary stream in bulk).
        let mut pkt = Packet::new(0, TimeBase::new(1, 44_100), buf.clone());
        pkt.pts = Some(0);

        let mut dec = make_decoder(&build_params(44_100, 2)).expect("decoder");
        dec.send_packet(&pkt).expect("send_packet (loas)");

        let mut frames = 0usize;
        let mut samples_total = 0usize;
        while let Ok(Frame::Audio(a)) = dec.receive_frame() {
            assert_eq!(a.samples as usize, FRAME_LEN);
            // interleaved stereo → FRAME_LEN * 2 channels * 2 bytes.
            assert_eq!(a.data[0].len(), FRAME_LEN * 2 * 2);
            frames += 1;
            samples_total += a.data[0].len() / 2;
        }
        assert!(frames > 0, "LOAS packet produced no frames");
        // 32 access units × 1024 × 2 channels.
        assert_eq!(samples_total, 65_536);
    }

    #[test]
    fn loas_trait_matches_loas_decoder_pcm() {
        let Some(buf) = fixture_bytes_ext("aac-latm-stream", "latm") else {
            return;
        };
        // Reference: bare LoasDecoder.
        let mut reference = LoasDecoder::new();
        let ref_frames = reference.decode_all(&buf).expect("LoasDecoder");
        let mut ref_pcm: Vec<i16> = Vec::new();
        for f in &ref_frames {
            ref_pcm.extend_from_slice(&f.pcm);
        }

        // Trait path: one bulk packet.
        let mut pkt = Packet::new(0, TimeBase::new(1, 44_100), buf);
        pkt.pts = Some(0);
        let mut dec = make_decoder(&build_params(44_100, 2)).expect("decoder");
        dec.send_packet(&pkt).expect("send_packet");
        let mut trait_pcm: Vec<i16> = Vec::new();
        while let Ok(Frame::Audio(a)) = dec.receive_frame() {
            for c in a.data[0].as_chunks::<2>().0 {
                trait_pcm.push(i16::from_le_bytes([c[0], c[1]]));
            }
        }
        assert_eq!(trait_pcm, ref_pcm, "LOAS trait diverged from LoasDecoder");
    }

    #[test]
    fn probe_scores_loas_sync() {
        // 0x2B7 syncword (0x56, top 3 bits of next byte set).
        let pkt = [0x56u8, 0xE0, 0x00, 0x00];
        let tag = CodecTag::mp4_object_type(MP4_OBJECT_TYPE_AAC);
        let ctx = ProbeContext::new(&tag).packet(&pkt);
        assert!((probe_aac(&ctx) - 0.9).abs() < f32::EPSILON);
    }

    #[test]
    fn make_decoder_builds_and_reports_id() {
        let dec = make_decoder(&build_params(44_100, 2)).expect("decoder builds");
        assert_eq!(dec.codec_id().as_str(), CODEC_ID_STR);
    }

    #[test]
    fn make_decoder_defaults_without_hints() {
        let p = CodecParameters::audio(CodecId::new(CODEC_ID_STR));
        let _ = make_decoder(&p).expect("default-params decoder builds");
    }

    #[test]
    fn receive_without_packet_is_need_more() {
        let mut dec = make_decoder(&build_params(44_100, 2)).unwrap();
        match dec.receive_frame() {
            Err(Error::NeedMore) => {}
            other => panic!("expected NeedMore, got {other:?}"),
        }
    }

    #[test]
    fn mono_fixture_decodes_one_frame_per_packet() {
        let Some(buf) = fixture_bytes("aac-lc-mono-8000-16kbps-adts") else {
            return;
        };
        let packets = split_into_packets(&buf);
        assert!(!packets.is_empty(), "fixture yielded zero packets");

        let mut dec = make_decoder(&build_params(8_000, 1)).expect("decoder");
        let mut frames = 0usize;
        for pkt in &packets {
            dec.send_packet(pkt).expect("send_packet");
            loop {
                match dec.receive_frame() {
                    Ok(Frame::Audio(a)) => {
                        assert_eq!(a.samples as usize, FRAME_LEN);
                        assert_eq!(a.data.len(), 1, "interleaved single plane");
                        // mono → FRAME_LEN samples * 1 channel * 2 bytes.
                        assert_eq!(a.data[0].len(), FRAME_LEN * 2);
                        assert_eq!(a.pts, pkt.pts);
                        frames += 1;
                    }
                    Ok(other) => panic!("expected Audio, got {other:?}"),
                    Err(Error::NeedMore) => break,
                    Err(e) => panic!("receive_frame: {e}"),
                }
            }
        }
        assert_eq!(frames, packets.len(), "one frame per packet");
    }

    #[test]
    fn stereo_fixture_decodes_two_channel_planes() {
        let Some(buf) = fixture_bytes("aac-lc-intensity-stereo") else {
            return;
        };
        let packets = split_into_packets(&buf);
        let mut dec = make_decoder(&build_params(44_100, 2)).expect("decoder");
        dec.send_packet(&packets[0]).expect("send_packet 0");
        let Frame::Audio(a) = dec.receive_frame().expect("frame 0") else {
            panic!("expected AudioFrame");
        };
        assert_eq!(a.samples as usize, FRAME_LEN);
        // interleaved stereo → FRAME_LEN * 2 channels * 2 bytes.
        assert_eq!(a.data[0].len(), FRAME_LEN * 2 * 2);
    }

    #[test]
    fn trait_decode_matches_stream_decoder_pcm() {
        // The trait wrapper must produce byte-identical PCM to the
        // StreamDecoder it adapts (same persistent state, same order).
        let Some(buf) = fixture_bytes("aac-lc-mono-8000-16kbps-adts") else {
            return;
        };
        let mut reference = StreamDecoder::new();
        let ref_frames = reference.decode_all(&buf).expect("reference decode_all");
        let mut ref_pcm: Vec<i16> = Vec::new();
        for f in &ref_frames {
            ref_pcm.extend_from_slice(&f.pcm);
        }

        let packets = split_into_packets(&buf);
        let mut dec = make_decoder(&build_params(8_000, 1)).expect("decoder");
        let mut trait_pcm: Vec<i16> = Vec::new();
        for pkt in &packets {
            dec.send_packet(pkt).expect("send_packet");
            while let Ok(Frame::Audio(a)) = dec.receive_frame() {
                for c in a.data[0].as_chunks::<2>().0 {
                    trait_pcm.push(i16::from_le_bytes([c[0], c[1]]));
                }
            }
        }
        assert_eq!(
            trait_pcm, ref_pcm,
            "trait decode diverged from StreamDecoder"
        );
    }

    #[test]
    fn flush_then_receive_yields_eof_after_drain() {
        let Some(buf) = fixture_bytes("aac-lc-mono-8000-16kbps-adts") else {
            return;
        };
        let packets = split_into_packets(&buf);
        let mut dec = make_decoder(&build_params(8_000, 1)).unwrap();
        dec.send_packet(&packets[0]).unwrap();
        dec.flush().unwrap();
        let _ = dec.receive_frame().expect("pending frame drains");
        match dec.receive_frame() {
            Err(Error::Eof) => {}
            other => panic!("expected Eof, got {other:?}"),
        }
    }

    #[test]
    fn send_after_flush_is_rejected() {
        let Some(buf) = fixture_bytes("aac-lc-mono-8000-16kbps-adts") else {
            return;
        };
        let packets = split_into_packets(&buf);
        let mut dec = make_decoder(&build_params(8_000, 1)).unwrap();
        dec.flush().unwrap();
        assert!(dec.send_packet(&packets[0]).is_err());
    }

    #[test]
    fn reset_re_enables_send_and_restores_clean_state() {
        let Some(buf) = fixture_bytes("aac-lc-mono-8000-16kbps-adts") else {
            return;
        };
        let packets = split_into_packets(&buf);

        // Decode the first frame fresh, capture its PCM.
        let mut dec = make_decoder(&build_params(8_000, 1)).unwrap();
        dec.send_packet(&packets[0]).unwrap();
        let Frame::Audio(first_clean) = dec.receive_frame().unwrap() else {
            panic!("audio");
        };

        // Advance a few frames (building overlap state), flush, reset.
        for pkt in packets.iter().take(4) {
            dec.send_packet(pkt).unwrap();
            while let Ok(Frame::Audio(_)) = dec.receive_frame() {}
        }
        dec.flush().unwrap();
        dec.reset().unwrap();

        // After reset the first frame decodes byte-identically again —
        // proving the overlap / state was wiped.
        dec.send_packet(&packets[0]).unwrap();
        let Frame::Audio(first_again) = dec.receive_frame().unwrap() else {
            panic!("audio");
        };
        assert_eq!(
            first_again.data, first_clean.data,
            "reset did not restore the initial decode state"
        );
    }

    #[test]
    fn multi_frame_packet_emits_one_audio_frame_each() {
        // A packet carrying two concatenated ADTS frames must yield two
        // AudioFrames (the streaming case where a demuxer batches frames).
        let Some(buf) = fixture_bytes("aac-lc-mono-8000-16kbps-adts") else {
            return;
        };
        let packets = split_into_packets(&buf);
        assert!(packets.len() >= 2);
        let mut joined = packets[0].data.clone();
        joined.extend_from_slice(&packets[1].data);
        let mut pkt = Packet::new(0, TimeBase::new(1, 8_000), joined);
        pkt.pts = Some(0);

        let mut dec = make_decoder(&build_params(8_000, 1)).unwrap();
        dec.send_packet(&pkt).unwrap();
        let mut n = 0usize;
        while let Ok(Frame::Audio(_)) = dec.receive_frame() {
            n += 1;
        }
        assert_eq!(n, 2, "two ADTS frames in one packet → two AudioFrames");
    }

    // ───────────────────── probe + registration ─────────────────────

    /// Pack a minimal, structurally-valid 7-byte ADTS fixed/variable
    /// header (protection_absent, LC mono 44.1 kHz, `aac_frame_length`
    /// covering just the header) MSB-first so the probe vector cannot
    /// drift out of sync with `AdtsHeader::parse`.
    fn synth_adts_header() -> [u8; 7] {
        let mut bits: Vec<u8> = Vec::new();
        let mut push = |val: u32, n: u32| {
            for i in (0..n).rev() {
                bits.push(((val >> i) & 1) as u8);
            }
        };
        push(0xFFF, 12); // syncword
        push(0, 1); // ID = MPEG-4
        push(0, 2); // layer
        push(1, 1); // protection_absent
        push(1, 2); // profile = LC (AOT 2)
        push(4, 4); // sampling_frequency_index = 44100
        push(0, 1); // private_bit
        push(1, 3); // channel_configuration = mono
        push(0, 1); // original_copy
        push(0, 1); // home
        push(0, 1); // copyright_identification_bit
        push(0, 1); // copyright_identification_start
        push(7, 13); // aac_frame_length = 7 (header only)
        push(0x7FF, 11); // adts_buffer_fullness = VBR sentinel
        push(0, 2); // number_of_raw_data_blocks_in_frame - 1
        let mut out = [0u8; 7];
        for (i, chunk) in bits.chunks(8).enumerate() {
            let mut b = 0u8;
            for (j, &bit) in chunk.iter().enumerate() {
                b |= bit << (7 - j);
            }
            out[i] = b;
        }
        out
    }

    #[test]
    fn probe_scores_adts_sync() {
        let hdr = synth_adts_header();
        let tag = CodecTag::mp4_object_type(MP4_OBJECT_TYPE_AAC);
        let ctx = ProbeContext::new(&tag).packet(&hdr);
        // Confirm the test vector is a well-formed ADTS header first.
        assert!(AdtsHeader::parse(&hdr).is_ok(), "test ADTS header invalid");
        assert!((probe_aac(&ctx) - 1.0).abs() < f32::EPSILON);
    }

    #[test]
    fn probe_scores_low_for_non_adts() {
        let pkt = [0x00u8, 0x00, 0x00, 0x00];
        let tag = CodecTag::mp4_object_type(MP4_OBJECT_TYPE_AAC);
        let ctx = ProbeContext::new(&tag).packet(&pkt);
        assert!(probe_aac(&ctx) < 0.5);
    }

    #[test]
    fn probe_default_without_packet() {
        let tag = CodecTag::mp4_object_type(MP4_OBJECT_TYPE_AAC);
        let ctx = ProbeContext::new(&tag);
        assert!((probe_aac(&ctx) - 0.5).abs() < f32::EPSILON);
    }

    #[test]
    fn probe_uses_fixture_first_bytes() {
        let Some(buf) = fixture_bytes("aac-lc-mono-8000-16kbps-adts") else {
            return;
        };
        let tag = CodecTag::mp4_object_type(MP4_OBJECT_TYPE_AAC);
        let ctx = ProbeContext::new(&tag).packet(&buf);
        assert!((probe_aac(&ctx) - 1.0).abs() < f32::EPSILON);
    }

    #[test]
    fn register_installs_decoder_factory() {
        let mut reg = CodecRegistry::new();
        register_codecs(&mut reg);
        assert!(reg.has_decoder(&CodecId::new(CODEC_ID_STR)));
        let _ = reg
            .first_decoder(&build_params(44_100, 2))
            .expect("registry-built decoder");
    }

    #[test]
    fn register_claims_all_tags() {
        let mut reg = CodecRegistry::new();
        register_codecs(&mut reg);
        for tag in [
            CodecTag::mp4_object_type(MP4_OBJECT_TYPE_AAC),
            CodecTag::wave_format(WAVE_FORMAT_RAW_AAC1),
            CodecTag::wave_format(WAVE_FORMAT_MPEG_ADTS_AAC),
            CodecTag::fourcc(b"mp4a"),
            CodecTag::fourcc(b"aac "),
            CodecTag::matroska("A_AAC"),
        ] {
            let ctx = ProbeContext::new(&tag);
            assert_eq!(
                reg.resolve_tag_ref(&ctx).map(|c| c.as_str()),
                Some(CODEC_ID_STR),
                "tag {tag:?} did not resolve to aac",
            );
        }
    }

    /// The `sbr_downsampled` codec option: the HE-AAC v1 fixture
    /// decodes at the core 22.05 kHz rate with 1024 samples per
    /// channel per frame, and the mode survives `reset()`.
    #[test]
    fn sbr_downsampled_option_emits_core_rate() {
        let Some(buf) = fixture_bytes("he-aac-v1-stereo-44100-32kbps-adts") else {
            return;
        };
        let packets = split_into_packets(&buf);
        assert!(packets.len() > 2);

        let mut params = build_params(22_050, 2);
        params.options.insert("sbr_downsampled", "true");
        let mut dec = make_decoder(&params).unwrap();

        let run = |dec: &mut Box<dyn Decoder>, pkts: &[Packet]| -> Vec<AudioFrame> {
            let mut frames = Vec::new();
            for pkt in pkts {
                dec.send_packet(pkt).unwrap();
                while let Ok(Frame::Audio(f)) = dec.receive_frame() {
                    frames.push(f);
                }
            }
            frames
        };
        let frames = run(&mut dec, &packets[..2]);
        assert_eq!(frames.len(), 2);
        for f in &frames {
            assert_eq!(f.samples, 1024, "downsampled SBR frame length");
            assert_eq!(f.data[0].len(), 1024 * 2 * 2);
        }

        // reset() keeps the selected mode.
        dec.reset().unwrap();
        let frames2 = run(&mut dec, &packets[..2]);
        assert_eq!(frames2.len(), 2);
        assert_eq!(frames2[0].samples, 1024);
        assert_eq!(
            frames2[0].data[0], frames[0].data[0],
            "post-reset decode differs"
        );
    }
}
