//! Carriage regressions found by decoding streams other tools wrote:
//!
//! * a LOAS stream fed to the registry decoder one sync frame per
//!   packet (the `StreamMuxConfig()` is only in some of the frames);
//! * a LOAS stream whose first frames precede the first
//!   `StreamMuxConfig()`;
//! * ER AAC ELD access units configured by an `AudioSpecificConfig`
//!   (MP4 / LATM carriage).

use oxideav_aac::asc::AudioSpecificConfig;
use oxideav_aac::codec_decoder::make_decoder;
use oxideav_aac::encoder::{EncoderConfig, StreamEncoder};
use oxideav_aac::latm_writer::LoasWriter;
use oxideav_core::{CodecId, CodecParameters, Decoder, Frame, Packet, TimeBase};

fn signal(n: usize, channels: usize) -> Vec<i16> {
    (0..n * channels)
        .map(|i| {
            let t = (i / channels) as f64;
            let c = (i % channels) as f64;
            (9000.0 * (0.031 * (1.0 + 0.3 * c) * t).sin() + 2500.0 * (0.27 * t + c).sin()) as i16
        })
        .collect()
}

fn decode(dec: &mut dyn Decoder, packets: &[Vec<u8>]) -> Vec<i16> {
    let mut out = Vec::new();
    for p in packets {
        dec.send_packet(&Packet::new(0, TimeBase::new(1, 48_000), p.clone()))
            .unwrap();
        while let Ok(Frame::Audio(a)) = dec.receive_frame() {
            out.extend(
                a.data[0]
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .map(|b| i16::from_le_bytes(*b)),
            );
        }
    }
    out
}

fn bare(extradata: &[u8]) -> Box<dyn Decoder> {
    let mut p = CodecParameters::audio(CodecId::new("aac"));
    p.extradata = extradata.to_vec();
    make_decoder(&p).unwrap()
}

/// AAC LC access units, their ASC, and the LOAS frames carrying them
/// with the configuration in every eighth frame.
fn lc_loas() -> (Vec<u8>, Vec<Vec<u8>>, Vec<Vec<u8>>) {
    let mut enc = StreamEncoder::new(EncoderConfig::new(48_000, 2, 128_000)).unwrap();
    enc.set_raw(true);
    let aus = enc.encode_all_access_units(&signal(20 * 1024, 2)).unwrap();
    let asc = enc.audio_specific_config().unwrap();
    let (_, bits) = AudioSpecificConfig::parse(&asc).unwrap();
    let mut w = LoasWriter::new(asc.clone(), bits as u32, 8).unwrap();
    let frames = aus.iter().map(|au| w.write_frame(au).unwrap()).collect();
    (asc, aus, frames)
}

#[test]
fn loas_one_sync_frame_per_packet() {
    let (asc, aus, frames) = lc_loas();
    let want = decode(&mut *bare(&asc), &aus);
    assert_eq!(want.len(), aus.len() * 1024 * 2);
    let plain = || make_decoder(&CodecParameters::audio(CodecId::new("aac"))).unwrap();
    // One frame per packet: only frames 0, 8, 16 carry the config.
    assert_eq!(decode(&mut *plain(), &frames), want);
    // Three frames per packet, and the whole stream in one.
    let grouped: Vec<Vec<u8>> = frames.chunks(3).map(|c| c.concat()).collect();
    assert_eq!(decode(&mut *plain(), &grouped), want);
    assert_eq!(decode(&mut *plain(), &[frames.concat()]), want);
}

#[test]
fn loas_frames_ahead_of_the_first_config_are_decoded_under_it() {
    let (asc, aus, frames) = lc_loas();
    // Drop the first frame: frames 1..=7 say useSameStreamMux with no
    // configuration seen yet; frame 8 brings it.
    let want = decode(&mut *bare(&asc), &aus[1..]);
    let plain = || make_decoder(&CodecParameters::audio(CodecId::new("aac"))).unwrap();
    let mut dec = plain();
    // Nothing comes out (and nothing fails) until the config arrives.
    assert!(decode(&mut *dec, &frames[1..8]).is_empty());
    let mut got = decode(&mut *dec, &frames[8..9]);
    assert_eq!(got.len(), 8 * 1024 * 2, "the seven held frames + frame 8");
    got.extend(decode(&mut *dec, &frames[9..]));
    assert_eq!(got, want);
    // The same through one buffer.
    assert_eq!(decode(&mut *plain(), &[frames[1..].concat()]), want);
}

#[test]
fn eld_access_units_decode_from_an_audio_specific_config() {
    for (frame_len, channels) in [(512usize, 1u8), (512, 2), (480, 2)] {
        let cfg = EncoderConfig::new(48_000, channels, 64_000 * u32::from(channels));
        let mut enc = StreamEncoder::new_eld(cfg, frame_len).unwrap();
        let ch = usize::from(channels);
        let aus = enc
            .encode_all_access_units(&signal(12 * frame_len, ch))
            .unwrap();
        let asc = enc.audio_specific_config().unwrap();
        let (parsed, bits) = AudioSpecificConfig::parse(&asc).unwrap();
        assert_eq!(parsed.aot, 39);

        // The direct ER entry point is the reference.
        let mut direct = oxideav_aac::decode::StreamDecoder::new();
        direct.set_frame_family(oxideav_aac::latm::asc_frame_family(&parsed));
        let mut want = Vec::new();
        for au in &aus {
            want.extend(
                direct
                    .decode_er_raw_data_block(
                        39,
                        parsed.sampling_frequency_index,
                        48_000,
                        channels,
                        Default::default(),
                        au,
                    )
                    .unwrap()
                    .pcm,
            );
        }
        assert!(want.iter().any(|&s| s.unsigned_abs() > 1000));

        // MP4 carriage: bare access units + extradata.
        let mut dec = bare(&asc);
        assert_eq!(decode(&mut *dec, &aus), want, "{frame_len} {channels}");
        let out = dec.output_params().unwrap();
        assert_eq!(out.sample_rate, Some(48_000));
        assert_eq!(out.channels, Some(u16::from(channels)));

        // LOAS carriage.
        let mut w = LoasWriter::new(asc.clone(), bits as u32, 4).unwrap();
        let frames: Vec<Vec<u8>> = aus.iter().map(|au| w.write_frame(au).unwrap()).collect();
        let mut dec = make_decoder(&CodecParameters::audio(CodecId::new("aac"))).unwrap();
        assert_eq!(
            decode(&mut *dec, &frames),
            want,
            "{frame_len} {channels} LOAS"
        );
    }
}

/// Drop the leading `program_config_element()` from an ADTS frame's
/// `raw_data_block()` (the frame is re-headed for its new length).
fn without_pce(frame: &[u8]) -> Vec<u8> {
    use oxideav_aac::adts::AdtsHeader;
    use oxideav_core::bits::{BitReader, BitWriter};
    let (mut header, off) = AdtsHeader::parse(frame).unwrap();
    let payload = &frame[off..];
    let mut r = BitReader::new(payload);
    assert_eq!(r.read_u32(3).unwrap(), 5, "ID_PCE leads the block");
    oxideav_aac::pce::Pce::parse(&mut r, 0).unwrap();
    let mut w = BitWriter::new();
    while r.bit_position() < payload.len() as u64 * 8 {
        w.write_u32(r.read_u32(1).unwrap(), 1);
    }
    let body = w.finish();
    header.aac_frame_length = (off + body.len()) as u16;
    let mut out = header.write().unwrap().to_vec();
    out.extend_from_slice(&body);
    out
}

/// MPEG-4 ADTS with `channel_configuration == 0`: frames ahead of the
/// first `program_config_element()` produce no output until it
/// arrives (ISO/IEC 14496-3 §1.A.3.2.1), then come out — in the same
/// channel order as every later frame.
#[test]
fn adts_frames_ahead_of_the_first_pce_wait_for_it() {
    use oxideav_aac::adts::AdtsHeader;
    use oxideav_core::ChannelLayout;
    let positions = ChannelLayout::Surround71.positions_owned();
    let mut enc =
        StreamEncoder::with_layout(EncoderConfig::new(48_000, 8, 384_000), &positions).unwrap();
    let stream = enc.encode_all(&signal(12 * 1024, 8)).unwrap();
    let mut frames: Vec<Vec<u8>> = Vec::new();
    let mut pos = 0;
    while pos < stream.len() {
        let (h, _) = AdtsHeader::parse(&stream[pos..]).unwrap();
        assert_eq!(h.channel_configuration, 0);
        frames.push(stream[pos..pos + h.aac_frame_length as usize].to_vec());
        pos += h.aac_frame_length as usize;
    }
    let plain = || make_decoder(&CodecParameters::audio(CodecId::new("aac"))).unwrap();
    let mut reference = plain();
    let want = decode(&mut *reference, &frames);
    assert_eq!(
        reference.output_params().unwrap().channel_layout,
        Some(ChannelLayout::Surround71)
    );

    // The element only in frame 5 (and none before or after).
    let sparse: Vec<Vec<u8>> = frames
        .iter()
        .enumerate()
        .map(|(i, f)| if i == 5 { f.clone() } else { without_pce(f) })
        .collect();
    let mut dec = plain();
    assert!(
        decode(&mut *dec, &sparse[..5]).is_empty(),
        "held, no output"
    );
    let mut got = decode(&mut *dec, &sparse[5..6]);
    assert_eq!(got.len(), 6 * 1024 * 8, "five held frames + frame 5");
    got.extend(decode(&mut *dec, &sparse[6..]));
    assert_eq!(got, want);
    assert_eq!(
        dec.output_params().unwrap().channel_layout,
        Some(ChannelLayout::Surround71)
    );
    // One packet holding the whole stream behaves the same.
    assert_eq!(decode(&mut *plain(), &[sparse.concat()]), want);
}
