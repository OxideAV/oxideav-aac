//! ER channel streams store an RVLC `scale_factor_data()` by error
//! sensitivity category (ISO/IEC 14496-3 §4.5.2.4.1 category table,
//! §4.5.2.4.2 "dependency structure according to category numbers"):
//! `rvlc_cod_sf` and `rvlc_esc_sf` are category 2 and follow the
//! channel stream's whole category-1 run; every other data element of
//! the block — `sf_concealment`, `rev_global_gain`,
//! `length_of_rvlc_sf`, the 9-bit `dpcm_noise_nrg` start value,
//! `sf_escapes_present`, `length_of_rvlc_escapes`,
//! `dpcm_noise_last_position` — is category 1 and keeps its place, in
//! syntax order. `tns_data()` (category 3) comes after the codewords.

use oxideav_aac::asc::AacResilienceFlags;
use oxideav_aac::ics_body::IcsBody;
use oxideav_aac::ics_info::{IcsInfo, WindowSequence, WindowShape};
use oxideav_aac::rvlc::{rvlc_encode, rvlc_esc_encode};
use oxideav_aac::scale_factor_data::{ErScaleFactorData, ScaleFactorData, ScaleFactorEntry};
use oxideav_aac::section_data::{Section, SectionData};
use oxideav_aac::tns_data::TnsData;
use oxideav_core::bits::{BitReader, BitWriter};

const AOT_ER_AAC_LC: u8 = 17;
const FS: u8 = 4;
const RVLC_ONLY: AacResilienceFlags = AacResilienceFlags {
    section_data: false,
    scalefactor_data: true,
    spectral_data: false,
};

fn ics(max_sfb: u8) -> IcsInfo {
    let mut bw = BitWriter::new();
    bw.write_u32(0, 1); // ics_reserved_bit
    bw.write_u32(0, 2); // ONLY_LONG_SEQUENCE
    bw.write_u32(0, 1); // window_shape
    bw.write_u32(u32::from(max_sfb), 6);
    bw.write_u32(0, 1); // predictor_data_present / ltp
    let buf = bw.finish();
    let info = IcsInfo::parse(&mut BitReader::new(&buf), AOT_ER_AAC_LC, FS, false).unwrap();
    assert_eq!(info.window_sequence, WindowSequence::OnlyLong);
    assert_eq!(info.window_shape, WindowShape::Sine);
    info
}

/// Four bands: spectrum (book 5), noise, noise, spectrum (book 5).
fn sections() -> SectionData {
    SectionData {
        sections: vec![vec![
            Section {
                codebook: 5,
                start: 0,
                end: 1,
            },
            Section {
                codebook: 13,
                start: 1,
                end: 3,
            },
            Section {
                codebook: 5,
                start: 3,
                end: 4,
            },
        ]],
        sfb_cb: vec![vec![5, 13, 13, 5]],
    }
}

fn put(bw: &mut BitWriter, (len, code): (u8, u32)) {
    bw.write_u32(code, u32::from(len));
}

/// The wire layout, written field by field from the standard's
/// category table, parses to the deltas that went in.
#[test]
fn hand_built_category_order_parses() {
    let info = ics(4);
    let section = sections();
    // Deltas: spectrum +2, noise start value 300, noise delta -9 (an
    // escape: -7 and magnitude 2), spectrum -1.
    let cw = [
        rvlc_encode(2).unwrap(),
        rvlc_encode(-7).unwrap(),
        rvlc_encode(-1).unwrap(),
    ];
    let esc = rvlc_esc_encode(2).unwrap();
    let rvlc_bits: u32 = cw.iter().map(|c| u32::from(c.0)).sum();

    let mut bw = BitWriter::new();
    bw.write_u32(140, 8); // global_gain
    info.write(&mut bw, AOT_ER_AAC_LC, FS, false).unwrap();
    section.write(&mut bw, WindowSequence::OnlyLong, 4).unwrap();
    // scale_factor_data(), category 1.
    bw.write_u32(1, 1); // sf_concealment
    bw.write_u32(141, 8); // rev_global_gain
    bw.write_u32(rvlc_bits + 9, 9); // length_of_rvlc_sf counts the PNS start value
    bw.write_u32(300, 9); // dpcm_noise_nrg (first PNS band)
    bw.write_u32(1, 1); // sf_escapes_present
    bw.write_u32(u32::from(esc.0), 8); // length_of_rvlc_escapes
    bw.write_u32(291, 9); // dpcm_noise_last_position
    // The rest of category 1.
    bw.write_u32(0, 1); // pulse_data_present
    bw.write_u32(1, 1); // tns_data_present
    bw.write_u32(0, 1); // gain_control_data_present
    // Category 2: rvlc_cod_sf, then rvlc_esc_sf.
    for c in cw {
        put(&mut bw, c);
    }
    put(&mut bw, esc);
    // Category 3: tns_data() with no filter (n_filt = 0, 2 bits).
    bw.write_u32(0, 2);
    let end = bw.bit_position();
    bw.write_u32(0x5A5A, 16); // spectral data would start here
    let buf = bw.finish();

    let mut br = BitReader::new(&buf);
    let body = IcsBody::parse_er(&mut br, AOT_ER_AAC_LC, FS, false, RVLC_ONLY).unwrap();
    assert_eq!(br.bit_position(), end);
    assert_eq!(body.spectral_data_bit_offset, end);
    let er = body.er_scale_factor_data.as_ref().unwrap();
    assert!(er.sf_concealment);
    assert_eq!(er.rev_global_gain, 141);
    assert_eq!(er.dpcm_noise_last_position, Some(291));
    assert_eq!(
        er.data.entries,
        vec![vec![
            ScaleFactorEntry::Dpcm(2),
            ScaleFactorEntry::NoisePcm(300),
            ScaleFactorEntry::NoiseDpcm(-9),
            ScaleFactorEntry::Dpcm(-1),
        ]]
    );
    assert!(body.tns_data_present);
    assert_eq!(body.tns_data.as_ref().map(|t| t.windows.len()), Some(1));

    // The syntax-order reading of the same bytes is a different
    // stream: the two orders cannot be confused.
    let mut br = BitReader::new(&buf);
    br.skip(8).unwrap();
    IcsInfo::parse(&mut br, AOT_ER_AAC_LC, FS, false).unwrap();
    SectionData::parse(&mut br, WindowSequence::OnlyLong, 1, 4).unwrap();
    let syntax = ErScaleFactorData::parse(&mut br, &section.sfb_cb, WindowSequence::OnlyLong);
    assert!(syntax.is_err() || syntax.unwrap().data.entries != er.data.entries);
}

/// Writer and parser agree over every shape of the block: intensity
/// bands with their backward seed, PNS with and without escapes,
/// escapes on each kind of record.
#[test]
fn write_er_parse_er_round_trip() {
    let info = ics(6);
    let cases: Vec<(Vec<u8>, ErScaleFactorData)> = vec![
        // Plain spectrum bands, no escapes.
        (
            vec![5, 5, 0, 5, 5, 5],
            er(vec![d(0), d(3), d(-6), d(1), d(0)], None, None),
        ),
        // Escapes on spectrum bands.
        (
            vec![5, 5, 5, 5, 5, 5],
            er(vec![d(0), d(20), d(-33), d(7), d(-7), d(6)], None, None),
        ),
        // PNS without escapes: no dpcm_noise_last_position.
        (
            vec![5, 13, 13, 5, 13, 5],
            er(vec![d(1), pcm(17), n(2), d(-2), n(-5), d(0)], None, None),
        ),
        // PNS with escapes: dpcm_noise_last_position present.
        (
            vec![13, 5, 13, 5, 13, 5],
            er(
                vec![pcm(511), d(9), n(-12), d(-2), n(30), d(0)],
                None,
                Some(123),
            ),
        ),
        // Intensity bands (dpcm_is_last_position closes the RVLC part),
        // with an escaped backward seed.
        (
            vec![5, 15, 14, 5, 15, 13],
            er(
                vec![d(0), i(4), i(-8), d(2), i(1), pcm(40)],
                Some(-11),
                Some(40),
            ),
        ),
        (
            vec![15, 15, 0, 0, 15, 5],
            er(vec![i(0), i(1), i(-1), d(0)], Some(3), None),
        ),
    ];
    for (k, (books, er)) in cases.into_iter().enumerate() {
        let section = one_band_sections(&books);
        let mut body = empty_body(140, section.clone(), er.clone());
        body.tns_data_present = k % 2 == 0;
        if body.tns_data_present {
            body.tns_data = Some(no_filter_tns());
        }
        let mut bw = BitWriter::new();
        body.write_with_ics_info_er(&mut bw, &info, AOT_ER_AAC_LC, RVLC_ONLY)
            .unwrap_or_else(|e| panic!("case {k}: {e}"));
        let bits = bw.bit_position();
        let buf = bw.finish();
        let mut br = BitReader::new(&buf);
        let parsed =
            IcsBody::parse_with_ics_info_er(&mut br, &info, AOT_ER_AAC_LC, false, RVLC_ONLY)
                .unwrap_or_else(|e| panic!("case {k}: {e}"));
        assert_eq!(br.bit_position(), bits, "case {k}");
        assert_eq!(parsed.er_scale_factor_data.as_ref(), Some(&er), "case {k}");
        assert_eq!(parsed.tns_data_present, body.tns_data_present, "case {k}");

        // The category-1 fields sit directly behind section_data():
        // sf_concealment, rev_global_gain, then length_of_rvlc_sf.
        let mut br = BitReader::new(&buf);
        br.skip(8).unwrap();
        SectionData::parse(&mut br, WindowSequence::OnlyLong, 1, 6).unwrap();
        let head =
            ErScaleFactorData::parse_category_1(&mut br, &section.sfb_cb, WindowSequence::OnlyLong)
                .unwrap();
        assert_eq!(head.rev_global_gain, er.rev_global_gain);
        assert_eq!(head.noise_pcm.is_some(), books.contains(&13));
        assert_eq!(head.dpcm_noise_last_position, er.dpcm_noise_last_position);
        // pulse_data_present, tns_data_present, gain_control_data_present.
        let flags = br.read_u32(3).unwrap();
        assert_eq!(flags, u32::from(body.tns_data_present) << 1, "case {k}");
        // Then exactly the codeword bits, then tns_data().
        let tail = bits - br.bit_position();
        let tns_bits = if body.tns_data_present { 2 } else { 0 };
        assert_eq!(tail, head.codeword_bits().unwrap() + tns_bits, "case {k}");
    }
}

fn d(v: i8) -> ScaleFactorEntry {
    ScaleFactorEntry::Dpcm(v)
}
fn n(v: i8) -> ScaleFactorEntry {
    ScaleFactorEntry::NoiseDpcm(v)
}
fn i(v: i8) -> ScaleFactorEntry {
    ScaleFactorEntry::Intensity(v)
}
fn pcm(v: u16) -> ScaleFactorEntry {
    ScaleFactorEntry::NoisePcm(v)
}

fn er(
    entries: Vec<ScaleFactorEntry>,
    is_last: Option<i16>,
    noise_last: Option<u16>,
) -> ErScaleFactorData {
    ErScaleFactorData {
        sf_concealment: false,
        rev_global_gain: 99,
        data: ScaleFactorData {
            entries: vec![entries],
        },
        dpcm_is_last_position: is_last,
        dpcm_noise_last_position: noise_last,
    }
}

/// One section per run of equal codebooks.
fn one_band_sections(books: &[u8]) -> SectionData {
    let mut sections = Vec::new();
    let mut start = 0usize;
    while start < books.len() {
        let mut end = start + 1;
        while end < books.len() && books[end] == books[start] {
            end += 1;
        }
        sections.push(Section {
            codebook: books[start],
            start: start as u8,
            end: end as u8,
        });
        start = end;
    }
    SectionData {
        sections: vec![sections],
        sfb_cb: vec![books.to_vec()],
    }
}

fn no_filter_tns() -> TnsData {
    let buf = [0u8; 1];
    TnsData::parse(&mut BitReader::new(&buf), WindowSequence::OnlyLong).unwrap()
}

fn empty_body(global_gain: u8, section_data: SectionData, er: ErScaleFactorData) -> IcsBody {
    IcsBody {
        global_gain,
        ics_info: None,
        section_data,
        scale_factor_data: er.data.clone(),
        pulse_data_present: false,
        pulse_data: None,
        tns_data_present: false,
        tns_data: None,
        gain_control_data_present: false,
        gain_control_data: None,
        spectral_data_bit_offset: 0,
        er_scale_factor_data: Some(er),
        reordered_spectral_lengths: None,
    }
}
