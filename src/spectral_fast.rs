//! Table-driven forms of the spectrum Huffman books (Tables 4.A.2 …
//! 4.A.12) for the hot paths: one lookup per codeword on the decode
//! side, one lookup per tuple for its bit cost on the encode side.
//!
//! The tables are derived once, at first use, from the transcribed
//! `(length, codeword)` rows of [`crate::spectrum_huffman`] and the
//! Table 4.95 book geometry; nothing here is a second source of truth.
//! Every entry point returns `None` whenever the plain path would not
//! take the common case (not enough bits left to look a whole word up,
//! a coefficient outside the book), and the caller then runs that
//! plain path, which also owns every error.

use std::sync::OnceLock;

use oxideav_core::bits::BitReader;

use crate::spectral_codebook::{MAX_QUANT, table_4_95};

/// One spectrum book, indexed for speed.
pub(crate) struct FastBook {
    /// Coefficients per codeword (2 or 4).
    pub(crate) dim: usize,
    /// Magnitudes are coded and sign bits follow the codeword.
    pub(crate) unsigned: bool,
    /// The ESC book: an in-band 16 announces an escape sequence.
    esc: bool,
    /// Largest in-band magnitude.
    lav: i32,
    /// Radix of the §4.6.3.3 index: `lav + 1` or `2 * lav + 1`.
    modulus: i32,
    /// Offset added to a signed coefficient to make it a digit.
    offset: i32,
    /// Longest codeword of the book, in bits.
    max_len: u32,
    /// Codeword length per index.
    lens: Vec<u8>,
    /// The coefficients of each index (magnitudes for an unsigned
    /// book), low frequency first.
    tuples: Vec<[i8; 4]>,
    /// For every `max_len`-bit window that starts with a codeword:
    /// `(index << 5) | length`. 0 where no codeword matches.
    direct: Vec<u16>,
}

fn build(cb: u8) -> Option<FastBook> {
    let row = table_4_95(cb).ok()?;
    let dim = usize::from(row.dimension?);
    let unsigned = row.is_unsigned();
    // The in-band LAV: the ESC book codes 0..=16 in band.
    let lav = if cb == 11 { 16 } else { row.lav? as i32 };
    let (modulus, offset) = if unsigned {
        (lav + 1, 0)
    } else {
        (2 * lav + 1, lav)
    };
    let entries = (modulus as usize).pow(dim as u32);
    let mut lens = Vec::with_capacity(entries);
    let mut codes = Vec::with_capacity(entries);
    let mut tuples = Vec::with_capacity(entries);
    for idx in 0..entries {
        let (len, code) = crate::spectral_data::codeword(cb, idx as u32).ok()?;
        lens.push(len);
        codes.push(code);
        let mut rest = idx as i32;
        let mut tuple = [0i8; 4];
        for slot in tuple[..dim].iter_mut().rev() {
            *slot = (rest % modulus - offset) as i8;
            rest /= modulus;
        }
        tuples.push(tuple);
    }
    let max_len = u32::from(*lens.iter().max()?);
    let mut direct = vec![0u16; 1 << max_len];
    for (idx, (&len, &code)) in lens.iter().zip(&codes).enumerate() {
        let shift = max_len - u32::from(len);
        let first = (u32::from(code) << shift) as usize;
        let entry = ((idx as u16) << 5) | u16::from(len);
        for slot in &mut direct[first..first + (1usize << shift)] {
            *slot = entry;
        }
    }
    Some(FastBook {
        dim,
        unsigned,
        esc: cb == 11,
        lav,
        modulus,
        offset,
        max_len,
        lens,
        tuples,
        direct,
    })
}

/// The indexed form of spectrum book `cb` (1..=11).
pub(crate) fn book(cb: u8) -> Option<&'static FastBook> {
    static BOOKS: OnceLock<Vec<Option<FastBook>>> = OnceLock::new();
    BOOKS
        .get_or_init(|| (0..=11).map(build).collect())
        .get(usize::from(cb))?
        .as_ref()
}

impl FastBook {
    /// Decode one codeword: its coefficients (magnitudes for an
    /// unsigned book). `None` — nothing consumed — when fewer bits
    /// than the book's longest codeword remain or no codeword
    /// matches.
    #[inline]
    pub(crate) fn decode(&self, reader: &mut BitReader<'_>) -> Option<[i8; 4]> {
        let window = reader.peek_u32(self.max_len).ok()?;
        let entry = self.direct[window as usize];
        if entry == 0 {
            return None;
        }
        reader.consume(u32::from(entry & 31)).ok()?;
        Some(self.tuples[usize::from(entry >> 5)])
    }

    /// Exact wire cost of one tuple: codeword, sign bits, escape
    /// sequences. `None` when a coefficient is outside the book.
    #[inline]
    pub(crate) fn bits(&self, coeffs: &[i32]) -> Option<u32> {
        let mut idx = 0i32;
        let mut extra = 0u32;
        for &v in &coeffs[..self.dim] {
            let digit = if self.unsigned {
                let mut a = v.abs();
                if a != 0 {
                    extra += 1;
                }
                if self.esc && a >= 16 {
                    if a > MAX_QUANT {
                        return None;
                    }
                    // escape_prefix of N ones, a separator, an
                    // (N + 4)-bit word: N = floor(log2(a)) - 4.
                    extra += 2 * (27 - a.leading_zeros()) + 5;
                    a = 16;
                }
                if a > self.lav {
                    return None;
                }
                a
            } else {
                if v.abs() > self.lav {
                    return None;
                }
                v + self.offset
            };
            idx = idx * self.modulus + digit;
        }
        Some(u32::from(self.lens[idx as usize]) + extra)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::spectral_data::{decode_codeword, tuple_bits_plain};
    use oxideav_core::bits::BitWriter;

    /// The lookup decodes every codeword of every book to the tuple
    /// the bit-serial decoder and the §4.6.3.3 index arithmetic give,
    /// with any bits behind it.
    #[test]
    fn lookup_matches_the_bit_serial_decoder() {
        for cb in 1..=11u8 {
            let b = book(cb).unwrap();
            for idx in 0..b.lens.len() as u32 {
                let (len, code) = crate::spectral_data::codeword(cb, idx).unwrap();
                for tail in [0u32, 0xFFFF, 0xA5A5] {
                    let mut w = BitWriter::new();
                    w.write_u32(u32::from(code), u32::from(len));
                    w.write_u32(tail, 16);
                    let buf = w.finish();
                    let mut slow = BitReader::new(&buf);
                    let want = decode_codeword(&mut slow, cb).unwrap();
                    assert_eq!(want, idx);
                    let tuple = crate::spectral_codebook::decode_index_to_tuple(cb, idx).unwrap();
                    let mut fast = BitReader::new(&buf);
                    let got = b.decode(&mut fast).unwrap();
                    assert_eq!(
                        fast.bit_position(),
                        slow.bit_position(),
                        "book {cb} idx {idx}"
                    );
                    for k in 0..4 {
                        assert_eq!(i32::from(got[k]), tuple[k], "book {cb} idx {idx}");
                    }
                }
                // With nothing behind the codeword the lookup either
                // agrees or declines.
                let mut w = BitWriter::new();
                w.write_u32(u32::from(code), u32::from(len));
                let buf = w.finish();
                let mut fast = BitReader::new(&buf);
                if let Some(got) = b.decode(&mut fast) {
                    assert_eq!(fast.bit_position(), u64::from(len));
                    assert_eq!(got, b.tuples[idx as usize]);
                } else {
                    assert_eq!(fast.bit_position(), 0);
                }
            }
        }
    }

    /// The cost lookup equals the plain count over each book's whole
    /// domain and just outside it, escapes included.
    #[test]
    fn cost_lookup_matches_the_plain_count() {
        let values: Vec<i32> = (-18..=18)
            .chain([
                31, 32, 33, 63, 64, 1000, 4095, 4096, 8191, 8192, -8191, -8192, -100,
            ])
            .collect();
        for cb in 1..=11u8 {
            let b = book(cb).unwrap();
            let mut tuple = [0i32; 4];
            let mut count = 0u32;
            // Every pair (and, for quads, the pair in both halves).
            for &x in &values {
                for &y in &values {
                    for shape in 0..2 {
                        tuple = [0; 4];
                        if b.dim == 2 {
                            tuple[0] = x;
                            tuple[1] = y;
                        } else if shape == 0 {
                            tuple = [x, y, x.signum(), 0];
                        } else {
                            tuple = [0, y.signum(), x, y];
                        }
                        let plain = tuple_bits_plain(cb, b.dim, &tuple[..b.dim]).ok();
                        assert_eq!(b.bits(&tuple), plain, "book {cb} {tuple:?}");
                        count += u32::from(plain.is_some());
                    }
                }
            }
            assert!(count > 8, "book {cb}");
            let _ = tuple;
        }
    }
}
