//! 5x7 ASCII bitmap font (printable 0x20..=0x7E) for the status display.
//!
//! Origin: hand-made for this project. Each glyph below was drawn here as
//! seven rows of five pixels (`0b10000` = leftmost pixel), in the usual 5x7
//! dot-matrix style of character LCDs; it is not copied from a font file.
//! Licensed with the rest of the repository (GPL-3.0-only).
//!
//! The rows are kept in source because they are reviewable as pictures;
//! [`glyph_columns`] turns them at compile time into the column bytes an
//! SSD1306 page expects (bit 0 = top pixel, bit 6 = bottom row, bit 7 blank).

/// Glyph width in pixels.
pub const GLYPH_WIDTH: usize = 5;

/// Glyph height in pixels (rows drawn); the 8th row of a page stays blank as
/// line spacing.
pub const GLYPH_HEIGHT: usize = 7;

/// First character in the table (space).
pub const FIRST_CHAR: u8 = 0x20;

/// Last character in the table (`~`).
pub const LAST_CHAR: u8 = 0x7E;

/// Number of glyphs: every printable ASCII character.
pub const GLYPH_COUNT: usize = (LAST_CHAR - FIRST_CHAR + 1) as usize;

/// Character drawn for bytes outside [`FIRST_CHAR`]..=[`LAST_CHAR`].
pub const FALLBACK_CHAR: u8 = b'?';

/// Glyph rows, top to bottom, indexed by `char - FIRST_CHAR`.
#[rustfmt::skip]
const ROWS: [[u8; GLYPH_HEIGHT]; GLYPH_COUNT] = [
    [0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000], // ' '
    [0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00000, 0b00100], // '!'
    [0b01010, 0b01010, 0b01010, 0b00000, 0b00000, 0b00000, 0b00000], // '"'
    [0b01010, 0b01010, 0b11111, 0b01010, 0b11111, 0b01010, 0b01010], // '#'
    [0b00100, 0b01111, 0b10100, 0b01110, 0b00101, 0b11110, 0b00100], // '$'
    [0b11000, 0b11001, 0b00010, 0b00100, 0b01000, 0b10011, 0b00011], // '%'
    [0b01100, 0b10010, 0b10100, 0b01000, 0b10101, 0b10010, 0b01101], // '&'
    [0b01100, 0b00100, 0b01000, 0b00000, 0b00000, 0b00000, 0b00000], // '\''
    [0b00010, 0b00100, 0b01000, 0b01000, 0b01000, 0b00100, 0b00010], // '('
    [0b01000, 0b00100, 0b00010, 0b00010, 0b00010, 0b00100, 0b01000], // ')'
    [0b00000, 0b00100, 0b10101, 0b01110, 0b10101, 0b00100, 0b00000], // '*'
    [0b00000, 0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00000], // '+'
    [0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b00100, 0b01000], // ','
    [0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000], // '-'
    [0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b01100], // '.'
    [0b00000, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b00000], // '/'
    [0b01110, 0b10001, 0b10011, 0b10101, 0b11001, 0b10001, 0b01110], // '0'
    [0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110], // '1'
    [0b01110, 0b10001, 0b00001, 0b00010, 0b00100, 0b01000, 0b11111], // '2'
    [0b11111, 0b00010, 0b00100, 0b00010, 0b00001, 0b10001, 0b01110], // '3'
    [0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010], // '4'
    [0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110], // '5'
    [0b00110, 0b01000, 0b10000, 0b11110, 0b10001, 0b10001, 0b01110], // '6'
    [0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000], // '7'
    [0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110], // '8'
    [0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00010, 0b01100], // '9'
    [0b00000, 0b01100, 0b01100, 0b00000, 0b01100, 0b01100, 0b00000], // ':'
    [0b00000, 0b01100, 0b01100, 0b00000, 0b01100, 0b00100, 0b01000], // ';'
    [0b00010, 0b00100, 0b01000, 0b10000, 0b01000, 0b00100, 0b00010], // '<'
    [0b00000, 0b00000, 0b11111, 0b00000, 0b11111, 0b00000, 0b00000], // '='
    [0b01000, 0b00100, 0b00010, 0b00001, 0b00010, 0b00100, 0b01000], // '>'
    [0b01110, 0b10001, 0b00001, 0b00010, 0b00100, 0b00000, 0b00100], // '?'
    [0b01110, 0b10001, 0b00001, 0b01101, 0b10101, 0b10101, 0b01110], // '@'
    [0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001], // 'A'
    [0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110], // 'B'
    [0b01110, 0b10001, 0b10000, 0b10000, 0b10000, 0b10001, 0b01110], // 'C'
    [0b11100, 0b10010, 0b10001, 0b10001, 0b10001, 0b10010, 0b11100], // 'D'
    [0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111], // 'E'
    [0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000], // 'F'
    [0b01110, 0b10001, 0b10000, 0b10111, 0b10001, 0b10001, 0b01111], // 'G'
    [0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001], // 'H'
    [0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110], // 'I'
    [0b00111, 0b00010, 0b00010, 0b00010, 0b00010, 0b10010, 0b01100], // 'J'
    [0b10001, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010, 0b10001], // 'K'
    [0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111], // 'L'
    [0b10001, 0b11011, 0b10101, 0b10101, 0b10001, 0b10001, 0b10001], // 'M'
    [0b10001, 0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001], // 'N'
    [0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110], // 'O'
    [0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000], // 'P'
    [0b01110, 0b10001, 0b10001, 0b10001, 0b10101, 0b10010, 0b01101], // 'Q'
    [0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001], // 'R'
    [0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110], // 'S'
    [0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100], // 'T'
    [0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110], // 'U'
    [0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100], // 'V'
    [0b10001, 0b10001, 0b10001, 0b10101, 0b10101, 0b10101, 0b01010], // 'W'
    [0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001], // 'X'
    [0b10001, 0b10001, 0b10001, 0b01010, 0b00100, 0b00100, 0b00100], // 'Y'
    [0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b11111], // 'Z'
    [0b01110, 0b01000, 0b01000, 0b01000, 0b01000, 0b01000, 0b01110], // '['
    [0b00000, 0b10000, 0b01000, 0b00100, 0b00010, 0b00001, 0b00000], // '\\'
    [0b01110, 0b00010, 0b00010, 0b00010, 0b00010, 0b00010, 0b01110], // ']'
    [0b00100, 0b01010, 0b10001, 0b00000, 0b00000, 0b00000, 0b00000], // '^'
    [0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b11111], // '_'
    [0b01000, 0b00100, 0b00010, 0b00000, 0b00000, 0b00000, 0b00000], // '`'
    [0b00000, 0b00000, 0b01110, 0b00001, 0b01111, 0b10001, 0b01111], // 'a'
    [0b10000, 0b10000, 0b10110, 0b11001, 0b10001, 0b10001, 0b11110], // 'b'
    [0b00000, 0b00000, 0b01110, 0b10000, 0b10000, 0b10001, 0b01110], // 'c'
    [0b00001, 0b00001, 0b01101, 0b10011, 0b10001, 0b10001, 0b01111], // 'd'
    [0b00000, 0b00000, 0b01110, 0b10001, 0b11111, 0b10000, 0b01110], // 'e'
    [0b00110, 0b01001, 0b01000, 0b11100, 0b01000, 0b01000, 0b01000], // 'f'
    [0b00000, 0b01111, 0b10001, 0b10001, 0b01111, 0b00001, 0b01110], // 'g'
    [0b10000, 0b10000, 0b10110, 0b11001, 0b10001, 0b10001, 0b10001], // 'h'
    [0b00100, 0b00000, 0b01100, 0b00100, 0b00100, 0b00100, 0b01110], // 'i'
    [0b00010, 0b00000, 0b00110, 0b00010, 0b00010, 0b10010, 0b01100], // 'j'
    [0b10000, 0b10000, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010], // 'k'
    [0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110], // 'l'
    [0b00000, 0b00000, 0b11010, 0b10101, 0b10101, 0b10001, 0b10001], // 'm'
    [0b00000, 0b00000, 0b10110, 0b11001, 0b10001, 0b10001, 0b10001], // 'n'
    [0b00000, 0b00000, 0b01110, 0b10001, 0b10001, 0b10001, 0b01110], // 'o'
    [0b00000, 0b00000, 0b11110, 0b10001, 0b11110, 0b10000, 0b10000], // 'p'
    [0b00000, 0b00000, 0b01101, 0b10011, 0b01111, 0b00001, 0b00001], // 'q'
    [0b00000, 0b00000, 0b10110, 0b11001, 0b10000, 0b10000, 0b10000], // 'r'
    [0b00000, 0b00000, 0b01110, 0b10000, 0b01110, 0b00001, 0b11110], // 's'
    [0b01000, 0b01000, 0b11100, 0b01000, 0b01000, 0b01001, 0b00110], // 't'
    [0b00000, 0b00000, 0b10001, 0b10001, 0b10001, 0b10011, 0b01101], // 'u'
    [0b00000, 0b00000, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100], // 'v'
    [0b00000, 0b00000, 0b10001, 0b10001, 0b10101, 0b10101, 0b01010], // 'w'
    [0b00000, 0b00000, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001], // 'x'
    [0b00000, 0b00000, 0b10001, 0b10001, 0b01111, 0b00001, 0b01110], // 'y'
    [0b00000, 0b00000, 0b11111, 0b00010, 0b00100, 0b01000, 0b11111], // 'z'
    [0b00010, 0b00100, 0b00100, 0b01000, 0b00100, 0b00100, 0b00010], // '{'
    [0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100], // '|'
    [0b01000, 0b00100, 0b00100, 0b00010, 0b00100, 0b00100, 0b01000], // '}'
    [0b00000, 0b00000, 0b01000, 0b10101, 0b00010, 0b00000, 0b00000], // '~'
];

/// Transpose one glyph from rows to SSD1306 column bytes.
const fn rows_to_columns(rows: &[u8; GLYPH_HEIGHT]) -> [u8; GLYPH_WIDTH] {
    let mut cols = [0u8; GLYPH_WIDTH];
    let mut c = 0;
    while c < GLYPH_WIDTH {
        let mask = 1u8 << (GLYPH_WIDTH - 1 - c);
        let mut r = 0;
        while r < GLYPH_HEIGHT {
            if rows[r] & mask != 0 {
                cols[c] |= 1 << r;
            }
            r += 1;
        }
        c += 1;
    }
    cols
}

/// Column bytes of every glyph, built at compile time from [`ROWS`].
const COLUMNS: [[u8; GLYPH_WIDTH]; GLYPH_COUNT] = {
    let mut out = [[0u8; GLYPH_WIDTH]; GLYPH_COUNT];
    let mut i = 0;
    while i < GLYPH_COUNT {
        out[i] = rows_to_columns(&ROWS[i]);
        i += 1;
    }
    out
};

/// SSD1306 column bytes of `ch` (bit 0 = top pixel). Bytes outside the
/// printable ASCII range draw [`FALLBACK_CHAR`].
pub const fn glyph_columns(ch: u8) -> &'static [u8; GLYPH_WIDTH] {
    let ch = if ch < FIRST_CHAR || ch > LAST_CHAR {
        FALLBACK_CHAR
    } else {
        ch
    };
    &COLUMNS[(ch - FIRST_CHAR) as usize]
}

// Every row value fits in 5 bits (a typo like 0b100000 fails the build).
const _: () = {
    let mut i = 0;
    while i < GLYPH_COUNT {
        let mut r = 0;
        while r < GLYPH_HEIGHT {
            assert!(ROWS[i][r] < (1 << GLYPH_WIDTH), "glyph row wider than 5 px");
            r += 1;
        }
        i += 1;
    }
};

#[cfg(test)]
mod tests {
    use super::*;

    /// Render `ch` back to seven `#`/`.` strings from the column bytes.
    fn picture(ch: u8) -> [String; GLYPH_HEIGHT] {
        let cols = glyph_columns(ch);
        core::array::from_fn(|r| {
            cols.iter()
                .map(|c| if c & (1 << r) != 0 { '#' } else { '.' })
                .collect()
        })
    }

    #[test]
    fn covers_printable_ascii() {
        assert_eq!(GLYPH_COUNT, 95);
        assert_eq!(ROWS.len(), 95);
    }

    #[test]
    fn space_is_blank_and_bit7_always_clear() {
        assert_eq!(glyph_columns(b' '), &[0; GLYPH_WIDTH]);
        for ch in FIRST_CHAR..=LAST_CHAR {
            for col in glyph_columns(ch) {
                assert_eq!(col & 0x80, 0, "glyph {:?} uses row 8", ch as char);
            }
        }
    }

    #[test]
    fn known_glyphs_transpose_correctly() {
        assert_eq!(
            picture(b'A'),
            [".###.", "#...#", "#...#", "#####", "#...#", "#...#", "#...#"]
        );
        assert_eq!(
            picture(b'7'),
            ["#####", "....#", "...#.", "..#..", ".#...", ".#...", ".#..."]
        );
        // Column bytes of 'L': full left column, bottom row elsewhere.
        assert_eq!(glyph_columns(b'L'), &[0x7F, 0x40, 0x40, 0x40, 0x40]);
    }

    #[test]
    fn out_of_range_bytes_draw_fallback() {
        let q = glyph_columns(FALLBACK_CHAR);
        assert_eq!(glyph_columns(0x00), q);
        assert_eq!(glyph_columns(0x1F), q);
        assert_eq!(glyph_columns(0x7F), q);
        assert_eq!(glyph_columns(0xC3), q);
    }

    #[test]
    fn every_non_space_glyph_has_ink() {
        for ch in (FIRST_CHAR + 1)..=LAST_CHAR {
            assert!(
                glyph_columns(ch).iter().any(|&c| c != 0),
                "glyph {:?} is empty",
                ch as char
            );
        }
    }

    /// Prints the whole font as ASCII art for visual review:
    /// `cargo test -p circuit-race-core font::tests::dump -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn dump() {
        for ch in FIRST_CHAR..=LAST_CHAR {
            println!("{:?}", ch as char);
            for row in picture(ch) {
                println!("  {row}");
            }
        }
    }
}
