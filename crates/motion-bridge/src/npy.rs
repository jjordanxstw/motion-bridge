//! A small reader for NumPy `.npy` arrays and `.npz` archives.
//!
//! Motion data from Python tools is usually saved with `numpy.save` (one
//! array per `.npy` file) or `numpy.savez` (several named arrays in a ZIP
//! archive). This module reads numeric arrays of any shape from both and
//! converts their elements to `f64`.
//!
//! Supported element types are booleans, signed and unsigned integers of 1
//! to 8 bytes, and 4- or 8-byte floats, in either byte order. Arrays in
//! Fortran order are rearranged into C order. Structured arrays, strings and
//! Python objects are rejected; [`NpzArchive::read`] only loads the arrays
//! that you ask for, so an archive may contain them alongside numeric data.
//!
//! # Example
//!
//! ```
//! use motion_bridge::npy::NpyArray;
//!
//! // The bytes that `numpy.save` writes for `numpy.array([1.5, 2.5])`.
//! let mut bytes = b"\x93NUMPY\x01\x00\x76\x00".to_vec();
//! let header = "{'descr': '<f8', 'fortran_order': False, 'shape': (2,), }";
//! bytes.extend(format!("{header:<117}\n").bytes());
//! bytes.extend(1.5f64.to_le_bytes());
//! bytes.extend(2.5f64.to_le_bytes());
//!
//! let array = NpyArray::from_bytes(&bytes)?;
//! assert_eq!(array.shape(), [2]);
//! assert_eq!(array.data(), [1.5, 2.5]);
//! # Ok::<(), motion_bridge::npy::NpyError>(())
//! ```

use std::io::{Read, Seek};

use thiserror::Error;

/// The first six bytes of every `.npy` file.
const MAGIC: &[u8] = b"\x93NUMPY";

/// A numeric NumPy array, with its elements converted to `f64` and stored in
/// C order (the last index changes fastest).
#[derive(Debug, Clone, PartialEq)]
pub struct NpyArray {
    shape: Vec<usize>,
    data: Vec<f64>,
}

impl NpyArray {
    /// Creates an array from its shape and its elements in C order (the
    /// last index changes fastest).
    ///
    /// This lets data that is already in memory, such as an array passed in
    /// from Python, go through the same readers as a file.
    ///
    /// # Errors
    ///
    /// Returns [`NpyError::ElementCount`] if the number of elements does
    /// not match the shape, or [`NpyError::TooLarge`] if the shape's element
    /// count overflows.
    ///
    /// # Example
    ///
    /// ```
    /// use motion_bridge::npy::NpyArray;
    ///
    /// let array = NpyArray::new(vec![2, 3], vec![0.0; 6])?;
    /// assert_eq!(array.shape(), [2, 3]);
    /// assert!(NpyArray::new(vec![2, 3], vec![0.0; 5]).is_err());
    /// # Ok::<(), motion_bridge::npy::NpyError>(())
    /// ```
    pub fn new(shape: Vec<usize>, data: Vec<f64>) -> Result<Self, NpyError> {
        let expected = shape
            .iter()
            .try_fold(1usize, |count, &dim| count.checked_mul(dim))
            .ok_or(NpyError::TooLarge)?;
        if data.len() != expected {
            return Err(NpyError::ElementCount {
                shape,
                actual: data.len(),
            });
        }
        Ok(Self { shape, data })
    }

    /// Parses the contents of a `.npy` file.
    ///
    /// # Errors
    ///
    /// Returns an [`NpyError`] if the bytes are not a valid `.npy` file, if
    /// the element type is not supported, or if the amount of data does not
    /// match the shape.
    pub fn from_bytes(bytes: &[u8]) -> Result<Self, NpyError> {
        let (header, data) = split_header(bytes)?;
        let header = Header::parse(header)?;

        let count = header
            .shape
            .iter()
            .try_fold(1usize, |count, &dim| count.checked_mul(dim))
            .ok_or(NpyError::TooLarge)?;
        let expected = count
            .checked_mul(header.dtype.size)
            .ok_or(NpyError::TooLarge)?;
        if data.len() != expected {
            return Err(NpyError::DataLength {
                expected,
                actual: data.len(),
            });
        }

        let values: Vec<f64> = data
            .chunks_exact(header.dtype.size)
            .map(|element| header.dtype.decode(element))
            .collect();
        let data = if header.fortran_order {
            fortran_to_c_order(&values, &header.shape)
        } else {
            values
        };
        Ok(Self {
            shape: header.shape,
            data,
        })
    }

    /// Reads a `.npy` file from `reader` until the end.
    ///
    /// # Errors
    ///
    /// Returns an [`NpyError`] if reading fails or the data is not a valid
    /// `.npy` file (see [`NpyArray::from_bytes`]).
    pub fn read(mut reader: impl Read) -> Result<Self, NpyError> {
        let mut bytes = Vec::new();
        reader.read_to_end(&mut bytes)?;
        Self::from_bytes(&bytes)
    }

    /// Returns the length of each dimension. A scalar has no dimensions.
    #[must_use]
    pub fn shape(&self) -> &[usize] {
        &self.shape
    }

    /// Returns the elements in C order.
    #[must_use]
    pub fn data(&self) -> &[f64] {
        &self.data
    }

    /// Consumes the array and returns its elements in C order.
    #[must_use]
    pub fn into_data(self) -> Vec<f64> {
        self.data
    }
}

/// A `.npz` archive: named arrays in a ZIP file, as written by
/// `numpy.savez` and `numpy.savez_compressed`.
#[derive(Debug)]
pub struct NpzArchive<R> {
    zip: zip::ZipArchive<R>,
}

impl<R: Read + Seek> NpzArchive<R> {
    /// Opens an archive.
    ///
    /// # Errors
    ///
    /// Returns [`NpyError::Archive`] if `reader` does not contain a valid
    /// ZIP archive, or [`NpyError::Io`] if reading fails.
    pub fn new(reader: R) -> Result<Self, NpyError> {
        let zip = zip::ZipArchive::new(reader).map_err(archive_error)?;
        Ok(Self { zip })
    }

    /// Returns the names of the arrays in the archive, without the `.npy`
    /// extension, in archive order.
    pub fn names(&self) -> impl Iterator<Item = &str> {
        self.zip
            .file_names()
            .filter_map(|name| name.strip_suffix(".npy"))
    }

    /// Returns `true` if the archive contains an array called `name`.
    #[must_use]
    pub fn contains(&self, name: &str) -> bool {
        self.names().any(|candidate| candidate == name)
    }

    /// Reads the array called `name`, or returns `None` if there is no such
    /// array.
    ///
    /// # Errors
    ///
    /// Returns an [`NpyError`] if the entry cannot be decompressed or is not
    /// a valid numeric `.npy` array.
    pub fn read(&mut self, name: &str) -> Result<Option<NpyArray>, NpyError> {
        let mut entry = match self.zip.by_name(&format!("{name}.npy")) {
            Ok(entry) => entry,
            Err(zip::result::ZipError::FileNotFound) => return Ok(None),
            Err(error) => return Err(archive_error(error)),
        };
        let mut bytes = Vec::new();
        entry.read_to_end(&mut bytes)?;
        NpyArray::from_bytes(&bytes).map(Some)
    }
}

fn archive_error(error: zip::result::ZipError) -> NpyError {
    match error {
        zip::result::ZipError::Io(error) => NpyError::Io(error),
        other => NpyError::Archive(other.to_string()),
    }
}

/// The ways in which reading a NumPy file can fail.
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum NpyError {
    /// Reading the data failed.
    #[error(transparent)]
    Io(#[from] std::io::Error),
    /// The data does not start with the `.npy` signature.
    #[error("not a NumPy .npy file: the signature is missing")]
    NotNpy,
    /// The `.npy` format version is newer than this reader understands.
    #[error("unsupported .npy format version {major}.{minor}")]
    UnsupportedVersion {
        /// Major version.
        major: u8,
        /// Minor version.
        minor: u8,
    },
    /// The header that describes the array is malformed.
    #[error("invalid .npy header: {0}")]
    InvalidHeader(String),
    /// The array's element type is not numeric, or not supported.
    #[error("unsupported array element type `{0}`; expected numbers")]
    UnsupportedType(String),
    /// The shape describes more data than can be addressed.
    #[error("the array shape is too large")]
    TooLarge,
    /// The amount of data does not match the shape and element type.
    #[error("the array should have {expected} bytes of data, but has {actual}")]
    DataLength {
        /// Bytes implied by the header.
        expected: usize,
        /// Bytes present.
        actual: usize,
    },
    /// The `.npz` ZIP archive is malformed or uses an unsupported feature.
    #[error("invalid .npz archive: {0}")]
    Archive(String),
    /// The number of elements given to [`NpyArray::new`] does not match the
    /// shape.
    #[error("an array of shape {shape:?} needs {} elements, but {actual} were given", shape.iter().product::<usize>())]
    ElementCount {
        /// The requested shape.
        shape: Vec<usize>,
        /// The number of elements given.
        actual: usize,
    },
}

/// Splits a `.npy` file into its header text and its data.
fn split_header(bytes: &[u8]) -> Result<(&str, &[u8]), NpyError> {
    let rest = bytes.strip_prefix(MAGIC).ok_or(NpyError::NotNpy)?;
    let [major, minor, rest @ ..] = rest else {
        return Err(NpyError::NotNpy);
    };
    let (header_len, rest) = match major {
        1 => match rest {
            [a, b, rest @ ..] => (usize::from(u16::from_le_bytes([*a, *b])), rest),
            _ => return Err(truncated()),
        },
        2 | 3 => match rest {
            [a, b, c, d, rest @ ..] => {
                let len = u32::from_le_bytes([*a, *b, *c, *d]);
                (usize::try_from(len).map_err(|_| NpyError::TooLarge)?, rest)
            }
            _ => return Err(truncated()),
        },
        _ => {
            return Err(NpyError::UnsupportedVersion {
                major: *major,
                minor: *minor,
            });
        }
    };
    if rest.len() < header_len {
        return Err(truncated());
    }
    let (header, data) = rest.split_at(header_len);
    let header = std::str::from_utf8(header)
        .map_err(|_| NpyError::InvalidHeader("the header is not valid text".into()))?;
    Ok((header, data))
}

fn truncated() -> NpyError {
    NpyError::InvalidHeader("the file ends inside the header".into())
}

/// The fields of a `.npy` header.
struct Header {
    dtype: Dtype,
    fortran_order: bool,
    shape: Vec<usize>,
}

impl Header {
    /// Parses a header such as
    /// `{'descr': '<f4', 'fortran_order': False, 'shape': (3, 72), }`.
    fn parse(text: &str) -> Result<Self, NpyError> {
        let mut parser = LiteralParser::new(text);
        let entries = parser.dict()?;
        parser.end()?;

        let mut descr = None;
        let mut fortran_order = None;
        let mut shape = None;
        for (key, value) in entries {
            match (key.as_str(), value) {
                ("descr", Literal::Str(text)) => descr = Some(text),
                ("descr", _) => {
                    return Err(NpyError::UnsupportedType("structured array".into()));
                }
                ("fortran_order", Literal::Bool(flag)) => fortran_order = Some(flag),
                ("shape", Literal::Tuple(items)) => {
                    let dims = items
                        .into_iter()
                        .map(|item| match item {
                            Literal::Int(dim) => {
                                usize::try_from(dim).map_err(|_| NpyError::TooLarge)
                            }
                            _ => Err(invalid("shape entries must be integers")),
                        })
                        .collect::<Result<Vec<_>, _>>()?;
                    shape = Some(dims);
                }
                (key @ ("fortran_order" | "shape"), _) => {
                    return Err(invalid(&format!("`{key}` has the wrong type")));
                }
                // Future versions may add keys; ignore them.
                _ => {}
            }
        }

        let descr = descr.ok_or_else(|| invalid("missing `descr`"))?;
        Ok(Self {
            dtype: Dtype::parse(&descr)?,
            fortran_order: fortran_order.ok_or_else(|| invalid("missing `fortran_order`"))?,
            shape: shape.ok_or_else(|| invalid("missing `shape`"))?,
        })
    }
}

fn invalid(message: &str) -> NpyError {
    NpyError::InvalidHeader(message.to_owned())
}

/// A supported element type.
#[derive(Debug, Clone, Copy)]
struct Dtype {
    kind: Kind,
    size: usize,
    big_endian: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Bool,
    Int,
    Uint,
    Float,
}

impl Dtype {
    /// Parses a type string such as `<f4`, `>i8` or `|u1`.
    fn parse(descr: &str) -> Result<Self, NpyError> {
        let unsupported = || NpyError::UnsupportedType(descr.to_owned());
        let mut chars = descr.chars();
        let (Some(order), Some(kind)) = (chars.next(), chars.next()) else {
            return Err(unsupported());
        };
        let size: usize = chars.as_str().parse().map_err(|_| unsupported())?;
        let kind = match kind {
            'b' => Kind::Bool,
            'i' => Kind::Int,
            'u' => Kind::Uint,
            'f' => Kind::Float,
            _ => return Err(unsupported()),
        };
        let size_ok = match kind {
            Kind::Bool => size == 1,
            Kind::Int | Kind::Uint => matches!(size, 1 | 2 | 4 | 8),
            Kind::Float => matches!(size, 4 | 8),
        };
        let big_endian = match order {
            '<' => false,
            '>' => true,
            '|' if size == 1 => false,
            _ => return Err(unsupported()),
        };
        if !size_ok {
            return Err(unsupported());
        }
        Ok(Self {
            kind,
            size,
            big_endian,
        })
    }

    /// Converts one element, given as exactly `self.size` bytes, to `f64`.
    #[allow(
        clippy::cast_precision_loss,
        reason = "64-bit integers beyond 2^53 lose precision, as they do in NumPy"
    )]
    #[allow(
        clippy::cast_possible_wrap,
        reason = "sign extension reinterprets the bits as a signed integer"
    )]
    fn decode(self, bytes: &[u8]) -> f64 {
        let mut buffer = [0u8; 8];
        buffer[..self.size].copy_from_slice(bytes);
        if self.big_endian {
            buffer[..self.size].reverse();
        }
        // `buffer` now holds the element in little-endian order, padded with
        // zeros.
        let unsigned = u64::from_le_bytes(buffer);
        match (self.kind, self.size) {
            (Kind::Bool | Kind::Uint, _) => unsigned as f64,
            (Kind::Int, size) => {
                // Sign-extend from `size` bytes.
                let shift = 64 - 8 * size;
                (((unsigned << shift) as i64) >> shift) as f64
            }
            (Kind::Float, 4) => f64::from(f32::from_le_bytes([
                buffer[0], buffer[1], buffer[2], buffer[3],
            ])),
            (Kind::Float, _) => f64::from_le_bytes(buffer),
        }
    }
}

/// Rearranges elements stored in Fortran order (first index fastest) into C
/// order (last index fastest).
fn fortran_to_c_order(values: &[f64], shape: &[usize]) -> Vec<f64> {
    let strides: Vec<usize> = shape
        .iter()
        .scan(1, |stride, &dim| {
            let current = *stride;
            *stride *= dim;
            Some(current)
        })
        .collect();
    let mut index = vec![0; shape.len()];
    let mut result = Vec::with_capacity(values.len());
    for _ in 0..values.len() {
        let offset: usize = index.iter().zip(&strides).map(|(i, s)| i * s).sum();
        result.push(values[offset]);
        for axis in (0..shape.len()).rev() {
            index[axis] += 1;
            if index[axis] < shape[axis] {
                break;
            }
            index[axis] = 0;
        }
    }
    result
}

/// A value in the Python literal syntax used by `.npy` headers.
#[derive(Debug)]
enum Literal {
    Str(String),
    Bool(bool),
    Int(u64),
    Tuple(Vec<Literal>),
    /// A list, as used by structured-array type descriptions. Its items are
    /// parsed but not kept.
    List,
}

/// Parses the small subset of Python literals that `.npy` headers use:
/// dicts with string keys, strings, booleans, non-negative integers, tuples
/// and lists.
struct LiteralParser<'a> {
    text: &'a str,
    position: usize,
}

impl<'a> LiteralParser<'a> {
    fn new(text: &'a str) -> Self {
        Self { text, position: 0 }
    }

    fn rest(&self) -> &'a str {
        &self.text[self.position..]
    }

    fn skip_whitespace(&mut self) {
        let rest = self.rest();
        self.position += rest.len() - rest.trim_start().len();
    }

    fn peek(&mut self) -> Option<char> {
        self.skip_whitespace();
        self.rest().chars().next()
    }

    fn expect(&mut self, expected: char) -> Result<(), NpyError> {
        if self.peek() == Some(expected) {
            self.position += expected.len_utf8();
            Ok(())
        } else {
            Err(invalid(&format!(
                "expected `{expected}` at offset {}",
                self.position
            )))
        }
    }

    /// Checks that only whitespace remains.
    fn end(&mut self) -> Result<(), NpyError> {
        match self.peek() {
            None => Ok(()),
            Some(_) => Err(invalid("unexpected text after the header dictionary")),
        }
    }

    fn dict(&mut self) -> Result<Vec<(String, Literal)>, NpyError> {
        self.expect('{')?;
        let mut entries = Vec::new();
        loop {
            if self.peek() == Some('}') {
                self.position += 1;
                return Ok(entries);
            }
            let Literal::Str(key) = self.value()? else {
                return Err(invalid("dictionary keys must be strings"));
            };
            self.expect(':')?;
            let value = self.value()?;
            entries.push((key, value));
            if self.peek() == Some(',') {
                self.position += 1;
            } else {
                self.expect('}')?;
                return Ok(entries);
            }
        }
    }

    /// Parses comma-separated values up to `close`, after the opening
    /// bracket.
    fn sequence(&mut self, close: char) -> Result<Vec<Literal>, NpyError> {
        let mut items = Vec::new();
        loop {
            if self.peek() == Some(close) {
                self.position += 1;
                return Ok(items);
            }
            items.push(self.value()?);
            if self.peek() == Some(',') {
                self.position += 1;
            } else {
                self.expect(close)?;
                return Ok(items);
            }
        }
    }

    fn value(&mut self) -> Result<Literal, NpyError> {
        match self.peek() {
            Some(quote @ ('\'' | '"')) => {
                self.position += 1;
                self.string(quote)
            }
            Some('(') => {
                self.position += 1;
                self.sequence(')').map(Literal::Tuple)
            }
            Some('[') => {
                self.position += 1;
                self.sequence(']').map(|_| Literal::List)
            }
            Some(c) if c.is_ascii_digit() => self.integer(),
            Some(_) => {
                for (word, flag) in [("True", true), ("False", false)] {
                    if self.rest().starts_with(word) {
                        self.position += word.len();
                        return Ok(Literal::Bool(flag));
                    }
                }
                Err(invalid(&format!(
                    "unexpected value at offset {}",
                    self.position
                )))
            }
            None => Err(invalid("the header ends unexpectedly")),
        }
    }

    /// Parses a string after its opening quote.
    fn string(&mut self, quote: char) -> Result<Literal, NpyError> {
        let mut result = String::new();
        let mut chars = self.rest().char_indices();
        while let Some((offset, c)) = chars.next() {
            match c {
                '\\' => match chars.next() {
                    Some((_, escaped)) => result.push(escaped),
                    None => break,
                },
                c if c == quote => {
                    self.position += offset + 1;
                    return Ok(Literal::Str(result));
                }
                c => result.push(c),
            }
        }
        Err(invalid("unterminated string"))
    }

    /// Parses a non-negative integer, with an optional Python 2 `L` suffix.
    fn integer(&mut self) -> Result<Literal, NpyError> {
        let rest = self.rest();
        let digits = rest.len() - rest.trim_start_matches(|c: char| c.is_ascii_digit()).len();
        let value = rest[..digits].parse().map_err(|_| NpyError::TooLarge)?;
        self.position += digits;
        if self.rest().starts_with('L') {
            self.position += 1;
        }
        Ok(Literal::Int(value))
    }
}
