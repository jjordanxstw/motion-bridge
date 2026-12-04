//! Helpers shared by the readers of motion data stored in NumPy files.

use std::io::{Read, Seek};

use crate::npy::{NpyArray, NpyError, NpzArchive};

/// Array names that hold the frame rate, in the order they are tried.
pub(crate) const FPS_KEYS: [&str; 4] = ["mocap_framerate", "mocap_frame_rate", "fps", "frame_rate"];

/// A NumPy file, recognized by its signature rather than its extension.
pub(crate) enum NumpyFile<R> {
    /// A `.npz` archive of named arrays.
    Archive(NpzArchive<R>),
    /// A single `.npy` array.
    Array(NpyArray),
}

impl<R: Read + Seek> NumpyFile<R> {
    /// Opens `reader` as a `.npz` archive or a `.npy` array. Returns `None`
    /// if the data starts with neither signature.
    pub(crate) fn open(mut reader: R) -> Result<Option<Self>, NpyError> {
        let mut signature = [0u8; 6];
        let length = read_up_to(&mut reader, &mut signature)?;
        reader.rewind()?;
        let signature = &signature[..length];
        if signature.starts_with(b"PK") {
            Ok(Some(Self::Archive(NpzArchive::new(reader)?)))
        } else if signature == b"\x93NUMPY" {
            Ok(Some(Self::Array(NpyArray::read(reader)?)))
        } else {
            Ok(None)
        }
    }
}

/// Returns `true` if `error` says that a `.npy` file holds pickled Python
/// objects (element type `|O`) instead of numbers.
pub(crate) fn is_pickle(error: &NpyError) -> bool {
    matches!(error, NpyError::UnsupportedType(descr) if descr == "|O")
}

/// Reads the first array in `names` that the archive contains.
pub(crate) fn read_first<R: Read + Seek>(
    archive: &mut NpzArchive<R>,
    names: &[&'static str],
) -> Result<Option<(&'static str, NpyArray)>, NpyError> {
    for &name in names {
        if let Some(array) = archive.read(name)? {
            return Ok(Some((name, array)));
        }
    }
    Ok(None)
}

/// Returns the value of an array that holds a single number, stored either
/// with no dimensions or as one element.
pub(crate) fn scalar(array: &NpyArray) -> Option<f64> {
    match (array.shape(), array.data()) {
        ([] | [1], [value]) => Some(*value),
        _ => None,
    }
}

/// Formats array names for an error message: `` `a`, `b` `` or "no arrays".
pub(crate) fn list_names(names: &[String]) -> String {
    if names.is_empty() {
        "no arrays".to_owned()
    } else {
        names
            .iter()
            .map(|name| format!("`{name}`"))
            .collect::<Vec<_>>()
            .join(", ")
    }
}

/// Fills as much of `buffer` as the reader allows and returns the number of
/// bytes read.
fn read_up_to(reader: &mut impl Read, buffer: &mut [u8]) -> std::io::Result<usize> {
    let mut filled = 0;
    while filled < buffer.len() {
        match reader.read(&mut buffer[filled..])? {
            0 => break,
            n => filled += n,
        }
    }
    Ok(filled)
}
