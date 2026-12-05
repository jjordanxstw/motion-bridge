//! Tests for the NumPy `.npy` and `.npz` reader.
//!
//! Files under `tests/fixtures/numpy` were written by NumPy itself with
//! `scripts/generate_npy_fixtures.py`. Edge cases are built byte by byte.

use std::fs::File;
use std::io::{Cursor, Write};
use std::path::PathBuf;

use motion_bridge::npy::{NpyArray, NpyError, NpzArchive};
use zip::write::SimpleFileOptions;
use zip::{CompressionMethod, ZipWriter};

const GRID: [f64; 6] = [0.0, 0.25, 0.5, 0.75, 1.0, 1.25];

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/numpy")
        .join(name)
}

fn read_fixture(name: &str) -> NpyArray {
    NpyArray::read(File::open(fixture(name)).unwrap()).unwrap()
}

/// Builds a version 1.0 `.npy` file with the given header dictionary.
fn npy_bytes(header: &str, data: &[u8]) -> Vec<u8> {
    let mut text = format!("{header}\n");
    // Pad so that the data starts at a multiple of 64 bytes, like NumPy.
    while (10 + text.len()) % 64 != 0 {
        text.insert(text.len() - 1, ' ');
    }
    let mut bytes = b"\x93NUMPY\x01\x00".to_vec();
    bytes.extend(u16::try_from(text.len()).unwrap().to_le_bytes());
    bytes.extend(text.bytes());
    bytes.extend(data);
    bytes
}

fn header(descr: &str, shape: &str) -> String {
    format!("{{'descr': '{descr}', 'fortran_order': False, 'shape': {shape}, }}")
}

fn f64_bytes(values: &[f64]) -> Vec<u8> {
    values.iter().flat_map(|v| v.to_le_bytes()).collect()
}

#[test]
fn reads_float32_arrays_written_by_numpy() {
    let array = read_fixture("f4_c.npy");
    assert_eq!(array.shape(), [2, 3]);
    assert_eq!(array.data(), GRID);
}

#[test]
fn reads_newer_format_versions() {
    for name in ["f4_v2.npy", "f4_v3.npy"] {
        let array = read_fixture(name);
        assert_eq!(array.shape(), [2, 3], "{name}");
        assert_eq!(array.data(), GRID, "{name}");
    }
}

#[test]
fn reads_big_endian_fortran_order_arrays() {
    let array = read_fixture("f8_be_fortran.npy");
    assert_eq!(array.shape(), [2, 3]);
    assert_eq!(array.data(), [0.0, 1.0, 2.0, 3.0, 4.0, 5.0]);
}

#[test]
fn reads_three_dimensional_integer_arrays() {
    let array = read_fixture("i2_3d.npy");
    assert_eq!(array.shape(), [2, 3, 4]);
    let expected: Vec<f64> = (-12..12).map(f64::from).collect();
    assert_eq!(array.into_data(), expected);
}

#[test]
fn reads_scalars_and_booleans() {
    let scalar = read_fixture("scalar.npy");
    assert_eq!(scalar.shape(), [0usize; 0]);
    assert_eq!(scalar.data(), [30.0]);

    let flags = read_fixture("bool.npy");
    assert_eq!(flags.shape(), [3]);
    assert_eq!(flags.data(), [1.0, 0.0, 1.0]);
}

#[test]
fn reads_archives_written_by_numpy() {
    for name in ["arrays.npz", "arrays_compressed.npz"] {
        let mut archive = NpzArchive::new(File::open(fixture(name)).unwrap()).unwrap();
        let mut names: Vec<&str> = archive.names().collect();
        names.sort_unstable();
        assert_eq!(names, ["fps", "name", "poses"], "{name}");
        assert!(archive.contains("poses") && !archive.contains("trans"));

        let poses = archive.read("poses").unwrap().unwrap();
        assert_eq!((poses.shape(), poses.data()), (&[2, 3][..], &GRID[..]));
        let fps = archive.read("fps").unwrap().unwrap();
        assert_eq!(fps.data(), [20.0]);
        assert!(archive.read("trans").unwrap().is_none());
        // Non-numeric arrays are only rejected when they are read.
        assert!(matches!(
            archive.read("name"),
            Err(NpyError::UnsupportedType(descr)) if descr == "<U4"
        ));
    }
}

#[test]
fn reads_archives_with_zip64_and_deflate_entries() {
    let entries = [
        ("stored", CompressionMethod::Stored, false),
        ("zip64", CompressionMethod::Stored, true),
        ("deflated", CompressionMethod::Deflated, true),
    ];
    let mut writer = ZipWriter::new(Cursor::new(Vec::new()));
    for (name, method, large_file) in entries {
        let options = SimpleFileOptions::default()
            .compression_method(method)
            .large_file(large_file);
        writer.start_file(format!("{name}.npy"), options).unwrap();
        writer
            .write_all(&npy_bytes(&header("<f8", "(6,)"), &f64_bytes(&GRID)))
            .unwrap();
    }
    let bytes = writer.finish().unwrap().into_inner();

    let mut archive = NpzArchive::new(Cursor::new(bytes)).unwrap();
    for (name, _, _) in entries {
        let array = archive.read(name).unwrap().unwrap();
        assert_eq!(array.data(), GRID, "{name}");
    }
}

#[test]
fn rejects_data_that_is_not_an_archive() {
    let bytes = npy_bytes(&header("<f8", "(1,)"), &f64_bytes(&[1.0]));
    let error = NpzArchive::new(Cursor::new(bytes)).unwrap_err();
    assert!(matches!(error, NpyError::Archive(_)), "{error:?}");
    assert!(error.to_string().starts_with("invalid .npz archive: "));
}

#[test]
fn decodes_every_supported_element_type() {
    let cases: [(&str, Vec<u8>, f64); 10] = [
        ("|b1", vec![1], 1.0),
        ("|i1", vec![0xff], -1.0),
        ("|u1", vec![0xff], 255.0),
        ("<i2", (-300i16).to_le_bytes().to_vec(), -300.0),
        ("<u2", 65535u16.to_le_bytes().to_vec(), 65535.0),
        (">i4", (-5i32).to_be_bytes().to_vec(), -5.0),
        (">u4", 4_000_000_000u32.to_be_bytes().to_vec(), 4e9),
        (
            "<i8",
            (-(1i64 << 40)).to_le_bytes().to_vec(),
            -(2f64.powi(40)),
        ),
        (">f4", 0.1f32.to_be_bytes().to_vec(), f64::from(0.1f32)),
        (">f8", 0.1f64.to_be_bytes().to_vec(), 0.1),
    ];
    for (descr, data, expected) in cases {
        let array = NpyArray::from_bytes(&npy_bytes(&header(descr, "(1,)"), &data)).unwrap();
        assert_eq!(array.data(), [expected], "{descr}");
    }
}

#[test]
fn rearranges_fortran_order_in_three_dimensions() {
    // Element (i, j, k) of a (2, 3, 4) array holds 100i + 10j + k. Fortran
    // order stores i fastest, then j, then k.
    let mut stored = Vec::new();
    for k in 0..4 {
        for j in 0..3 {
            for i in 0..2 {
                stored.push(f64::from(100 * i + 10 * j + k));
            }
        }
    }
    let text = "{'descr': '<f8', 'fortran_order': True, 'shape': (2, 3, 4), }";
    let array = NpyArray::from_bytes(&npy_bytes(text, &f64_bytes(&stored))).unwrap();

    let mut expected = Vec::new();
    for i in 0..2 {
        for j in 0..3 {
            for k in 0..4 {
                expected.push(f64::from(100 * i + 10 * j + k));
            }
        }
    }
    assert_eq!(array.into_data(), expected);
}

#[test]
fn accepts_header_variations() {
    let variants = [
        // Python 2 wrote long integers with an `L` suffix.
        "{'descr': '<f8', 'fortran_order': False, 'shape': (2L,), }",
        // Double quotes, no trailing comma, different key order.
        r#"{"shape": (2,), "fortran_order": False, "descr": "<f8"}"#,
        // Unknown keys are ignored.
        "{'descr': '<f8', 'fortran_order': False, 'shape': (2,), 'extra': [1, (2, 3)]}",
    ];
    for text in variants {
        let array = NpyArray::from_bytes(&npy_bytes(text, &f64_bytes(&[1.0, 2.0]))).unwrap();
        assert_eq!(array.data(), [1.0, 2.0], "{text}");
    }
}

#[test]
fn reads_empty_arrays() {
    let array = NpyArray::from_bytes(&npy_bytes(&header("<f4", "(0, 72)"), &[])).unwrap();
    assert_eq!(array.shape(), [0, 72]);
    assert_eq!(array.data(), [0.0f64; 0]);
}

#[test]
fn rejects_files_without_the_signature() {
    for bytes in [&b""[..], b"\x93NUMP", b"PK\x03\x04rest", b"\x93NUMPY"] {
        assert!(
            matches!(NpyArray::from_bytes(bytes), Err(NpyError::NotNpy)),
            "{bytes:?}"
        );
    }
}

#[test]
fn rejects_unknown_format_versions() {
    let mut bytes = npy_bytes(&header("<f8", "(1,)"), &f64_bytes(&[1.0]));
    bytes[6] = 4;
    let error = NpyArray::from_bytes(&bytes).unwrap_err();
    assert!(matches!(
        error,
        NpyError::UnsupportedVersion { major: 4, minor: 0 }
    ));
    assert_eq!(error.to_string(), "unsupported .npy format version 4.0");
}

#[test]
fn rejects_truncated_headers() {
    let bytes = npy_bytes(&header("<f8", "(1,)"), &[]);
    for length in [8, 9, 20] {
        assert!(
            matches!(
                NpyArray::from_bytes(&bytes[..length]),
                Err(NpyError::InvalidHeader(_))
            ),
            "length {length}"
        );
    }
}

#[test]
fn rejects_unsupported_element_types() {
    let descrs = [
        "<U6", "|O", "<f2", "<c16", "=f8", "<i3", "|b2", "|f8", "", "<",
    ];
    for descr in descrs {
        let result = NpyArray::from_bytes(&npy_bytes(&header(descr, "(0,)"), &[]));
        assert!(
            matches!(&result, Err(NpyError::UnsupportedType(found)) if found == descr),
            "{descr}: {result:?}"
        );
    }
    let structured = "{'descr': [('x', '<f4')], 'fortran_order': False, 'shape': (0,), }";
    let error = NpyArray::from_bytes(&npy_bytes(structured, &[])).unwrap_err();
    assert_eq!(
        error.to_string(),
        "unsupported array element type `structured array`; expected numbers"
    );
}

#[test]
fn rejects_data_of_the_wrong_length() {
    for data in [vec![0u8; 15], vec![0u8; 17]] {
        let actual = data.len();
        let error = NpyArray::from_bytes(&npy_bytes(&header("<f8", "(2,)"), &data)).unwrap_err();
        assert!(
            matches!(error, NpyError::DataLength { expected: 16, actual: a } if a == actual),
            "{error:?}"
        );
    }
}

#[test]
fn rejects_shapes_too_large_to_address() {
    let huge = format!("({}, {})", u64::MAX / 2, 4);
    let error = NpyArray::from_bytes(&npy_bytes(&header("<f8", &huge), &[])).unwrap_err();
    assert!(matches!(error, NpyError::TooLarge), "{error:?}");

    let overflow = "(99999999999999999999999,)";
    let error = NpyArray::from_bytes(&npy_bytes(&header("<f8", overflow), &[])).unwrap_err();
    assert!(matches!(error, NpyError::TooLarge), "{error:?}");
}

#[test]
fn rejects_malformed_headers() {
    let headers = [
        "{'fortran_order': False, 'shape': (1,)}",
        "{'descr': '<f8', 'shape': (1,)}",
        "{'descr': '<f8', 'fortran_order': False}",
        "{'descr': '<f8', 'fortran_order': 0, 'shape': (1,)}",
        "{'descr': '<f8', 'fortran_order': False, 'shape': [1]}",
        "{'descr': '<f8', 'fortran_order': False, 'shape': ('1',)}",
        "{'descr': '<f8', 'fortran_order': False, 'shape': (1,)} extra",
        "{'descr': '<f8, 'fortran_order': False, 'shape': (1,)}",
        "{'descr' '<f8'}",
        "{1: 2}",
        "['descr']",
        "{'descr': '<f8', 'fortran_order': Maybe, 'shape': (1,)}",
        "{'descr': '<f8'",
    ];
    for text in headers {
        let result = NpyArray::from_bytes(&npy_bytes(text, &f64_bytes(&[1.0])));
        assert!(
            matches!(result, Err(NpyError::InvalidHeader(_))),
            "{text}: {result:?}"
        );
    }
}

mod properties {
    use super::{header, npy_bytes};
    use motion_bridge::npy::NpyArray;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn float_arrays_round_trip(
            shape in prop::collection::vec(0usize..5, 0..4),
            big_endian in any::<bool>(),
            seed in prop::collection::vec(-1e6..1e6f64, 64),
        ) {
            let count: usize = shape.iter().product();
            let values = &seed[..count];
            let dims: Vec<String> = shape.iter().map(ToString::to_string).collect();
            let shape_text = match dims.len() {
                1 => format!("({},)", dims[0]),
                _ => format!("({})", dims.join(", ")),
            };
            let (descr, data): (&str, Vec<u8>) = if big_endian {
                (">f8", values.iter().flat_map(|v| v.to_be_bytes()).collect())
            } else {
                ("<f8", values.iter().flat_map(|v| v.to_le_bytes()).collect())
            };
            let array = NpyArray::from_bytes(&npy_bytes(&header(descr, &shape_text), &data))
                .unwrap();
            prop_assert_eq!(array.shape(), shape.as_slice());
            prop_assert_eq!(array.data(), values);
        }

        #[test]
        fn arbitrary_bytes_never_panic(
            version in 0u8..5,
            body in prop::collection::vec(any::<u8>(), 0..200),
        ) {
            let mut bytes = b"\x93NUMPY".to_vec();
            bytes.push(version);
            bytes.push(0);
            bytes.extend(body);
            let _ = NpyArray::from_bytes(&bytes);
        }

        #[test]
        fn arbitrary_headers_never_panic(text in r"[{}()\[\]',:0-9a-zA-Z<>| ]{0,80}") {
            let _ = NpyArray::from_bytes(&npy_bytes(&text, &[0u8; 16]));
        }
    }
}

#[test]
fn builds_arrays_from_memory() {
    let array = NpyArray::new(vec![2, 2], vec![1.0, 2.0, 3.0, 4.0]).unwrap();
    assert_eq!(array.shape(), [2, 2]);
    assert_eq!(array.data(), [1.0, 2.0, 3.0, 4.0]);

    let scalar = NpyArray::new(Vec::new(), vec![7.0]).unwrap();
    assert_eq!(scalar.shape(), [] as [usize; 0]);
    let empty = NpyArray::new(vec![0, 3], Vec::new()).unwrap();
    assert_eq!(empty.data(), [] as [f64; 0]);
}

#[test]
fn rejects_data_that_does_not_fit_the_shape() {
    let error = NpyArray::new(vec![2, 3], vec![0.0; 5]).unwrap_err();
    assert!(
        matches!(&error, NpyError::ElementCount { actual: 5, .. }),
        "{error:?}"
    );
    assert_eq!(
        error.to_string(),
        "an array of shape [2, 3] needs 6 elements, but 5 were given"
    );
    assert!(matches!(
        NpyArray::new(vec![usize::MAX, 2], Vec::new()),
        Err(NpyError::TooLarge)
    ));
}
