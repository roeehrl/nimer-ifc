//! Clean-room `IfcGloballyUniqueId` 22-character base-64 UUID compression and decompression.
//!
//! Per the buildingSMART `IfcGloballyUniqueId` specification, a 128-bit UUID is encoded into
//! 22 characters using the 64-character alphabet:
//! `0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz_$`
//!
//! The leading character encodes the top 2 bits (`'0'..='3'`) and the remaining 21 characters
//! encode 6 bits each (`2 + 21 * 6 = 128` bits) in big-endian network byte order.

use crate::error::IfcError;
use uuid::Uuid;

const IFC_BASE64_ALPHABET: &[u8; 64] =
    b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz_$";

/// Deterministic namespace UUID for `nimer-ifc` synthetic / derived identifiers.
pub const NIMER_IFC_NAMESPACE: Uuid = Uuid::from_bytes([
    0x6e, 0x69, 0x6d, 0x65, 0x72, 0x2d, 0x69, 0x66, 0x63, 0x2d, 0x30, 0x30, 0x30, 0x30, 0x30, 0x31,
]);

/// Deterministic UUIDv5 derived from a stable key string.
pub fn deterministic_uuid(key: &str) -> Uuid {
    Uuid::new_v5(&NIMER_IFC_NAMESPACE, key.as_bytes())
}

/// Deterministic 22-character `IfcGloballyUniqueId` derived from a stable key string.
pub fn deterministic_ifc_guid(key: &str) -> String {
    compress_uuid(&deterministic_uuid(key))
}

/// Compress a 128-bit [`Uuid`] into a 22-character `IfcGloballyUniqueId`.
pub fn compress_uuid(uuid: &Uuid) -> String {
    let bits = u128::from_be_bytes(*uuid.as_bytes());
    let mut out = [0u8; 22];
    for (i, slot) in out.iter_mut().enumerate() {
        let shift = (21 - i) * 6;
        let idx = ((bits >> shift) & 0x3F) as usize;
        *slot = IFC_BASE64_ALPHABET[idx];
    }
    // Safety: all bytes come from ASCII `IFC_BASE64_ALPHABET`.
    String::from_utf8(out.to_vec()).expect("IFC base64 alphabet is ASCII")
}

/// Decompress a 22-character `IfcGloballyUniqueId` into a 128-bit [`Uuid`].
pub fn decompress_guid(guid: &str) -> Result<Uuid, IfcError> {
    let bytes = guid.as_bytes();
    if bytes.len() != 22 {
        return Err(IfcError::InvalidGuid(format!(
            "expected 22 characters, got {} in '{guid}'",
            bytes.len()
        )));
    }

    let mut acc: u128 = 0;
    for (i, &b) in bytes.iter().enumerate() {
        let digit = decode_char(b).ok_or_else(|| {
            IfcError::InvalidGuid(format!(
                "invalid character '{}' at index {i} in '{guid}'",
                b as char
            ))
        })?;
        if i == 0 && digit > 3 {
            return Err(IfcError::InvalidGuid(format!(
                "leading character '{}' overflows 128-bit GlobalId in '{guid}' (must be '0'..='3')",
                b as char
            )));
        }
        acc = (acc << 6) | (digit as u128);
    }

    Ok(Uuid::from_bytes(acc.to_be_bytes()))
}

/// Returns `true` if `guid` is a valid 22-character `IfcGloballyUniqueId`.
pub fn is_valid_ifc_guid(guid: &str) -> bool {
    decompress_guid(guid).is_ok()
}

fn decode_char(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'A'..=b'Z' => Some(b - b'A' + 10),
        b'a'..=b'z' => Some(b - b'a' + 36),
        b'_' => Some(62),
        b'$' => Some(63),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_boundary_uuids() {
        let nil = Uuid::nil();
        let nil_guid = compress_uuid(&nil);
        assert_eq!(nil_guid, "0000000000000000000000");
        assert_eq!(decompress_guid(&nil_guid).unwrap(), nil);

        let max = Uuid::from_bytes([0xFF; 16]);
        let max_guid = compress_uuid(&max);
        assert_eq!(max_guid, "3$$$$$$$$$$$$$$$$$$$$$");
        assert_eq!(decompress_guid(&max_guid).unwrap(), max);
    }

    #[test]
    fn round_trip_deterministic_and_parsed_uuids() {
        let samples = [
            "550e8400-e29b-41d4-a716-446655440000",
            "6ba7b810-9dad-11d1-80b4-00c04fd430c8",
            "f47ac10b-58cc-4372-a567-0e02b2c3d479",
            "01234567-89ab-cdef-0123-456789abcdef",
        ];
        for s in samples {
            let u = Uuid::parse_str(s).unwrap();
            let g = compress_uuid(&u);
            assert_eq!(g.len(), 22);
            assert!(is_valid_ifc_guid(&g));
            assert_eq!(decompress_guid(&g).unwrap(), u);
        }
    }

    #[test]
    fn rejects_invalid_length_chars_and_overflow() {
        assert!(decompress_guid("short").is_err());
        assert!(decompress_guid("00000000000000000000000").is_err());
        assert!(decompress_guid("000000000000000000000-").is_err());
        // Leading '4' has bit 2 set, exceeding 128 bits.
        assert!(decompress_guid("4000000000000000000000").is_err());
    }
}
