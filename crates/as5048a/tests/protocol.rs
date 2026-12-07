use as5048a::ProtocolError;
use as5048a::protocol::{
    DATA_MASK, ERROR_MASK, PARITY_MASK, READ_MASK, build_read_command, decode_response,
    has_even_parity, with_even_parity,
};
use as5048a::registers::{
    ANGLE_REGISTER, CLEAR_ERROR_REGISTER, COUNTS_PER_REVOLUTION, DIAGNOSTICS_REGISTER,
    MAGNITUDE_REGISTER, NOP,
};

fn expected_even_parity(word: u16) -> bool {
    let odd = (0..u16::BITS).fold(false, |odd, bit| odd ^ ((word >> bit) & 1 != 0));
    !odd
}

#[test]
fn protocol_constants_match_the_frame_layout() {
    assert_eq!(PARITY_MASK, 0x8000);
    assert_eq!(READ_MASK, 0x4000);
    assert_eq!(ERROR_MASK, 0x4000);
    assert_eq!(DATA_MASK, 0x3FFF);
    assert_eq!(NOP, 0x0000);
    assert_eq!(COUNTS_PER_REVOLUTION, 16_384);
}

#[test]
fn build_read_command_matches_known_cases() {
    let cases = [
        (0x0000, Ok(0xC000)),
        (CLEAR_ERROR_REGISTER, Ok(0x4001)),
        (DIAGNOSTICS_REGISTER, Ok(0x7FFD)),
        (MAGNITUDE_REGISTER, Ok(0x7FFE)),
        (ANGLE_REGISTER, Ok(0xFFFF)),
        (0x4000, Err(ProtocolError::InvalidRegisterAddress)),
    ];

    for (address, expected) in cases {
        assert_eq!(build_read_command(address), expected, "{address:#06X}");
    }
}

#[test]
fn decode_response_matches_known_cases() {
    let cases = [
        (0x0000, Ok(0)),
        (0x8001, Ok(1)),
        (0x0001, Err(ProtocolError::InvalidParity)),
        (0xC000, Err(ProtocolError::SensorErrorFlag)),
        (0x3FFF, Ok(16_383)),
        (0x4000, Err(ProtocolError::InvalidParity)),
    ];

    for (word, expected) in cases {
        assert_eq!(decode_response(word), expected, "{word:#06X}");
    }
}

#[test]
fn parity_detection_is_correct_for_every_possible_word() {
    for word in u16::MIN..=u16::MAX {
        assert_eq!(
            has_even_parity(word),
            expected_even_parity(word),
            "{word:#06X}"
        );
    }
}

#[test]
fn parity_is_correct_for_every_possible_word() {
    for word in u16::MIN..=u16::MAX {
        let result = with_even_parity(word);

        assert!(has_even_parity(result), "{word:#06X} -> {result:#06X}");
        assert_eq!(result & 0x7FFF, word & 0x7FFF, "{word:#06X}");
    }
}

#[test]
fn setting_parity_is_idempotent() {
    for word in u16::MIN..=u16::MAX {
        let result = with_even_parity(word);

        assert_eq!(with_even_parity(result), result, "{word:#06X}");
    }
}

#[test]
fn build_read_command_encodes_every_valid_address() {
    for address in 0x0000..=0x3FFF {
        let command = address | 0x4000;
        let expected = if expected_even_parity(command) {
            command
        } else {
            command | 0x8000
        };

        assert_eq!(build_read_command(address), Ok(expected), "{address:#06X}");
    }
}

#[test]
fn build_read_command_rejects_every_invalid_address() {
    for address in 0x4000..=u16::MAX {
        assert_eq!(
            build_read_command(address),
            Err(ProtocolError::InvalidRegisterAddress),
            "{address:#06X}"
        );
    }
}

#[test]
fn decode_response_classifies_every_possible_word() {
    for word in u16::MIN..=u16::MAX {
        let expected = if !expected_even_parity(word) {
            Err(ProtocolError::InvalidParity)
        } else if word & 0x4000 != 0 {
            Err(ProtocolError::SensorErrorFlag)
        } else {
            Ok(word & 0x3FFF)
        };

        assert_eq!(decode_response(word), expected, "{word:#06X}");
    }
}

#[test]
fn protocol_functions_can_be_used_in_const_context() {
    const PARITY_OK: bool = has_even_parity(0xFFFF);
    const ADJUSTED: u16 = with_even_parity(0x7FFF);
    const COMMAND: Result<u16, ProtocolError> = build_read_command(ANGLE_REGISTER);
    const RESPONSE: Result<u16, ProtocolError> = decode_response(0x8001);

    assert_eq!(
        (PARITY_OK, ADJUSTED, COMMAND, RESPONSE),
        (true, 0xFFFF, Ok(0xFFFF), Ok(1))
    );
}
