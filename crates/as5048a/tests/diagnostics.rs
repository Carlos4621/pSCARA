use as5048a::{Diagnostics, ProtocolError};

#[test]
fn decodes_known_diagnostics_including_extreme_agc() {
    let cases = [
        (0x0000, 0, false, false, false),
        (0x0100, 0, true, false, true),
        (0x0155, 85, true, false, true),
        (0x0197, 151, true, false, true),
        (0x01FF, 255, true, false, true),
        (0x0300, 0, true, true, false),
        (0x0500, 0, true, false, false),
        (0x0900, 0, true, false, false),
    ];

    for (raw, agc, ocf, cof, healthy) in cases {
        let diagnostics = Diagnostics::new(raw).unwrap();
        assert_eq!(diagnostics.raw(), raw);
        assert_eq!(diagnostics.agc(), agc);
        assert_eq!(diagnostics.ocf(), ocf);
        assert_eq!(diagnostics.cof(), cof);
        assert_eq!(diagnostics.is_healthy(), healthy);
    }
}

#[test]
fn every_14_bit_value_preserves_raw_data_and_decodes_all_flags() {
    for raw in 0..=0x3FFF {
        let diagnostics = Diagnostics::new(raw).unwrap();
        let flags = (raw >> 8) & 0x0F;
        let ocf = flags & 0x01 != 0;
        let cof = flags & 0x02 != 0;
        let comp_low = flags & 0x04 != 0;
        let comp_high = flags & 0x08 != 0;

        assert_eq!(diagnostics.raw(), raw);
        assert_eq!(diagnostics.agc(), raw.to_le_bytes()[0]);
        assert_eq!((diagnostics.ocf(), diagnostics.cof()), (ocf, cof));
        assert_eq!(
            (diagnostics.comp_low(), diagnostics.comp_high()),
            (comp_low, comp_high)
        );
        assert_eq!(diagnostics.is_angle_valid(), flags & 0x03 == 0x01);
        assert_eq!(diagnostics.is_magnetic_field_valid(), flags & 0x0C == 0);
        assert_eq!(diagnostics.is_healthy(), flags == 0x01);
    }
}

#[test]
fn every_value_outside_the_14_bit_range_is_rejected() {
    for raw in 0x4000..=u16::MAX {
        assert_eq!(
            Diagnostics::new(raw),
            Err(ProtocolError::InvalidDiagnosticValue)
        );
    }
}
