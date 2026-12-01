//! Unit tests.

use super::*;

#[test]
fn function_bits_round_trip() {
    for f in [
        Function::Input,
        Function::Output,
        Function::Alt0,
        Function::Alt1,
        Function::Alt2,
        Function::Alt3,
        Function::Alt4,
        Function::Alt5,
    ] {
        assert_eq!(Function::from_bits(f.bits()), f);
    }
}

#[test]
fn bank_bits() {
    assert_eq!(bank_bit(GPSET0, 0), (GPSET0, 1));
    assert_eq!(bank_bit(GPSET0, 42), (GPSET0 + 4, 1 << 10));
}
