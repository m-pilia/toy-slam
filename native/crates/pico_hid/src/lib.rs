//! Protocol of the pico-imu USB HID sensor hub: feature reports to configure
//! the sensors and input reports carrying their samples. All multi-byte fields
//! are little-endian; every report starts with its report ID byte.

use std::fmt;

pub const VENDOR_ID: u16 = 0x1209;
pub const PRODUCT_ID: u16 = 0x0001;
pub const IN_ENDPOINT_ADDRESS: u8 = 0x81;

pub const FEATURE_REPORT_LEN: usize = 11;
pub const AXIS3_INPUT_REPORT_LEN: usize = 21;
pub const TEMPERATURE_INPUT_REPORT_LEN: usize = 13;

const STANDARD_GRAVITY: f64 = 9.80665;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum ReportId {
    Accel = 1,
    Gyro = 2,
    Temperature = 3,
}

impl ReportId {
    pub const ALL: [ReportId; 3] = [ReportId::Accel, ReportId::Gyro, ReportId::Temperature];

    pub fn from_u8(value: u8) -> Option<Self> {
        match value {
            1 => Some(ReportId::Accel),
            2 => Some(ReportId::Gyro),
            3 => Some(ReportId::Temperature),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            ReportId::Accel => "accel",
            ReportId::Gyro => "gyro",
            ReportId::Temperature => "temperature",
        }
    }

    fn input_report_len(self) -> usize {
        match self {
            ReportId::Accel | ReportId::Gyro => AXIS3_INPUT_REPORT_LEN,
            ReportId::Temperature => TEMPERATURE_INPUT_REPORT_LEN,
        }
    }
}

// HID sensor selectors are 1-based indices into the usage list of the
// descriptor; values outside 1..=6 leave the firmware state unchanged.
pub const REPORTING_NO_EVENTS: u8 = 1;
pub const REPORTING_ALL_EVENTS: u8 = 2;
pub const POWER_D0_FULL_POWER: u8 = 2;
pub const POWER_D4_POWER_OFF: u8 = 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ParseError {
    Empty,
    UnknownReportId(u8),
    WrongLength {
        report_id: ReportId,
        expected: usize,
        actual: usize,
    },
}

impl fmt::Display for ParseError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ParseError::Empty => write!(f, "empty report"),
            ParseError::UnknownReportId(id) => write!(f, "unknown report ID {id}"),
            ParseError::WrongLength {
                report_id,
                expected,
                actual,
            } => write!(
                f,
                "{} report has {actual} bytes, expected {expected}",
                report_id.name()
            ),
        }
    }
}

impl std::error::Error for ParseError {}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FeatureReport {
    pub reporting_state: u8,
    pub power_state: u8,
    pub report_interval_ms: u32,
    /// Read-only: the firmware ignores it on SET_REPORT.
    pub minimum_report_interval_ms: u32,
}

impl FeatureReport {
    pub fn enabled(report_interval_ms: u32) -> Self {
        Self {
            reporting_state: REPORTING_ALL_EVENTS,
            power_state: POWER_D0_FULL_POWER,
            report_interval_ms,
            minimum_report_interval_ms: 0,
        }
    }

    pub fn disabled(report_interval_ms: u32) -> Self {
        Self {
            reporting_state: REPORTING_NO_EVENTS,
            power_state: POWER_D4_POWER_OFF,
            report_interval_ms,
            minimum_report_interval_ms: 0,
        }
    }

    pub fn is_reporting(&self) -> bool {
        self.reporting_state == REPORTING_ALL_EVENTS
    }

    pub fn is_powered(&self) -> bool {
        self.power_state == POWER_D0_FULL_POWER
    }

    pub fn encode(&self, report_id: ReportId) -> [u8; FEATURE_REPORT_LEN] {
        let mut bytes = [0; FEATURE_REPORT_LEN];
        bytes[0] = report_id as u8;
        bytes[1] = self.reporting_state;
        bytes[2] = self.power_state;
        bytes[3..7].copy_from_slice(&self.report_interval_ms.to_le_bytes());
        bytes[7..11].copy_from_slice(&self.minimum_report_interval_ms.to_le_bytes());
        bytes
    }

    /// Parses a GET_REPORT response, which includes the leading report ID.
    pub fn parse(bytes: &[u8]) -> Result<(ReportId, Self), ParseError> {
        let report_id = parse_report_id(bytes)?;
        check_length(report_id, FEATURE_REPORT_LEN, bytes.len())?;
        Ok((
            report_id,
            Self {
                reporting_state: bytes[1],
                power_state: bytes[2],
                report_interval_ms: read_u32(&bytes[3..7]),
                minimum_report_interval_ms: read_u32(&bytes[7..11]),
            },
        ))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InputReport {
    Accel {
        micro_g: [i32; 3],
        timestamp_us: u64,
    },
    Gyro {
        milli_deg_per_s: [i32; 3],
        timestamp_us: u64,
    },
    Temperature {
        centi_celsius: i32,
        timestamp_us: u64,
    },
}

impl InputReport {
    pub fn parse(bytes: &[u8]) -> Result<Self, ParseError> {
        let report_id = parse_report_id(bytes)?;
        check_length(report_id, report_id.input_report_len(), bytes.len())?;
        let payload = &bytes[1..];
        Ok(match report_id {
            ReportId::Accel => InputReport::Accel {
                micro_g: read_axis3(payload),
                timestamp_us: read_u64(&payload[12..20]),
            },
            ReportId::Gyro => InputReport::Gyro {
                milli_deg_per_s: read_axis3(payload),
                timestamp_us: read_u64(&payload[12..20]),
            },
            ReportId::Temperature => InputReport::Temperature {
                centi_celsius: read_i32(&payload[0..4]),
                timestamp_us: read_u64(&payload[4..12]),
            },
        })
    }

    pub fn report_id(&self) -> ReportId {
        match self {
            InputReport::Accel { .. } => ReportId::Accel,
            InputReport::Gyro { .. } => ReportId::Gyro,
            InputReport::Temperature { .. } => ReportId::Temperature,
        }
    }

    /// Microseconds since Pico boot, captured at the IMU data-ready interrupt.
    pub fn timestamp_us(&self) -> u64 {
        match *self {
            InputReport::Accel { timestamp_us, .. }
            | InputReport::Gyro { timestamp_us, .. }
            | InputReport::Temperature { timestamp_us, .. } => timestamp_us,
        }
    }

    /// Accel in m/s², gyro in rad/s, temperature in °C (first element only).
    pub fn si_values(&self) -> [f64; 3] {
        match *self {
            InputReport::Accel { micro_g, .. } => micro_g.map(micro_g_to_mps2),
            InputReport::Gyro { milli_deg_per_s, .. } => milli_deg_per_s.map(milli_deg_per_s_to_rad_per_s),
            InputReport::Temperature { centi_celsius, .. } => {
                [centi_celsius_to_celsius(centi_celsius), 0.0, 0.0]
            }
        }
    }
}

pub fn micro_g_to_mps2(value: i32) -> f64 {
    f64::from(value) * STANDARD_GRAVITY * 1e-6
}

pub fn milli_deg_per_s_to_rad_per_s(value: i32) -> f64 {
    f64::from(value) * std::f64::consts::PI / 180_000.0
}

pub fn centi_celsius_to_celsius(value: i32) -> f64 {
    f64::from(value) / 100.0
}

fn parse_report_id(bytes: &[u8]) -> Result<ReportId, ParseError> {
    let first = *bytes.first().ok_or(ParseError::Empty)?;
    ReportId::from_u8(first).ok_or(ParseError::UnknownReportId(first))
}

fn check_length(report_id: ReportId, expected: usize, actual: usize) -> Result<(), ParseError> {
    if actual == expected {
        Ok(())
    } else {
        Err(ParseError::WrongLength {
            report_id,
            expected,
            actual,
        })
    }
}

fn read_axis3(payload: &[u8]) -> [i32; 3] {
    [
        read_i32(&payload[0..4]),
        read_i32(&payload[4..8]),
        read_i32(&payload[8..12]),
    ]
}

fn read_u32(bytes: &[u8]) -> u32 {
    u32::from_le_bytes(bytes.try_into().expect("caller passes 4 bytes"))
}

fn read_i32(bytes: &[u8]) -> i32 {
    i32::from_le_bytes(bytes.try_into().expect("caller passes 4 bytes"))
}

fn read_u64(bytes: &[u8]) -> u64 {
    u64::from_le_bytes(bytes.try_into().expect("caller passes 8 bytes"))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn axis3_report(report_id: u8, xyz: [i32; 3], timestamp_us: u64) -> Vec<u8> {
        let mut bytes = vec![report_id];
        for value in xyz {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
        bytes.extend_from_slice(&timestamp_us.to_le_bytes());
        bytes
    }

    fn temperature_report(report_id: u8, centi_celsius: i32, timestamp_us: u64) -> Vec<u8> {
        let mut bytes = vec![report_id];
        bytes.extend_from_slice(&centi_celsius.to_le_bytes());
        bytes.extend_from_slice(&timestamp_us.to_le_bytes());
        bytes
    }

    fn assert_close(actual: f64, expected: f64) {
        assert!((actual - expected).abs() < 1e-12, "{actual} != {expected}");
    }

    #[test]
    fn enabled_feature_report_bytes() {
        assert_eq!(
            FeatureReport::enabled(5).encode(ReportId::Gyro),
            [2, 2, 2, 5, 0, 0, 0, 0, 0, 0, 0]
        );
    }

    #[test]
    fn disabled_feature_report_bytes() {
        assert_eq!(
            FeatureReport::disabled(1000).encode(ReportId::Temperature),
            [3, 1, 6, 0xE8, 0x03, 0, 0, 0, 0, 0, 0]
        );
    }

    #[test]
    fn feature_readback_parses_firmware_defaults() {
        let defaults = [(1, 10, 2), (2, 10, 2), (3, 1000, 100)];
        for (id, interval, minimum) in defaults {
            let mut bytes = vec![id, REPORTING_NO_EVENTS, POWER_D4_POWER_OFF];
            bytes.extend_from_slice(&u32::to_le_bytes(interval));
            bytes.extend_from_slice(&u32::to_le_bytes(minimum));

            let (report_id, report) = FeatureReport::parse(&bytes).unwrap();

            assert_eq!(report_id as u8, id);
            assert!(!report.is_reporting());
            assert!(!report.is_powered());
            assert_eq!(report.report_interval_ms, interval);
            assert_eq!(report.minimum_report_interval_ms, minimum);
        }
    }

    #[test]
    fn feature_readback_rejects_wrong_lengths() {
        let bytes = FeatureReport::enabled(5).encode(ReportId::Accel);
        assert_eq!(
            FeatureReport::parse(&bytes[..10]),
            Err(ParseError::WrongLength {
                report_id: ReportId::Accel,
                expected: 11,
                actual: 10
            })
        );
        let mut long = bytes.to_vec();
        long.push(0);
        assert!(FeatureReport::parse(&long).is_err());
    }

    #[test]
    fn accel_report_decodes_axes_sign_and_timestamp() {
        let bytes = axis3_report(1, [1_000_000, -1_000, 7], 123_456);

        let report = InputReport::parse(&bytes).unwrap();

        assert_eq!(
            report,
            InputReport::Accel {
                micro_g: [1_000_000, -1_000, 7],
                timestamp_us: 123_456
            }
        );
        let [x, y, _] = report.si_values();
        assert_close(x, 9.80665);
        assert_close(y, -0.00980665);
    }

    #[test]
    fn gyro_report_decodes_to_rad_per_s() {
        let bytes = axis3_report(2, [0, 180_000, -180_000], 1);

        let report = InputReport::parse(&bytes).unwrap();

        assert_eq!(report.report_id(), ReportId::Gyro);
        let [x, y, z] = report.si_values();
        assert_close(x, 0.0);
        assert_close(y, std::f64::consts::PI);
        assert_close(z, -std::f64::consts::PI);
    }

    #[test]
    fn temperature_report_decodes_to_celsius() {
        let report = InputReport::parse(&temperature_report(3, 2_512, 99)).unwrap();

        assert_eq!(report.timestamp_us(), 99);
        assert_close(report.si_values()[0], 25.12);
    }

    #[test]
    fn timestamp_above_32_bits_survives() {
        let timestamp_us = (1 << 40) + 5;

        let report = InputReport::parse(&axis3_report(1, [0; 3], timestamp_us)).unwrap();

        assert_eq!(report.timestamp_us(), timestamp_us);
    }

    #[test]
    fn unknown_report_id_is_rejected() {
        assert_eq!(
            InputReport::parse(&axis3_report(4, [0; 3], 0)),
            Err(ParseError::UnknownReportId(4))
        );
        assert_eq!(InputReport::parse(&[]), Err(ParseError::Empty));
    }

    #[test]
    fn short_reports_are_rejected() {
        let bytes = axis3_report(2, [1, 2, 3], 4);
        assert!(InputReport::parse(&bytes[..20]).is_err());
        assert!(InputReport::parse(&[1]).is_err());
    }

    #[test]
    fn temperature_sized_accel_report_is_rejected() {
        assert_eq!(
            InputReport::parse(&temperature_report(1, 2_512, 0)),
            Err(ParseError::WrongLength {
                report_id: ReportId::Accel,
                expected: 21,
                actual: 13
            })
        );
    }
}
