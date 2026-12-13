//! Live IMU statistics for the UI over a sliding window of host time.

use std::collections::VecDeque;

use pico_hid::{InputReport, ReportId};

pub const WINDOW_NS: i64 = 1_000_000_000;
pub const PLOT_WINDOW_NS: i64 = 10_000_000_000;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorSnapshot {
    /// NaN until the first report. Temperature only uses the first element.
    pub values: [f64; 3],
    pub rate_hz: f64,
    /// Largest difference between consecutive Pico timestamps; NaN with fewer
    /// than two reports in the window.
    pub max_gap_ms: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuSnapshot {
    /// Indexed by `ReportId as usize - 1`.
    pub sensors: [SensorSnapshot; 3],
    /// Max − min of (host rx − Pico timestamp) over all sensors; NaN without
    /// reports in the window.
    pub usb_offset_spread_ms: f64,
    pub accepted_reports: u64,
    pub rejected_reports: u64,
}

#[derive(Default)]
struct SensorWindow {
    latest: Option<[f64; 3]>,
    /// (host rx ns, Pico timestamp µs)
    reports: VecDeque<(i64, u64)>,
}

#[derive(Default)]
pub struct ImuStats {
    sensors: [SensorWindow; 3],
    /// (host rx ns, values) of accel and gyro over `PLOT_WINDOW_NS`.
    history: [VecDeque<(i64, [f32; 3])>; 2],
    /// (host rx ns, host rx − Pico timestamp in ns)
    offsets: VecDeque<(i64, i64)>,
    accepted_reports: u64,
    rejected_reports: u64,
}

impl ImuStats {
    pub fn on_report(&mut self, report: &InputReport, host_rx_ns: i64) {
        let sensor = &mut self.sensors[sensor_index(report.report_id())];
        sensor.latest = Some(report.si_values());
        sensor.reports.push_back((host_rx_ns, report.timestamp_us()));
        if let Some(history) = self.history.get_mut(sensor_index(report.report_id())) {
            history.push_back((host_rx_ns, report.si_values().map(|value| value as f32)));
            while history
                .front()
                .is_some_and(|(host_ns, _)| *host_ns <= host_rx_ns - PLOT_WINDOW_NS)
            {
                history.pop_front();
            }
        }
        self.offsets
            .push_back((host_rx_ns, usb_offset_ns(report.timestamp_us(), host_rx_ns)));
        self.accepted_reports += 1;
        self.prune(host_rx_ns);
    }

    pub fn on_rejected_report(&mut self) {
        self.rejected_reports += 1;
    }

    pub fn snapshot(&mut self, now_ns: i64) -> ImuSnapshot {
        self.prune(now_ns);
        let sensors = std::array::from_fn(|index| {
            let sensor = &self.sensors[index];
            let max_gap_us = sensor
                .reports
                .iter()
                .zip(sensor.reports.iter().skip(1))
                .map(|((_, previous), (_, next))| next.saturating_sub(*previous))
                .max();
            SensorSnapshot {
                values: sensor.latest.unwrap_or([f64::NAN; 3]),
                rate_hz: sensor.reports.len() as f64 * 1e9 / WINDOW_NS as f64,
                max_gap_ms: max_gap_us.map_or(f64::NAN, |gap| gap as f64 / 1e3),
            }
        });
        let offsets = self.offsets.iter().map(|(_, offset)| *offset);
        let usb_offset_spread_ms = match (offsets.clone().min(), offsets.max()) {
            (Some(min), Some(max)) => (max - min) as f64 / 1e6,
            _ => f64::NAN,
        };
        ImuSnapshot {
            sensors,
            usb_offset_spread_ms,
            accepted_reports: self.accepted_reports,
            rejected_reports: self.rejected_reports,
        }
    }

    /// Accel and gyro over the last `PLOT_WINDOW_NS`, at most `max_points`
    /// rows of [seconds before `now_ns`, accel xyz, gyro xyz]; each sensor's
    /// latest value at the row time (decimated by sample count).
    pub fn plot(&self, now_ns: i64, max_points: usize) -> Vec<[f32; 7]> {
        let [accel, gyro] = &self.history;
        let step = accel.len().div_ceil(max_points.max(1)).max(1);
        let mut gyro_index = 0;
        let mut rows = Vec::with_capacity(accel.len() / step + 1);
        for &(host_ns, acc) in accel.iter().step_by(step) {
            while gyro_index + 1 < gyro.len() && gyro[gyro_index + 1].0 <= host_ns {
                gyro_index += 1;
            }
            let gyr = gyro.get(gyro_index).map_or([f32::NAN; 3], |(_, values)| *values);
            rows.push([
                (now_ns - host_ns) as f32 * 1e-9,
                acc[0],
                acc[1],
                acc[2],
                gyr[0],
                gyr[1],
                gyr[2],
            ]);
        }
        rows
    }

    fn prune(&mut self, now_ns: i64) {
        let oldest_ns = now_ns - WINDOW_NS;
        for sensor in &mut self.sensors {
            while sensor
                .reports
                .front()
                .is_some_and(|(host_ns, _)| *host_ns <= oldest_ns)
            {
                sensor.reports.pop_front();
            }
        }
        while self
            .offsets
            .front()
            .is_some_and(|(host_ns, _)| *host_ns <= oldest_ns)
        {
            self.offsets.pop_front();
        }
    }
}

pub fn sensor_index(report_id: ReportId) -> usize {
    report_id as usize - 1
}

pub fn usb_offset_ns(pico_timestamp_us: u64, host_rx_ns: i64) -> i64 {
    host_rx_ns - (pico_timestamp_us as i64) * 1000
}

#[cfg(test)]
mod tests {
    use super::*;

    const PERIOD_US: u64 = 5_000;
    const HOST_START_NS: i64 = 50_000_000_000;

    fn accel(timestamp_us: u64) -> InputReport {
        InputReport::Accel {
            micro_g: [0, 0, 1_000_000],
            timestamp_us,
        }
    }

    /// Accel at 200 Hz for 1 s, with the report at index 100 missing. Host
    /// reception lags the Pico clock by 3 ms, plus 0..=1 ms of jitter.
    fn scripted_stats() -> (ImuStats, i64) {
        let mut stats = ImuStats::default();
        let mut last_host_ns = 0;
        for index in 0..200 {
            if index == 100 {
                continue;
            }
            let timestamp_us = 1_000_000 + index * PERIOD_US;
            let jitter_ns = (index % 2) as i64 * 1_000_000;
            last_host_ns = HOST_START_NS + (index * PERIOD_US) as i64 * 1000 + 3_000_000 + jitter_ns;
            stats.on_report(&accel(timestamp_us), last_host_ns);
        }
        (stats, last_host_ns)
    }

    #[test]
    fn rate_counts_reports_in_window() {
        let (mut stats, now_ns) = scripted_stats();

        let snapshot = stats.snapshot(now_ns);

        let accel = snapshot.sensors[0];
        assert_eq!(accel.rate_hz, 199.0);
        assert!((accel.values[2] - 9.80665).abs() < 1e-9);
        assert_eq!(snapshot.accepted_reports, 199);
        assert!(snapshot.sensors[1].rate_hz == 0.0 && snapshot.sensors[1].values[0].is_nan());
    }

    #[test]
    fn gap_detects_missing_report() {
        let (mut stats, now_ns) = scripted_stats();

        let snapshot = stats.snapshot(now_ns);

        assert_eq!(snapshot.sensors[0].max_gap_ms, 10.0);
    }

    #[test]
    fn offset_spread_reflects_jitter() {
        let (mut stats, now_ns) = scripted_stats();

        let snapshot = stats.snapshot(now_ns);

        assert_eq!(snapshot.usb_offset_spread_ms, 1.0);
    }

    #[test]
    fn old_reports_leave_window() {
        let (mut stats, now_ns) = scripted_stats();

        let snapshot = stats.snapshot(now_ns + WINDOW_NS);

        assert_eq!(snapshot.sensors[0].rate_hz, 0.0);
        assert!(snapshot.sensors[0].max_gap_ms.is_nan());
        assert!(snapshot.usb_offset_spread_ms.is_nan());
        assert!((snapshot.sensors[0].values[2] - 9.80665).abs() < 1e-9);
    }

    #[test]
    fn plot_is_decimated_to_max_points() {
        let (stats, now_ns) = scripted_stats();

        let rows = stats.plot(now_ns, 50);

        assert!(rows.len() <= 50 && rows.len() >= 40, "{} rows", rows.len());
        assert!(rows.windows(2).all(|pair| pair[1][0] < pair[0][0]));
        assert!((rows[0][3] - 9.80665).abs() < 1e-5);
    }

    #[test]
    fn rejected_reports_are_counted() {
        let mut stats = ImuStats::default();

        stats.on_rejected_report();

        assert_eq!(stats.snapshot(0).rejected_reports, 1);
    }
}
