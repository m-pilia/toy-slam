//! Online linear map from Pico time (µs since Pico boot) to phone
//! `CLOCK_BOOTTIME` (ns), from (Pico timestamp, host reception time) pairs.
//!
//! USB delivery only ever delays a report, so the lower envelope of
//! (rx − Pico time) is the least-delayed path. The fit takes the minimum per
//! bin and puts a least-squares line through the bin minima: its intercept is
//! the clock offset (plus the minimal, constant latency), its slope the drift.

use std::collections::VecDeque;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClockSyncConfig {
    pub window_ns: i64,
    pub bin_ns: i64,
    pub refit_period_ns: i64,
    /// Span of Pico time needed before the first fit.
    pub min_span_ns: i64,
}

impl Default for ClockSyncConfig {
    fn default() -> Self {
        Self {
            window_ns: 30_000_000_000,
            bin_ns: 500_000_000,
            refit_period_ns: 1_000_000_000,
            min_span_ns: 3_000_000_000,
        }
    }
}

/// host_ns = pico_ns + offset_ns + drift · (pico_ns − reference_pico_ns)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClockFit {
    pub reference_pico_ns: i64,
    pub offset_ns: f64,
    /// Dimensionless (ns per ns); `drift_ppm()` for display.
    pub drift: f64,
    /// RMS distance of the bin minima from the line.
    pub residual_ns: f64,
}

impl ClockFit {
    pub fn map_ns(&self, pico_us: u64) -> i64 {
        let pico_ns = pico_us as i64 * 1000;
        let offset = self.offset_ns + self.drift * (pico_ns - self.reference_pico_ns) as f64;
        pico_ns + offset.round() as i64
    }

    /// Offset (host − Pico) at the given Pico time.
    pub fn offset_at_ns(&self, pico_us: u64) -> f64 {
        self.map_ns(pico_us) as f64 - (pico_us as i64 * 1000) as f64
    }

    pub fn drift_ppm(&self) -> f64 {
        self.drift * 1e6
    }
}

#[derive(Debug)]
pub struct ClockSync {
    config: ClockSyncConfig,
    /// (Pico ns, host rx − Pico ns), in Pico time order.
    pairs: VecDeque<(i64, i64)>,
    fit: Option<ClockFit>,
    next_fit_host_ns: Option<i64>,
}

impl ClockSync {
    pub fn new(config: ClockSyncConfig) -> Self {
        Self {
            config,
            pairs: VecDeque::new(),
            fit: None,
            next_fit_host_ns: None,
        }
    }

    pub fn fit(&self) -> Option<&ClockFit> {
        self.fit.as_ref()
    }

    /// Returns the new fit when this pair triggered a refit.
    pub fn add(&mut self, pico_us: u64, host_rx_ns: i64) -> Option<ClockFit> {
        let pico_ns = pico_us as i64 * 1000;
        if let Some(&(last_pico_ns, _)) = self.pairs.back()
            && pico_ns + self.config.bin_ns < last_pico_ns
        {
            // The Pico rebooted: its clock restarted.
            self.pairs.clear();
            self.fit = None;
            self.next_fit_host_ns = None;
        }
        if self.pairs.back().is_some_and(|&(last, _)| pico_ns < last) {
            return None;
        }
        self.pairs.push_back((pico_ns, host_rx_ns - pico_ns));
        while self
            .pairs
            .front()
            .is_some_and(|&(oldest, _)| oldest < pico_ns - self.config.window_ns)
        {
            self.pairs.pop_front();
        }

        let span_ns = pico_ns - self.pairs.front().map_or(pico_ns, |&(oldest, _)| oldest);
        if span_ns < self.config.min_span_ns {
            return None;
        }
        if self.next_fit_host_ns.is_some_and(|next| host_rx_ns < next) {
            return None;
        }
        self.next_fit_host_ns = Some(host_rx_ns + self.config.refit_period_ns);
        self.fit = fit_lower_envelope(&self.pairs, self.config.bin_ns);
        self.fit
    }
}

fn fit_lower_envelope(pairs: &VecDeque<(i64, i64)>, bin_ns: i64) -> Option<ClockFit> {
    let first_ns = pairs.front()?.0;
    let mut minima: Vec<(i64, i64)> = Vec::new();
    let mut current_bin = None;
    for &(pico_ns, offset_ns) in pairs {
        let bin = (pico_ns - first_ns) / bin_ns;
        if current_bin != Some(bin) {
            current_bin = Some(bin);
            minima.push((pico_ns, offset_ns));
        } else if let Some(last) = minima.last_mut()
            && offset_ns < last.1
        {
            *last = (pico_ns, offset_ns);
        }
    }
    if minima.len() < 2 {
        return None;
    }

    let count = minima.len() as f64;
    let reference_pico_ns = (minima.iter().map(|&(x, _)| x as f64).sum::<f64>() / count).round() as i64;
    // Relative to the first minimum, so f64 keeps sub-ns precision.
    let base_offset_ns = minima[0].1;
    let points: Vec<(f64, f64)> = minima
        .iter()
        .map(|&(x, y)| ((x - reference_pico_ns) as f64, (y - base_offset_ns) as f64))
        .collect();
    let mean_y = points.iter().map(|&(_, y)| y).sum::<f64>() / count;
    let sxx: f64 = points.iter().map(|&(x, _)| x * x).sum();
    let sxy: f64 = points.iter().map(|&(x, y)| x * (y - mean_y)).sum();
    let drift = if sxx > 0.0 { sxy / sxx } else { 0.0 };
    let residual_sq = points
        .iter()
        .map(|&(x, y)| (y - mean_y - drift * x).powi(2))
        .sum::<f64>()
        / count;
    Some(ClockFit {
        reference_pico_ns,
        offset_ns: base_offset_ns as f64 + mean_y,
        drift,
        residual_ns: residual_sq.sqrt(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const TRUE_OFFSET_NS: i64 = 123_456_789_000;
    const TRUE_DRIFT: f64 = 30e-6;
    const PICO_START_US: u64 = 2_000_000;

    /// Deterministic xorshift, uniform in (0, 1).
    struct Rng(u64);

    impl Rng {
        fn uniform(&mut self) -> f64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            ((self.0 >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        }
    }

    fn true_host_ns(pico_us: u64) -> i64 {
        let pico_ns = pico_us as i64 * 1000;
        pico_ns + TRUE_OFFSET_NS + (TRUE_DRIFT * (pico_ns - PICO_START_US as i64 * 1000) as f64) as i64
    }

    /// Reports every 2.5 ms (accel and gyro interleaved at 200 Hz each) with
    /// exponential USB delay (mean 1 ms) and 1 % of 20 ms outliers.
    fn simulate(sync: &mut ClockSync, duration_s: u64) -> Vec<Option<ClockFit>> {
        let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
        let mut fits = Vec::new();
        for index in 0..duration_s * 400 {
            let pico_us = PICO_START_US + index * 2500;
            let mut delay_ns = -1e6 * rng.uniform().ln();
            if rng.uniform() < 0.01 {
                delay_ns += 20e6;
            }
            fits.push(sync.add(pico_us, true_host_ns(pico_us) + delay_ns as i64));
        }
        fits
    }

    #[test]
    fn recovers_offset_and_drift() {
        let mut sync = ClockSync::new(ClockSyncConfig::default());

        simulate(&mut sync, 20);

        let fit = sync.fit().unwrap();
        let pico_us = PICO_START_US + 20_000_000;
        let error_ns = fit.map_ns(pico_us) - true_host_ns(pico_us);
        assert!(error_ns.abs() < 100_000, "offset error {error_ns} ns");
        assert!(
            (fit.drift_ppm() - TRUE_DRIFT * 1e6).abs() < 2.0,
            "drift {} ppm",
            fit.drift_ppm()
        );
    }

    #[test]
    fn no_fit_before_minimum_span() {
        let mut sync = ClockSync::new(ClockSyncConfig::default());

        let fits = simulate(&mut sync, 4);

        let first_fit = fits.iter().position(Option::is_some).unwrap();
        // 3 s at 400 reports/s.
        assert!(first_fit >= 1200, "first fit at report {first_fit}");
    }

    #[test]
    fn refits_once_per_period() {
        let mut sync = ClockSync::new(ClockSyncConfig::default());

        let fits = simulate(&mut sync, 10);

        let count = fits.iter().filter(|fit| fit.is_some()).count();
        assert!((7..=8).contains(&count), "{count} fits");
    }

    #[test]
    fn pico_reboot_restarts_fit() {
        let mut sync = ClockSync::new(ClockSyncConfig::default());
        simulate(&mut sync, 5);

        sync.add(1_000, 0);

        assert!(sync.fit().is_none());
    }
}
