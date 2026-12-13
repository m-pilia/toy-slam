//! Combines the separate accel and gyro reports into one sample per accel
//! report, at the accel timestamp, with the gyro linearly interpolated between
//! the two surrounding gyro reports. Times are Pico µs.

use std::collections::VecDeque;

pub const MAX_GYRO_DISTANCE_US: u64 = 20_000;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PairedSample {
    pub pico_us: u64,
    pub acc: [f64; 3],
    pub gyr: [f64; 3],
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PairingCounters {
    /// Accel samples without a gyro report on each side within
    /// `MAX_GYRO_DISTANCE_US`.
    pub dropped: u64,
    /// Reports whose timestamp is not newer than the previous one.
    pub rejected: u64,
}

#[derive(Debug, Default)]
pub struct Pairing {
    gyro: VecDeque<(u64, [f64; 3])>,
    pending_accel: VecDeque<(u64, [f64; 3])>,
    last_accel_us: Option<u64>,
    counters: PairingCounters,
}

impl Pairing {
    pub fn counters(&self) -> PairingCounters {
        self.counters
    }

    pub fn add_accel(&mut self, pico_us: u64, acc: [f64; 3], out: &mut Vec<PairedSample>) {
        if self.last_accel_us.is_some_and(|last| pico_us <= last) {
            self.counters.rejected += 1;
            return;
        }
        self.last_accel_us = Some(pico_us);
        self.pending_accel.push_back((pico_us, acc));
        // Without gyro reports the queue would grow forever.
        while self
            .pending_accel
            .front()
            .is_some_and(|&(oldest, _)| oldest + 2 * MAX_GYRO_DISTANCE_US < pico_us)
        {
            self.pending_accel.pop_front();
            self.counters.dropped += 1;
        }
        self.resolve(out);
    }

    pub fn add_gyro(&mut self, pico_us: u64, gyr: [f64; 3], out: &mut Vec<PairedSample>) {
        if self.gyro.back().is_some_and(|&(last, _)| pico_us <= last) {
            self.counters.rejected += 1;
            return;
        }
        self.gyro.push_back((pico_us, gyr));
        self.resolve(out);
        self.prune_gyro();
    }

    fn resolve(&mut self, out: &mut Vec<PairedSample>) {
        let Some(&(newest_gyro_us, _)) = self.gyro.back() else {
            return;
        };
        while let Some(&(accel_us, acc)) = self.pending_accel.front() {
            if newest_gyro_us < accel_us {
                return;
            }
            self.pending_accel.pop_front();
            match self.interpolate_gyro(accel_us) {
                Some(gyr) => out.push(PairedSample {
                    pico_us: accel_us,
                    acc,
                    gyr,
                }),
                None => self.counters.dropped += 1,
            }
        }
    }

    fn interpolate_gyro(&self, pico_us: u64) -> Option<[f64; 3]> {
        let after = self.gyro.partition_point(|&(gyro_us, _)| gyro_us < pico_us);
        let (t1, g1) = *self.gyro.get(after)?;
        if t1 == pico_us {
            return Some(g1);
        }
        let (t0, g0) = *self.gyro.get(after.checked_sub(1)?)?;
        if pico_us - t0 > MAX_GYRO_DISTANCE_US || t1 - pico_us > MAX_GYRO_DISTANCE_US {
            return None;
        }
        let w = (pico_us - t0) as f64 / (t1 - t0) as f64;
        Some(std::array::from_fn(|axis| g0[axis] + w * (g1[axis] - g0[axis])))
    }

    /// Keeps the gyro reports that pending or future accel samples may need.
    fn prune_gyro(&mut self) {
        let oldest_needed_us = self
            .pending_accel
            .front()
            .map_or(self.gyro.back().map_or(0, |&(t, _)| t), |&(t, _)| t);
        while self.gyro.len() > 1 && self.gyro[1].0 <= oldest_needed_us {
            self.gyro.pop_front();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gyro_at(pico_us: u64) -> [f64; 3] {
        let t = pico_us as f64 * 1e-6;
        [0.5 * t, -2.0 * t + 1.0, 3.0]
    }

    #[test]
    fn interpolates_gyro_at_accel_times() {
        let mut pairing = Pairing::default();
        let mut out = Vec::new();
        // Gyro on a 5 ms grid, accel offset by 1.5 ms; each accel report
        // arrives before the gyro report that follows it.
        pairing.add_gyro(1_000_000, gyro_at(1_000_000), &mut out);
        for step in 0..10u64 {
            let accel_us = 1_001_500 + step * 5_000;
            pairing.add_accel(accel_us, [0.0, 0.0, 9.8], &mut out);
            let gyro_us = 1_005_000 + step * 5_000;
            pairing.add_gyro(gyro_us, gyro_at(gyro_us), &mut out);
        }

        assert_eq!(out.len(), 10);
        for sample in &out {
            let expected = gyro_at(sample.pico_us);
            for axis in 0..3 {
                assert!((sample.gyr[axis] - expected[axis]).abs() < 1e-9);
            }
        }
        assert_eq!(pairing.counters(), PairingCounters::default());
    }

    #[test]
    fn drops_accel_without_close_gyro() {
        let mut pairing = Pairing::default();
        let mut out = Vec::new();
        pairing.add_gyro(1_000_000, [0.0; 3], &mut out);
        pairing.add_accel(1_001_000, [0.0; 3], &mut out);
        // Gap of 50 ms in the gyro stream.
        pairing.add_gyro(1_050_000, [0.0; 3], &mut out);

        assert!(out.is_empty());
        assert_eq!(pairing.counters().dropped, 1);
    }

    #[test]
    fn drops_accel_before_first_gyro() {
        let mut pairing = Pairing::default();
        let mut out = Vec::new();
        pairing.add_accel(1_000_000, [0.0; 3], &mut out);
        pairing.add_gyro(1_002_000, [0.0; 3], &mut out);

        assert!(out.is_empty());
        assert_eq!(pairing.counters().dropped, 1);
    }

    #[test]
    fn rejects_duplicate_and_out_of_order_timestamps() {
        let mut pairing = Pairing::default();
        let mut out = Vec::new();
        pairing.add_gyro(1_000_000, [0.0; 3], &mut out);
        pairing.add_gyro(1_000_000, [0.0; 3], &mut out);
        pairing.add_accel(1_002_000, [0.0; 3], &mut out);
        pairing.add_accel(1_001_000, [0.0; 3], &mut out);

        assert_eq!(pairing.counters().rejected, 2);
    }

    #[test]
    fn exact_gyro_timestamp_is_used_directly() {
        let mut pairing = Pairing::default();
        let mut out = Vec::new();
        pairing.add_gyro(1_000_000, [1.0, 2.0, 3.0], &mut out);
        pairing.add_accel(1_000_000, [0.0; 3], &mut out);

        assert_eq!(out.len(), 1);
        assert_eq!(out[0].gyr, [1.0, 2.0, 3.0]);
    }
}
