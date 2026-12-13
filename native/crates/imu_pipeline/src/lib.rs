//! pico-imu reports → time-mapped, paired IMU samples for VINS.

pub mod clock_sync;
pub mod pairing;

use clock_sync::{ClockFit, ClockSync, ClockSyncConfig};
use pairing::{PairedSample, Pairing, PairingCounters};
use pico_hid::InputReport;

/// On the phone clock (`CLOCK_BOOTTIME`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuSample {
    pub t_ns: i64,
    pub acc: [f64; 3],
    pub gyr: [f64; 3],
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct PipelineOutput {
    pub samples: Vec<ImuSample>,
    /// Set when this report triggered a refit of the clock map.
    pub fit: Option<ClockFit>,
}

/// A Pico timestamp this far behind the previous one means the Pico rebooted.
const REBOOT_JUMP_US: u64 = 1_000_000;

#[derive(Debug)]
pub struct ImuPipeline {
    sync: ClockSync,
    pairing: Pairing,
    last_pico_us: Option<u64>,
    last_output_ns: Option<i64>,
}

impl Default for ImuPipeline {
    fn default() -> Self {
        Self::new(ClockSyncConfig::default())
    }
}

impl ImuPipeline {
    pub fn new(config: ClockSyncConfig) -> Self {
        Self {
            sync: ClockSync::new(config),
            pairing: Pairing::default(),
            last_pico_us: None,
            last_output_ns: None,
        }
    }

    pub fn fit(&self) -> Option<&ClockFit> {
        self.sync.fit()
    }

    pub fn pairing_counters(&self) -> PairingCounters {
        self.pairing.counters()
    }

    /// Samples paired before the first clock fit are discarded.
    pub fn on_report(&mut self, report: &InputReport, host_rx_ns: i64) -> PipelineOutput {
        let pico_us = report.timestamp_us();
        if self
            .last_pico_us
            .is_some_and(|last| pico_us + REBOOT_JUMP_US < last)
        {
            self.pairing = Pairing::default();
        }
        self.last_pico_us = Some(pico_us);
        let fit = self.sync.add(report.timestamp_us(), host_rx_ns);
        let mut paired = Vec::new();
        match report {
            InputReport::Accel { .. } => {
                self.pairing
                    .add_accel(report.timestamp_us(), report.si_values(), &mut paired)
            }
            InputReport::Gyro { .. } => {
                self.pairing
                    .add_gyro(report.timestamp_us(), report.si_values(), &mut paired)
            }
            InputReport::Temperature { .. } => {}
        }
        let samples = match self.sync.fit().copied() {
            Some(fit) => paired.iter().map(|sample| self.map(&fit, sample)).collect(),
            None => Vec::new(),
        };
        PipelineOutput { samples, fit }
    }

    /// Refits move the map slightly; outputs stay strictly increasing.
    fn map(&mut self, fit: &ClockFit, sample: &PairedSample) -> ImuSample {
        let mut t_ns = fit.map_ns(sample.pico_us);
        if let Some(last) = self.last_output_ns {
            t_ns = t_ns.max(last + 1);
        }
        self.last_output_ns = Some(t_ns);
        ImuSample {
            t_ns,
            acc: sample.acc,
            gyr: sample.gyr,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const OFFSET_NS: i64 = 40_000_000_000;

    fn run(seconds: u64) -> (ImuPipeline, Vec<ImuSample>) {
        let mut pipeline = ImuPipeline::default();
        let mut samples = Vec::new();
        for step in 0..seconds * 200 {
            let accel_us = 1_000_000 + step * 5_000;
            let gyro_us = accel_us + 1_000;
            // Jittery reception: the clock fit must still yield increasing times.
            let jitter_ns = ((step * 7919) % 900_000) as i64;
            let accel = InputReport::Accel {
                micro_g: [0, 0, 1_000_000],
                timestamp_us: accel_us,
            };
            let gyro = InputReport::Gyro {
                milli_deg_per_s: [0, 0, 0],
                timestamp_us: gyro_us,
            };
            samples.extend(
                pipeline
                    .on_report(&accel, accel_us as i64 * 1000 + OFFSET_NS + jitter_ns)
                    .samples,
            );
            samples.extend(
                pipeline
                    .on_report(&gyro, gyro_us as i64 * 1000 + OFFSET_NS + jitter_ns)
                    .samples,
            );
        }
        (pipeline, samples)
    }

    #[test]
    fn no_samples_before_first_fit() {
        let (pipeline, samples) = run(2);

        assert!(pipeline.fit().is_none());
        assert!(samples.is_empty());
    }

    #[test]
    fn recovers_after_pico_reboot() {
        let (mut pipeline, _) = run(5);
        let mut samples = Vec::new();

        // The Pico restarts its clock; reception continues on the phone clock.
        for step in 0..1000u64 {
            let accel_us = 1_000 + step * 5_000;
            let host_ns = 100_000_000_000 + (step * 5_000_000) as i64;
            let accel = InputReport::Accel {
                micro_g: [0, 0, 1_000_000],
                timestamp_us: accel_us,
            };
            let gyro = InputReport::Gyro {
                milli_deg_per_s: [0, 0, 0],
                timestamp_us: accel_us + 1_000,
            };
            samples.extend(pipeline.on_report(&accel, host_ns).samples);
            samples.extend(pipeline.on_report(&gyro, host_ns + 1_000_000).samples);
        }

        assert!(samples.len() > 300, "{} samples", samples.len());
        assert_eq!(pipeline.pairing_counters().rejected, 0);
    }

    #[test]
    fn mapped_times_strictly_increase() {
        let (_, samples) = run(10);

        assert!(samples.len() > 1000);
        assert!(samples.windows(2).all(|pair| pair[1].t_ns > pair[0].t_ns));
        let first = samples[0];
        assert!((first.acc[2] - 9.80665).abs() < 1e-9);
    }
}
