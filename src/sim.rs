//!  Simulating turning a scenario into clean data plus a noisy radar stream.
use rand::SeedableRng;
use rand_chacha::ChaCha8Rng;
use rand_distr::{Distribution, Normal};

use crate::messages::{Message, Micros, RadarFrame, RadarTarget, TruthFrame, TruthTarget};
use crate::scenario::{Scenario, State};

#[derive(Debug, Clone)]
pub struct RadarConfig {
    pub period_us: Micros,
    pub pos_noise_std: f64,
    pub speed_noise_std: f64,
    pub max_range: f64,
    pub half_fov_deg: f64,
    pub max_targets: usize,
}

impl Default for RadarConfig {
    fn default() -> Self {
        Self {
            period_us: 100_000,
            pos_noise_std: 0.05,
            speed_noise_std: 0.05,
            max_range: 6.0,
            half_fov_deg: 60.0,
            max_targets: 3,
        }
    }
}

impl RadarConfig {
    pub fn in_view(&self, x: f64, y: f64) -> bool {
        let range = x.hypot(y);
        let bearing_deg = x.atan2(y).to_degrees();
        range <= self.max_range && bearing_deg.abs() <= self.half_fov_deg
    }
}

#[derive(Debug, Clone)]
pub struct SimConfig {
    pub seed: u64,
    pub truth_period_us: Micros,
    pub radar: RadarConfig,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            seed: 1,
            truth_period_us: 20_000,
            radar: RadarConfig::default(),
        }
    }
}

pub fn radial_speed(s: &State) -> f64 {
    let range = s.x.hypot(s.y);
    if range < 1e-9 {
        return 0.0;
    }
    (s.x * s.vx + s.y * s.vy) / range
}

fn ticks(period_us: Micros, duration_s: f64) -> impl Iterator<Item = Micros> {
    let end_us = (duration_s * 1e6).round() as Micros;
    (0..).map(move |k| k * period_us).take_while(move |t| *t <= end_us)
}

fn seconds(t_us: Micros) -> f64 {
    t_us as f64 / 1e6
}

pub fn run(scenario: &Scenario, cfg: &SimConfig) -> Vec<Message> {
    let mut messages = Vec::new();

    for t_us in ticks(cfg.truth_period_us, scenario.duration) {
        let targets = scenario
            .paths
            .iter()
            .filter_map(|p| {
                p.state_at(seconds(t_us)).map(|s| TruthTarget {
                    id: p.id,
                    x: s.x,
                    y: s.y,
                    vx: s.vx,
                    vy: s.vy,
                })
            })
            .collect();
        messages.push(Message::Truth(TruthFrame { t_us, targets }));
    }

    let mut rng = ChaCha8Rng::seed_from_u64(cfg.seed);
    rng.set_stream(1);
    let radar = &cfg.radar;
    let pos_noise = Normal::new(0.0, radar.pos_noise_std).expect("pos_noise_std must be >= 0");
    let speed_noise =
        Normal::new(0.0, radar.speed_noise_std).expect("speed_noise_std must be >= 0");

    for t_us in ticks(radar.period_us, scenario.duration) {
        let mut targets = Vec::new();
        for path in &scenario.paths {
            let Some(s) = path.state_at(seconds(t_us)) else {
                continue; 
            };
            if !radar.in_view(s.x, s.y) {
                continue;
            }
            targets.push(RadarTarget {
                x: s.x + pos_noise.sample(&mut rng),
                y: s.y + pos_noise.sample(&mut rng),
                speed: radial_speed(&s) + speed_noise.sample(&mut rng),
            });
        }
        targets.truncate(radar.max_targets);
        messages.push(Message::Radar(RadarFrame { t_us, targets }));
    }

    messages.sort_by_key(|m| (m.t_us(), m.topic_order()));
    messages
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::recording::to_jsonl;
    use crate::scenario::by_name;

    fn cfg(seed: u64) -> SimConfig {
        SimConfig {
            seed,
            ..SimConfig::default()
        }
    }

    #[test]
    fn same_seed_gives_identical_bytes() {
        let scenario = by_name("stop-and-stand").unwrap();
        let a = to_jsonl(&run(&scenario, &cfg(7)));
        let b = to_jsonl(&run(&scenario, &cfg(7)));
        assert_eq!(a, b);
    }

    #[test]
    fn zero_noise_radar_reports_the_truth() {
        let mut c = cfg(1);
        c.radar.pos_noise_std = 0.0;
        c.radar.speed_noise_std = 0.0;
        let msgs = run(&by_name("walk-to-door").unwrap(), &c);
        // At t = 1 s the person is at (0.4, 4.5).
        let frame = msgs
            .iter()
            .find_map(|m| match m {
                Message::Radar(f) if f.t_us == 1_000_000 => Some(f),
                _ => None,
            })
            .unwrap();
        assert_eq!(frame.targets.len(), 1);
        assert!((frame.targets[0].x - 0.4).abs() < 1e-12);
        assert!((frame.targets[0].y - 4.5).abs() < 1e-12);
        assert!(frame.targets[0].speed < 0.0, "approaching should be negative");
    }

    #[test]
    fn field_of_view_and_range_limits() {
        let r = RadarConfig::default();
        assert!(r.in_view(0.0, 3.0)); // straight ahead
        assert!(!r.in_view(0.0, 6.5)); // too far
        assert!(!r.in_view(5.0, 1.0)); // too far off to the side 
        assert!(!r.in_view(0.0, -1.0)); // behind the sensor
    }

    #[test]
    fn walking_past_enters_and_leaves_the_view() {
        let msgs = run(&by_name("walk-past").unwrap(), &cfg(1));
        let counts: Vec<usize> = msgs
            .iter()
            .filter_map(|m| match m {
                Message::Radar(f) => Some(f.targets.len()),
                _ => None,
            })
            .collect();
        assert_eq!(counts.first(), Some(&0));
        assert_eq!(counts.last(), Some(&0));
        assert!(counts.contains(&1));
    }

    #[test]
    fn sideways_motion_has_no_radial_speed() {
        let s = State { x: 0.0, y: 3.0, vx: 1.3, vy: 0.0 };
        assert_eq!(radial_speed(&s), 0.0);
    }
}
