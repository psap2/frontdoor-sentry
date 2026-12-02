//! scripted paths that simulate people walking

#[derive(Debug, Clone, Copy)]
pub struct Waypoint {
    pub t: f64,
    pub x: f64,
    pub y: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct State {
    pub x: f64,
    pub y: f64,
    pub vx: f64,
    pub vy: f64,
}

#[derive(Debug, Clone)]
pub struct Path {
    pub id: u32,
    pub waypoints: Vec<Waypoint>,
}

impl Path {
    pub fn state_at(&self, t: f64) -> Option<State> {
        let first = self.waypoints.first()?;
        let last = self.waypoints.last()?;
        if t < first.t || t > last.t {
            return None;
        }
        for pair in self.waypoints.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            if t <= b.t {
                let leg_seconds = b.t - a.t;
                let vx = (b.x - a.x) / leg_seconds;
                let vy = (b.y - a.y) / leg_seconds;
                let since_a = t - a.t;
                return Some(State {
                    x: a.x + vx * since_a,
                    y: a.y + vy * since_a,
                    vx,
                    vy,
                });
            }
        }
        None
    }
}

#[derive(Debug, Clone)]
pub struct Scenario {
    pub name: &'static str,
    pub duration: f64,
    pub paths: Vec<Path>,
}

/// testing scenarios
pub const NAMES: [&str; 4] = ["walk-to-door", "walk-past", "stop-and-stand", "run-to-door"];

fn wp(t: f64, x: f64, y: f64) -> Waypoint {
    Waypoint { t, x, y }
}

pub fn by_name(name: &str) -> Option<Scenario> {
    match name {
        "walk-to-door" => Some(Scenario {
            name: "walk-to-door",
            duration: 6.0,
            paths: vec![Path {
                id: 1,
                waypoints: vec![wp(0.0, 0.5, 5.5), wp(5.0, 0.0, 0.5)],
            }],
        }),
        "walk-past" => Some(Scenario {
            name: "walk-past",
            duration: 9.0,
            paths: vec![Path {
                id: 1,
                waypoints: vec![wp(0.0, -6.0, 3.0), wp(9.0, 6.0, 3.0)],
            }],
        }),
        "stop-and-stand" => Some(Scenario {
            name: "stop-and-stand",
            duration: 9.0,
            paths: vec![Path {
                id: 1,
                waypoints: vec![
                    wp(0.0, 1.0, 5.5),
                    wp(3.0, 0.5, 2.5),
                    wp(6.0, 0.5, 2.5),
                    wp(8.0, 0.0, 0.5),
                ],
            }],
        }),
        "run-to-door" => Some(Scenario {
            name: "run-to-door",
            duration: 2.7,
            paths: vec![Path {
                id: 1,
                waypoints: vec![wp(0.0, 0.5, 5.5), wp(1.7, 0.0, 0.5)],
            }],
        }),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn straight() -> Path {
        Path {
            id: 1,
            waypoints: vec![wp(0.0, 0.0, 4.0), wp(2.0, 0.0, 2.0)],
        }
    }

    #[test]
    fn halfway_along_a_leg() {
        let s = straight().state_at(1.0).unwrap();
        assert_eq!((s.x, s.y, s.vx, s.vy), (0.0, 3.0, 0.0, -1.0));
    }

    #[test]
    fn absent_before_and_after_the_path() {
        assert!(straight().state_at(-0.1).is_none());
        assert!(straight().state_at(2.1).is_none());
        assert!(straight().state_at(2.0).is_some());
    }

    #[test]
    fn standing_still_has_zero_velocity() {
        let s = by_name("stop-and-stand").unwrap().paths[0]
            .state_at(4.5)
            .unwrap();
        assert_eq!((s.x, s.y, s.vx, s.vy), (0.5, 2.5, 0.0, 0.0));
    }

    #[test]
    fn every_listed_name_resolves() {
        for name in NAMES {
            assert_eq!(by_name(name).unwrap().name, name);
        }
        assert!(by_name("nope").is_none());
    }
}
