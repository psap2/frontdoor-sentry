/// declaring the shapes of the data for what a message will look like 

use serde::{Deserialize, Serialize};

pub type Micros = u64;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TruthTarget {
    pub id: u32,
    pub x: f64,
    pub y: f64,
    pub vx: f64,
    pub vy: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TruthFrame {
    pub t_us: Micros,
    pub targets: Vec<TruthTarget>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RadarTarget {
    pub x: f64,
    pub y: f64,
    pub speed: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RadarFrame {
    pub t_us: Micros,
    pub targets: Vec<RadarTarget>,
}

/// `{"topic":"raw.radar","t_us":100000,"targets":[...]}`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "topic")]
pub enum Message {
    #[serde(rename = "truth")]
    Truth(TruthFrame),
    #[serde(rename = "raw.radar")]
    Radar(RadarFrame),
}

impl Message {
    pub fn t_us(&self) -> Micros {
        match self {
            Message::Truth(f) => f.t_us,
            Message::Radar(f) => f.t_us,
        }
    }

    /// tie-break
    pub fn topic_order(&self) -> u8 {
        match self {
            Message::Truth(_) => 0,
            Message::Radar(_) => 1,
        }
    }
}
