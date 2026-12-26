//! What an aircraft ran into, how hard, and what it lost
//! ([#60](https://github.com/MatthewK84/MJKPhysics/issues/60)): one entry for each blow, Eqs. (CRA-1)
//! and (CRA-2).

use std::fmt;

use mjk_math::{StateHash, StateHasher, Vec3, World};

/// How long a blow lasts, s: what the two do to each other in this time after they meet counts as
/// one.
pub const BLOW_S: f64 = 0.05;

/// The slowest approach that counts as a blow, m/s.
pub const LEAST_BLOW_M_S: f64 = 0.2;

/// The most entries kept.
pub const MAX_CRASHES: usize = 128;

/// What happened.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CrashKind {
    /// A part of the frame hit something.
    Impact,
    /// A turning propeller hit something.
    Strike,
    /// A part came off.
    Loss,
}

impl CrashKind {
    /// As written in a log.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Impact => "impact",
            Self::Strike => "strike",
            Self::Loss => "loss",
        }
    }
}

/// One blow, or one loss.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Blow {
    time_s: f64,
    kind: CrashKind,
    part: usize,
    /// What it hit; none for a loss.
    against: Option<usize>,
    impulse_n_s: Vec3<World>,
    energy_j: f64,
}

/// An entry of the log, with its names.
#[derive(Clone, Debug, PartialEq)]
pub struct Crash {
    /// When it began, s.
    pub time_s: f64,
    /// What happened.
    pub kind: CrashKind,
    /// The part of the aircraft.
    pub part: String,
    /// What it hit; none for a loss.
    pub against: Option<String>,
    /// The impulse on the aircraft, N·s; for a loss, the one its mount could not give, or that of the
    /// blades.
    pub impulse_n_s: f64,
    /// The energy the aircraft lost, J; for a loss, what broke the part off.
    pub energy_j: f64,
}

impl fmt::Display for Crash {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let what = match (&self.against, self.kind) {
            (Some(other), CrashKind::Strike) => format!("{} struck {other}", self.part),
            (Some(other), _) => format!("{} hit {other}", self.part),
            (None, _) => format!("{} came off", self.part),
        };
        write!(
            f,
            "{:.3} s: {what}: {:.3} N·s, {:.3} J",
            self.time_s, self.impulse_n_s, self.energy_j
        )
    }
}

/// What a part does to something in one step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Push {
    /// The number of the part.
    pub part: usize,
    /// The number of what it hits.
    pub against: usize,
    /// The impulse on the aircraft, N·s.
    pub impulse_n_s: Vec3<World>,
    /// The energy it takes, J.
    pub energy_j: f64,
}

/// The crashes of one flight, in order.
#[derive(Clone, Debug, PartialEq)]
pub struct CrashLog {
    /// The aircraft's parts.
    parts: Vec<String>,
    /// What stands around it.
    others: Vec<String>,
    blows: Vec<Blow>,
    /// The entries there was no room for.
    dropped: u32,
}

impl CrashLog {
    /// An empty log of an aircraft of `parts` among `others`.
    #[must_use]
    pub fn new(parts: Vec<String>, others: Vec<String>) -> Self {
        Self {
            parts,
            others,
            blows: Vec::with_capacity(MAX_CRASHES),
            dropped: 0,
        }
    }

    fn add(&mut self, blow: Blow) {
        if self.blows.len() < MAX_CRASHES {
            self.blows.push(blow);
        } else {
            self.dropped = self.dropped.saturating_add(1);
        }
    }

    /// Adds `push` at `time_s` to the blow that lasts, or begins one if the two meet at
    /// `approach_m_s` and that is fast enough.
    pub fn note(&mut self, time_s: f64, push: &Push, kind: CrashKind, approach_m_s: f64) {
        let lasts = |blow: &&mut Blow| {
            let is_same = blow.part == push.part && blow.against == Some(push.against);
            is_same && (time_s - blow.time_s).total_cmp(&BLOW_S).is_lt()
        };
        if let Some(blow) = self.blows.iter_mut().rev().find(lasts) {
            blow.impulse_n_s += push.impulse_n_s;
            blow.energy_j += push.energy_j;
            if kind == CrashKind::Strike {
                blow.kind = kind;
            }
        } else if approach_m_s.total_cmp(&LEAST_BLOW_M_S).is_ge() {
            self.add(Blow {
                time_s,
                kind,
                part: push.part,
                against: Some(push.against),
                impulse_n_s: push.impulse_n_s,
                energy_j: push.energy_j,
            });
        }
    }

    /// Notes that `part` came off at `time_s`, through this impulse and energy.
    pub fn lose(&mut self, time_s: f64, part: usize, (impulse_n_s, energy_j): (Vec3<World>, f64)) {
        self.add(Blow {
            time_s,
            kind: CrashKind::Loss,
            part,
            against: None,
            impulse_n_s,
            energy_j,
        });
    }

    /// The entries there was no room for.
    #[must_use]
    pub const fn dropped(&self) -> u32 {
        self.dropped
    }

    /// The crashes so far, with their names.
    #[must_use]
    pub fn crashes(&self) -> Vec<Crash> {
        let named = |names: &[String], number: usize| {
            let name = names.get(number);
            name.cloned().unwrap_or_default()
        };
        let entries = self.blows.iter().map(|blow| Crash {
            time_s: blow.time_s,
            kind: blow.kind,
            part: named(&self.parts, blow.part),
            against: blow.against.map(|other| named(&self.others, other)),
            impulse_n_s: blow.impulse_n_s.norm(),
            energy_j: blow.energy_j,
        });
        entries.collect()
    }
}

impl StateHash for CrashLog {
    fn hash_state(&self, hasher: &mut StateHasher) {
        for blow in &self.blows {
            blow.time_s.hash_state(hasher);
            blow.impulse_n_s.hash_state(hasher);
            blow.energy_j.hash_state(hasher);
        }
    }
}
