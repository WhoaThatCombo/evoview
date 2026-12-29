//! The weather: the game's own presets, one enum and one parser for all of
//! evoview (command line, environment, F5, the track editor, comparisons).
//!
//! The numbers are the game's, `system/weather/*.weatherdata` as its table
//! `system/weather_presets.table` lists them. What a frame capture of each shows
//! (wind strength and gusts, wetness, precipitation) is these and not the
//! older `gamemodeselectionweathertype_*` files.
//!
//! What the game makes of them (client exe 20261209, its sky renderer's
//! weather setter 0x1421fda20 and frame update 0x1421f4090):
//!
//!   cloud cover of the cloud pass = 1.2 x cloud_coverage, 0 .. 2.2
//!   dullness = 2.5 x gloominess, 0 .. 1: turns the air's haze up from 3 to
//!     15 and its blue to grey, takes the sun away, dims the clouds, and is
//!     what the grade's "by gloominess" curves are read at
//!   ground fog = the larger of fog and 0.25 x precipitation
//!
//! Evoview's own effects (drops, spray, wipers, puddles) go by its `rain`,
//! 0..1 with 0.65 the game's rain (rain.rs); `Preset::rain` is that number.

use std::sync::RwLock;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Weather {
    Clear,
    ScatteredClouds,
    BrokenClouds,
    Overcast,
    Damp,
    Drizzle,
    Rain,
    HeavyRain,
    Custom,
}

/// What one weather is made of (the game's WeatherData), and evoview's own
/// measure of its rain.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Preset {
    pub cloud_coverage: f32,
    pub fog: f32,
    pub gloominess: f32,
    pub precipitation: f32,
    /// how wet the track is when the session opens
    pub wetness: f32,
    pub ambient_c: f32,
    pub wind: f32,
    pub gust: f32,
    /// evoview's falling rain, 0..1 (rain.rs)
    pub rain: f32,
}

const fn p(cloud_coverage: f32, fog: f32, gloominess: f32, precipitation: f32, wetness: f32, ambient_c: f32, wind: f32, gust: f32, rain: f32) -> Preset {
    Preset { cloud_coverage, fog, gloominess, precipitation, wetness, ambient_c, wind, gust, rain }
}

impl Weather {
    pub const ALL: [Weather; 9] = [
        Weather::Clear, Weather::ScatteredClouds, Weather::BrokenClouds, Weather::Overcast, Weather::Damp,
        Weather::Drizzle, Weather::Rain, Weather::HeavyRain, Weather::Custom,
    ];

    /// The game's name (GameModeSelectionWeatherType_*).
    pub fn name(self) -> &'static str {
        match self {
            Weather::Clear => "CLEAR",
            Weather::ScatteredClouds => "SCATTERED_CLOUDS",
            Weather::BrokenClouds => "BROKEN_CLOUDS",
            Weather::Overcast => "OVERCAST",
            Weather::Damp => "DAMP",
            Weather::Drizzle => "DRIZZLE",
            Weather::Rain => "RAIN",
            Weather::HeavyRain => "HEAVY_RAIN",
            Weather::Custom => "CUSTOM",
        }
    }

    /// The game's names in any case, with '-', ' ' or nothing for the '_',
    /// and the first word alone ("scattered", "broken", "heavy").
    pub fn parse(s: &str) -> Option<Weather> {
        let key = |s: &str| s.chars().filter(|c| c.is_ascii_alphanumeric()).collect::<String>().to_ascii_uppercase();
        let k = key(s);
        if k.is_empty() {
            return None;
        }
        Self::ALL.into_iter().find(|w| key(w.name()) == k || w.name().contains('_') && w.name().split('_').next() == Some(k.as_str()))
    }

    pub fn preset(self) -> Preset {
        match self {
            Weather::Clear => p(0.0, 0.0, 0.0, 0.0, 0.0, 29.689, 0.2, 0.1, 0.0),
            Weather::ScatteredClouds => p(0.25, 0.0, 0.0, 0.0, 0.0, 28.035, 0.2, 0.1, 0.0),
            Weather::BrokenClouds => p(0.5, 0.0, 0.0, 0.0, 0.0, 26.91, 0.25, 0.1, 0.0),
            Weather::Overcast => p(0.8, 0.01, 0.3, 0.0, 0.0, 25.2, 0.4, 0.3, 0.0),
            Weather::Damp => p(0.51, 0.0, 0.0, 0.0, 0.7, 26.864, 0.3, 0.2, 0.0),
            Weather::Drizzle => p(0.86, 0.2, 0.75, 0.1, 0.1, 22.465, 0.8, 0.5, 0.3),
            Weather::Rain => p(1.0, 0.1, 0.9, 0.35, 0.3, 20.702, 0.8, 0.6, 0.65),
            Weather::HeavyRain => p(1.0, 0.34, 1.0, 0.7, 0.7, 14.803, 1.0, 1.0, 1.0),
            Weather::Custom => p(0.0, 0.05, 0.0, 0.0, 0.0, 23.381, 0.0, 0.0, 0.0),
        }
    }
}

impl Preset {
    fn mix(&self, b: &Preset, t: f32) -> Preset {
        let m = |x: f32, y: f32| x + (y - x) * t;
        Preset {
            cloud_coverage: m(self.cloud_coverage, b.cloud_coverage),
            fog: m(self.fog, b.fog),
            gloominess: m(self.gloominess, b.gloominess),
            precipitation: m(self.precipitation, b.precipitation),
            wetness: m(self.wetness, b.wetness),
            ambient_c: m(self.ambient_c, b.ambient_c),
            wind: m(self.wind, b.wind),
            gust: m(self.gust, b.gust),
            rain: m(self.rain, b.rain),
        }
    }

    /// The weather that goes with an amount of rain (EVOVIEW_RAIN, F5):
    /// the game's presets with rain, and what lies between them.
    pub fn of_rain(rain: f32) -> Preset {
        let steps = [Weather::Clear, Weather::Drizzle, Weather::Rain, Weather::HeavyRain].map(Weather::preset);
        let r = rain.clamp(0.0, 1.0);
        let i = steps.iter().rposition(|s| s.rain <= r).unwrap_or(0).min(steps.len() - 2);
        steps[i].mix(&steps[i + 1], (r - steps[i].rain) / (steps[i + 1].rain - steps[i].rain))
    }

    /// The cloud pass's coverage (0x1421fcca0).
    pub fn cover(&self) -> f32 {
        (1.2 * self.cloud_coverage).clamp(0.0, 2.2)
    }

    /// 0 a fair day .. 1 a dull one (see the module's text).
    pub fn dull(&self) -> f32 {
        (2.5 * self.gloominess).clamp(0.0, 1.0)
    }

    /// The fog that lies on the ground, the density of the game's second
    /// fog layer.
    pub fn ground_fog(&self) -> f32 {
        self.fog.max(0.25 * self.precipitation)
    }

    /// How much of the sun is left for the ground (sunShadowingFactor, 1 for
    /// every weather up to DAMP and 0 from OVERCAST on in its frames).
    /// ⚠ Between dullness 0 and 0.75 no preset lies: a straight line to 0.5.
    pub fn sun(&self) -> f32 {
        (1.0 - 2.0 * self.dull()).clamp(0.0, 1.0)
    }
}

static CHOSEN: RwLock<Option<Option<Weather>>> = RwLock::new(None);

/// The weather asked for: `--weather NAME`, EVOVIEW_WEATHER, or
/// EVOVIEW_REF_WEATHER (the comparisons with the game's pictures).
pub fn chosen() -> Option<Weather> {
    if let Some(w) = *CHOSEN.read().unwrap() {
        return w;
    }
    let args: Vec<String> = std::env::args().collect();
    let name = args.iter().position(|a| a == "--weather").and_then(|i| args.get(i + 1).cloned())
        .or_else(|| ["EVOVIEW_WEATHER", "EVOVIEW_REF_WEATHER"].iter().find_map(|k| crate::envc::var(k).ok()));
    let w = name.and_then(|n| {
        let w = Weather::parse(&n);
        if w.is_none() {
            println!("weather {n}: not one of {}", Weather::ALL.map(Weather::name).join(", "));
        }
        w
    });
    set(w);
    w
}

/// The rain a session opens with: the chosen weather's; without one
/// EVOVIEW_RAIN's. (One place, for the drops, the tyres and the setup.)
pub fn rain_at_start() -> f32 {
    let env = || crate::envc::var("EVOVIEW_RAIN").ok().and_then(|v| v.parse::<f32>().ok()).filter(|v| v.is_finite());
    chosen().map(|w| w.preset().rain).or_else(env).unwrap_or(0.0).clamp(0.0, 1.0)
}

/// Choose a weather (None: it goes by the rain alone).
pub fn set(w: Option<Weather>) {
    *CHOSEN.write().unwrap() = Some(w);
}

/// The weather now: the chosen one as long as its rain falls; once F5 or the
/// editor has changed the rain, the weather that goes with that.
pub fn now() -> Preset {
    let r = crate::rain::rain();
    match chosen().map(Weather::preset) {
        Some(p) if (p.rain - r).abs() < 0.01 => p,
        _ => Preset::of_rain(r),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_go_both_ways() {
        for w in Weather::ALL {
            assert_eq!(Weather::parse(w.name()), Some(w));
            assert_eq!(Weather::parse(&w.name().to_lowercase().replace('_', "-")), Some(w));
        }
        assert_eq!(Weather::parse("scattered"), Some(Weather::ScatteredClouds));
        assert_eq!(Weather::parse("heavy rain"), Some(Weather::HeavyRain));
        assert_eq!(Weather::parse("rain"), Some(Weather::Rain));
        assert_eq!(Weather::parse("snow"), None);
        assert_eq!(Weather::parse(""), None);
    }

    /// The rain alone gives the game's presets at their own amounts, and
    /// nothing jumps between them.
    #[test]
    fn rain_alone_picks_the_presets() {
        for w in [Weather::Clear, Weather::Drizzle, Weather::Rain, Weather::HeavyRain] {
            let (a, b) = (Preset::of_rain(w.preset().rain), w.preset());
            assert!((a.cloud_coverage - b.cloud_coverage).abs() < 1e-5 && (a.fog - b.fog).abs() < 1e-5, "{w:?}: {a:?}");
        }
        let mut last = Preset::of_rain(0.0);
        for i in 1..=100 {
            let n = Preset::of_rain(i as f32 * 0.01);
            assert!((n.cover() - last.cover()).abs() < 0.05 && (n.dull() - last.dull()).abs() < 0.08);
            last = n;
        }
    }

    /// The game's own frames: sunShadowingFactor, and the cover the clouds of
    /// its pictures were found at.
    #[test]
    fn what_the_game_makes_of_them() {
        let of = |w: Weather| (w.preset().cover(), w.preset().dull(), w.preset().sun(), w.preset().ground_fog());
        assert_eq!(of(Weather::Clear), (0.0, 0.0, 1.0, 0.0));
        let near = |a: (f32, f32, f32, f32), b: (f32, f32, f32, f32)| {
            assert!((a.0 - b.0).abs() + (a.1 - b.1).abs() + (a.2 - b.2).abs() + (a.3 - b.3).abs() < 1e-4, "{a:?} for {b:?}")
        };
        near(of(Weather::ScatteredClouds), (0.3, 0.0, 1.0, 0.0));
        near(of(Weather::Overcast), (0.96, 0.75, 0.0, 0.01));
        near(of(Weather::Damp), (0.612, 0.0, 1.0, 0.0));
        near(of(Weather::HeavyRain), (1.2, 1.0, 0.0, 0.34));
    }
}
