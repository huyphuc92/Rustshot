//! Which microphone to record, and following it as devices come and go.
//!
//! With no microphone chosen (`rec_mic_device = ""`, "Auto") a microphone
//! the user attached wins over the one built into the PC; with one chosen,
//! that one is used while it is connected and the automatic choice stands in
//! while it is not. The decisions are here, without any system call; the
//! Windows back end lists the devices and opens the streams
//! (`win/wasapi.rs`). Linux and macOS leave the default to the sound server.
#![cfg_attr(not(windows), allow(dead_code))] // unit-tested everywhere, used on Windows

use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Mutex, PoisonError};

/// How surely a microphone is one the user attached to be heard with; the
/// automatic choice takes the highest.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Class {
    /// Built in, virtual (a "cable"), a line input, or unknown: only used
    /// as the system's default.
    Other,
    /// A webcam's, or a Bluetooth headset's (opening it drops the headset
    /// to call quality): better than the built-in one, but a microphone on
    /// a cable is preferred.
    Side,
    /// Plugged into a sound jack. Below USB: a PC that cannot sense its
    /// jacks reports them as connected with nothing in them.
    Jack,
    /// A USB microphone or headset.
    Usb,
}

/// An active microphone.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Mic {
    pub id: String,
    pub name: String,
    pub class: Class,
}

/// The class of a microphone on `bus` (the device enumerator's name: `USB`,
/// `HDAUDIO`, `BTHENUM`, ...); `jack`: it is on a socket (not integrated);
/// `voice`: a microphone or headset, not a line input.
pub fn classify(bus: &str, jack: bool, voice: bool, name: &str) -> Class {
    let (bus, name) = (bus.to_ascii_uppercase(), name.to_lowercase());
    if bus.starts_with("BTH") {
        Class::Side
    } else if bus.starts_with("USB") {
        // "Microphone (HD Pro Webcam C920)", "Microphone (USB Camera)".
        if name.contains("webcam") || name.contains("camera") { Class::Side } else { Class::Usb }
    } else if jack && voice {
        Class::Jack
    } else {
        Class::Other
    }
}

/// The best of `mics` with none in use: the highest class, the system's
/// `default` among equals.
fn best<'a>(mics: &'a [Mic], default: Option<&str>) -> Option<&'a Mic> {
    let top = mics.iter().map(|m| m.class).max()?;
    let mut of_top = mics.iter().filter(|m| m.class == top);
    of_top.clone().find(|m| Some(m.id.as_str()) == default).or_else(|| of_top.next())
}

/// Follows the microphone to record through changes of the device list.
pub struct Follower {
    /// The chosen microphone's id ("" = automatic).
    want: String,
    /// The ids at the last [`Follower::choose`] (`None` before the first).
    seen: Option<Vec<String>>,
}

impl Follower {
    pub fn new(want: &str) -> Follower {
        Follower { want: want.to_owned(), seen: None }
    }

    /// The microphone to record now, out of the active `mics`, while `cur`
    /// is being recorded. Automatic: one just plugged in is taken at once,
    /// an attached one in use is kept, else the best there is.
    pub fn choose<'a>(&mut self, mics: &'a [Mic], default: Option<&str>, cur: Option<&str>) -> Option<&'a Mic> {
        let seen = self.seen.replace(mics.iter().map(|m| m.id.clone()).collect());
        if let Some(m) = mics.iter().find(|m| m.id == self.want) {
            return Some(m);
        }
        let new = |m: &&Mic| seen.as_ref().is_some_and(|s| !s.contains(&m.id));
        if let Some(m) = mics.iter().filter(|m| m.class >= Class::Jack).find(new) {
            return Some(m);
        }
        let cur = mics.iter().find(|m| Some(m.id.as_str()) == cur && m.class >= Class::Jack);
        cur.or_else(|| best(mics, default))
    }
}

/// What the capture thread tells the UI: the microphone in use, and that
/// the list of devices changed.
#[derive(Debug, Default)]
pub struct MicNow {
    name: Mutex<String>,
    /// Counts changes of the microphone in use / of the device list.
    switched: AtomicU32,
    listed: AtomicU32,
}

impl MicNow {
    /// The microphone in use is now `name` ("" = none is connected);
    /// nothing when it was already (the same one opened again).
    pub fn set(&self, name: &str) {
        let mut cur = self.name.lock().unwrap_or_else(PoisonError::into_inner);
        if *cur != name {
            name.clone_into(&mut cur);
            self.switched.fetch_add(1, Ordering::SeqCst);
        }
    }

    /// Its name ("" = none, or not known).
    pub fn name(&self) -> String {
        self.name.lock().unwrap_or_else(PoisonError::into_inner).clone()
    }

    /// Changes whenever the microphone in use did (0 before).
    pub fn switched(&self) -> u32 {
        self.switched.load(Ordering::SeqCst)
    }

    /// Microphones came or went.
    pub fn list_changed(&self) {
        self.listed.fetch_add(1, Ordering::SeqCst);
    }

    /// Changes whenever [`MicNow::list_changed`] was called.
    pub fn listed(&self) -> u32 {
        self.listed.load(Ordering::SeqCst)
    }
}

/// Convert one packet from `from` to `to` (rate, channels): a stream that
/// took over from another keeps to the format the mixer was told. One
/// channel goes to all, extra ones are dropped; the rate linearly.
pub fn adapt(data: &[f32], from: (u32, u16), to: (u32, u16)) -> Vec<f32> {
    let (fc, tc) = (usize::from(from.1.max(1)), usize::from(to.1.max(1)));
    let n = data.len() / fc;
    if n == 0 {
        return Vec::new();
    }
    let at = |i: usize, c: usize| data[i.min(n - 1) * fc + if fc == 1 { 0 } else { c.min(fc - 1) }];
    let frames = (n as u64 * u64::from(to.0) / u64::from(from.0.max(1))) as usize;
    let step = f64::from(from.0) / f64::from(to.0.max(1));
    let mut out = Vec::with_capacity(frames * tc);
    for k in 0..frames {
        let p = k as f64 * step;
        let (i, f) = (p as usize, p.fract() as f32);
        out.extend((0..tc).map(|c| at(i, c) + (at(i + 1, c) - at(i, c)) * f));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mic(id: &str, class: Class) -> Mic {
        Mic { id: id.into(), name: id.to_uppercase(), class }
    }

    fn id(m: Option<&Mic>) -> Option<&str> {
        m.map(|m| m.id.as_str())
    }

    #[test]
    fn classes_by_bus_and_socket() {
        assert_eq!(classify("USB", false, true, "Microphone (Yeti Stereo Microphone)"), Class::Usb);
        assert_eq!(classify("usb", false, false, "Digital Audio Interface"), Class::Usb);
        assert_eq!(classify("USB", false, true, "Microphone (HD Pro Webcam C920)"), Class::Side);
        assert_eq!(classify("BTHHFENUM", false, true, "Headset (WH-1000XM4)"), Class::Side);
        assert_eq!(classify("HDAUDIO", true, true, "Microphone (Realtek Audio)"), Class::Jack);
        assert_eq!(classify("HDAUDIO", true, false, "Line In (Realtek Audio)"), Class::Other);
        assert_eq!(classify("INTELAUDIO", false, true, "Microphone Array"), Class::Other);
        assert_eq!(classify("ROOT", false, true, "CABLE Output (VB-Audio)"), Class::Other);
    }

    #[test]
    fn starts_with_an_attached_microphone_else_the_default() {
        let (built, cam, jack, usb) =
            (mic("built", Class::Other), mic("cam", Class::Side), mic("jack", Class::Jack), mic("usb", Class::Usb));
        let first = |mics: &[Mic], def| id(Follower::new("").choose(mics, def, None)).map(str::to_owned);
        let all = [built.clone(), cam.clone(), jack.clone(), usb.clone()];
        assert_eq!(first(&all, Some("built")).as_deref(), Some("usb"));
        assert_eq!(first(&all[..3], Some("built")).as_deref(), Some("jack"));
        assert_eq!(first(&all[..2], Some("built")).as_deref(), Some("cam"));
        assert_eq!(first(&all[..1], Some("built")).as_deref(), Some("built"));
        assert_eq!(first(&all[..1], None).as_deref(), Some("built"), "no default set");
        assert_eq!(first(&[], None), None);
        // Among equals the system's default, else the first.
        let two = [mic("a", Class::Usb), mic("b", Class::Usb), mic("c", Class::Other)];
        assert_eq!(first(&two, Some("b")).as_deref(), Some("b"));
        assert_eq!(first(&two, Some("c")).as_deref(), Some("a"));
        let plain = [mic("x", Class::Other), mic("y", Class::Other)];
        assert_eq!(first(&plain, Some("y")).as_deref(), Some("y"));
    }

    #[test]
    fn plugging_in_switches_and_unplugging_goes_back() {
        let (built, usb, jack) = (mic("built", Class::Other), mic("usb", Class::Usb), mic("jack", Class::Jack));
        let mut f = Follower::new("");
        let alone = [built.clone()];
        assert_eq!(id(f.choose(&alone, Some("built"), None)), Some("built"));
        let two = [built.clone(), usb.clone()];
        assert_eq!(id(f.choose(&two, Some("built"), Some("built"))), Some("usb"));
        // The newest wins, also over a higher class; nothing new: it stays.
        let three = [built.clone(), usb.clone(), jack.clone()];
        assert_eq!(id(f.choose(&three, Some("built"), Some("usb"))), Some("jack"));
        assert_eq!(id(f.choose(&three, Some("usb"), Some("jack"))), Some("jack"), "only the default changed");
        assert_eq!(id(f.choose(&two, Some("built"), Some("jack"))), Some("usb"));
        assert_eq!(id(f.choose(&alone, Some("built"), Some("usb"))), Some("built"));
        assert_eq!(id(f.choose(&[], None, Some("built"))), None);
        assert_eq!(id(f.choose(&two, Some("built"), None)), Some("usb"), "back again");
    }

    #[test]
    fn the_built_in_one_follows_the_systems_default_and_side_ones_do_not_take_over() {
        let (a, b, cam, usb) = (mic("a", Class::Other), mic("b", Class::Other), mic("cam", Class::Side), mic("usb", Class::Usb));
        let mut f = Follower::new("");
        let ab = [a.clone(), b.clone()];
        assert_eq!(id(f.choose(&ab, Some("a"), None)), Some("a"));
        assert_eq!(id(f.choose(&ab, Some("b"), Some("a"))), Some("b"));
        let mut f = Follower::new("");
        assert_eq!(id(f.choose(&[a.clone(), usb.clone()], Some("a"), None)), Some("usb"));
        assert_eq!(id(f.choose(&[a, usb, cam], Some("cam"), Some("usb"))), Some("usb"));
    }

    #[test]
    fn a_chosen_microphone_is_kept_while_connected() {
        let (built, usb, own) = (mic("built", Class::Other), mic("usb", Class::Usb), mic("own", Class::Other));
        let mut f = Follower::new("own");
        assert_eq!(id(f.choose(&[built.clone(), own.clone()], Some("built"), None)), Some("own"));
        let all = [built.clone(), own.clone(), usb.clone()];
        assert_eq!(id(f.choose(&all, Some("usb"), Some("own"))), Some("own"), "another plugged in");
        assert_eq!(id(f.choose(&[built.clone(), usb.clone()], Some("built"), Some("own"))), Some("usb"), "unplugged");
        assert_eq!(id(f.choose(&all, Some("built"), Some("usb"))), Some("own"), "and back");
    }

    #[test]
    fn packets_take_the_announced_format() {
        assert_eq!(adapt(&[0.1, 0.2], (48_000, 1), (48_000, 2)), vec![0.1, 0.1, 0.2, 0.2]);
        assert_eq!(adapt(&[0.1, 0.2, 0.3, 0.4], (48_000, 2), (48_000, 1)), vec![0.1, 0.3]);
        let up = adapt(&[0.0, 1.0], (24_000, 1), (48_000, 1));
        assert_eq!(up, vec![0.0, 0.5, 1.0, 1.0]);
        assert_eq!(adapt(&vec![0.5; 882], (44_100, 2), (48_000, 2)).len(), 960);
        assert!(adapt(&[], (44_100, 2), (48_000, 2)).is_empty());
    }

    #[test]
    fn the_ui_sees_changes() {
        let n = MicNow::default();
        assert_eq!((n.name().as_str(), n.switched(), n.listed()), ("", 0, 0));
        n.set("Yeti");
        n.set("Yeti");
        n.list_changed();
        assert_eq!((n.name().as_str(), n.switched(), n.listed()), ("Yeti", 1, 1));
    }
}
