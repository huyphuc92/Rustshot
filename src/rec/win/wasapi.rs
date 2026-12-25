//! Sound through WASAPI (shared mode): loopback of the default render
//! endpoint (system sound) and capture endpoints (microphones).
//!
//! Each stream asks for 48 kHz stereo f32 and lets the audio engine convert
//! (`AUTOCONVERTPCM`, including the down-mix of a multichannel device). If
//! the device refuses, the stream runs at its mix format instead: any rate
//! (the mixer resamples), and more than two channels are down-mixed here
//! ([`downmix_matrix`], ITU-R BS.775 style).
//!
//! Each stream runs on its own thread, polling the capture client every
//! 10 ms. Packets go into a ring holding at most one second, each with the
//! instant its first frame was captured (from the packet's QPC position);
//! when the reader falls behind, the oldest packets are dropped. A read
//! hands out the contiguous run of packets from the oldest on and stops at
//! a discontinuity (one the device reports, or packets dropped from the
//! ring), so the mixer can place what follows by its own timestamp.
//! Loopback delivers no packets while nothing plays: the mixer treats the
//! gap as silence.
//!
//! The thread also looks at the device list every [`LOOK`]: the microphone
//! is the one [`Follower`] chooses (one just plugged in takes over, another
//! stands in for one unplugged), and the loopback follows the default
//! output, which Windows moves to a headset when it is plugged in. The
//! format told to the mixer stays that of the first stream; packets of a
//! later one that differs are converted ([`adapt`]).

use super::{com_init, in_mta};
use crate::rec::mic::{adapt, classify, Follower, Mic, MicNow};
use crate::rec::AudioSource;
use anyhow::{anyhow, bail, Context, Result};
use crate::rec::ring::Ring;
use std::sync::atomic::{AtomicBool, Ordering};
use crate::chan as mpsc;
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::{Duration, Instant};
use windows::core::{Interface, GUID, PCWSTR, PWSTR};
use windows::Win32::Devices::FunctionDiscovery::{PKEY_Device_EnumeratorName, PKEY_Device_FriendlyName};
use windows::Win32::Foundation::PROPERTYKEY;
use windows::Win32::Media::Audio::{
    eCapture, eConsole, eRender, EDataFlow, Headset, IAudioCaptureClient, IAudioClient, IDeviceTopology, IMMDevice,
    IMMDeviceEnumerator, IPart, MMDeviceEnumerator, Microphone, PKEY_AudioEndpoint_FormFactor, AUDCLNT_BUFFERFLAGS_DATA_DISCONTINUITY, AUDCLNT_BUFFERFLAGS_SILENT,
    AUDCLNT_BUFFERFLAGS_TIMESTAMP_ERROR, AUDCLNT_SHAREMODE_SHARED, AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM,
    AUDCLNT_STREAMFLAGS_LOOPBACK, AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY, DEVICE_STATE_ACTIVE, WAVEFORMATEX,
    WAVEFORMATEXTENSIBLE, WAVEFORMATEXTENSIBLE_0,
};
use windows::Win32::Media::KernelStreaming::{IKsJackDescription, KSJACK_DESCRIPTION};
use windows::Win32::System::Com::StructuredStorage::{PropVariantClear, PropVariantToStringAlloc, PropVariantToUInt32, PROPVARIANT};
use windows::Win32::System::Com::{CoCreateInstance, CoTaskMemFree, CLSCTX_ALL, STGM_READ};
use windows::Win32::System::Performance::{QueryPerformanceCounter, QueryPerformanceFrequency};

/// How often the capture thread looks for packets.
const POLL: Duration = Duration::from_millis(10);
/// How often it looks whether the devices changed.
const LOOK: Duration = Duration::from_secs(1);
/// WASAPI buffer: well above the poll interval.
const BUFFER_HNS: i64 = 2_000_000;
/// The format asked for: the mixer's own.
const WANT_RATE: u32 = 48_000;
/// `KSDATAFORMAT_SUBTYPE_IEEE_FLOAT`.
const FLOAT_SUBTYPE: GUID = GUID::from_u128(0x00000003_0000_0010_8000_00aa00389b71);
const EXTENSIBLE: u16 = 0xFFFE;

/// Sample layout of a mix format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Sample {
    F32,
    I16,
    I24,
    I32,
}

/// Parse a mix format: (layout, rate, channels, bytes per frame).
pub(crate) fn parse_format(f: &WAVEFORMATEX, sub: Option<GUID>) -> Result<(Sample, u32, u16, usize)> {
    const PCM: u32 = 1;
    const FLOAT: u32 = 3;
    // Extensible formats name the tag in the first field of the subformat
    // GUID ({tag-0000-0010-8000-00aa00389b71}).
    let tag = if f.wFormatTag == EXTENSIBLE {
        sub.map(|g| g.data1).ok_or_else(|| anyhow!("extensible format without a subformat"))?
    } else {
        u32::from(f.wFormatTag)
    };
    let bits = f.wBitsPerSample;
    let kind = match (tag, bits) {
        (FLOAT, 32) => Sample::F32,
        (PCM, 16) => Sample::I16,
        (PCM, 24) => Sample::I24,
        (PCM, 32) => Sample::I32,
        (t, b) => bail!("unsupported audio format (tag {t}, {b} bits)"),
    };
    let (ch, rate) = (f.nChannels, f.nSamplesPerSec);
    let block = usize::from(f.nBlockAlign);
    let bytes = match kind {
        Sample::I16 => 2,
        Sample::I24 => 3,
        _ => 4,
    };
    if ch == 0 || rate == 0 || block != bytes * usize::from(ch) {
        bail!("unsupported audio format ({ch} channels, {rate} Hz, block {block})");
    }
    Ok((kind, rate, ch, block))
}

/// Append `data` (interleaved samples of `kind`) to `out` as f32.
pub(crate) fn to_f32(kind: Sample, data: &[u8], out: &mut Vec<f32>) {
    match kind {
        Sample::F32 => out.extend(data.as_chunks::<4>().0.iter().map(|b| f32::from_le_bytes(*b))),
        Sample::I16 => out.extend(data.as_chunks::<2>().0.iter().map(|b| f32::from(i16::from_le_bytes(*b)) / 32768.0)),
        Sample::I24 => out.extend(
            data.as_chunks::<3>().0.iter().map(|b| (i32::from_le_bytes([0, b[0], b[1], b[2]]) >> 8) as f32 / 8_388_608.0),
        ),
        Sample::I32 => {
            out.extend(data.as_chunks::<4>().0.iter().map(|b| i32::from_le_bytes(*b) as f32 / 2_147_483_648.0))
        }
    }
}

/// The channel mask Windows assumes for `channels` when a format has none
/// (`KSAUDIO_SPEAKER_*`).
fn default_mask(channels: u16) -> u32 {
    match channels {
        1 => 0x4,
        2 => 0x3,
        3 => 0x7,
        4 => 0x33,
        5 => 0x37,
        6 => 0x3F,
        7 => 0x13F,
        _ => 0x63F,
    }
}

/// Stereo gains (left, right) of each channel of a `channels`-channel
/// stream laid out by `mask` (`dwChannelMask`; channels take the set bits
/// in order). ITU-R BS.775 style: front left/right as they are, centre and
/// LFE folded into both at -3 dB, surrounds (side, back) and the top
/// layer at -3 dB on their side, centred rear/top speakers at -6 dB into
/// both. Not normalised: the mixer clamps, and stereo content in a
/// multichannel mix (only FL/FR carry sound) keeps its level. Channels
/// without a speaker in the mask are dropped.
pub(crate) fn downmix_matrix(channels: u16, mask: u32) -> Vec<[f32; 2]> {
    const H: f32 = std::f32::consts::FRAC_1_SQRT_2;
    let mask = if mask == 0 { default_mask(channels) } else { mask };
    let gains = |bit: u32| match bit {
        0x1 | 0x40 => [1.0, 0.0],                 // FL, front left of centre
        0x2 | 0x80 => [0.0, 1.0],                 // FR, front right of centre
        0x4 | 0x8 => [H, H],                      // FC, LFE
        0x10 | 0x200 | 0x1000 | 0x8000 => [H, 0.0], // BL, SL, top front/back left
        0x20 | 0x400 | 0x4000 | 0x20000 => [0.0, H], // BR, SR, top front/back right
        0x100 | 0x800 | 0x2000 | 0x10000 => [0.5, 0.5], // BC, top centre, top front/back centre
        _ => [0.0, 0.0],
    };
    let mut bits = (0..32).map(|i| 1u32 << i).filter(|b| mask & b != 0);
    (0..channels).map(|_| bits.next().map_or([0.0, 0.0], gains)).collect()
}

/// Down-mix interleaved frames of `m.len()` channels to stereo.
pub(crate) fn downmix(m: &[[f32; 2]], data: &[f32], out: &mut Vec<f32>) {
    for f in data.chunks_exact(m.len()) {
        let (mut l, mut r) = (0.0, 0.0);
        for (s, g) in f.iter().zip(m) {
            l += s * g[0];
            r += s * g[1];
        }
        out.extend([l, r]);
    }
}

/// A capture stream: microphone, or (via [`WasapiLoopback`]) system sound.
pub struct WasapiCapture {
    rate: u32,
    channels: u16,
    ring: Arc<Ring>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

/// System sound: loopback of the default render device.
pub struct WasapiLoopback(WasapiCapture);

impl WasapiLoopback {
    pub fn open() -> Result<WasapiLoopback> {
        WasapiCapture::start(Endpoint::Loopback).map(WasapiLoopback)
    }
}

/// What a capture thread records.
enum Endpoint {
    /// The default output's sound.
    Loopback,
    /// The microphone the follower chooses; the UI is told which.
    Mic(Follower, Arc<MicNow>),
}

impl WasapiCapture {
    /// The microphone with `device_id` while it is connected, else (and for
    /// "") the automatic choice; `now` is told which one it is. With no
    /// microphone connected it waits for one, silent.
    pub fn open(device_id: &str, now: Arc<MicNow>) -> Result<WasapiCapture> {
        WasapiCapture::start(Endpoint::Mic(Follower::new(device_id), now))
    }

    fn start(ep: Endpoint) -> Result<WasapiCapture> {
        let stop = Arc::new(AtomicBool::new(false));
        let (tx, rx) = mpsc::sync_channel(1);
        let ring = Arc::new(Ring::new(0));
        let (stop2, ring2) = (stop.clone(), ring.clone());
        let thread = std::thread::Builder::new()
            .name("rec-audio".into())
            .spawn(move || run(ep, tx, &ring2, &stop2))
            .context("start the audio thread")?;
        let (rate, channels) = match rx.recv() {
            Ok(Ok(v)) => v,
            Ok(Err(e)) => {
                let _ = thread.join();
                return Err(e);
            }
            Err(_) => {
                let _ = thread.join();
                bail!("the audio thread stopped");
            }
        };
        Ok(WasapiCapture { rate, channels, ring, stop, thread: Some(thread) })
    }
}

impl Drop for WasapiCapture {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

impl AudioSource for WasapiCapture {
    fn rate(&self) -> u32 {
        self.rate
    }

    fn channels(&self) -> u16 {
        self.channels
    }

    fn read(&mut self, out: &mut Vec<f32>) -> usize {
        self.read_timed(out).0
    }

    fn read_timed(&mut self, out: &mut Vec<f32>) -> (usize, Option<Instant>) {
        self.ring.take(out)
    }
}

impl AudioSource for WasapiLoopback {
    fn rate(&self) -> u32 {
        self.0.rate()
    }

    fn channels(&self) -> u16 {
        self.0.channels()
    }

    fn read(&mut self, out: &mut Vec<f32>) -> usize {
        self.0.read(out)
    }

    fn read_timed(&mut self, out: &mut Vec<f32>) -> (usize, Option<Instant>) {
        self.0.read_timed(out)
    }
}

fn enumerator() -> Result<IMMDeviceEnumerator> {
    unsafe { CoCreateInstance(&MMDeviceEnumerator, None, CLSCTX_ALL) }.context("open the audio device list")
}

/// The endpoint with `id`.
fn device(en: &IMMDeviceEnumerator, id: &str) -> Result<IMMDevice> {
    let w: Vec<u16> = id.encode_utf16().chain(Some(0)).collect();
    unsafe { en.GetDevice(PCWSTR(w.as_ptr())) }.with_context(|| format!("audio device {id} not found"))
}

/// A string the system allocated, freed.
fn take_str(s: PWSTR) -> String {
    let r = unsafe { s.to_string() }.unwrap_or_default();
    unsafe { CoTaskMemFree(Some(s.0 as *const _)) };
    r
}

/// The id of the default endpoint of `flow`, if there is one.
fn default_id(en: &IMMDeviceEnumerator, flow: EDataFlow) -> Option<String> {
    unsafe { en.GetDefaultAudioEndpoint(flow, eConsole).ok()?.GetId().ok().map(take_str) }
}

/// The active endpoints of `flow` with their ids.
fn active(en: &IMMDeviceEnumerator, flow: EDataFlow) -> windows::core::Result<Vec<(String, IMMDevice)>> {
    unsafe {
        let all = en.EnumAudioEndpoints(flow, DEVICE_STATE_ACTIVE)?;
        let devs = (0..all.GetCount()?).filter_map(|i| all.Item(i).ok());
        Ok(devs.filter_map(|d| Some((take_str(d.GetId().ok()?), d))).collect())
    }
}

struct Stream {
    client: IAudioClient,
    capture: IAudioCaptureClient,
    kind: Sample,
    rate: u32,
    /// Channels the device delivers.
    channels: u16,
    block: usize,
    /// Down-mix to stereo (more than two channels).
    mix: Option<Vec<[f32; 2]>>,
}

impl Drop for Stream {
    fn drop(&mut self) {
        let _ = unsafe { self.client.Stop() };
    }
}

impl Stream {
    /// Channels handed to the mixer.
    fn out_channels(&self) -> u16 {
        if self.mix.is_some() { 2 } else { self.channels }
    }

    /// Rate and channels handed to the mixer.
    fn format(&self) -> (u32, u16) {
        (self.rate, self.out_channels())
    }
}

/// 48 kHz stereo f32, as a `WAVEFORMATEXTENSIBLE`.
fn stereo_f32() -> WAVEFORMATEXTENSIBLE {
    WAVEFORMATEXTENSIBLE {
        Format: WAVEFORMATEX {
            wFormatTag: EXTENSIBLE,
            nChannels: 2,
            nSamplesPerSec: WANT_RATE,
            nAvgBytesPerSec: WANT_RATE * 8,
            nBlockAlign: 8,
            wBitsPerSample: 32,
            cbSize: 22,
        },
        Samples: WAVEFORMATEXTENSIBLE_0 { wValidBitsPerSample: 32 },
        dwChannelMask: 0x3,
        SubFormat: FLOAT_SUBTYPE,
    }
}

/// Open the endpoint `id` (`loopback`: an output, for what it plays) and
/// start capturing.
fn open_stream(en: &IMMDeviceEnumerator, id: &str, loopback: bool) -> Result<Stream> {
    let s = init_stream(&device(en, id)?, loopback)?;
    unsafe { s.client.Start() }.context("start capturing")?;
    Ok(s)
}

fn init_stream(dev: &IMMDevice, loopback: bool) -> Result<Stream> {
    let base = if loopback { AUDCLNT_STREAMFLAGS_LOOPBACK } else { 0 };
    unsafe {
        // The mixer's format, converted by the audio engine.
        let client: IAudioClient = dev.Activate(CLSCTX_ALL, None).context("activate the audio client")?;
        let want = stereo_f32();
        let flags = base | AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM | AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY;
        let asked = client.Initialize(AUDCLNT_SHAREMODE_SHARED, flags, BUFFER_HNS, 0, &want as *const _ as *const WAVEFORMATEX, None);
        let client = match asked {
            Ok(()) => {
                let capture: IAudioCaptureClient = client.GetService().context("get the capture client")?;
                return Ok(Stream { client, capture, kind: Sample::F32, rate: WANT_RATE, channels: 2, block: 8, mix: None });
            }
            // A failed Initialize leaves the client unusable: start over.
            Err(_) => dev.Activate::<IAudioClient>(CLSCTX_ALL, None).context("activate the audio client")?,
        };
        let fmt = client.GetMixFormat().context("read the mix format")?;
        let f = std::ptr::read_unaligned(fmt);
        let ext = (f.wFormatTag == EXTENSIBLE && f.cbSize >= 22)
            .then(|| std::ptr::read_unaligned(fmt as *const WAVEFORMATEXTENSIBLE));
        let (sub, mask) = (ext.map(|e| e.SubFormat), ext.map_or(0, |e| e.dwChannelMask));
        let parsed = parse_format(&f, sub);
        let init = parsed.as_ref().ok().map(|_| client.Initialize(AUDCLNT_SHAREMODE_SHARED, base, BUFFER_HNS, 0, fmt, None));
        CoTaskMemFree(Some(fmt as *const _));
        let (kind, rate, channels, block) = parsed?;
        init.context("no format")?.context("start the audio stream")?;
        let capture: IAudioCaptureClient = client.GetService().context("get the capture client")?;
        let mix = (channels > 2).then(|| downmix_matrix(channels, mask));
        Ok(Stream { client, capture, kind, rate, channels, block, mix })
    }
}

type Ready = mpsc::SyncSender<Result<(u32, u16)>>;

/// The endpoint a capture thread records and its stream, kept up with the
/// device list.
struct Tracker {
    en: IMMDeviceEnumerator,
    ep: Endpoint,
    /// The active endpoints and the default one, at the last look.
    known: Option<(Vec<String>, Option<String>)>,
    /// The endpoint being recorded.
    cur: Option<(String, Stream)>,
}

impl Tracker {
    fn flow(&self) -> EDataFlow {
        if matches!(self.ep, Endpoint::Loopback) { eRender } else { eCapture }
    }

    /// Look at the devices; when they changed (or nothing is recorded),
    /// open the one to record now. True when another stream took over. An
    /// error leaves what is recorded as it is.
    fn look(&mut self) -> Result<bool> {
        let flow = self.flow();
        let mut devs = active(&self.en, flow).context("list the audio devices")?;
        let default = default_id(&self.en, flow);
        let ids: Vec<String> = devs.iter().map(|d| d.0.clone()).collect();
        let listed = self.known.as_ref().is_some_and(|k| k.0 != ids);
        let known = Some((ids, default.clone()));
        if self.cur.is_some() && self.known == known {
            return Ok(false);
        }
        // Failures are said once per change, not on every look.
        let changed = self.known != known;
        self.known = known;
        let cur = self.cur.as_ref().map(|c| c.0.clone());
        let mut failed = None;
        let (id, stream) = match &mut self.ep {
            Endpoint::Loopback => {
                let id = default.context("no audio output device")?;
                if cur.as_ref() == Some(&id) {
                    return Ok(false);
                }
                let s = open_stream(&self.en, &id, true)?;
                (id, s)
            }
            Endpoint::Mic(follow, now) => {
                if listed {
                    now.list_changed();
                }
                let mut mics: Vec<Mic> = devs.drain(..).map(|(id, d)| describe(id, &d)).collect();
                loop {
                    let Some(m) = follow.choose(&mics, default.as_deref(), cur.as_deref()).cloned() else {
                        // None connected, or none that opens.
                        self.cur = None;
                        now.set("");
                        return failed.map_or(Ok(false), Err);
                    };
                    if cur.as_ref() == Some(&m.id) {
                        return Ok(false);
                    }
                    match open_stream(&self.en, &m.id, false) {
                        Ok(s) => {
                            now.set(&m.name);
                            break (m.id, s);
                        }
                        // In use exclusively, just gone, ...: the next best.
                        Err(e) => {
                            if changed {
                                eprintln!("rustshot: microphone {} not opened: {e:#}", m.name);
                            }
                            mics.retain(|x| x.id != m.id);
                            failed.get_or_insert(e);
                        }
                    }
                }
            }
        };
        self.cur = Some((id, stream));
        Ok(true)
    }
}

fn run(ep: Endpoint, ready: Ready, ring: &Ring, stop: &AtomicBool) {
    com_init();
    let first = enumerator().and_then(|en| {
        let mut t = Tracker { en, ep, known: None, cur: None };
        t.look().map(|_| t)
    });
    let mut t = match first {
        Ok(t) => t,
        Err(e) => {
            let _ = ready.send(Err(e));
            return;
        }
    };
    // No microphone yet: what one will be asked for.
    let told = t.cur.as_ref().map_or((WANT_RATE, 2), |c| c.1.format());
    ring.set_cap(told.0 as usize * usize::from(told.1));
    let _ = ready.send(Ok(told));
    let qpc = Qpc::new();
    let (mut raw, mut buf) = (Vec::new(), Vec::new());
    // The next packet is another stream's first: placed by its own time.
    let mut cut = false;
    let mut looked = Instant::now();
    while !stop.load(Ordering::Relaxed) {
        std::thread::sleep(POLL);
        if let Some((_, s)) = &t.cur
            && let Err(e) = drain(s, &qpc, ring, told, &mut cut, &mut raw, &mut buf)
        {
            // Unplugged or its format changed: silent until the next look.
            eprintln!("rustshot: audio capture interrupted: {e}");
            t.cur = None;
        }
        if looked.elapsed() >= LOOK {
            looked = Instant::now();
            // On an error what is recorded stays; the next look tries again.
            cut |= t.look().unwrap_or(false);
        }
    }
}

/// Maps QPC positions (100-ns units, as `GetBuffer` reports them) to
/// `Instant`s by the distance from the counter's current value.
struct Qpc {
    freq: i128,
}

impl Qpc {
    fn new() -> Qpc {
        let mut f = 0i64;
        let _ = unsafe { QueryPerformanceFrequency(&mut f) };
        Qpc { freq: i128::from(f.max(1)) }
    }

    /// The instant of `pos` (100 ns units); `None` if the counter fails or
    /// `pos` is in the future.
    fn instant(&self, pos: u64) -> Option<Instant> {
        let mut c = 0i64;
        let now = Instant::now();
        unsafe { QueryPerformanceCounter(&mut c) }.ok()?;
        let now_hns = i128::from(c) * 10_000_000 / self.freq;
        let ago = u64::try_from(now_hns - i128::from(pos)).ok()?;
        now.checked_sub(Duration::from_nanos(ago.saturating_mul(100)))
    }
}

/// Move the packets `s` has into `ring`, in the format `told` to the mixer.
fn drain(
    s: &Stream,
    qpc: &Qpc,
    ring: &Ring,
    told: (u32, u16),
    cut: &mut bool,
    raw: &mut Vec<f32>,
    buf: &mut Vec<f32>,
) -> windows::core::Result<()> {
    unsafe {
        while s.capture.GetNextPacketSize()? > 0 {
            let (mut data, mut frames, mut flags, mut qpos) = (std::ptr::null_mut(), 0u32, 0u32, 0u64);
            s.capture.GetBuffer(&mut data, &mut frames, &mut flags, None, Some(&mut qpos))?;
            raw.clear();
            let n = frames as usize * s.block;
            if flags & AUDCLNT_BUFFERFLAGS_SILENT.0 as u32 != 0 || data.is_null() {
                raw.resize(frames as usize * usize::from(s.channels), 0.0);
            } else {
                to_f32(s.kind, std::slice::from_raw_parts(data, n), raw);
            }
            s.capture.ReleaseBuffer(frames)?;
            let len = Duration::from_nanos(u64::from(frames) * 1_000_000_000 / u64::from(s.rate));
            let stamped = (flags & AUDCLNT_BUFFERFLAGS_TIMESTAMP_ERROR.0 as u32 == 0 && qpos != 0)
                .then(|| qpc.instant(qpos))
                .flatten();
            // Without a usable timestamp: it was just captured.
            let at = stamped.unwrap_or_else(|| Instant::now().checked_sub(len).unwrap_or_else(Instant::now));
            let cont = flags & AUDCLNT_BUFFERFLAGS_DATA_DISCONTINUITY.0 as u32 == 0 && !std::mem::take(cut);
            let data = match &s.mix {
                Some(m) => {
                    buf.clear();
                    downmix(m, raw, buf);
                    &*buf
                }
                None => &*raw,
            };
            if s.format() == told {
                ring.push(at, data, cont);
            } else {
                ring.push(at, &adapt(data, s.format(), told), cont);
            }
        }
    }
    Ok(())
}

/// Active microphones as (endpoint id, friendly name).
pub fn list_mics() -> Vec<(String, String)> {
    in_mta(|| {
        let devs = enumerator().and_then(|en| Ok(active(&en, eCapture)?)).unwrap_or_default();
        devs.into_iter().map(|(id, d)| (friendly_name(&d).unwrap_or_else(|| id.clone()), id)).map(|(n, id)| (id, n)).collect()
    })
}

/// The property `key` of `dev`, read by `get`.
fn prop<T>(dev: &IMMDevice, key: &PROPERTYKEY, get: impl FnOnce(&PROPVARIANT) -> windows::core::Result<T>) -> Option<T> {
    unsafe {
        let mut v = dev.OpenPropertyStore(STGM_READ).ok()?.GetValue(key).ok()?;
        let r = get(&v).ok();
        let _ = PropVariantClear(&mut v);
        r
    }
}

fn prop_str(dev: &IMMDevice, key: &PROPERTYKEY) -> Option<String> {
    prop(dev, key, |v| unsafe { PropVariantToStringAlloc(v) }.map(take_str)).filter(|s| !s.is_empty())
}

fn friendly_name(dev: &IMMDevice) -> Option<String> {
    prop_str(dev, &PKEY_Device_FriendlyName)
}

/// What the choice of a microphone goes by.
fn describe(id: String, dev: &IMMDevice) -> Mic {
    let name = friendly_name(dev).unwrap_or_else(|| id.clone());
    let bus = prop_str(dev, &PKEY_Device_EnumeratorName).unwrap_or_default();
    let form = prop(dev, &PKEY_AudioEndpoint_FormFactor, |v| unsafe { PropVariantToUInt32(v) });
    let voice = form.is_some_and(|f| f == Microphone.0 as u32 || f == Headset.0 as u32);
    let class = classify(&bus, on_jack(dev).unwrap_or(false), voice, &name);
    Mic { id, name, class }
}

/// Whether the endpoint is a socket (not a device built into the PC), as
/// its driver describes it.
fn on_jack(dev: &IMMDevice) -> windows::core::Result<bool> {
    /// `ePortConnJack`.
    const JACK: i32 = 0;
    unsafe {
        let part: IPart = dev.Activate::<IDeviceTopology>(CLSCTX_ALL, None)?.GetConnector(0)?.GetConnectedTo()?.cast()?;
        let mut p = std::ptr::null_mut();
        part.Activate(CLSCTX_ALL.0, &IKsJackDescription::IID, Some(&mut p))?;
        let jacks = IKsJackDescription::from_raw(p);
        for i in 0..jacks.GetJackCount()? {
            let mut d = KSJACK_DESCRIPTION::default();
            jacks.GetJackDescription(i, &mut d)?;
            if d.PortConnection.0 == JACK {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fmt(tag: u16, ch: u16, rate: u32, bits: u16) -> WAVEFORMATEX {
        let block = ch * bits / 8;
        WAVEFORMATEX {
            wFormatTag: tag,
            nChannels: ch,
            nSamplesPerSec: rate,
            nAvgBytesPerSec: rate * u32::from(block),
            nBlockAlign: block,
            wBitsPerSample: bits,
            cbSize: 0,
        }
    }

    #[test]
    fn mix_formats_parse() {
        let float_sub = GUID::from_u128(0x00000003_0000_0010_8000_00aa00389b71);
        let pcm_sub = GUID::from_u128(0x00000001_0000_0010_8000_00aa00389b71);
        assert_eq!(parse_format(&fmt(0xFFFE, 2, 48000, 32), Some(float_sub)).unwrap(), (Sample::F32, 48000, 2, 8));
        assert_eq!(parse_format(&fmt(0xFFFE, 6, 44100, 24), Some(pcm_sub)).unwrap(), (Sample::I24, 44100, 6, 18));
        assert_eq!(parse_format(&fmt(1, 1, 16000, 16), None).unwrap(), (Sample::I16, 16000, 1, 2));
        assert_eq!(parse_format(&fmt(3, 2, 96000, 32), None).unwrap(), (Sample::F32, 96000, 2, 8));
        assert!(parse_format(&fmt(0xFFFE, 2, 48000, 32), None).is_err());
        assert!(parse_format(&fmt(3, 2, 48000, 64), None).is_err());
        assert!(parse_format(&fmt(1, 0, 48000, 16), None).is_err());
        // What the stream asks for parses as itself.
        let w = stereo_f32();
        assert_eq!(parse_format(&w.Format, Some(w.SubFormat)).unwrap(), (Sample::F32, 48000, 2, 8));
    }

    #[test]
    fn samples_convert_to_f32() {
        let mut out = Vec::new();
        to_f32(Sample::I16, &[0x00, 0x80, 0xFF, 0x7F, 0, 0], &mut out);
        assert_eq!(out, vec![-1.0, 32767.0 / 32768.0, 0.0]);
        out.clear();
        to_f32(Sample::I24, &[0x00, 0x00, 0x80, 0x00, 0x00, 0x40], &mut out);
        assert_eq!(out, vec![-1.0, 0.5]);
        out.clear();
        to_f32(Sample::I32, &(i32::MIN).to_le_bytes(), &mut out);
        assert_eq!(out, vec![-1.0]);
        out.clear();
        to_f32(Sample::F32, &0.25f32.to_le_bytes(), &mut out);
        assert_eq!(out, vec![0.25]);
    }

    const H: f32 = std::f32::consts::FRAC_1_SQRT_2;

    #[test]
    fn downmix_matrix_for_5_1_and_7_1() {
        // 5.1: FL FR FC LFE BL BR.
        let m51 = vec![[1.0, 0.0], [0.0, 1.0], [H, H], [H, H], [H, 0.0], [0.0, H]];
        assert_eq!(downmix_matrix(6, 0x3F), m51);
        // 5.1 (side): FL FR FC LFE SL SR.
        assert_eq!(downmix_matrix(6, 0x60F), m51);
        // No mask: the default 5.1 layout.
        assert_eq!(downmix_matrix(6, 0), m51);
        // 7.1: FL FR FC LFE BL BR SL SR.
        let m71 = downmix_matrix(8, 0x63F);
        assert_eq!(m71, vec![[1.0, 0.0], [0.0, 1.0], [H, H], [H, H], [H, 0.0], [0.0, H], [H, 0.0], [0.0, H]]);
        // A mask naming fewer speakers than channels: the rest are dropped.
        assert_eq!(downmix_matrix(4, 0x3), vec![[1.0, 0.0], [0.0, 1.0], [0.0, 0.0], [0.0, 0.0]]);
        // Applied to frames: FL only stays left; FC goes to both at -3 dB.
        let mut out = Vec::new();
        downmix(&m51, &[0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.2, 0.4], &mut out);
        assert_eq!(out.len(), 4);
        assert_eq!(&out[..2], &[0.5, 0.0]);
        assert!((out[2] - (H + 0.2 * H)).abs() < 1e-6 && (out[3] - (H + 0.4 * H)).abs() < 1e-6, "{out:?}");
    }

    #[test]
    fn qpc_positions_map_to_instants() {
        let q = Qpc::new();
        let mut c = 0i64;
        unsafe { QueryPerformanceCounter(&mut c) }.unwrap();
        let hns = (i128::from(c) * 10_000_000 / q.freq) as u64;
        let now = Instant::now();
        // 20 ms ago.
        let at = q.instant(hns - 200_000).unwrap();
        let ago = now.saturating_duration_since(at);
        assert!(ago >= Duration::from_millis(19) && ago <= Duration::from_millis(25), "{ago:?}");
        assert!(q.instant(hns + 100_000_000).is_none(), "in the future");
    }
}
