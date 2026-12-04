//! dm_recorder — production out-of-process recorder for `make record-pubsub`.
//!
//! Subscribes to data planes the control process publishes and writes one
//! `.rrd` (Rerun 0.33) PER EPISODE into an output dir + a `session.json`
//! manifest, fully isolated from the control loop (so encoder cold-start / disk /
//! flush never hitch the operator, and a recorder crash leaves the arms
//! untouched). One recording per episode is Rerun's intended pattern for
//! episodic data — the viewer scopes its timeline/charts to a single take:
//!   * camera frames  — existing C++ daemon POSIX shm rings (attach by name, read-only)
//!   * state/action   — the Python state ring (`/dm_state_*`); each slot carries the
//!                      reference timestamp + the episode index it belongs to
//!   * episode events — a Unix datagram socket: `discard <ep>`, `commit <ep> <grade>`,
//!                      `session_end`
//!
//! The `.rrd` is converted to LeRobot v3 later by `rrd_to_lerobot.py` (`make export`).

mod ring;
mod tj;
use ring::{CameraRingReader, StateRingReader};
use tj::TjCompressor;

use std::collections::{HashMap, HashSet};
use std::io::Write;
use std::os::unix::net::UnixDatagram;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

static SESSION_END: AtomicBool = AtomicBool::new(false);
extern "C" fn on_term(_: libc::c_int) {
    SESSION_END.store(true, Ordering::SeqCst);
}

struct CamCfg {
    name: String,
    shm: String,
}

struct Args {
    cams: Vec<CamCfg>,
    state_shm: String,
    event_socket: String,
    fps: u32,
    out: String,
    manifest: String,
    quality: u8,
    task: String,
    // Per-element labels for the state/action vectors. Empty → filled with
    // index strings ("0".."N-1") once the ring dims are known. Each becomes its
    // own scalar entity (/observation/state/<name>, /action/<name>) so the
    // viewer shows one named timeline per motor, and the names are written to
    // the manifest so the exporter can reassemble the vectors in order.
    state_names: Vec<String>,
    action_names: Vec<String>,
    // Record-time observation-alignment mode (0/1), passed through to the
    // manifest for provenance (the export applies its own deterministic rule).
    obs_align: u8,
}

fn parse_args() -> Args {
    let mut a = Args {
        cams: vec![],
        state_shm: "/dm_state_0".into(),
        event_socket: "/tmp/dm_record_events.sock".into(),
        fps: 50,
        out: "/tmp/dm_session".into(), // output DIR for per-episode episode_<i>.rrd files
        manifest: "/tmp/dm_session/session.json".into(),
        quality: 85,
        task: "unnamed task".into(),
        state_names: vec![],
        action_names: vec![],
        obs_align: 0,
    };
    let mut it = std::env::args().skip(1);
    while let Some(k) = it.next() {
        let mut val = || it.next().expect("missing value");
        match k.as_str() {
            "--cam" => {
                // name=top,shm=/lerobot_cam_123_abc
                let spec = val();
                let mut name = String::from("cam");
                let mut shm = String::new();
                for kv in spec.split(',') {
                    let (k, v) = kv.split_once('=').expect("--cam key=val");
                    match k {
                        "name" => name = v.into(),
                        "shm" => shm = v.into(),
                        _ => panic!("unknown cam key {k}"),
                    }
                }
                assert!(!shm.is_empty(), "--cam needs shm=");
                a.cams.push(CamCfg { name, shm });
            }
            "--state-shm" => a.state_shm = val(),
            "--event-socket" => a.event_socket = val(),
            "--fps" => a.fps = val().parse().unwrap(),
            "--out" => a.out = val(),
            "--manifest" => a.manifest = val(),
            "--quality" => a.quality = val().parse().unwrap(),
            "--task" => a.task = val(),
            "--state-names" => a.state_names = val().split(',').map(|s| s.to_string()).collect(),
            "--action-names" => a.action_names = val().split(',').map(|s| s.to_string()).collect(),
            "--obs-align" => a.obs_align = val().parse().unwrap_or(0),
            other => panic!("unknown arg {other}"),
        }
    }
    assert!(!a.cams.is_empty(), "need at least one --cam");
    a
}

#[derive(Default)]
struct EventState {
    discarded: HashSet<i64>,
    grades: HashMap<i64, f64>,
}

/// Grade/discard events + a generation counter the main loop polls (one atomic
/// load per tick) to know when the manifest needs a rewrite without taking the
/// lock. `gen` is bumped while the lock is held, so a load that equals the
/// last-written value means the written manifest already covered every event.
#[derive(Default)]
struct Events {
    state: Mutex<EventState>,
    gen: AtomicU64,
}

/// Bind the Unix datagram socket and consume episode events into shared state.
fn spawn_event_thread(path: &str, ev: Arc<Events>) {
    let _ = std::fs::remove_file(path);
    let sock = match UnixDatagram::bind(path) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("[recorder] WARN: cannot bind event socket {path}: {e} (no grade/discard events)");
            return;
        }
    };
    let _ = sock.set_read_timeout(Some(Duration::from_millis(200)));
    std::thread::spawn(move || {
        let mut buf = [0u8; 512];
        loop {
            if SESSION_END.load(Ordering::SeqCst) {
                break;
            }
            match sock.recv(&mut buf) {
                Ok(n) => {
                    let line = String::from_utf8_lossy(&buf[..n]);
                    for msg in line.split('\n') {
                        let parts: Vec<&str> = msg.split_whitespace().collect();
                        match parts.as_slice() {
                            ["discard", ep] => {
                                if let Ok(ep) = ep.parse::<i64>() {
                                    let mut st = ev.state.lock().unwrap();
                                    st.discarded.insert(ep);
                                    ev.gen.fetch_add(1, Ordering::SeqCst);
                                }
                            }
                            ["commit", ep, grade] => {
                                if let (Ok(ep), Ok(g)) = (ep.parse::<i64>(), grade.parse::<f64>()) {
                                    let mut st = ev.state.lock().unwrap();
                                    st.grades.insert(ep, g);
                                    ev.gen.fetch_add(1, Ordering::SeqCst);
                                }
                            }
                            ["session_end"] => SESSION_END.store(true, Ordering::SeqCst),
                            _ => {}
                        }
                    }
                }
                Err(_) => {} // timeout — loop to re-check SESSION_END
            }
        }
    });
}

struct EpisodeRange {
    index: i64,
    num_frames: i64,
    // real_time bounds (ref_ts of first/last sample) — recorded in the manifest.
    start_ts_ns: u64,
    end_ts_ns: u64,
    // This episode's own .rrd file (relative to the output dir). One recording per
    // episode is Rerun's intended pattern for episodic data: the viewer scopes its
    // timeline + charts to a single take, with no cross-episode bleed.
    file: String,
}

/// What to do with a sample whose `episode_index` is `sample`, given the current open
/// episode (`cur`) and the highest index we've ever opened (`max_started`).
///
/// Episode indices from the control stream are monotonic, but at a take boundary the
/// stream can briefly BOUNCE — republishing the just-finished index out of order
/// (observed live: `N, N+1, N, N+1`). Treating every "index != current" as a rollover
/// then re-`.save()`d `episode_<N>.rrd`, which TRUNCATES the finished take down to the
/// sub-second bounce fragment (the last open of a path wins) and planted a duplicate
/// manifest row — silent data loss (6 takes destroyed this way in one 361-episode
/// session, e.g. episode 69's 2465-frame take clobbered to 135 frames). So a sample for
/// an already-started index that isn't the current one is a replay to SKIP; only a
/// strictly-higher index rolls over to a new episode.
#[derive(Debug, PartialEq, Eq)]
enum Transition {
    Continue, // same episode — keep logging into it
    Skip,     // replayed/out-of-order sample for an already-started index — drop it
    Rollover, // a genuinely new, higher episode index — close the prior, open this one
}

fn episode_transition(cur: Option<i64>, max_started: i64, sample: i64) -> Transition {
    match cur {
        Some(ci) if ci == sample => Transition::Continue,
        _ if sample <= max_started => Transition::Skip,
        _ => Transition::Rollover,
    }
}

/// Atomically (tmp + rename) write the session manifest: the pre-rendered static
/// header + every completed, non-discarded episode with its grade so far.
///
/// Called on every episode rollover and on every grade/discard event — NOT only
/// at exit. The grades live nowhere else until this write, so a recorder that
/// dies without it (SIGKILL after a stuck flush, panic, power) used to lose the
/// WHOLE session's pedal grades; now it can only lose the in-flight episode's.
/// The atomic rename also means the hub's 1 Hz manifest watcher can stage +
/// upload mid-session copies without ever reading a half-written file.
fn write_manifest(
    manifest_path: &str,
    header: &str,
    eps: &[EpisodeRange],
    evs: &EventState,
) -> std::io::Result<()> {
    let mut eps_json: Vec<String> = Vec::new();
    for e in eps {
        if evs.discarded.contains(&e.index) {
            continue;
        }
        let q = evs.grades.get(&e.index).copied();
        let qual = q.map(|g| format!("{g}")).unwrap_or_else(|| "null".into());
        eps_json.push(format!(
            "{{\"episode_index\": {}, \"file\": {:?}, \"num_frames\": {}, \"start_ts_ns\": {}, \"end_ts_ns\": {}, \"quality\": {}}}",
            e.index, e.file, e.num_frames, e.start_ts_ns, e.end_ts_ns, qual
        ));
    }
    let m = format!("{{\n{header},\n  \"episodes\": [{}]\n}}\n", eps_json.join(", "));
    let tmp = format!("{manifest_path}.tmp");
    std::fs::File::create(&tmp)?.write_all(m.as_bytes())?;
    std::fs::rename(&tmp, manifest_path)
}

/// The env var the recording process sets to its code stamp (a one-line JSON object,
/// see ledream `lerobot/recording/code_stamp.py`).
const CODE_STAMP_ENV: &str = "DM_EPISODE_STAMP";
const CODE_STAMP_MAX_BYTES: usize = 64 * 1024;

/// The code stamp to record, from the raw `DM_EPISODE_STAMP` value: a single-line
/// JSON object of at most 64 KiB, passed on verbatim. Err says why there is none.
fn code_stamp_from_env(raw: Option<String>) -> Result<String, &'static str> {
    let raw = raw.ok_or("not set")?;
    let s = raw.trim();
    if s.is_empty() {
        return Err("empty");
    }
    if s.len() > CODE_STAMP_MAX_BYTES {
        return Err("longer than 64 KiB");
    }
    if s.contains('\n') || s.contains('\r') {
        return Err("not one line");
    }
    if !(s.starts_with('{') && s.ends_with('}')) {
        return Err("not a JSON object");
    }
    // Parsed, not only shaped like an object: it goes verbatim into session.json, which
    // must stay valid JSON whatever the caller sent.
    if !is_json(s) {
        return Err("not valid JSON");
    }
    Ok(s.to_string())
}

// A strict JSON checker (RFC 8259: literals, numbers, strings with their escapes,
// nesting up to JSON_MAX_DEPTH), enough to keep a malformed stamp out of the
// manifest without a JSON crate (the build is --locked).
const JSON_MAX_DEPTH: usize = 64;

fn is_json(s: &str) -> bool {
    let b = s.as_bytes();
    json_value(b, 0, 0).map(|i| skip_ws(b, i) == b.len()).unwrap_or(false)
}

fn skip_ws(b: &[u8], mut i: usize) -> usize {
    while i < b.len() && matches!(b[i], b' ' | b'\n' | b'\r' | b'\t') {
        i += 1;
    }
    i
}

fn json_string(b: &[u8], mut i: usize) -> Option<usize> {
    if b.get(i) != Some(&b'"') {
        return None;
    }
    i += 1;
    loop {
        match *b.get(i)? {
            b'"' => return Some(i + 1),
            b'\\' => match *b.get(i + 1)? {
                b'"' | b'\\' | b'/' | b'b' | b'f' | b'n' | b'r' | b't' => i += 2,
                b'u' => {
                    let hex = b.get(i + 2..i + 6)?;
                    if !hex.iter().all(|c| c.is_ascii_hexdigit()) {
                        return None;
                    }
                    i += 6;
                }
                _ => return None,
            },
            c if c < 0x20 => return None,
            _ => i += 1,
        }
    }
}

fn digits(b: &[u8], mut i: usize) -> usize {
    while i < b.len() && b[i].is_ascii_digit() {
        i += 1;
    }
    i
}

fn json_number(b: &[u8], mut i: usize) -> Option<usize> {
    if b.get(i) == Some(&b'-') {
        i += 1;
    }
    match *b.get(i)? {
        b'0' => i += 1,
        b'1'..=b'9' => i = digits(b, i),
        _ => return None,
    }
    if b.get(i) == Some(&b'.') {
        let j = digits(b, i + 1);
        if j == i + 1 {
            return None;
        }
        i = j;
    }
    if matches!(b.get(i), Some(b'e') | Some(b'E')) {
        i += 1;
        if matches!(b.get(i), Some(b'+') | Some(b'-')) {
            i += 1;
        }
        let j = digits(b, i);
        if j == i {
            return None;
        }
        i = j;
    }
    Some(i)
}

fn json_value(b: &[u8], i: usize, depth: usize) -> Option<usize> {
    if depth > JSON_MAX_DEPTH {
        return None;
    }
    let mut i = skip_ws(b, i);
    match *b.get(i)? {
        b'{' => {
            i = skip_ws(b, i + 1);
            if b.get(i) == Some(&b'}') {
                return Some(i + 1);
            }
            loop {
                i = skip_ws(b, json_string(b, skip_ws(b, i))?);
                if b.get(i) != Some(&b':') {
                    return None;
                }
                i = skip_ws(b, json_value(b, i + 1, depth + 1)?);
                match *b.get(i)? {
                    b',' => i += 1,
                    b'}' => return Some(i + 1),
                    _ => return None,
                }
            }
        }
        b'[' => {
            i = skip_ws(b, i + 1);
            if b.get(i) == Some(&b']') {
                return Some(i + 1);
            }
            loop {
                i = skip_ws(b, json_value(b, i, depth + 1)?);
                match *b.get(i)? {
                    b',' => i += 1,
                    b']' => return Some(i + 1),
                    _ => return None,
                }
            }
        }
        b'"' => json_string(b, i),
        b't' => b.get(i..i + 4).filter(|w| *w == b"true").map(|_| i + 4),
        b'f' => b.get(i..i + 5).filter(|w| *w == b"false").map(|_| i + 5),
        b'n' => b.get(i..i + 4).filter(|w| *w == b"null").map(|_| i + 4),
        _ => json_number(b, i),
    }
}

/// The static manifest header plus the top-level `code_stamp` object, when there is one.
fn header_with_code_stamp(header: String, stamp: Option<&str>) -> String {
    match stamp {
        Some(js) => format!("{header},\n  \"code_stamp\": {js}"),
        None => header,
    }
}

/// Per-series static styling, applied to EACH per-episode recording so every
/// episode file is self-contained: observation (FOLLOWER) draws as a solid line,
/// action (LEADER) as points (Rerun's closest to dotted), and the matching
/// obs/action of a joint share a color (paired by index).
fn apply_styling(
    rec: &rerun::RecordingStream,
    state_names: &[String],
    action_names: &[String],
) -> Result<(), Box<dyn std::error::Error>> {
    const PALETTE: [[u8; 3]; 7] = [
        [31, 119, 180], [255, 127, 14], [44, 160, 44], [214, 39, 40],
        [148, 103, 189], [140, 86, 75], [227, 119, 194],
    ];
    for (i, name) in state_names.iter().enumerate() {
        let c = PALETTE[i % PALETTE.len()];
        rec.log_static(
            format!("/observation/state/{}", name.replace('/', "_")),
            &rerun::SeriesLines::new().with_colors([c]).with_names([name.clone()]),
        )?;
    }
    for (i, name) in action_names.iter().enumerate() {
        let c = PALETTE[i % PALETTE.len()];
        rec.log_static(
            format!("/action/{}", name.replace('/', "_")),
            &rerun::SeriesPoints::new()
                .with_colors([c])
                .with_names([name.clone()])
                .with_marker_sizes([2.0]),
        )?;
    }
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut a = parse_args();
    unsafe { libc::signal(libc::SIGTERM, on_term as *const () as libc::sighandler_t); }
    unsafe { libc::signal(libc::SIGINT, on_term as *const () as libc::sighandler_t); }
    // Self-terminate if the parent (the control process) dies — so a crashed or
    // killed recording session can't leave an orphaned recorder writing to the
    // .rrd (concurrent writes with the next run corrupt it). On parent death the
    // kernel raises SIGTERM, handled above → clean finalize. The getppid check
    // closes the race where the parent already exited before the prctl call.
    #[cfg(target_os = "linux")]
    unsafe {
        libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM as libc::c_ulong,
                    0 as libc::c_ulong, 0 as libc::c_ulong, 0 as libc::c_ulong);
        if libc::getppid() == 1 {
            SESSION_END.store(true, Ordering::SeqCst);
        }
    }

    // Attach to existing camera rings (read-only; the control process owns the daemons).
    let mut cams: Vec<(String, CameraRingReader, Vec<u8>)> = Vec::new();
    for c in &a.cams {
        let r = CameraRingReader::open(&c.shm)?;
        eprintln!("[recorder] cam '{}' attached: {}x{} ({} B/frame)", c.name, r.width, r.height, r.frame_bytes);
        let buf = vec![0u8; r.frame_bytes];
        cams.push((c.name.clone(), r, buf));
    }
    // Attach to the state ring (driver of the recording cadence).
    let state = StateRingReader::open(&a.state_shm)?;
    eprintln!("[recorder] state ring: dim(state={}, action={}) ring={}", state.state_dim, state.action_dim, state.ring_size);
    // Fall back to index labels if names were absent or don't match the ring
    // dims (keeps per-component logging + the manifest self-consistent).
    if a.state_names.len() != state.state_dim {
        a.state_names = (0..state.state_dim).map(|i| i.to_string()).collect();
    }
    if a.action_names.len() != state.action_dim {
        a.action_names = (0..state.action_dim).map(|i| i.to_string()).collect();
    }

    let ev = Arc::new(Events::default());
    spawn_event_thread(&a.event_socket, ev.clone());

    let tjc = TjCompressor::new();
    std::fs::create_dir_all(&a.out)?;  // --out is now a DIRECTORY of per-episode .rrd files

    // Static manifest fields, rendered once — write_manifest only re-renders the
    // per-episode list (the one part that changes during a session).
    let cams_json: Vec<String> = cams.iter().map(|(name, r, _)|
        format!("{{\"name\": {:?}, \"width\": {}, \"height\": {}}}", name, r.width, r.height)).collect();
    let snames_json: String = a.state_names.iter().map(|n| format!("{n:?}")).collect::<Vec<_>>().join(", ");
    let anames_json: String = a.action_names.iter().map(|n| format!("{n:?}")).collect::<Vec<_>>().join(", ");
    // The code it was recorded with: read once, written into the manifest header and
    // into every episode's .rrd as the recording property `code_stamp`.
    let code_stamp = match code_stamp_from_env(std::env::var(CODE_STAMP_ENV).ok()) {
        Ok(js) => Some(js),
        Err(why) => {
            eprintln!("[recorder] WARN: no code stamp recorded ({CODE_STAMP_ENV} {why})");
            None
        }
    };
    let manifest_header = header_with_code_stamp(
        format!(
            "  \"fps\": {},\n  \"task\": {:?},\n  \"state_dim\": {},\n  \"action_dim\": {},\n  \"obs_align\": {},\n  \"state_names\": [{}],\n  \"action_names\": [{}],\n  \"dir\": {:?},\n  \"cameras\": [{}]",
            a.fps, a.task, state.state_dim, state.action_dim, a.obs_align, snames_json, anames_json, a.out, cams_json.join(", ")
        ),
        code_stamp.as_deref(),
    );

    let mut eps: Vec<EpisodeRange> = Vec::new();
    let mut cur: Option<EpisodeRange> = None;
    let mut max_index_started: i64 = -1; // highest episode index ever opened — guards boundary-bounce replays
    let mut rec: Option<rerun::RecordingStream> = None; // the current episode's stream
    let mut frame: i64 = 0; // per-episode frame counter (resets each episode)
    let mut drops: u64 = 0;
    let mut last_cam_ts = vec![0u64; cams.len()]; // per-cam last-logged capture ts (dedup)
    let mut consumed = state.write_idx(); // skip pre-existing slots
    let mut manifest_gen: u64 = 0; // event generation covered by the last manifest write

    while !SESSION_END.load(Ordering::SeqCst) {
        // A grade/discard arrived since the last manifest write (typically the
        // operator grading the just-finished take while the ring is idle) →
        // persist it now. Load the generation BEFORE rendering: an event that
        // slips in mid-write bumps it further and triggers one more write.
        let g = ev.gen.load(Ordering::SeqCst);
        if g != manifest_gen {
            let evs = ev.state.lock().unwrap();
            if let Err(e) = write_manifest(&a.manifest, &manifest_header, &eps, &evs) {
                eprintln!("[recorder] WARN: manifest write failed: {e}");
            }
            manifest_gen = g;
        }
        let w = state.write_idx();
        if w < consumed {
            // write_idx went backwards → the ring was re-created under us (a
            // different session re-using the shm name). Resync rather than
            // underflowing the unsigned subtraction (and don't emit garbage).
            consumed = w;
            continue;
        }
        if w == consumed {
            std::thread::sleep(Duration::from_micros(300));
            continue;
        }
        if w - consumed > state.ring_size {
            drops += (w - consumed) - state.ring_size;
            consumed = w - state.ring_size;
        }
        for idx in consumed..w {
            let s = match state.read_index(idx) {
                Some(s) => s,
                None => {
                    drops += 1;
                    continue;
                }
            };
            // New episode index → close the prior recording, open a fresh one (one .rrd
            // per episode). Each gets its own recording-id + static styling, so the file
            // is self-contained and the viewer can scope to it. A boundary bounce (an
            // already-finished index republished out of order) is skipped, not rolled
            // over — reopening its file would truncate the finished take (see
            // episode_transition).
            match episode_transition(cur.as_ref().map(|c| c.index), max_index_started, s.episode_index) {
                Transition::Continue => {}
                Transition::Skip => continue,
                Transition::Rollover => {
                    if let Some(r) = rec.take() {
                        let _ = r.flush_blocking(); // close the prior episode's file
                    }
                    if let Some(c) = cur.take() {
                        // A discarded take's .rrd would otherwise linger until session-end
                        // cleanup — long enough for the hub's file-existence watcher to copy,
                        // register, and upload it the instant THIS next episode's file appears
                        // (it ingests episode_<N> once any later-indexed file exists). Delete
                        // it now, before that next file is created, so the watcher never sees
                        // it. The session-end manifest pass still covers a discard of the very
                        // last episode (no next-episode transition to trigger this).
                        let gen_now = ev.gen.load(Ordering::SeqCst);
                        let evs = ev.state.lock().unwrap();
                        if evs.discarded.contains(&c.index) {
                            let _ = std::fs::remove_file(format!("{}/{}", a.out, c.file));
                        }
                        eps.push(c);
                        // The completed episode goes into the manifest immediately (its
                        // grade merges in via the event-generation check when committed).
                        if let Err(e) = write_manifest(&a.manifest, &manifest_header, &eps, &evs) {
                            eprintln!("[recorder] WARN: manifest write failed: {e}");
                        }
                        manifest_gen = gen_now;
                    }
                    let file = format!("episode_{:03}.rrd", s.episode_index);
                    let r = rerun::RecordingStreamBuilder::new("dm_record")
                        .recording_id(format!("episode-{}", s.episode_index))
                        .save(format!("{}/{}", a.out, file))?;
                    apply_styling(&r, &a.state_names, &a.action_names)?;
                    if let Some(js) = &code_stamp {
                        if let Err(e) = r.send_property("code_stamp", &rerun::TextDocument::new(js.clone())) {
                            eprintln!("[recorder] WARN: code stamp not written into {file}: {e}");
                        }
                    }
                    rec = Some(r);
                    frame = 0;
                    last_cam_ts.iter_mut().for_each(|t| *t = 0); // re-log the first frame of each episode
                    max_index_started = s.episode_index;
                    cur = Some(EpisodeRange {
                        index: s.episode_index,
                        num_frames: 0,
                        start_ts_ns: s.ref_ts_ns,
                        end_ts_ns: s.ref_ts_ns,
                        file,
                    });
                }
            }
            let rec = rec.as_ref().expect("episode stream open");
            rec.set_time_sequence("frame", frame);

            // Cameras: log each at its OWN kernel capture timestamp, deduped —
            // skip when the at-or-before frame hasn't advanced since we last
            // logged it. State arrives at the control rate (~250 Hz) but cameras
            // only update at ~their fps, so without dedup every JPEG would be
            // logged ~5×. Logging at the true capture ts (not the slot ref_ts)
            // keeps the .rrd faithful so the exporter can do a deterministic
            // camera-anchored align=1 join.
            let mut cap_ts: Vec<u64> = Vec::with_capacity(cams.len());
            for (ci, (name, reader, buf)) in cams.iter_mut().enumerate() {
                if let Some(meta) = reader.read_index_at_ts(s.ref_ts_ns, buf) {
                    cap_ts.push(meta.capture_mono_ns);
                    // The image, at its true capture time, deduped (skip if unchanged).
                    if meta.capture_mono_ns != last_cam_ts[ci] {
                        last_cam_ts[ci] = meta.capture_mono_ns;
                        rec.set_duration_secs("real_time", meta.capture_mono_ns as f64 / 1e9);
                        let jpg = tjc.compress_bgr(buf, reader.width as i32, reader.height as i32, a.quality as i32);
                        rec.log(format!("/cam/{name}"), &rerun::EncodedImage::from_file_contents(jpg))?;
                    }
                    // Latency diagnostics, stamped at the sampling tick (ref_ts) so
                    // they line up with the joints: how old the frame was when we
                    // sampled it, and how long the daemon took to decode+publish it.
                    rec.set_duration_secs("real_time", s.ref_ts_ns as f64 / 1e9);
                    let age_ms = s.ref_ts_ns.saturating_sub(meta.capture_mono_ns) as f64 / 1e6;
                    let decode_ms = meta.published_mono_ns.saturating_sub(meta.capture_mono_ns) as f64 / 1e6;
                    rec.log(format!("/diagnostics/image_age_ms/{name}"), &rerun::Scalars::new([age_ms]))?;
                    rec.log(format!("/diagnostics/decode_latency_ms/{name}"), &rerun::Scalars::new([decode_ms]))?;
                }
            }
            // Inter-camera skew = FULL SPREAD (newest − oldest capture) across all
            // cameras at this sample — the worst-case misalignment of the
            // free-running/unsynced cameras, not a pairwise or anchor-relative delta.
            if cap_ts.len() >= 2 {
                let skew_ms = (cap_ts.iter().max().unwrap() - cap_ts.iter().min().unwrap()) as f64 / 1e6;
                rec.set_duration_secs("real_time", s.ref_ts_ns as f64 / 1e9);
                rec.log("/diagnostics/inter_camera_skew_ms", &rerun::Scalars::new([skew_ms]))?;
            }
            // State/action at the joint sample's own timestamp. One named scalar
            // entity per motor → one timeline per motor in the viewer (unfold
            // /observation/state). The exporter reassembles the vectors from
            // these columns in manifest (state_names) order.
            rec.set_duration_secs("real_time", s.ref_ts_ns as f64 / 1e9);
            for (i, &v) in s.state.iter().enumerate() {
                rec.log(
                    format!("/observation/state/{}", a.state_names[i].replace('/', "_")),
                    &rerun::Scalars::new([v as f64]),
                )?;
            }
            for (i, &v) in s.action.iter().enumerate() {
                rec.log(
                    format!("/action/{}", a.action_names[i].replace('/', "_")),
                    &rerun::Scalars::new([v as f64]),
                )?;
            }
            // Rollout phase + intervention, stamped at the joint sample's time so
            // they line up with state/action. Only logged for policy rollouts
            // (control_phase >= 0); plain teleop recordings publish PHASE_NONE and
            // therefore carry no /intervention or /control_phase timeline, so the
            // exporter adds those columns only when they really exist.
            if s.control_phase >= 0 {
                rec.log("/control_phase", &rerun::Scalars::new([s.control_phase as f64]))?;
                let intervening = (s.control_phase == ring::PHASE_CORRECTING) as i32;
                rec.log("/intervention", &rerun::Scalars::new([intervening as f64]))?;
            }

            if let Some(c) = cur.as_mut() {
                c.num_frames += 1;
                c.end_ts_ns = s.ref_ts_ns;
            }
            frame += 1;
        }
        consumed = w;
    }
    if let Some(c) = cur.take() {
        eps.push(c);
    }
    if let Some(r) = rec.take() {
        let tf = Instant::now();
        r.flush_blocking()?; // close the final episode's file
        eprintln!("[recorder] flush_blocking {:.1} ms", tf.elapsed().as_secs_f64() * 1e3);
    }

    // ── final manifest (delete discarded episodes' files, attach last grades) ──
    // Mid-session writes already persisted everything up to the last rollover /
    // grade event; this pass folds in the final episode + any grade that raced
    // session_end, and deletes a last-episode discard's file (no next-episode
    // rollover ever fired for it).
    let evs = ev.state.lock().unwrap();
    let mut kept = 0;
    for e in &eps {
        if evs.discarded.contains(&e.index) {
            let _ = std::fs::remove_file(format!("{}/{}", a.out, e.file)); // discarded → delete its file
        } else {
            kept += 1;
        }
    }
    write_manifest(&a.manifest, &manifest_header, &eps, &evs)?;

    let total: i64 = eps.iter().map(|e| e.num_frames).sum();
    eprintln!(
        "[recorder] done: {} episodes ({} kept, {} discarded), {} frames, {} cam(s), state-drops={} -> {}/ (manifest {})",
        eps.len(), kept, eps.len() - kept, total, cams.len(), drops, a.out, a.manifest
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn manifest_lists_completed_non_discarded_with_grades() {
        let dir = std::env::temp_dir().join(format!("dm_recorder_test_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mpath = dir.join("session.json");
        let eps = vec![
            EpisodeRange { index: 0, num_frames: 10, start_ts_ns: 1, end_ts_ns: 2, file: "episode_000.rrd".into() },
            EpisodeRange { index: 1, num_frames: 20, start_ts_ns: 3, end_ts_ns: 4, file: "episode_001.rrd".into() },
            EpisodeRange { index: 2, num_frames: 30, start_ts_ns: 5, end_ts_ns: 6, file: "episode_002.rrd".into() },
        ];
        let mut evs = EventState::default();
        evs.grades.insert(0, 4.0);
        evs.discarded.insert(1);
        write_manifest(mpath.to_str().unwrap(), "  \"fps\": 50", &eps, &evs).unwrap();
        let s = std::fs::read_to_string(&mpath).unwrap();
        assert!(s.contains("\"episode_index\": 0") && s.contains("\"quality\": 4"));
        assert!(!s.contains("episode_001"), "discarded episode must not be listed");
        assert!(s.contains("\"episode_index\": 2") && s.contains("\"quality\": null"));
        // Atomic write: no temp file left behind.
        assert!(!dir.join("session.json.tmp").exists());
        // Re-write (a later grade commit) replaces, not appends.
        evs.grades.insert(2, 1.5);
        write_manifest(mpath.to_str().unwrap(), "  \"fps\": 50", &eps, &evs).unwrap();
        let s2 = std::fs::read_to_string(&mpath).unwrap();
        assert!(s2.contains("\"quality\": 1.5"));
        assert_eq!(s2.matches("episode_index").count(), 2);
        assert!(is_json(&s2), "manifest is not valid JSON:\n{s2}");

        // With a code stamp the header gains a top-level object and stays valid JSON.
        let stamp = r#"{"code_branch":"main","code_commit":"0123abc","code_dirty":false,"dev_toggles":["a","b"],"stamp_source":"hub"}"#;
        let header = header_with_code_stamp("  \"fps\": 50,\n  \"cameras\": [{\"name\": \"top\"}]".into(), Some(stamp));
        write_manifest(mpath.to_str().unwrap(), &header, &eps, &evs).unwrap();
        let s3 = std::fs::read_to_string(&mpath).unwrap();
        assert!(is_json(&s3), "manifest with code_stamp is not valid JSON:\n{s3}");
        assert!(s3.contains(&format!("\"code_stamp\": {stamp}")));
        assert_eq!(header_with_code_stamp("  \"fps\": 50".into(), None), "  \"fps\": 50");
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn code_stamp_from_env_takes_one_line_json_objects_only() {
        let ok = r#"{"code_commit":"0123abc","stamp_source":"recorder"}"#;
        assert_eq!(code_stamp_from_env(Some(ok.into())), Ok(ok.to_string()));
        assert_eq!(code_stamp_from_env(Some(format!("  {ok}\n"))), Ok(ok.to_string()));
        assert!(code_stamp_from_env(None).is_err());
        assert!(code_stamp_from_env(Some("".into())).is_err());
        assert!(code_stamp_from_env(Some("   ".into())).is_err());
        assert!(code_stamp_from_env(Some("[1, 2]".into())).is_err());
        assert!(code_stamp_from_env(Some("\"text\"".into())).is_err());
        assert!(code_stamp_from_env(Some("{\"a\": 1,\n\"b\": 2}".into())).is_err());
        let long = format!("{{\"a\": \"{}\"}}", "x".repeat(CODE_STAMP_MAX_BYTES));
        assert!(code_stamp_from_env(Some(long)).is_err());
        // Shaped like an object but not JSON: never written into the manifest.
        for bad in [
            r#"{"a": NaN}"#,
            r#"{"a": Infinity}"#,
            r#"{"a": 1,}"#,
            r#"{"a" 1}"#,
            r#"{"a": "x"} {"b": 2}"#,
            r#"{"a": "unterminated}"#,
            r#"{"a": "\q"}"#,
            r#"{"a": 01}"#,
            r#"{"a": tru}"#,
            "{\"a\": \"tab\there\"}",
        ] {
            assert_eq!(code_stamp_from_env(Some(bad.into())), Err("not valid JSON"), "{bad}");
        }
        let deep = format!("{{\"a\": {}1{}}}", "[".repeat(JSON_MAX_DEPTH + 1), "]".repeat(JSON_MAX_DEPTH + 1));
        assert_eq!(code_stamp_from_env(Some(deep)), Err("not valid JSON"));
        let fine = r#"{"a": [1, -2.5e3, true, false, null, "\u00e9\n", {"b": {}}], "c": 0}"#;
        assert_eq!(code_stamp_from_env(Some(fine.into())), Ok(fine.to_string()));
    }

    #[test]
    fn episode_transition_skips_boundary_bounce() {
        // Clean monotonic stream 0,0,1,1: one rollover per new index, no skips.
        assert_eq!(episode_transition(None, -1, 0), Transition::Rollover);
        assert_eq!(episode_transition(Some(0), 0, 0), Transition::Continue);
        assert_eq!(episode_transition(Some(0), 0, 1), Transition::Rollover);
        assert_eq!(episode_transition(Some(1), 1, 1), Transition::Continue);

        // The live-observed boundary bounce N, N+1, N, N+1: after N+1 is open, the
        // replayed N must be SKIPPED (a rollover would reopen and truncate N's take),
        // and the trailing N+1 continues the same open episode.
        let n = 69_i64;
        assert_eq!(episode_transition(Some(n), n, n + 1), Transition::Rollover); // open N+1
        assert_eq!(episode_transition(Some(n + 1), n + 1, n), Transition::Skip); // replayed N: drop
        assert_eq!(episode_transition(Some(n + 1), n + 1, n + 1), Transition::Continue); // real N+1 tail
        // Any older replayed index is skipped too, never reopened.
        assert_eq!(episode_transition(Some(n + 1), n + 1, n - 5), Transition::Skip);
    }
}
