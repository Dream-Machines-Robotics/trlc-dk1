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

mod durable_close;
mod ring;
mod tj;
use durable_close::{invalid, Seal};
use ring::{CameraRingReader, StateRingReader};
use tj::TjCompressor;

use std::collections::{HashMap, HashSet};
use std::io::Write;
use std::os::unix::net::{SocketAddr, UnixDatagram};
use std::path::Path;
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
    durable_close: bool,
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
        durable_close: false,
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
            "--durable-close" => a.durable_close = true,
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
    if std::env::args().skip(1).eq(["--capabilities"]) {
        println!("durable-close-v1");
        return Ok(());
    }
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
    if !a.durable_close {
        spawn_event_thread(&a.event_socket, ev.clone());
    }

    let tjc = TjCompressor::new();
    std::fs::create_dir_all(&a.out)?;  // --out is now a DIRECTORY of per-episode .rrd files
    if a.durable_close {
        durable_close::sync_parent(Path::new(&a.out))?;
    }

    // Static manifest fields, rendered once — write_manifest only re-renders the
    // per-episode list (the one part that changes during a session).
    let cams_json: Vec<String> = cams.iter().map(|(name, r, _)|
        format!("{{\"name\": {:?}, \"width\": {}, \"height\": {}}}", name, r.width, r.height)).collect();
    let snames_json: String = a.state_names.iter().map(|n| format!("{n:?}")).collect::<Vec<_>>().join(", ");
    let anames_json: String = a.action_names.iter().map(|n| format!("{n:?}")).collect::<Vec<_>>().join(", ");
    let manifest_header = format!(
        "  \"fps\": {},\n  \"task\": {:?},\n  \"state_dim\": {},\n  \"action_dim\": {},\n  \"obs_align\": {},\n  \"state_names\": [{}],\n  \"action_names\": [{}],\n  \"dir\": {:?},\n  \"cameras\": [{}]",
        a.fps, a.task, state.state_dim, state.action_dim, a.obs_align, snames_json, anames_json, a.out, cams_json.join(", ")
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
    let mut durable_writer: Option<durable_close::Writer> = None;
    let mut first_write_idx = 0;
    let mut pending_seal: Option<(Seal, SocketAddr)> = None;
    let mut last_sealed = None;
    let durable_socket = a.durable_close
        .then(|| durable_close::bind_socket(&a.event_socket)).transpose()?;

    while !SESSION_END.load(Ordering::SeqCst) {
        if let Some(socket) = &durable_socket {
            let mut buf = [0u8; 512];
            match socket.recv_from(&mut buf) {
                Ok((n, _)) if &buf[..n] == b"session_end" => break,
                Ok((n, address)) if address.as_pathname().is_some() => {
                    if &buf[..n] == b"ready" {
                        let _ = socket.send_to_addr(b"durable-close-v1", &address);
                        continue;
                    }
                    let message = std::str::from_utf8(&buf[..n])?;
                    let words = message.split_whitespace().collect::<Vec<_>>();
                    let seal = Seal::parse(&words)?;
                    if Some(seal) == last_sealed {
                        seal.ack(socket, &address);
                    } else {
                        if pending_seal.as_ref().is_some_and(|(pending, _)| seal != *pending)
                            || last_sealed.is_some_and(|last| seal.episode <= last.episode)
                        {
                            return Err(invalid("conflicting seal or already closed trial").into());
                        }
                        pending_seal = Some((seal, address));
                    }
                }
                Ok(_) => return Err(invalid("seal sender must bind a reply socket").into()),
                Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => (),
                Err(error) => return Err(error.into()),
            }
        }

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
        if let Some((seal, _)) = pending_seal.as_ref() {
            if w > seal.end {
                return Err(invalid("publisher advanced beyond authorized trial cutoff").into());
            }
            if consumed == seal.end {
                let (seal, address) = pending_seal.take().expect("seal pending");
                let out = Path::new(&a.out);
                if let Some(c) = cur.take() {
                    seal.validate_consumed(c.index, first_write_idx, consumed, c.num_frames)?;
                    let destination = out.join(&c.file);
                    let bytes = durable_writer.take().expect("durable writer open").finish(
                        rec.take().expect("recording stream open"),
                        seal.grade.map(|_| destination.as_path()),
                    )?;
                    if let Some(grade) = seal.grade {
                        let mut evs = ev.state.lock().unwrap();
                        evs.grades.insert(c.index, grade.into());
                        let (file, start_ns, end_ns) = (c.file.clone(), c.start_ts_ns, c.end_ts_ns);
                        eps.push(c);
                        write_manifest(&a.manifest, &manifest_header, &eps, &evs)?;
                        let manifest = Path::new(&a.manifest);
                        std::fs::File::open(manifest)?.sync_all()?;
                        durable_close::sync_parent(manifest)?;
                        durable_close::publish_receipt(out, seal, &file, bytes, start_ns, end_ns)?;
                    }
                } else if seal.grade.is_some() || seal.first != seal.end {
                    return Err(invalid("trial to seal has no recording").into());
                }
                max_index_started = seal.episode;
                last_sealed = Some(seal);
                seal.ack(durable_socket.as_ref().expect("durable socket"), &address);
            }
        }
        if w < consumed {
            if a.durable_close {
                return Err(invalid("state ring reset while recording").into());
            }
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
            if a.durable_close {
                return Err(invalid("unread trial samples were overwritten").into());
            }
            drops += (w - consumed) - state.ring_size;
            consumed = w - state.ring_size;
        }
        for idx in consumed..w {
            let s = match state.read_index(idx) {
                Some(s) if a.durable_close && s.seq != idx => {
                    return Err(invalid("unexpected trial sample sequence").into());
                }
                Some(s) => s,
                None => {
                    if a.durable_close {
                        return Err(invalid("could not read trial sample").into());
                    }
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
                Transition::Skip if a.durable_close => {
                    return Err(invalid("publisher wrote to a sealed trial").into());
                }
                Transition::Skip => continue,
                Transition::Rollover => {
                    if a.durable_close && cur.is_some() {
                        return Err(invalid("new trial started before the previous seal").into());
                    }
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
                    let stream = rerun::RecordingStreamBuilder::new("dm_record")
                        .recording_id(format!("episode-{}", s.episode_index));
                    let r = if a.durable_close {
                        let (r, writer) = durable_close::Writer::open(Path::new(&a.out), &file, stream)?;
                        durable_writer = Some(writer);
                        first_write_idx = idx;
                        r
                    } else {
                        stream.save(format!("{}/{}", a.out, file))?
                    };
                    apply_styling(&r, &a.state_names, &a.action_names)?;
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
    if a.durable_close {
        // A safety stop or lost controller can leave an unsealed partial file.
        // Only an explicit completed seal can make it a learner input.
        return Ok(());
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
        std::fs::remove_dir_all(&dir).ok();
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
