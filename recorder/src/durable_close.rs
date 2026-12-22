//! Explicitly sealed trial recordings. Used only by the online recorder.

use rerun::external::re_log_encoding::{rrd::EncodingOptions, Encoder};
use rerun::log::LogMsg;
use rerun::sink::{LogSink, SinkFlushError};
use std::fs::{self, File};
use std::io::{self, Write};
use std::os::unix::fs::PermissionsExt;
use std::os::unix::net::{SocketAddr, UnixDatagram};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::Duration;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Seal {
    pub episode: i64,
    pub first: u64,
    pub end: u64,
    pub grade: Option<u8>,
}

impl Seal {
    pub fn parse(words: &[&str]) -> io::Result<Self> {
        match words {
            ["seal", episode, first, end, grade] => {
                let seal = Self {
                    episode: episode.parse().map_err(io::Error::other)?,
                    first: first.parse().map_err(io::Error::other)?,
                    end: end.parse().map_err(io::Error::other)?,
                    grade: match *grade {
                        "0" => Some(0),
                        "1" => Some(1),
                        "discard" => None,
                        _ => return Err(invalid("seal grade must be 0, 1 or discard")),
                    },
                };
                if seal.episode >= 0
                    && seal.first <= seal.end
                    && (seal.grade.is_none() || seal.first < seal.end)
                {
                    return Ok(seal);
                }
                Err(invalid("invalid seal index or cutoff"))
            }
            _ => Err(invalid(
                "expected seal <attempt_index> <first> <end> <grade|discard>",
            )),
        }
    }

    pub fn validate_consumed(
        self,
        episode: i64,
        first: u64,
        end: u64,
        frames: i64,
    ) -> io::Result<()> {
        if self.episode != episode
            || self.first != first
            || self.end != end
            || u64::try_from(frames).ok() != Some(self.end - self.first)
        {
            return Err(invalid(
                "trial does not cover exactly the requested state ring slots",
            ));
        }
        Ok(())
    }

    pub fn ack(self, socket: &UnixDatagram, address: &SocketAddr) {
        let ack = format!("sealed {} {} {}", self.episode, self.first, self.end);
        if let Err(error) = socket.send_to_addr(ack.as_bytes(), address) {
            // The caller can resend the same seal to get its acknowledgement.
            eprintln!("[recorder] could not acknowledge sealed trial: {error}");
        }
    }
}

pub fn invalid(message: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message)
}

pub fn bind_socket(path: &str) -> io::Result<UnixDatagram> {
    let socket = UnixDatagram::bind(path)?;
    fs::set_permissions(path, fs::Permissions::from_mode(0o600))?;
    socket.set_nonblocking(true)?;
    Ok(socket)
}

/// Rerun's normal FileSink reports flush failures but writes its footer when
/// dropped and only logs footer failures. Here both failures reach the caller.
struct CheckedEncoder {
    encoder: Option<Encoder<File>>,
    error: Option<String>,
}

#[derive(Clone)]
struct CheckedSink(Arc<Mutex<CheckedEncoder>>);

impl LogSink for CheckedSink {
    fn send(&self, message: LogMsg) {
        let mut state = self.0.lock().unwrap();
        if state.error.is_none() {
            let result = state
                .encoder
                .as_mut()
                .expect("open writer")
                .append(&message);
            if let Err(error) = result {
                state.error = Some(error.to_string());
            }
        }
    }

    fn flush_blocking(&self, _timeout: Duration) -> Result<(), SinkFlushError> {
        let mut state = self.0.lock().unwrap();
        if let Some(error) = &state.error {
            return Err(SinkFlushError::failed(error));
        }
        if let Some(encoder) = state.encoder.as_mut() {
            encoder
                .flush_blocking()
                .map_err(|error| SinkFlushError::failed(error.to_string()))?;
        }
        Ok(())
    }
}

pub struct Writer {
    path: PathBuf,
    sink: CheckedSink,
}

impl Writer {
    pub fn open(
        out: &Path,
        file: &str,
        stream: rerun::RecordingStreamBuilder,
    ) -> Result<(rerun::RecordingStream, Self), Box<dyn std::error::Error>> {
        if std::env::var_os("_RERUN_TEST_FORCE_SAVE").is_some() {
            return Err(invalid("durable recording disallows forced Rerun output").into());
        }
        let path = out.join(format!(".{file}.partial"));
        let file = File::create_new(&path)?;
        let encoder = Encoder::new_eager(
            rerun::build_info().version,
            EncodingOptions::PROTOBUF_COMPRESSED,
            file,
        )?;
        let sink = CheckedSink(Arc::new(Mutex::new(CheckedEncoder {
            encoder: Some(encoder),
            error: None,
        })));
        // A buffered stream has captured its initialization messages; set_sink
        // forwards them to this sink before it forwards subsequent log calls.
        let stream = stream.buffered()?;
        if !stream.is_enabled() {
            return Err(invalid("durable recording needs Rerun enabled").into());
        }
        stream.set_sink(Box::new(sink.clone()));
        Ok((stream, Self { path, sink }))
    }

    pub fn finish(
        self,
        stream: rerun::RecordingStream,
        destination: Option<&Path>,
    ) -> Result<u64, Box<dyn std::error::Error>> {
        stream.flush_blocking()?;
        drop(stream);
        let mut state = self.sink.0.lock().unwrap();
        if let Some(error) = state.error.take() {
            return Err(io::Error::other(error).into());
        }
        let mut encoder = state.encoder.take().expect("open writer");
        encoder.finish()?;
        encoder.flush_blocking()?;
        let file = encoder.into_inner()?;
        let bytes = file.metadata()?.len();
        if let Some(destination) = destination {
            file.sync_all()?;
            drop(file);
            // Create the final name without overwriting an existing trial.
            fs::hard_link(&self.path, destination)?;
            fs::remove_file(&self.path)?;
            sync_parent(destination)?;
        } else {
            drop(file);
            fs::remove_file(&self.path)?;
            sync_parent(&self.path)?;
        }
        Ok(bytes)
    }
}

pub fn sync_parent(path: &Path) -> io::Result<()> {
    let parent = path.parent().filter(|p| !p.as_os_str().is_empty());
    File::open(parent.unwrap_or_else(|| Path::new(".")))?.sync_all()
}

pub fn publish_receipt(
    out: &Path,
    seal: Seal,
    file: &str,
    bytes: u64,
    start_ns: u64,
    end_ns: u64,
) -> io::Result<()> {
    let name = format!("episode_{:03}.closed.json", seal.episode);
    let staged = out.join(format!(".{name}.partial"));
    let final_path = out.join(&name);
    let grade = seal
        .grade
        .ok_or_else(|| invalid("discard has no receipt"))?;
    let mut receipt = File::create_new(&staged)?;
    writeln!(
        receipt,
        "{{\"version\":1,\"episode_index\":{},\"first_write_idx\":{},\"end_write_idx_exclusive\":{},\"grade\":{},\"file\":{:?},\"bytes\":{},\"start_ts_ns\":{},\"end_ts_ns\":{}}}",
        seal.episode, seal.first, seal.end, grade, file, bytes, start_ns, end_ns,
    )?;
    receipt.sync_all()?;
    drop(receipt);
    fs::hard_link(&staged, &final_path)?;
    fs::remove_file(staged)?;
    sync_parent(&final_path)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn seal_requires_binary_grade_and_complete_matching_cut() {
        let seal = Seal::parse(&["seal", "4", "12", "15", "1"]).unwrap();
        assert!(seal.validate_consumed(4, 12, 15, 3).is_ok());
        assert!(seal.validate_consumed(3, 12, 15, 3).is_err());
        assert!(seal.validate_consumed(4, 12, 15, 2).is_err());
        assert!(seal.validate_consumed(4, 12, 16, 3).is_err());
        assert!(Seal::parse(&["seal", "4", "12", "15", "0.25"]).is_err());
        assert!(Seal::parse(&["seal", "4", "12", "12", "1"]).is_err());
        assert!(Seal::parse(&["seal", "4", "12", "12", "discard"]).is_ok());
    }
}
