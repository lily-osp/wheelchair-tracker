//! SIM7600CE-T AT transport, async.
//!
//! Ported from `Sim7600At.{h,cpp}`, which was verified against firmware
//! LE20B05SIM7600M22 (AT+CSUB: MDM9x07_LE20_S_22_V1.14_240221) over USB.
//! The pure parsing/classification/validation logic lives in `at.rs` and is
//! host-tested; this module is the timing/transport glue that needs a real
//! UART. Bench-checklist item before trusting it on hardware.
//!
//! Hardware notes baked in from that testing:
//!   - GNSS is AT+CGPS, NOT AT+CGNSPWR.
//!   - AT+CGPSNMEAPORTCFG=3 wedges the AT port. Use 1 (or skip NMEA - this
//!     firmware never reads NMEA).
//!   - AT+CIFSR is broken; use AT+CGPADDR.
//!   - With echo off, action-form commands return BARE values.
//!   - +CPIN/+CEREG must not be filtered as URCs.

use core::fmt::Write as _;

use embassy_time::{Duration, Instant, Timer, with_timeout};
use esp_hal::uart::Uart;
use heapless::{String, Vec as HVec};

use crate::at::{
    AtResult, LINE_CAP, LineBuffer, LineKind, classify, cme_code, field, find, first_non_empty,
    valid_apn, valid_body, valid_number,
};

pub const MAX_LINES: usize = 8;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModemError {
    Timeout,
    Rejected,
    Uart,
    /// Value rejected by local validation (line protocol injection guard).
    InvalidValue,
}

pub struct CommandOutput {
    pub res: AtResult,
    pub lines: HVec<String<LINE_CAP>, MAX_LINES>,
    pub urcs: HVec<String<LINE_CAP>, 4>,
}

impl CommandOutput {
    const fn empty() -> Self {
        Self {
            res: AtResult::EMPTY,
            lines: HVec::new(),
            urcs: HVec::new(),
        }
    }

    /// First line with `prefix`.
    pub fn line_with(&self, prefix: &str) -> Option<&str> {
        let strs: HVec<&str, MAX_LINES> = HVec::from_iter(self.lines.iter().map(|s| s.as_str()));
        find(strs.iter().copied(), prefix)
    }

    pub fn value(&self, prefix: &str, index: usize) -> String<64> {
        match self.line_with(prefix) {
            Some(l) => field(l, index),
            None => String::new(),
        }
    }

    /// First non-empty payload line - for bare-value action replies.
    pub fn bare_value(&self) -> Option<&str> {
        let strs: HVec<&str, MAX_LINES> = HVec::from_iter(self.lines.iter().map(|s| s.as_str()));
        first_non_empty(strs.iter().copied())
    }
}

pub struct Sim7600<'d> {
    uart: &'d mut Uart<'d, esp_hal::Async>,
    timeout: Duration,
    retries: u8,
    buf: LineBuffer,
}

impl<'d> Sim7600<'d> {
    pub fn new(uart: &'d mut Uart<'d, esp_hal::Async>, timeout: Duration, retries: u8) -> Self {
        let mut this = Self {
            uart,
            timeout,
            retries,
            buf: LineBuffer::new(),
        };
        this.drain();
        this
    }

    /// Writes every byte to the async UART. `Uart::write` only fills the
    /// hardware TX FIFO (~128 bytes) and may return a short count, so callers
    /// must loop; all commands/URLs/HTTP bodies go through this path.
    async fn write_all(&mut self, bytes: &[u8]) -> Result<(), ModemError> {
        let mut remaining = bytes;
        while !remaining.is_empty() {
            match self.uart.write_async(remaining).await {
                Ok(0) => return Err(ModemError::Uart),
                Ok(n) => remaining = &remaining[n..],
                Err(_) => return Err(ModemError::Uart),
            }
        }
        Ok(())
    }

    /// Raw byte write for protocols with their own framing (AT+HTTPDATA body,
    /// AT+HTTPACTION URC wait). Writes the complete slice.
    pub async fn write_raw(&mut self, bytes: &[u8]) -> Result<(), ModemError> {
        self.write_all(bytes).await
    }

    /// Discards buffered input - after a baud change or a hard reset.
    pub fn drain(&mut self) {
        self.buf.reset();
        let mut sink = [0u8; 64];
        // `read` waits for data; only `read_buffered` drains without hanging.
        while self
            .uart
            .read_buffered(&mut sink)
            .map(|n| n > 0)
            .unwrap_or(false)
        {}
    }

    /// Sends one command and reads to the first terminal result code, with
    /// internal timeout-retry: a real ERROR will not fix itself, only a
    /// timeout is retried, with a bare CR to resync the stream (mirrors the
    /// C++ `command()`).
    pub async fn command(&mut self, cmd: &str, timeout: Option<Duration>) -> CommandOutput {
        let t = timeout.unwrap_or(self.timeout);
        for attempt in 0..=self.retries {
            let out = self.send_and_read(cmd, t).await;
            if !out.res.timed_out || attempt == self.retries {
                return out;
            }
            // Timed out: the module is mid-reply. A bare CR resyncs.
            Timer::after_millis(20).await;
            self.buf.reset();
            let _ = self.write_all(b"\r\n").await;
            self.buf.reset();
            Timer::after_millis(100 * (attempt as u64 + 1)).await;
        }
        CommandOutput::empty()
    }

    pub async fn ok(&mut self, cmd: &str) -> bool {
        self.command(cmd, None).await.res.ok
    }

    /// `(ok, timed_out)` without handing the large CommandOutput to callers.
    pub async fn ok_or_timed_out(&mut self, cmd: &str) -> (bool, bool) {
        let out = self.command(cmd, None).await;
        (out.res.ok, out.res.timed_out)
    }

    /// Wait for the module to answer AT. Call after pulsing PWRKEY.
    pub async fn sync(&mut self, attempts: u8, delay_ms: u32) -> bool {
        for _ in 0..attempts {
            let out = self.send_and_read("AT", Duration::from_millis(1000)).await;
            if out.res.ok {
                return true;
            }
            self.drain();
            Timer::after_millis(delay_ms as u64).await;
        }
        false
    }

    /// Bring-up: echo off, qualified errors, SMS text mode, never sleep.
    pub async fn bring_up(&mut self, apn: Option<&str>) -> bool {
        self.drain();
        if !self.ok("AT").await {
            return false;
        }
        for cmd in [
            "ATE0", // echo off: bare replies follow
            "AT+CMEE=2",
            "AT+CMGF=1",
            "AT+CSCS=\"GSM\"",
            "AT+CNMI=2,1", // new SMS as +CMTI on the AT port
            "AT+CSCLK=0",  // never sleep under us
        ] {
            if !self.ok(cmd).await {
                return false;
            }
        }
        match apn {
            Some(a) if !a.is_empty() => self.set_apn(a).await,
            _ => true,
        }
    }

    pub async fn set_apn(&mut self, apn: &str) -> bool {
        if !valid_apn(apn) {
            return false;
        }
        let mut cmd = String::<96>::new();
        let _ = write!(cmd, "AT+CGDCONT=1,\"IP\",\"{}\"", apn);
        self.ok(cmd.as_str()).await
    }

    /// RSSI in dBm, -999 when the modem reports unknown.
    pub async fn signal(&mut self) -> i32 {
        let out = self.command("AT+CSQ", None).await;
        if !out.res.ok {
            return -999;
        }
        let v: i32 = out.value("+CSQ", 0).parse().unwrap_or(99);
        if v == 99 { -999 } else { -113 + 2 * v }
    }

    /// Registered: home (1) or roaming (5).
    pub async fn is_registered(&mut self) -> bool {
        let out = self.command("AT+CEREG?", None).await;
        if !out.res.ok {
            return false;
        }
        let stat: i32 = out.value("+CEREG", 1).parse().unwrap_or(0);
        stat == 1 || stat == 5
    }

    pub async fn is_attached(&mut self) -> bool {
        let out = self.command("AT+CGATT?", None).await;
        out.res.ok && out.value("+CGATT", 0) == "1"
    }

    /// SIM status, e.g. "READY".
    pub async fn sim_status(&mut self) -> String<32> {
        let v = self.command("AT+CPIN?", None).await.value("+CPIN", 0);
        let mut s = String::new();
        let _ = s.push_str(v.as_str());
        s
    }

    /// Manufacturer / model / firmware. With echo off these reply bare, so
    /// take the first non-empty payload line rather than a "+CGMR:"-style
    /// prefix.
    pub async fn info(&mut self) -> Option<(String<48>, String<32>, String<48>)> {
        let mfg = self.command("AT+CGMI", None).await;
        let mdl = self.command("AT+CGMM", None).await;
        let fw = self.command("AT+CGMR", None).await;
        if !(mfg.res.ok && mdl.res.ok && fw.res.ok) {
            return None;
        }
        let mut model = String::<32>::new();
        let _ = model.push_str(mdl.bare_value().unwrap_or(""));
        if model.is_empty() {
            return None;
        }
        // CGMR is prefixed ("+CGMR: ...") on this firmware; CGMI/CGMM are bare.
        let fw_str = fw.value("+CGMR", 0);
        let fw_out = if fw_str.is_empty() {
            fw.bare_value().unwrap_or("")
        } else {
            fw_str.as_str()
        };
        Some((str_s(mfg.bare_value().unwrap_or("")), model, str_s(fw_out)))
    }

    /// GNSS power with NMEA routed to the modem's own port (1) - never 3,
    /// which wedges the AT channel.
    pub async fn gnss_on(&mut self) -> bool {
        // Idempotent: on firmware LE20B05SIM7600M22, AT+CGPS=1 returns ERROR
        // when GNSS is already on, so probe first.
        let st = self.command("AT+CGPS?", None).await;
        if st.res.ok && st.value("+CGPS", 0) == "1" {
            return true;
        }
        if !self.ok("AT+CGPSNMEAPORTCFG=1").await {
            return false;
        }
        self.ok("AT+CGPS=1").await
    }

    pub async fn gnss_off(&mut self, settle_ms: u32) {
        let _ = self.ok("AT+CGPS=0").await;
        if settle_ms > 0 {
            Timer::after_millis(settle_ms as u64).await;
        }
    }

    /// Polls AT+CGNSSINFO (falls back to AT+CGPSINFO on ERROR; the exact
    /// capability set of this firmware build is unverified - issue #7).
    pub async fn position(&mut self) -> Option<crate::gpsinfo::Fix> {
        let out = self.command("AT+CGNSSINFO", None).await;
        if out.res.ok
            && let Some(l) = out.line_with("+CGNSSINFO")
        {
            return crate::gpsinfo::parse_position_line(l);
        }
        let out = self.command("AT+CGPSINFO", None).await;
        out.line_with("+CGPSINFO")
            .and_then(crate::gpsinfo::parse_position_line)
    }

    /// Sends one SMS; returns the message reference.
    pub async fn sms_send(&mut self, number: &str, text: &str) -> Result<u16, ModemError> {
        let Some(clean) = valid_number(number) else {
            return Err(ModemError::InvalidValue);
        };
        if !valid_body(text) {
            return Err(ModemError::InvalidValue);
        }

        let mut cmd = String::<48>::new();
        let _ = write!(cmd, "AT+CMGS=\"{}\"", clean);

        // Phase 1: send, wait for the '>' prompt. The prompt is a bare '>'
        // with no trailing newline, so a line-only reader would block until
        // the body is sent. Scan bytes directly, while still classifying any
        // complete error line (e.g. a rejected number).
        self.buf.reset();
        self.write_all(cmd.as_bytes()).await?;
        self.write_all(b"\r\n").await?;
        if let Err(e) = self.wait_prompt(b'>', Duration::from_millis(20_000)).await {
            // Abort input mode in case the prompt timed out after partially
            // arriving; ESC is harmless if the modem already rejected.
            let _ = self.write_all(b"\x1b").await;
            self.drain();
            return Err(e);
        }
        self.buf.reset();
        // Phase 2: body plus CR before Ctrl-Z; without the CR some firmware
        // includes it in the message.
        self.write_all(text.as_bytes()).await?;
        self.write_all(b"\r\x1a").await?;
        // Phase 3: normal terminating result code.
        let out = self.read_lines(Duration::from_millis(20_000)).await;
        if !out.res.ok {
            return Err(if out.res.timed_out {
                ModemError::Timeout
            } else {
                ModemError::Rejected
            });
        }
        out.value("+CMGS", 0)
            .parse()
            .map_err(|_| ModemError::Rejected)
    }

    /// Idempotent power-on probe: true when the module answers.
    pub async fn answers(&mut self) -> bool {
        self.send_and_read("AT", Duration::from_millis(700))
            .await
            .res
            .ok
    }

    /// Dials the PPP data connection; returns once the stream is binary.
    pub async fn dial(&mut self, timeout: Duration) -> Result<(), ModemError> {
        self.write_all(b"ATD*99***1#\r\n").await?;
        let deadline = Instant::now() + timeout;
        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.as_ticks() == 0 {
                return Err(ModemError::Timeout);
            }
            let mut chunk = [0u8; 128];
            match with_timeout(remaining, self.uart.read_async(&mut chunk)).await {
                Ok(Ok(n)) => {
                    let mut pending: [String<LINE_CAP>; MAX_LINES] =
                        core::array::from_fn(|_| String::new());
                    let got = self.buf.feed(&chunk[..n], &mut pending);
                    for line in &pending[..got] {
                        // SIMCom appends the DTE speed ("CONNECT 115200") on
                        // some builds; the prefix is what matters.
                        if line
                            .get(..7)
                            .is_some_and(|head| head.eq_ignore_ascii_case("CONNECT"))
                        {
                            return Ok(());
                        }
                        if classify(line) == LineKind::Err {
                            return Err(ModemError::Rejected);
                        }
                    }
                }
                Ok(Err(_)) => return Err(ModemError::Uart),
                Err(_) => return Err(ModemError::Timeout),
            }
        }
    }

    /// Reads lines until one starts with `prefix` (case-insensitive). Used for
    /// non-terminal replies: the `DOWNLOAD` prompt and `+HTTPACTION` URCs.
    pub async fn wait_line(&mut self, prefix: &str, timeout: Duration) -> Option<String<LINE_CAP>> {
        self.wait_line_result(prefix, timeout).await.ok()
    }

    /// Like `wait_line`, but returns a qualified `ERROR` line immediately as
    /// `Rejected` instead of waiting out the whole timeout; `Timeout`/`Uart`
    /// are likewise distinct from a stale/unrelated line.
    pub async fn wait_line_result(
        &mut self,
        prefix: &str,
        timeout: Duration,
    ) -> Result<String<LINE_CAP>, ModemError> {
        let mut pending: [String<LINE_CAP>; MAX_LINES] = core::array::from_fn(|_| String::new());
        let deadline = Instant::now() + timeout;
        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.as_ticks() == 0 {
                return Err(ModemError::Timeout);
            }
            let mut chunk = [0u8; 256];
            match with_timeout(remaining, self.uart.read_async(&mut chunk)).await {
                Ok(Ok(n)) => {
                    let got = self.buf.feed(&chunk[..n], &mut pending);
                    for line in &pending[..got] {
                        if line
                            .get(..prefix.len())
                            .is_some_and(|head| head.eq_ignore_ascii_case(prefix))
                        {
                            return Ok(line.clone());
                        }
                        if classify(line) == LineKind::Err {
                            return Err(ModemError::Rejected);
                        }
                    }
                }
                Ok(Err(_)) => return Err(ModemError::Uart),
                Err(_) => return Err(ModemError::Timeout),
            }
        }
    }

    async fn send_and_read(&mut self, cmd: &str, timeout: Duration) -> CommandOutput {
        if self.write_all(cmd.as_bytes()).await.is_err() || self.write_all(b"\r\n").await.is_err() {
            return CommandOutput::empty();
        }
        self.read_lines(timeout).await
    }

    /// Waits for a single-byte prompt that may not be newline-terminated
    /// (the SMS `> ` prompt). Complete lines before the prompt are still
    /// classified so an ERROR reply fails fast.
    async fn wait_prompt(&mut self, prompt: u8, timeout: Duration) -> Result<(), ModemError> {
        let mut pending: [String<LINE_CAP>; MAX_LINES] = core::array::from_fn(|_| String::new());
        let deadline = Instant::now() + timeout;
        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.as_ticks() == 0 {
                return Err(ModemError::Timeout);
            }
            let mut chunk = [0u8; 128];
            match with_timeout(remaining, self.uart.read_async(&mut chunk)).await {
                Ok(Ok(n)) => {
                    if chunk[..n].contains(&prompt) {
                        return Ok(());
                    }
                    let got = self.buf.feed(&chunk[..n], &mut pending);
                    if pending[..got]
                        .iter()
                        .any(|line| classify(line) == LineKind::Err)
                    {
                        return Err(ModemError::Rejected);
                    }
                }
                Ok(Err(_)) => return Err(ModemError::Uart),
                Err(_) => return Err(ModemError::Timeout),
            }
        }
    }

    /// Reads lines until OK/ERROR/timeout, classifying as it goes.
    async fn read_lines(&mut self, timeout: Duration) -> CommandOutput {
        let mut out = CommandOutput::empty();
        let mut pending: [String<LINE_CAP>; MAX_LINES] = core::array::from_fn(|_| String::new());
        let deadline = Instant::now() + timeout;

        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.as_ticks() == 0 {
                out.res.timed_out = true;
                out.res.ok = false;
                return out;
            }

            let mut chunk = [0u8; 256];
            match with_timeout(remaining, self.uart.read_async(&mut chunk)).await {
                Ok(Ok(n)) => {
                    let got = self.buf.feed(&chunk[..n], &mut pending);
                    for line in &pending[..got] {
                        match classify(line) {
                            LineKind::Ok => {
                                out.res.ok = true;
                                return out;
                            }
                            LineKind::Err => {
                                if line.starts_with("+CME ERROR") || line.starts_with("+CMS ERROR")
                                {
                                    out.res.cme_code = cme_code(line);
                                }
                                out.res.ok = false;
                                return out;
                            }
                            LineKind::Urc => {
                                let _ = out.urcs.push(line.clone());
                            }
                            LineKind::Data => {
                                let _ = out.lines.push(line.clone());
                            }
                        }
                    }
                }
                Ok(Err(_)) => {
                    out.res.ok = false;
                    return out;
                }
                // Outer deadline - the reads above are bounded by the same
                // deadline, so this is the common timeout exit.
                Err(_) => {
                    out.res.timed_out = true;
                    out.res.ok = false;
                    return out;
                }
            }
        }
    }
}

fn str_s(s: &str) -> String<48> {
    let mut out = String::new();
    let _ = out.push_str(s);
    out
}
