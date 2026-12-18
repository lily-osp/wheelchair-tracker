use std::path::Path;

fn main() {
    // Generate Adafruit IO constants from adafruit.toml for every target
    // (firmware and host tests), so secrets live in a config file instead
    // of source.
    generate_aio_config();

    // The linker args only apply to the firmware target; host tests link
    // against the system toolchain and must not see them.
    if std::env::var("CARGO_CFG_TARGET_ARCH").as_deref() != Ok("riscv32") {
        return;
    }
    linker_be_nice();
    // make sure linkall.x is the last linker script (otherwise might cause problems with flip-link)
    println!("cargo:rustc-link-arg=-Tlinkall.x");
}

fn linker_be_nice() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() > 2 {
        let kind = &args[1];
        let what = &args[2];

        match kind.as_str() {
            "undefined-symbol" => match what.as_str() {
                what if what.starts_with("_defmt_") => {
                    eprintln!();
                    eprintln!(
                        "💡 `defmt` not found - make sure `defmt.x` is added as a linker script and you have included `use defmt_rtt as _;`"
                    );
                    eprintln!();
                }
                "_stack_start" => {
                    eprintln!();
                    eprintln!("💡 Is the linker script `linkall.x` missing?");
                    eprintln!();
                }
                what if what.starts_with("esp_rtos_") => {
                    eprintln!();
                    eprintln!(
                        "💡 `esp-radio` has no scheduler enabled. Make sure you have initialized `esp-rtos` or provided an external scheduler."
                    );
                    eprintln!();
                }
                "embedded_test_linker_file_not_added_to_rustflags" => {
                    eprintln!();
                    eprintln!(
                        "💡 `embedded-test` not found - make sure `embedded-test.x` is added as a linker script for tests"
                    );
                    eprintln!();
                }
                "free"
                | "malloc"
                | "calloc"
                | "get_free_internal_heap_size"
                | "malloc_internal"
                | "realloc_internal"
                | "calloc_internal"
                | "free_internal" => {
                    eprintln!();
                    eprintln!(
                        "💡 Did you forget the `esp-alloc` dependency or didn't enable the `compat` feature on it?"
                    );
                    eprintln!();
                }
                _ => (),
            },
            // we don't have anything helpful for "missing-lib" yet
            _ => {
                std::process::exit(1);
            }
        }

        std::process::exit(0);
    }

    println!(
        "cargo:rustc-link-arg=--error-handling-script={}",
        std::env::current_exe().unwrap().display()
    );
}

fn generate_aio_config() {
    let manifest_dir = std::env::var("CARGO_MANIFEST_DIR").unwrap();
    let config_path = Path::new(&manifest_dir).join("adafruit.toml");
    let is_firmware = std::env::var("CARGO_CFG_TARGET_ARCH").as_deref() == Ok("riscv32");
    let (content, used_example) = match std::fs::read_to_string(&config_path) {
        Ok(content) => (content, false),
        Err(_) if !is_firmware => {
            // Host tests only need the generated type/constants; they must not
            // require a developer's real Adafruit key to build from a clone.
            let example_path = Path::new(&manifest_dir).join("adafruit.toml.example");
            println!("cargo:rerun-if-changed={}", example_path.display());
            let example = std::fs::read_to_string(&example_path).unwrap_or_else(|_| {
                panic!(
                    "missing {} - copy adafruit.toml.example and fill in your Adafruit IO key",
                    config_path.display()
                )
            });
            (example, true)
        }
        Err(_) => panic!(
            "missing {} - copy adafruit.toml.example and fill in your Adafruit IO key",
            config_path.display()
        ),
    };

    let mut host: Option<String> = None;
    let mut port: Option<u16> = None;
    let mut key: Option<String> = None;
    let mut user: Option<String> = None;
    let mut location_feed: Option<String> = None;
    let mut time_feed: Option<String> = None;
    let mut owner: Option<String> = None;
    let mut apn: Option<String> = None;
    let mut section = String::new();

    for raw in content.lines() {
        let line = strip_comment(raw).trim();
        if line.is_empty() {
            continue;
        }
        if line.starts_with('[') && line.ends_with(']') {
            section = line[1..line.len() - 1].trim().to_string();
            continue;
        }
        if section != "aio" {
            continue;
        }
        let Some((k, v)) = line.split_once('=') else {
            continue;
        };
        let k = k.trim();
        let v = v.trim();
        let val = parse_toml_string(v);
        match k {
            "host" => host = Some(val),
            "port" => {
                port = Some(val.parse().expect("aio.port must be a number"));
            }
            "key" => key = Some(val),
            "user" => user = Some(val),
            "location_feed" => location_feed = Some(val),
            "time_feed" => time_feed = Some(val),
            "owner" => owner = Some(val),
            "apn" => apn = Some(val),
            _ => {}
        }
    }

    let host = host.unwrap_or_default();
    let port = port.unwrap_or(80);
    let key = key.unwrap_or_default();
    let user = user.unwrap_or_default();
    let location_feed = location_feed.unwrap_or_else(|| "location".to_string());
    let time_feed = time_feed.unwrap_or_else(|| "time".to_string());
    if !used_example {
        for (name, value) in [
            ("host", host.as_str()),
            ("key", key.as_str()),
            ("user", user.as_str()),
            ("location_feed", location_feed.as_str()),
        ] {
            if value.is_empty() || value.starts_with("YOUR_") {
                panic!(
                    "aio.{name} missing or still a placeholder in {}",
                    config_path.display()
                );
            }
        }
        if !host
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'-' | b':'))
        {
            panic!(
                "aio.host has invalid characters in {}",
                config_path.display()
            );
        }
        for (name, value) in [
            ("key", key.as_str()),
            ("user", user.as_str()),
            ("location_feed", location_feed.as_str()),
        ] {
            if !value
                .bytes()
                .all(|b| b.is_ascii_graphic() && !matches!(b, b'"' | b'\\' | b'#'))
            {
                panic!(
                    "aio.{name} has invalid characters in {}",
                    config_path.display()
                );
            }
        }
    }
    let owner = owner
        .filter(|value| !value.is_empty() && value != "YOUR_OWNER_NUMBER")
        .unwrap_or_default();

    fn esc(s: &str) -> String {
        s.replace('\\', "\\\\").replace('"', "\\\"")
    }

    let code = format!(
        "pub const CFG_AIO_HOST: &str = \"{}\";\n\
         pub const CFG_AIO_PORT: u16 = {};\n\
         pub const CFG_AIO_KEY: &str = \"{}\";\n\
         pub const CFG_AIO_USER: &str = \"{}\";\n\
         pub const CFG_AIO_FEED_LOCATION: &str = \"{}\";\n\
         pub const CFG_AIO_FEED_TIME: &str = \"{}\";\n",
        esc(&host),
        port,
        esc(&key),
        esc(&user),
        esc(&location_feed),
        esc(&time_feed)
    );

    let code = format!("{}pub const CFG_OWNER: &str = \"{}\";\n", code, esc(&owner));

    // APN is operator data, not a secret, but it belongs next to the key so
    // one file configures a whole SIM swap.
    let apn = apn
        .filter(|value| !value.is_empty() && value != "YOUR_APN")
        .unwrap_or_default();
    let code = format!("{}pub const CFG_APN: &str = \"{}\";\n", code, esc(&apn));
    let out_dir = std::env::var("OUT_DIR").unwrap();
    std::fs::write(Path::new(&out_dir).join("aio_config.rs"), code).unwrap();
    println!("cargo:rerun-if-changed={}", config_path.display());
}

/// Strips a `#` comment outside double quotes so `key = "x" # note` parses.
fn strip_comment(line: &str) -> &str {
    let mut in_quotes = false;
    let mut escaped = false;
    for (i, ch) in line.char_indices() {
        if escaped {
            escaped = false;
            continue;
        }
        match ch {
            '\\' if in_quotes => escaped = true,
            '"' => in_quotes = !in_quotes,
            '#' if !in_quotes => return &line[..i],
            _ => {}
        }
    }
    line
}

fn parse_toml_string(value: &str) -> String {
    let value = value.trim();
    if value.len() >= 2 && value.starts_with('"') && value.ends_with('"') {
        let inner = &value[1..value.len() - 1];
        let mut out = String::with_capacity(inner.len());
        let mut chars = inner.chars();
        while let Some(c) = chars.next() {
            if c == '\\' {
                match chars.next() {
                    Some('"') => out.push('"'),
                    Some('\\') => out.push('\\'),
                    Some('n') => out.push('\n'),
                    Some('t') => out.push('\t'),
                    Some(other) => {
                        out.push('\\');
                        out.push(other);
                    }
                    None => out.push('\\'),
                }
            } else {
                out.push(c);
            }
        }
        out
    } else {
        value.to_string()
    }
}
