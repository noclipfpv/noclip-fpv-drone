//! Noclip FPV Drone Replacement, by NoclipFPV: puts the 5-inch race drone model into GTA VI's
//! `levels.rpf` (build 1.0.2.1), or takes it out again.
//!
//! The model lives in one 282,624-byte region of `levels.rpf` (the `dzy200_hi` and `dzy200` bodies
//! of one nested archive). The patch data is that region XOR-ed with the 5-inch version, so it is
//! useless without the player's own game file. Installing and removing are the same XOR, each
//! checked against the SHA-256 of the region before and after: nothing is written unless the
//! region is exactly the stock one (install) or exactly the 5-inch one (remove), so no backup file
//! is needed and the rest of the archive is never touched.
//!
//! The patch data (`data/delta.bin`) holds the converted model and is not part of the GPL source:
//! see the README.

use sha2::{Digest, Sha256};
use std::fs::{File, OpenOptions};
use std::io::{self, BufRead, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

/// `levels.rpf` of GTA VI build 1.0.2.1.
const FILE_SIZE: u64 = 76_155_065_056;
/// Where the drone's two bodies sit in it.
const OFFSET: u64 = 0x115b_f540_00;
const LEN: usize = 0x45000;
const SHA_STOCK: &str = "e9696ce322f6d247a803d7cb66439112289ecaf8f69db6425cef088bc394ef6d";
const SHA_5INCH: &str = "829d2e91b566f4f0e67d02856899bff4e3b525b24585cde5f8eb7361256e025f";

static DELTA: &[u8] = include_bytes!("../data/delta.bin");

#[derive(PartialEq, Clone, Copy)]
enum State {
    Stock,
    FiveInch,
    Unknown,
}

fn sha(b: &[u8]) -> String {
    Sha256::digest(b).iter().map(|x| format!("{x:02x}")).collect()
}

fn state_of(region: &[u8]) -> State {
    match sha(region).as_str() {
        SHA_STOCK => State::Stock,
        SHA_5INCH => State::FiveInch,
        _ => State::Unknown,
    }
}

fn read_region(path: &Path) -> io::Result<Vec<u8>> {
    let mut f = File::open(path)?;
    let mut buf = vec![0u8; LEN];
    f.seek(SeekFrom::Start(OFFSET))?;
    f.read_exact(&mut buf)?;
    Ok(buf)
}

/// Finds levels.rpf from a path the player gave: the file itself or the game folder.
fn resolve(p: &str) -> Option<PathBuf> {
    let p = PathBuf::from(p.trim().trim_matches('"'));
    if p.is_file() {
        return Some(p);
    }
    let f = p.join("levels.rpf");
    f.is_file().then_some(f)
}

fn ask(prompt: &str) -> String {
    print!("{prompt}");
    let _ = io::stdout().flush();
    let mut s = String::new();
    let _ = io::stdin().lock().read_line(&mut s);
    s.trim().to_string()
}

fn pause() {
    ask("\nPress Enter to close.");
}

fn main() {
    println!("Noclip FPV Drone Replacement - 5-inch drone model patcher 1.0.0, by NoclipFPV");
    println!("For GTA VI build 1.0.2.1. Close the game before going on.\n");
    if DELTA.len() != LEN {
        println!("This patcher was built without its model data. Download the release package.");
        return pause();
    }

    // 1. levels.rpf: dropped on the exe, next to the exe, or typed / dragged in here.
    let mut path = std::env::args().nth(1).and_then(|a| resolve(&a));
    if path.is_none() {
        path = std::env::current_exe().ok().and_then(|e| e.parent().and_then(|d| resolve(&d.to_string_lossy())));
    }
    while path.is_none() {
        let s = ask("Drag your GTA VI game folder (or its levels.rpf) into this window, then press Enter:\n> ");
        if s.is_empty() {
            return;
        }
        path = resolve(&s);
        if path.is_none() {
            println!("No levels.rpf there.\n");
        }
    }
    let path = path.unwrap();
    println!("Game file: {}", path.display());

    // 2. Check it.
    let size = match std::fs::metadata(&path) {
        Ok(m) => m.len(),
        Err(e) => {
            println!("Can't read it: {e}");
            return pause();
        }
    };
    if size != FILE_SIZE {
        println!("This levels.rpf is not the one of GTA VI build 1.0.2.1 (size {size} bytes). Nothing done.");
        return pause();
    }
    let region = match read_region(&path) {
        Ok(r) => r,
        Err(e) => {
            println!("Can't read it: {e}");
            return pause();
        }
    };
    let state = state_of(&region);
    match state {
        State::Stock => println!("Race drone model now: the game's own (stock).\n"),
        State::FiveInch => println!("Race drone model now: the Noclip 5-inch.\n"),
        State::Unknown => {
            println!("The race drone's data in this levels.rpf is neither the stock one nor the 5-inch one");
            println!("(another mod, or another game build). Nothing done. Verify the game files and try again.");
            return pause();
        }
    }

    // 3. Ask.
    let (verb, target) = if state == State::Stock {
        ("Install the 5-inch model", State::FiveInch)
    } else {
        ("Put the game's own model back", State::Stock)
    };
    let a = ask(&format!("{verb}? [Y/N] "));
    if !a.eq_ignore_ascii_case("y") {
        println!("Nothing done.");
        return pause();
    }

    // 4. Write: region XOR delta, then read back and check.
    let new: Vec<u8> = region.iter().zip(DELTA).map(|(a, b)| a ^ b).collect();
    if state_of(&new) != target {
        println!("Internal check failed: nothing written.");
        return pause();
    }
    let res = (|| -> io::Result<()> {
        let mut f = OpenOptions::new().read(true).write(true).open(&path)?;
        f.seek(SeekFrom::Start(OFFSET))?;
        f.write_all(&new)?;
        f.sync_all()
    })();
    if let Err(e) = res {
        println!("Writing failed: {e}");
        println!("Is the game (or larp) still running? Close it and try again. The file was not changed if");
        println!("the error came before writing; run the patcher again to see its state.");
        return pause();
    }
    match read_region(&path).map(|r| state_of(&r)) {
        Ok(s) if s == target => {
            if target == State::FiveInch {
                println!("Done: the 5-inch model is installed.");
                println!("Set drone_model = \"5inch\" in larp\\mods\\noclip_fpv_drone.toml (the package's toml already does).");
            } else {
                println!("Done: the game's own drone model is back.");
                println!("Set drone_model = \"stock\" in larp\\mods\\noclip_fpv_drone.toml.");
            }
        }
        _ => {
            println!("The data read back is not what was written! Verify the game files with your launcher,");
            println!("which restores levels.rpf.");
        }
    }
    pause();
}
