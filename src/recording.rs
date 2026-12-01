use std::fs;
use std::io;
use std::path::Path;

use crate::messages::Message;

pub fn to_jsonl(messages: &[Message]) -> String {
    let mut out = String::new();
    for m in messages {
        out.push_str(&serde_json::to_string(m).expect("messages always serialize"));
        out.push('\n');
    }
    out
}

pub fn from_jsonl(text: &str) -> Result<Vec<Message>, serde_json::Error> {
    text.lines()
        .filter(|line| !line.trim().is_empty())
        .map(serde_json::from_str)
        .collect()
}

pub fn write(path: &Path, messages: &[Message]) -> io::Result<()> {
    fs::write(path, to_jsonl(messages))
}

pub fn read(path: &Path) -> io::Result<Vec<Message>> {
    let text = fs::read_to_string(path)?;
    from_jsonl(&text).map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario::by_name;
    use crate::sim::{run, SimConfig};

    #[test]
    fn a_recording_reads_back_unchanged() {
        let msgs = run(&by_name("walk-past").unwrap(), &SimConfig::default());
        let back = from_jsonl(&to_jsonl(&msgs)).unwrap();
        assert_eq!(msgs, back);
    }

    #[test]
    fn lines_carry_their_topic() {
        let msgs = run(&by_name("walk-to-door").unwrap(), &SimConfig::default());
        let text = to_jsonl(&msgs);
        let mut lines = text.lines();
        assert!(lines.next().unwrap().starts_with(r#"{"topic":"truth","t_us":0,"#));
        assert!(lines.next().unwrap().starts_with(r#"{"topic":"raw.radar","t_us":0,"#));
    }

    #[test]
    fn garbage_is_an_error_not_a_panic() {
        assert!(from_jsonl("not json\n").is_err());
    }
}
