use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Deserializer, Serialize, de};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs::{self, File},
    io::{self, Write},
    path::{Path, PathBuf},
};

const VERSION: u32 = 1;
pub const MAX_DEVICES: usize = 64;

#[derive(Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Registry {
    // Only an absent field may produce the internal legacy marker (zero).
    #[serde(default, deserialize_with = "read_version")]
    version: u32,
    devices: Vec<String>,
    #[serde(deserialize_with = "read_roles")]
    pub roles: BTreeMap<String, String>,
}

impl Default for Registry {
    fn default() -> Self {
        Self {
            version: VERSION,
            devices: Vec::new(),
            roles: BTreeMap::new(),
        }
    }
}

fn read_version<'de, D: Deserializer<'de>>(input: D) -> Result<u32, D::Error> {
    let version = u32::deserialize(input)?;
    if version != VERSION {
        return Err(de::Error::custom(format!(
            "unsupported registry version {version}"
        )));
    }
    Ok(version)
}

// Deserializing directly into a BTreeMap silently discards repeated keys.
fn read_roles<'de, D: Deserializer<'de>>(input: D) -> Result<BTreeMap<String, String>, D::Error> {
    struct Roles;
    impl<'de> de::Visitor<'de> for Roles {
        type Value = BTreeMap<String, String>;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.write_str("a sensor-to-role object")
        }

        fn visit_map<M: de::MapAccess<'de>>(self, mut map: M) -> Result<Self::Value, M::Error> {
            let mut roles = BTreeMap::new();
            while let Some((key, label)) = map.next_entry()? {
                if roles.insert(key, label).is_some() {
                    return Err(de::Error::custom("duplicate sensor assignment"));
                }
            }
            Ok(roles)
        }
    }
    input.deserialize_map(Roles)
}

fn write_new(path: &Path, bytes: &[u8]) -> io::Result<()> {
    let mut file = File::create_new(path)?;
    let result = file.write_all(bytes).and_then(|_| file.sync_all());
    if result.is_err() {
        drop(file);
        let _ = fs::remove_file(path);
    }
    result
}

pub struct Store {
    path: PathBuf,
    _lock: File,
}

impl Store {
    pub fn open(path: Option<PathBuf>) -> Result<(Self, Registry)> {
        let dir = path.unwrap_or_else(|| {
            std::env::var_os("LOCALAPPDATA")
                .map(PathBuf::from)
                .unwrap_or_else(|| PathBuf::from("state"))
                .join("SlimeVR-Next")
        });
        fs::create_dir_all(&dir)?;
        let lock = File::options()
            .create(true)
            .truncate(false)
            .read(true)
            .write(true)
            .open(dir.join("devices.lock"))?;
        lock.try_lock()
            .context("registry in use; stop the other server before assigning roles")?;
        let store = Self {
            path: dir.join("devices.json"),
            _lock: lock,
        };
        if !store.path.try_exists()? {
            return Ok((store, Registry::default()));
        }
        let bytes = fs::read(&store.path)?;
        // Serde also accepts positional arrays for structs. Require named fields.
        ensure!(
            bytes.iter().find(|b| !b.is_ascii_whitespace()) == Some(&b'{'),
            "expected a registry object; refusing to overwrite"
        );
        let mut data: Registry = serde_json::from_slice(&bytes)
            .context("invalid device registry; refusing to overwrite")?;
        data.validate()?;
        if data.version == 0 {
            let backup = dir.join("devices.json.bak");
            match write_new(&backup, &bytes) {
                Ok(()) => {}
                Err(e) if e.kind() == io::ErrorKind::AlreadyExists => {
                    // A previous attempt may have stopped before the rename.
                    ensure!(
                        fs::symlink_metadata(&backup)?.is_file() && fs::read(&backup)? == bytes,
                        "conflicting devices.json.bak; refusing to migrate"
                    );
                }
                Err(e) => return Err(e).context("could not back up legacy registry"),
            }
            data.version = VERSION;
            store.save(&data)?;
        }
        Ok((store, data))
    }
    pub fn save(&self, data: &Registry) -> Result<()> {
        ensure!(data.version == VERSION, "unsupported registry version");
        data.validate()?;
        let temp = self.path.with_extension("tmp");
        write_new(&temp, &serde_json::to_vec_pretty(data)?)
            .context("could not create devices.tmp for registry update")?;
        if let Err(e) = fs::rename(&temp, &self.path) {
            let _ = fs::remove_file(temp);
            return Err(e).context("could not replace device registry");
        }
        Ok(())
    }
}
impl Registry {
    fn valid_device(id: &str) -> bool {
        id.len() == 12
            && id
                .bytes()
                .all(|b| b.is_ascii_hexdigit() && !b.is_ascii_uppercase())
            && !matches!(id, "000000000000" | "ffffffffffff")
    }

    fn validate(&self) -> Result<()> {
        ensure!(
            self.devices.len() <= MAX_DEVICES,
            "registry exceeds device limit"
        );
        let mut devices = BTreeSet::new();
        for id in &self.devices {
            ensure!(Self::valid_device(id), "invalid device ID");
            ensure!(devices.insert(id), "duplicate device ID");
        }
        let mut labels = BTreeSet::new();
        for (key, role) in &self.roles {
            let (board, sensor) = key.split_once(':').context("expected board:sensor")?;
            let board: u16 = board.parse().context("invalid board number")?;
            let sensor: u8 = sensor.parse().context("invalid sensor number")?;
            ensure!(
                *key == format!("{board}:{sensor}"),
                "expected canonical board:sensor"
            );
            ensure!(
                (1..=self.devices.len()).contains(&usize::from(board)),
                "unknown board"
            );
            ensure!(
                role != "-"
                    && (1..=32).contains(&role.len())
                    && role
                        .bytes()
                        .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-'),
                "use a role like left_thigh"
            );
            ensure!(
                labels.insert(role.to_ascii_lowercase()),
                "role already assigned"
            );
        }
        Ok(())
    }

    pub fn resolve(&mut self, key: String) -> Option<(u16, bool)> {
        if let Some(index) = self.devices.iter().position(|id| id == &key) {
            return Some((index as u16 + 1, false));
        }
        if self.devices.len() >= MAX_DEVICES || !Self::valid_device(&key) {
            return None;
        }
        self.devices.push(key);
        Some((self.devices.len() as u16, true))
    }
}

pub fn assign(dir: Option<PathBuf>, board: u16, sensor: u8, role: String) -> Result<()> {
    let (store, mut data) = Store::open(dir)?;
    ensure!(
        (1..=data.devices.len()).contains(&usize::from(board)),
        "unknown board"
    );
    let key = format!("{board}:{sensor}");
    if role == "-" {
        data.roles.remove(&key);
    } else {
        data.roles.insert(key, role);
    }
    store.save(&data)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};

    const LEGACY: &str = "{ \"devices\": [\"abcd00000002\", \"abcd00000001\"], \"roles\": {\"2:255\":\"Left_Foot\"} }\r\n";

    struct TestDir(PathBuf);
    impl TestDir {
        fn new() -> Self {
            static NEXT: AtomicUsize = AtomicUsize::new(0);
            let dir = std::env::temp_dir().join(format!(
                "slime-registry-unit-{}-{}",
                std::process::id(),
                NEXT.fetch_add(1, Ordering::Relaxed)
            ));
            fs::create_dir(&dir).unwrap();
            Self(dir)
        }

        fn open(&self) -> Result<(Store, Registry)> {
            Store::open(Some(self.0.clone()))
        }
    }
    impl Drop for TestDir {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    #[test]
    fn migrates_once_preserving_slots_and_exact_backup() -> Result<()> {
        let dir = TestDir::new();
        let path = dir.0.join("devices.json");
        let backup = dir.0.join("devices.json.bak");
        fs::write(&path, LEGACY)?;
        let (store, mut data) = dir.open()?;
        assert_eq!(data.resolve("abcd00000001".into()), Some((2, false)));
        assert_eq!(data.roles["2:255"], "Left_Foot");
        assert_eq!(fs::read(&backup)?, LEGACY.as_bytes());
        let saved: serde_json::Value = serde_json::from_slice(&fs::read(&path)?)?;
        assert_eq!(saved["version"], 1);
        assert_eq!(saved["devices"][0], "abcd00000002");
        drop(store);
        assign(Some(dir.0.clone()), 1, 0, "chest".into())?;
        let (_, reopened) = dir.open()?;
        assert_eq!(reopened.roles["1:0"], "chest");
        assert_eq!(reopened.roles["2:255"], "Left_Foot");
        assert_eq!(fs::read(&backup)?, LEGACY.as_bytes());
        Ok(())
    }

    #[test]
    fn migration_preserves_conflicts_and_retries_after_interruption() -> Result<()> {
        let dir = TestDir::new();
        let path = dir.0.join("devices.json");
        let backup = dir.0.join("devices.json.bak");
        let temp = dir.0.join("devices.tmp");
        fs::write(&path, LEGACY)?;
        fs::write(&backup, "older backup")?;
        assert!(dir.open().is_err());
        assert_eq!(fs::read_to_string(&backup)?, "older backup");
        assert_eq!(fs::read_to_string(&path)?, LEGACY);
        fs::remove_file(&backup)?;
        fs::write(&temp, "pending")?;
        assert!(dir.open().is_err());
        assert_eq!(fs::read_to_string(&temp)?, "pending");
        assert_eq!(fs::read_to_string(&backup)?, LEGACY);
        assert_eq!(fs::read_to_string(&path)?, LEGACY);
        fs::remove_file(temp)?;
        assert_eq!(dir.open()?.1.version, VERSION);
        Ok(())
    }

    #[test]
    fn invalid_files_are_never_migrated_or_replaced() -> Result<()> {
        let dir = TestDir::new();
        let path = dir.0.join("devices.json");
        for input in [
            "{",
            "[1,[],{}]",
            r#"{"version":0,"devices":[],"roles":{}}"#,
            r#"{"version":2,"devices":[],"roles":{}}"#,
            r#"{"version":null,"devices":[],"roles":{}}"#,
            r#"{"version":"1","devices":[],"roles":{}}"#,
            r#"{"version":1,"version":1,"devices":[],"roles":{}}"#,
            r#"{"devices":[],"roles":{},"extra":true}"#,
            r#"{"devices":[]}"#,
            r#"{"devices":["abcd00000001","abcd00000001"],"roles":{}}"#,
            r#"{"devices":["000000000000"],"roles":{}}"#,
            r#"{"devices":["ffffffffffff"],"roles":{}}"#,
            r#"{"devices":["ABCD00000001"],"roles":{}}"#,
            r#"{"devices":["bad"],"roles":{}}"#,
            r#"{"devices":["abcd00000001"],"roles":{"1:0":"a","1:0":"b"}}"#,
            r#"{"version":1,"devices":[],"roles":{"1:0":"chest"}}"#,
        ] {
            fs::write(&path, input)?;
            assert!(dir.open().is_err(), "{input}");
            assert_eq!(fs::read_to_string(&path)?, input);
            assert!(!dir.0.join("devices.json.bak").exists());
            assert!(!dir.0.join("devices.tmp").exists());
        }
        Ok(())
    }

    #[test]
    fn fresh_registry_validates_before_replacement() -> Result<()> {
        let dir = TestDir::new();
        let (store, mut data) = dir.open()?;
        assert!(!store.path.exists());
        assert_eq!(data.resolve("invalid".into()), None);
        for i in 1..=64 {
            assert_eq!(data.resolve(format!("{i:012x}")), Some((i, true)));
        }
        assert_eq!(data.resolve("abcd00000001".into()), None);
        data.roles.insert("64:255".into(), "A".repeat(32));
        store.save(&data)?;
        let saved = fs::read(&store.path)?;
        assert_eq!(
            serde_json::from_slice::<serde_json::Value>(&saved)?["version"],
            1
        );
        assert!(!dir.0.join("devices.json.bak").exists());
        for key in [
            "0:0", "65:0", "1:256", "1:-1", "1", "1:0:0", "01:0", "1:+0", "1:00",
        ] {
            data.roles.insert(key.into(), "test".into());
            assert!(store.save(&data).is_err(), "{key}");
            data.roles.remove(key);
        }
        for role in ["", "-", "bad role", "é", &"a".repeat(32), &"b".repeat(33)] {
            data.roles.insert("1:0".into(), role.into());
            assert!(store.save(&data).is_err(), "{role}");
        }
        data.roles.clear();
        data.devices.push("abcd00000001".into());
        assert!(store.save(&data).is_err());
        assert_eq!(fs::read(&store.path)?, saved);
        Ok(())
    }
}
