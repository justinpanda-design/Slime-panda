use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeMap,
    fs::{self, File},
    path::PathBuf,
};

#[derive(Default, Clone, Serialize, Deserialize)]
pub struct Registry {
    devices: Vec<String>,
    pub roles: BTreeMap<String, String>,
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
        let path = dir.join("devices.json");
        let data: Registry = if path.try_exists()? {
            serde_json::from_reader(File::open(&path)?)
                .context("invalid device registry; refusing to overwrite")?
        } else {
            Registry::default()
        };
        ensure!(data.devices.len() <= 64, "registry exceeds device limit");
        Ok((Self { path, _lock: lock }, data))
    }
    pub fn save(&self, data: &Registry) -> Result<()> {
        let temp = self.path.with_extension("tmp");
        fs::write(&temp, serde_json::to_vec_pretty(data)?)?;
        fs::rename(temp, &self.path)?;
        Ok(())
    }
}
impl Registry {
    pub fn resolve(&mut self, key: String) -> Option<(u16, bool)> {
        if let Some(index) = self.devices.iter().position(|id| id == &key) {
            return Some((index as u16 + 1, false));
        }
        if self.devices.len() >= 64 {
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
        ensure!(
            (1..=32).contains(&role.len())
                && role
                    .bytes()
                    .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-'),
            "use a role like left_thigh"
        );
        ensure!(
            !data
                .roles
                .iter()
                .any(|(k, v)| k != &key && v.eq_ignore_ascii_case(&role)),
            "role already assigned"
        );
        data.roles.insert(key, role);
    }
    store.save(&data)
}
