//! Multi-language Micromouse solver plugin loader & on-the-fly compiler.
//!
//! Supports:
//!   - Precompiled C-ABI shared libraries (`.so`)
//!   - C source files (`.c`) -> compiled automatically with `gcc`
//!   - C++ source files (`.cpp`, `.cc`, `.cxx`) -> compiled automatically with `g++`
//!   - Rust crates (`Cargo.toml`, `.rs`, or crate directory) -> compiled with `cargo build --release`
//!   - Built-in non-solving demo controller (zero external files required)

use micromouse_sdk::{MicromouseSolver, MmCommand, MmConfig, MmSensorReading, MM_ABI_VERSION};
use std::ffi::{CStr, CString};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

type AbiVersionFn = unsafe extern "C" fn() -> u32;
type AlgoNameFn = unsafe extern "C" fn() -> *const libc::c_char;
type InitFn = unsafe extern "C" fn(*const MmConfig);
type StepFn = unsafe extern "C" fn(*const MmSensorReading) -> MmCommand;

/// Dynamic shared-library solver loaded via POSIX `dlopen`.
pub struct DynamicPluginSolver {
    handle: *mut libc::c_void,
    name: String,
    source_path: PathBuf,
    so_path: PathBuf,
    init_fn: InitFn,
    step_fn: StepFn,
}

// Safety: Solver plugin calls are serialized by `&mut self` inside a single simulation runner.
unsafe impl Send for DynamicPluginSolver {}

impl Drop for DynamicPluginSolver {
    fn drop(&mut self) {
        if !self.handle.is_null() {
            // SAFETY: handle came from a successful dlopen in open_shared_lib and is closed only
            // here, once; the function pointers into it die with self.
            unsafe {
                libc::dlclose(self.handle);
            }
            self.handle = std::ptr::null_mut();
        }
    }
}

impl DynamicPluginSolver {
    /// Load any `.c`, `.cpp`, `Cargo.toml` / Rust directory, or `.so` plugin.
    pub fn load_any(path: &Path, sdk_root: &Path) -> Result<Self, String> {
        let so_path = compile_if_needed(path, sdk_root)?;
        Self::open_shared_lib(&so_path, path)
    }

    pub fn so_path(&self) -> &Path {
        &self.so_path
    }

    pub fn source_path(&self) -> &Path {
        &self.source_path
    }

    pub fn display_name(&self) -> &str {
        &self.name
    }

    fn open_shared_lib(so_path: &Path, orig_path: &Path) -> Result<Self, String> {
        let canonical = fs::canonicalize(so_path).unwrap_or_else(|_| so_path.to_path_buf());
        // Copy to a unique temp file per load so rebuilding & reloading the same `.so` in the GUI
        // never hits Linux dlopen inode caching!
        let cache_dir = std::env::temp_dir().join("mmsim_plugin_instances");
        fs::create_dir_all(&cache_dir).map_err(|e| {
            format!(
                "Failed to create plugin cache directory '{}': {e}",
                cache_dir.display()
            )
        })?;
        let stamp = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let unique_so = cache_dir.join(format!("loaded_{}_{}.so", std::process::id(), stamp));
        fs::copy(&canonical, &unique_so).map_err(|e| {
            format!(
                "Failed to stage shared library '{}': {}",
                canonical.display(),
                e
            )
        })?;

        let c_path = CString::new(unique_so.to_string_lossy().as_bytes())
            .map_err(|e| format!("Invalid path bytes for dlopen: {e}"))?;

        // SAFETY: c_path and the symbol names are NUL-terminated C strings that outlive the calls.
        // dlerror's message is copied before the next dl* call can free it. Each symbol is
        // transmuted to the signature the C contract (sdk/c/micromouse_api.h) declares for it,
        // after its null check, and the handle is closed on every early return.
        unsafe {
            // Clear previous errors
            let _ = libc::dlerror();
            let handle = libc::dlopen(c_path.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL);
            if handle.is_null() {
                let err_ptr = libc::dlerror();
                let msg = if err_ptr.is_null() {
                    "unknown dlopen error".to_owned()
                } else {
                    CStr::from_ptr(err_ptr).to_string_lossy().into_owned()
                };
                return Err(format!(
                    "dlopen failed for '{}': {}",
                    canonical.display(),
                    msg
                ));
            }

            let ver_ptr = libc::dlsym(handle, c"mm_abi_version".as_ptr());
            if !ver_ptr.is_null() {
                let ver_fn: AbiVersionFn = std::mem::transmute(ver_ptr);
                let v = ver_fn();
                if v != MM_ABI_VERSION {
                    libc::dlclose(handle);
                    return Err(format!(
                        "Plugin ABI version mismatch: expected {MM_ABI_VERSION}, got {v}"
                    ));
                }
            }

            let init_ptr = libc::dlsym(handle, c"mm_init".as_ptr());
            let step_ptr = libc::dlsym(handle, c"mm_step".as_ptr());

            if init_ptr.is_null() || step_ptr.is_null() {
                libc::dlclose(handle);
                return Err(format!(
                    "Plugin '{}' must export `mm_init` and `mm_step` C-ABI symbols",
                    canonical.display()
                ));
            }

            let init_fn: InitFn = std::mem::transmute(init_ptr);
            let step_fn: StepFn = std::mem::transmute(step_ptr);

            let name_ptr = libc::dlsym(handle, c"mm_algorithm_name".as_ptr());
            let name = if name_ptr.is_null() {
                orig_path
                    .file_name()
                    .and_then(|s| s.to_str())
                    .unwrap_or("Plugin")
                    .to_owned()
            } else {
                let name_fn: AlgoNameFn = std::mem::transmute(name_ptr);
                let s_ptr = name_fn();
                if s_ptr.is_null() {
                    orig_path
                        .file_name()
                        .and_then(|s| s.to_str())
                        .unwrap_or("Plugin")
                        .to_owned()
                } else {
                    CStr::from_ptr(s_ptr).to_string_lossy().into_owned()
                }
            };

            Ok(Self {
                handle,
                name,
                source_path: orig_path.to_path_buf(),
                so_path: canonical,
                init_fn,
                step_fn,
            })
        }
    }
}

impl MicromouseSolver for DynamicPluginSolver {
    fn init(&mut self, config: &MmConfig) {
        // SAFETY: init_fn is mm_init of the library self keeps open, and config is a live
        // MmConfig whose layout matches the C header.
        unsafe {
            (self.init_fn)(std::ptr::from_ref::<MmConfig>(config));
        }
    }

    fn step(&mut self, sensors: &MmSensorReading) -> MmCommand {
        // SAFETY: step_fn is mm_step of the library self keeps open, and sensors is a live
        // MmSensorReading whose layout matches the C header.
        unsafe { (self.step_fn)(std::ptr::from_ref::<MmSensorReading>(sensors)) }
    }
}

/// Compile `.c`, `.cpp`, or Rust crate into a `.so` shared library if `path` is source code.
pub fn compile_if_needed(path: &Path, sdk_root: &Path) -> Result<PathBuf, String> {
    if !path.exists() {
        return Err(format!(
            "Algorithm path '{}' does not exist",
            path.display()
        ));
    }

    if path.is_dir() {
        let cargo_toml = path.join("Cargo.toml");
        if cargo_toml.exists() {
            return compile_rust_crate(&cargo_toml);
        }
        // Check for single .c or .cpp inside directory
        for entry in fs::read_dir(path).map_err(|e| e.to_string())?.flatten() {
            let p = entry.path();
            if let Some(ext) = p.extension().and_then(|e| e.to_str()) {
                if matches!(ext, "c" | "cpp" | "cc" | "cxx") {
                    return compile_if_needed(&p, sdk_root);
                }
            }
        }
        return Err(format!(
            "Directory '{}' contains neither Cargo.toml nor C/C++ source files",
            path.display()
        ));
    }

    let file_name = path.file_name().and_then(|s| s.to_str()).unwrap_or("");
    if file_name == "Cargo.toml" {
        return compile_rust_crate(path);
    }

    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();

    match ext.as_str() {
        "so" => Ok(path.to_path_buf()),
        "c" => compile_c_or_cpp(path, sdk_root, false),
        "cpp" | "cc" | "cxx" => compile_c_or_cpp(path, sdk_root, true),
        "rs" => {
            // Walk upward to find enclosing Cargo.toml
            let mut cur = path.parent();
            while let Some(dir) = cur {
                let ct = dir.join("Cargo.toml");
                if ct.exists() {
                    return compile_rust_crate(&ct);
                }
                cur = dir.parent();
            }
            Err(format!(
                "Rust file '{}' is not inside a Cargo crate (missing Cargo.toml)",
                path.display()
            ))
        }
        _ => Err(format!(
            "Unsupported algorithm file '{}'. Expected .c, .cpp, Cargo.toml, .rs, or .so",
            path.display()
        )),
    }
}

fn compile_c_or_cpp(src: &Path, sdk_root: &Path, is_cpp: bool) -> Result<PathBuf, String> {
    let include_dir = sdk_root.join("c");
    let out_dir = std::env::temp_dir().join("mmsim_compiled_solvers");
    fs::create_dir_all(&out_dir).map_err(|e| e.to_string())?;

    let stem = src.file_stem().and_then(|s| s.to_str()).unwrap_or("solver");
    let out_so = out_dir.join(format!("lib{stem}.so"));

    let compiler = if is_cpp { "g++" } else { "gcc" };
    let mut cmd = Command::new(compiler);
    if is_cpp {
        cmd.arg("-std=c++20");
    } else {
        cmd.arg("-std=c11");
    }
    cmd.args(["-O2", "-shared", "-fPIC", "-Wall"])
        .arg("-I")
        .arg(&include_dir)
        .arg(src)
        .arg("-lm")
        .arg("-o")
        .arg(&out_so);

    let output = cmd
        .output()
        .map_err(|e| format!("Failed to invoke `{compiler}`: {e}"))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        return Err(format!("{compiler} compilation failed:\n{stderr}"));
    }
    Ok(out_so)
}

fn compile_rust_crate(cargo_toml: &Path) -> Result<PathBuf, String> {
    // Try `--offline` first so sandboxed/airgapped builds succeed instantly
    let mut out = Command::new("cargo")
        .args(["build", "--release", "--offline", "--manifest-path"])
        .arg(cargo_toml)
        .output()
        .map_err(|e| format!("Failed to invoke `cargo`: {e}"))?;

    if !out.status.success() {
        out = Command::new("cargo")
            .args(["build", "--release", "--manifest-path"])
            .arg(cargo_toml)
            .output()
            .map_err(|e| format!("Failed to invoke `cargo`: {e}"))?;
    }

    if !out.status.success() {
        let stderr = String::from_utf8_lossy(&out.stderr);
        return Err(format!("Cargo build failed:\n{stderr}"));
    }

    let manifest_text = fs::read_to_string(cargo_toml).map_err(|e| e.to_string())?;
    let val: toml::Value = toml::from_str(&manifest_text).map_err(|e| e.to_string())?;
    let pkg_name = val
        .get("package")
        .and_then(|p| p.get("name"))
        .and_then(|n| n.as_str())
        .ok_or_else(|| "Missing [package].name in Cargo.toml".to_owned())?;
    let lib_stem = val
        .get("lib")
        .and_then(|l| l.get("name"))
        .and_then(|n| n.as_str())
        .map(|s| s.to_owned())
        .unwrap_or_else(|| pkg_name.replace('-', "_"));
    let so_filename = format!("lib{lib_stem}.so");

    // Locate target/release/lib<name>.so in crate dir or parent workspace dir
    let crate_dir = cargo_toml.parent().unwrap_or_else(|| Path::new("."));
    let mut cur = Some(crate_dir);
    while let Some(d) = cur {
        let candidate = d.join("target").join("release").join(&so_filename);
        if candidate.exists() {
            return Ok(candidate);
        }
        cur = d.parent();
    }

    Err(format!(
        "Compiled crate '{}', but could not find '{}' (ensure `[lib] crate-type = [\"cdylib\"]`)",
        cargo_toml.display(),
        so_filename
    ))
}

/// Built-in, non-solving demo controller.
///
/// It lets the simulator run out-of-the-box with zero external files. It only cruises straight down open corridors and turns toward the more
/// open side when blocked — it does NOT map the maze or plan a path. Bring your own solver!
pub struct BuiltinDemoSolver {
    wheel_track_meters: f32,
}

impl Default for BuiltinDemoSolver {
    fn default() -> Self {
        Self::new()
    }
}

impl BuiltinDemoSolver {
    pub fn new() -> Self {
        Self {
            wheel_track_meters: 0.065,
        }
    }
}

impl MicromouseSolver for BuiltinDemoSolver {
    fn c_name(&self) -> &'static [u8] {
        b"Built-in Demo (Corridor Cruiser)\0"
    }

    fn init(&mut self, config: &MmConfig) {
        self.wheel_track_meters = config.wheel_track_m.max(0.04);
    }

    fn step(&mut self, sensors: &MmSensorReading) -> MmCommand {
        if sensors.goal_reached != 0 {
            return MmCommand::stop_solved("Demo: Goal Reached!");
        }

        if sensors.wall_front == 0 && sensors.front_m > 0.085 {
            let mut steer_deg = 0.0f32;
            if sensors.wall_left != 0 && sensors.wall_right != 0 {
                steer_deg = ((sensors.left_m - sensors.right_m) * 70.0).clamp(-18.0, 18.0);
            }
            return MmCommand::vector(steer_deg, 0.65, 4.5, "Demo: Cruising");
        }

        let turn_rate_dps = if sensors.left_m >= sensors.right_m {
            210.0
        } else {
            -210.0
        };
        MmCommand::twist(0.0, turn_rate_dps, 5.5, "Demo: Turning")
    }
}
