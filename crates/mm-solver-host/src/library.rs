//! Loading a solver library with `dlopen` and calling it through the C contract.

use crate::abi::{self, MM_ABI_VERSION, MM_OK, MmCell, MmCommand, MmConfig, MmSensorFrame};
use micromouse_sdk::MicromouseSolver;
use mm_api::{Cell, ConfigOwned, Phase, ReplyOwned, SensorFrame, SolverFault};
use std::ffi::{CStr, CString, c_char, c_void};
use std::path::Path;

type AbiVersionFn = unsafe extern "C" fn() -> u32;
type NameFn = unsafe extern "C" fn() -> *const c_char;
type InitFn = unsafe extern "C" fn(*const MmConfig) -> i32;
type StepFn = unsafe extern "C" fn(*const MmSensorFrame) -> MmCommand;
type PhaseFn = unsafe extern "C" fn() -> u32;
type TargetFn = unsafe extern "C" fn() -> MmCell;

/// The longest solver name kept, in bytes.
const NAME_LEN_MAX: usize = 128;

/// Why a solver library could not be loaded.
#[derive(Debug)]
pub enum LoadError {
    /// The path holds a NUL byte.
    Path(std::ffi::NulError),
    /// `dlopen` refused the library, with its message.
    Open(String),
    /// A required function is not exported: `mm_abi_version`, `mm_init` or `mm_step`.
    Missing(&'static str),
    /// `mm_abi_version` returned another version.
    Version(u32),
}

impl std::fmt::Display for LoadError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Path(_) => f.write_str("the library path holds a NUL byte"),
            Self::Open(message) => write!(f, "dlopen failed: {message}"),
            Self::Missing(symbol) => write!(f, "the library does not export `{symbol}`"),
            Self::Version(v) => write!(
                f,
                "the library is for ABI version {v}, this simulator runs {MM_ABI_VERSION}"
            ),
        }
    }
}

impl std::error::Error for LoadError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Path(e) => Some(e),
            _ => None,
        }
    }
}

/// An open library, closed on drop.
struct Handle(*mut c_void);

impl Drop for Handle {
    fn drop(&mut self) {
        // SAFETY: the handle came from a successful dlopen and is closed only here, after every CSolver function
        // pointer into it is gone with the CSolver that owns this.
        unsafe {
            libc::dlclose(self.0);
        }
    }
}

/// A loaded solver library, adapted to [`MicromouseSolver`].
pub struct CSolver {
    name: String,
    init: InitFn,
    step: StepFn,
    phase: Option<PhaseFn>,
    target: Option<TargetFn>,
    /// Declared last: dropped after the function pointers into it.
    #[expect(
        dead_code,
        reason = "held only to close the library when the solver drops"
    )]
    handle: Handle,
}

// SAFETY: the library's functions are called through `&mut self` or `&self` of one CSolver, and the SDK's server holds
// it behind a mutex, so they never run on two threads at once; a C solver keeps no thread-bound state across calls
// by the contract.
unsafe impl Send for CSolver {}

impl Handle {
    /// The symbol `name`, or null.
    fn symbol(&self, name: &CStr) -> *mut c_void {
        // SAFETY: the handle is open while self lives, and name is NUL-terminated.
        unsafe { libc::dlsym(self.0, name.as_ptr()) }
    }
}

impl CSolver {
    /// Loads the solver library at `path` and checks its ABI version.
    ///
    /// # Errors
    ///
    /// The library does not open, lacks a required function, or is for another ABI version.
    pub fn load(path: &Path) -> Result<Self, LoadError> {
        use std::os::unix::ffi::OsStrExt;
        let c_path = CString::new(path.as_os_str().as_bytes()).map_err(LoadError::Path)?;
        // SAFETY: c_path is NUL-terminated and outlives the call. dlerror's message is copied before the next dl*
        // call can free it.
        let handle = unsafe {
            libc::dlerror();
            let handle = libc::dlopen(c_path.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL);
            if handle.is_null() {
                let err = libc::dlerror();
                let message = if err.is_null() {
                    "no message".to_owned()
                } else {
                    CStr::from_ptr(err).to_string_lossy().into_owned()
                };
                return Err(LoadError::Open(message));
            }
            Handle(handle)
        };
        let fallback = path.file_name().map_or_else(
            || "C solver".to_owned(),
            |n| n.to_string_lossy().into_owned(),
        );
        let required = |name: &CStr, shown: &'static str| {
            let ptr = handle.symbol(name);
            if ptr.is_null() {
                Err(LoadError::Missing(shown))
            } else {
                Ok(ptr)
            }
        };
        let (version, init, step) = (
            required(c"mm_abi_version", "mm_abi_version")?,
            required(c"mm_init", "mm_init")?,
            required(c"mm_step", "mm_step")?,
        );
        let (name, phase, target) = (
            handle.symbol(c"mm_algorithm_name"),
            handle.symbol(c"mm_phase"),
            handle.symbol(c"mm_target"),
        );
        // SAFETY: each non-null symbol is transmuted to the signature sdk/c/micromouse_api.h declares for it, which
        // abi.rs mirrors (checked by the layout test), and called only while the handle is open. A name is a C
        // string the library keeps while loaded.
        unsafe {
            let version = std::mem::transmute::<*mut c_void, AbiVersionFn>(version)();
            if version != MM_ABI_VERSION {
                return Err(LoadError::Version(version));
            }
            let name = if name.is_null() {
                None
            } else {
                let ptr = std::mem::transmute::<*mut c_void, NameFn>(name)();
                // only the first NAME_LEN_MAX bytes of a name count
                (!ptr.is_null()).then(|| {
                    let bytes = CStr::from_ptr(ptr).to_bytes();
                    String::from_utf8_lossy(bytes.get(..NAME_LEN_MAX).unwrap_or(bytes)).into_owned()
                })
            };
            Ok(Self {
                name: name.unwrap_or(fallback),
                init: std::mem::transmute::<*mut c_void, InitFn>(init),
                step: std::mem::transmute::<*mut c_void, StepFn>(step),
                phase: (!phase.is_null())
                    .then(|| std::mem::transmute::<*mut c_void, PhaseFn>(phase)),
                target: (!target.is_null())
                    .then(|| std::mem::transmute::<*mut c_void, TargetFn>(target)),
                handle,
            })
        }
    }
}

impl MicromouseSolver for CSolver {
    fn name(&self) -> &str {
        &self.name
    }

    fn init(&mut self, config: &ConfigOwned) -> Result<(), SolverFault> {
        let c_config = MmConfig::from_config(config)?;
        // SAFETY: init is the library's mm_init, open while self lives; c_config is a live MmConfig matching the
        // header's layout.
        let accepted = unsafe { (self.init)(&raw const c_config) };
        if accepted == MM_OK {
            Ok(())
        } else {
            Err(SolverFault::Unsupported)
        }
    }

    fn step(&mut self, frame: &SensorFrame) -> Result<ReplyOwned, SolverFault> {
        let c_frame = MmSensorFrame::from(frame);
        // SAFETY: step is the library's mm_step, open while self lives; c_frame is a live MmSensorFrame matching the
        // header's layout.
        let command = unsafe { (self.step)(&raw const c_frame) };
        command.to_reply()
    }

    fn phase(&self) -> Phase {
        // SAFETY: phase is the library's mm_phase, open while self lives.
        self.phase
            .and_then(|f| abi::phase(unsafe { f() }))
            .unwrap_or(Phase::Idle)
    }

    fn target(&self) -> Cell {
        // SAFETY: target is the library's mm_target, open while self lives.
        self.target
            .map_or(Cell { col: 0, row: 0 }, |f| abi::target(unsafe { f() }))
    }
}
