//! Loading a solver library with `dlopen` and calling it through the C contract.

use crate::abi::{
    self, MM_ABI_VERSION, MM_OK, MM_SETTING_CHOICES_MAX, MmCell, MmCommand, MmConfig,
    MmSensorFrame, MmSettings,
};
use crate::settings::{self, Field, Served, TableError};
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
type SettingsFn = unsafe extern "C" fn() -> *const MmSettings;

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
    /// The table `mm_settings` returns is broken: why.
    Settings(TableError),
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
            Self::Settings(e) => write!(f, "the library's settings table is broken: {e}"),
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
    /// The settings the library declares, served from its own struct.
    settings: Option<Served>,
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
        let (name, phase, target, table) = (
            handle.symbol(c"mm_algorithm_name"),
            handle.symbol(c"mm_phase"),
            handle.symbol(c"mm_target"),
            handle.symbol(c"mm_settings"),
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
            let table = if table.is_null() {
                None
            } else {
                read_table(std::mem::transmute::<*mut c_void, SettingsFn>(table)())
                    .map_err(LoadError::Settings)?
            };
            let name = name.unwrap_or(fallback);
            let settings = table
                .map(|(values, fields)| settings::serve(&name, values, fields))
                .transpose()
                .map_err(LoadError::Settings)?;
            Ok(Self {
                name,
                settings,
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

/// The settings struct of a library: `size_bytes` at `ptr`, which the library keeps while loaded.
pub(crate) struct Values {
    ptr: *mut u8,
    size_bytes: usize,
}

// SAFETY: the struct is touched only through the CSolver that owns this, which the SDK's server holds behind a mutex,
// and never while the library runs: the backend refuses a write during a run, and `mm_init` and `mm_step` take `&mut`
// of the same CSolver.
unsafe impl Send for Values {}

impl Values {
    /// The `len` bytes at `offset`; `None` past the struct's end.
    #[cfg(test)]
    pub(crate) fn for_test(ptr: *mut u8, size_bytes: usize) -> Self {
        Self { ptr, size_bytes }
    }

    pub(crate) fn read(&self, offset: usize, len: usize) -> Option<Vec<u8>> {
        let end = offset.checked_add(len)?;
        (end <= self.size_bytes).then(|| {
            // SAFETY: offset..end is inside the struct of `size_bytes` the library keeps at ptr while loaded; bytes
            // of any value are valid u8s.
            unsafe { std::slice::from_raw_parts(self.ptr.add(offset), len) }.to_vec()
        })
    }

    /// Writes `bytes` at `offset`; false, writing nothing, past the struct's end.
    pub(crate) fn write(&mut self, offset: usize, bytes: &[u8]) -> bool {
        let fits = offset
            .checked_add(bytes.len())
            .is_some_and(|end| end <= self.size_bytes);
        if fits {
            // SAFETY: offset..offset + len is inside the struct the library keeps at ptr while loaded, and nothing
            // else reads or writes it now (see the Send impl); the bytes are a value of the field's C type, checked
            // by the caller.
            unsafe {
                std::ptr::copy_nonoverlapping(bytes.as_ptr(), self.ptr.add(offset), bytes.len());
            }
        }
        fits
    }
}

/// A C string the library keeps while loaded, as an owned string; `None` for null.
///
/// # Safety
///
/// `ptr` is null or points to a NUL-terminated string.
unsafe fn owned(ptr: *const c_char) -> Option<String> {
    (!ptr.is_null()).then(|| {
        // SAFETY: the caller's: a NUL-terminated string, not null here.
        unsafe { CStr::from_ptr(ptr) }
            .to_string_lossy()
            .into_owned()
    })
}

/// The table `mm_settings` returned, copied: the struct and its fields; `None` for null or no settings.
///
/// # Safety
///
/// `table` is null or points to an `MmSettings` the library keeps while loaded, as the header describes it.
unsafe fn read_table(table: *const MmSettings) -> Result<Option<(Values, Vec<Field>)>, TableError> {
    // SAFETY: the caller's: null or a live MmSettings.
    let Some(table) = (unsafe { table.as_ref() }) else {
        return Ok(None);
    };
    if table.count == 0 {
        return Ok(None);
    }
    if table.values.is_null() || table.settings.is_null() {
        return Err(TableError::Null);
    }
    let count = usize::try_from(table.count).ok().ok_or(TableError::Null)?;
    // SAFETY: settings points to count MmSettings the library keeps while loaded.
    let entries = unsafe { std::slice::from_raw_parts(table.settings, count) };
    let mut fields = Vec::with_capacity(count);
    for (i, entry) in entries.iter().enumerate() {
        // SAFETY: names, docs and choices are NUL-terminated C strings or null, as the header asks.
        let name = unsafe { owned(entry.name) }.ok_or(TableError::Unnamed(i))?;
        let mut choices = vec![];
        if !entry.choices.is_null() {
            for k in 0..=MM_SETTING_CHOICES_MAX {
                // SAFETY: choices is a NULL-terminated array of C strings; reading stops at its NULL, or one past
                // the most it may have, which is refused.
                let choice = unsafe { *entry.choices.add(k) };
                // SAFETY: each choice is a NUL-terminated C string, or the NULL that ends them.
                match unsafe { owned(choice) } {
                    Some(c) if k < MM_SETTING_CHOICES_MAX => choices.push(c),
                    Some(_) => return Err(TableError::Choices { name }),
                    None => break,
                }
            }
        }
        fields.push(Field {
            // SAFETY: as for the name.
            doc: unsafe { owned(entry.doc) }.unwrap_or_default(),
            kind: entry.kind,
            offset: entry.offset,
            min: entry.min,
            max: entry.max,
            choices,
            name,
        });
    }
    let values = Values {
        ptr: table.values.cast(),
        size_bytes: usize::try_from(table.size_bytes)
            .ok()
            .ok_or(TableError::Null)?,
    };
    Ok(Some((values, fields)))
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

    fn settings(&mut self) -> Option<&mut dyn micromouse_sdk::settings::Module> {
        self.settings.as_mut().map(Served::module)
    }
}
