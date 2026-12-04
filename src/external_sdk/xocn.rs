// SPDX-License-Identifier: GPL-3.0-or-later

use std::sync::OnceLock;

#[cfg(target_os = "windows")]
type PathChar = u16;
#[cfg(target_os = "macos")]
type PathChar = std::ffi::c_char;

type Probe = unsafe extern "C" fn(*const PathChar) -> u64;
type Configured = unsafe extern "C" fn() -> bool;

struct Reader {
    probe: Probe,
    configured: Configured,
}

static READER: OnceLock<Option<Reader>> = OnceLock::new();

pub const DECODER: &str = "XOCN";

// The suffix selects the Sony reader without claiming ordinary MXF files.
pub fn player_url(url: &str) -> String {
    format!("{url}.gyroflow-xocn")
}

#[cfg(target_os = "windows")]
fn load_reader() -> Option<Reader> {
    use std::os::windows::ffi::OsStrExt;
    use windows::Win32::System::LibraryLoader::{
        GetProcAddress, LOAD_LIBRARY_SEARCH_DEFAULT_DIRS, LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR, LoadLibraryExW,
    };
    use windows::core::{PCWSTR, s};

    let dll = std::env::current_exe().ok()?.with_file_name("mdk-xocn.dll");
    if !dll.is_file() {
        return None;
    }
    let path: Vec<_> = dll.as_os_str().encode_wide().chain([0]).collect();
    // MDK and the probe share this module for the lifetime of the application.
    let module = unsafe {
        LoadLibraryExW(PCWSTR(path.as_ptr()), None, LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_DEFAULT_DIRS)
    }.ok()?;
    let probe = unsafe { GetProcAddress(module, s!("gyroflow_xocn_probe")) }?;
    let configured = unsafe { GetProcAddress(module, s!("gyroflow_xocn_configured")) }?;
    Some(Reader {
        probe: unsafe { std::mem::transmute::<_, Probe>(probe) },
        configured: unsafe { std::mem::transmute::<_, Configured>(configured) },
    })
}

#[cfg(target_os = "macos")]
fn load_reader() -> Option<Reader> {
    use std::ffi::{CString, c_char, c_int, c_void};
    use std::os::unix::ffi::OsStrExt;
    unsafe extern "C" {
        fn dlopen(path: *const c_char, mode: c_int) -> *mut c_void;
        fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
    }
    const RTLD_NOW: c_int = 0x2;
    const RTLD_LOCAL: c_int = 0x4;

    // `just mdk` builds the reader into mdk.framework beside mdk-crm, and the build copies the framework
    // to Contents/Frameworks (target/Frameworks when run from cargo).
    let dylib = std::env::current_exe().ok()?.parent()?.join("../Frameworks/mdk.framework/Versions/A/libmdk-xocn.dylib");
    if !dylib.is_file() {
        return None;
    }
    let path = CString::new(dylib.as_os_str().as_bytes()).ok()?;
    // MDK and the probe share this module for the lifetime of the application.
    let module = unsafe { dlopen(path.as_ptr(), RTLD_NOW | RTLD_LOCAL) };
    if module.is_null() {
        return None;
    }
    let probe = unsafe { dlsym(module, c"gyroflow_xocn_probe".as_ptr()) };
    let configured = unsafe { dlsym(module, c"gyroflow_xocn_configured".as_ptr()) };
    if probe.is_null() || configured.is_null() {
        return None;
    }
    Some(Reader {
        probe: unsafe { std::mem::transmute::<*mut c_void, Probe>(probe) },
        configured: unsafe { std::mem::transmute::<*mut c_void, Configured>(configured) },
    })
}

pub fn enabled() -> bool {
    READER.get_or_init(load_reader).as_ref().is_some_and(|reader| unsafe { (reader.configured)() })
}

pub fn source_size(url: &str) -> Option<(usize, usize)> {
    if !enabled() {
        return None;
    }
    let path = url::Url::parse(url).ok()?.to_file_path().ok()?;
    #[cfg(target_os = "windows")]
    let path: Vec<PathChar> = {
        use std::os::windows::ffi::OsStrExt;
        path.as_os_str().encode_wide().chain([0]).collect()
    };
    #[cfg(target_os = "macos")]
    let path = {
        use std::os::unix::ffi::OsStrExt;
        std::ffi::CString::new(path.as_os_str().as_bytes()).ok()?
    };
    let reader = READER.get_or_init(load_reader).as_ref()?;
    let size = unsafe { (reader.probe)(path.as_ptr()) };
    (size != 0).then_some(((size >> 32) as usize, (size as u32) as usize))
}
