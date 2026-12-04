//! Background work of the app: the one place it starts a thread, so the window never waits on a build or a process.

/// Runs `work` on a new thread named `name`, which ends on its own.
///
/// # Errors
///
/// The OS refused a new thread; `work` is dropped without running.
pub(crate) fn spawn(name: &str, work: impl FnOnce() + Send + 'static) -> std::io::Result<()> {
    std::thread::Builder::new()
        .name(name.to_owned())
        .spawn(work)
        .map(drop)
}
