//! Optional system packages. Native CAD and physics never depend on these.
//! Only local, read-only APT queries run without an explicit user action.
use eframe::egui;
use std::{
    path::Path,
    process::{Child, Command, Output, Stdio},
    sync::mpsc::{self, Receiver, TryRecvError},
    thread,
    time::Duration,
};

const ROS_GUIDE: &str = "https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html";
const TERMINAL: &str = "/usr/bin/x-terminal-emulator";
const PACKAGES: [&str; 5] = [
    "ros-jazzy-ros-base",
    "ros-jazzy-rviz2",
    "ros-jazzy-desktop",
    "ros-dev-tools",
    "kicad",
];

struct Entry {
    title: &'static str,
    description: &'static str,
    indices: &'static [usize],
}

const ENTRIES: [Entry; 6] = [
    Entry {
        title: "ROS 2 Jazzy — full development",
        description: "Desktop, RViz, demos and ROS development tools. Largest option.",
        indices: &[2, 3],
    },
    Entry {
        title: "ROS 2 Jazzy — base",
        description: "Communication, Python/C++ APIs, messages and command-line tools.",
        indices: &[0],
    },
    Entry {
        title: "RViz 2",
        description: "Visualize ROS messages and MechaLab's simulated body frames.",
        indices: &[1],
    },
    Entry {
        title: "ROS 2 Jazzy — desktop",
        description: "Base, RViz and ROS examples. No development tool bundle.",
        indices: &[2],
    },
    Entry {
        title: "ROS development tools",
        description: "Build ROS workspaces and manage their dependencies.",
        indices: &[3],
    },
    Entry {
        title: "KiCad",
        description: "Optional external PCB editor. Not required for native CAD or physics.",
        indices: &[4],
    },
];

#[derive(Clone, Debug, PartialEq, Eq)]
enum PackageState {
    Installed(String),
    Available(String),
    NoCandidate,
    QueryFailed,
}

#[derive(Clone, Debug)]
struct Snapshot {
    supported: bool,
    os_name: String,
    terminal_available: bool,
    ros_setup: bool,
    packages: [PackageState; PACKAGES.len()],
}

/// Parse exact os-release keys without sourcing a shell script. Derivatives
/// and other Ubuntu releases do not receive Jazzy APT installation controls.
fn os_value<'a>(contents: &'a str, key: &str) -> Option<&'a str> {
    contents.lines().find_map(|line| {
        let (name, value) = line.split_once('=')?;
        if name != key {
            return None;
        }
        Some(value.trim().trim_matches('"').trim_matches('\''))
    })
}

fn supported_host(os: &str, platform: &str, arch: &str) -> bool {
    platform == "linux"
        && matches!(arch, "x86_64" | "aarch64")
        && os_value(os, "ID") == Some("ubuntu")
        && os_value(os, "VERSION_ID") == Some("24.04")
        && os_value(os, "VERSION_CODENAME") == Some("noble")
}

fn installed_version(output: &str) -> Option<&str> {
    let (status, version) = output.trim().split_once('\t')?;
    (matches!(status, "install ok installed" | "hold ok installed") && !version.is_empty())
        .then_some(version)
}

fn candidate_version(output: &str) -> Option<&str> {
    output.lines().find_map(|line| {
        let value = line.trim().strip_prefix("Candidate:")?.trim();
        (!value.is_empty() && value != "(none)").then_some(value)
    })
}

fn local_query(program: &str, args: &[&str]) -> std::io::Result<Output> {
    // Absolute system tools, bounded wait, no shell, no network operations.
    Command::new("/usr/bin/timeout")
        .args(["--kill-after=1s", "5s", program])
        .args(args)
        .env("LC_ALL", "C")
        .env_remove("APT_CONFIG")
        .stdin(Stdio::null())
        .output()
}

fn probe_package(package: &str) -> PackageState {
    let installed = local_query(
        "/usr/bin/dpkg-query",
        &["-W", "-f=${Status}\t${Version}", "--", package],
    );
    match installed {
        Ok(result) if result.status.success() => {
            let output = String::from_utf8_lossy(&result.stdout);
            if let Some(version) = installed_version(&output) {
                return PackageState::Installed(version.to_owned());
            }
            // Residual config files can be reinstalled. Interrupted or
            // otherwise uncertain dpkg states must be repaired manually.
            if !output.starts_with("deinstall ok config-files\t") {
                return PackageState::QueryFailed;
            }
        }
        Ok(result)
            if result.status.code() == Some(1)
                && String::from_utf8_lossy(&result.stderr)
                    .contains("no packages found matching") => {}
        _ => return PackageState::QueryFailed,
    }
    match local_query("/usr/bin/apt-cache", &["policy", "--", package]) {
        Ok(result) if result.status.success() => {
            match candidate_version(&String::from_utf8_lossy(&result.stdout)) {
                Some(version) => PackageState::Available(version.to_owned()),
                None => PackageState::NoCandidate,
            }
        }
        _ => PackageState::QueryFailed,
    }
}

fn probe() -> Snapshot {
    let os = std::fs::read_to_string("/etc/os-release").unwrap_or_default();
    let supported = supported_host(&os, std::env::consts::OS, std::env::consts::ARCH);
    let can_query = [
        "/usr/bin/timeout",
        "/usr/bin/dpkg-query",
        "/usr/bin/apt-cache",
    ]
    .iter()
    .all(|path| Path::new(path).is_file());
    Snapshot {
        supported,
        os_name: os_value(&os, "PRETTY_NAME")
            .unwrap_or("Unknown OS")
            .to_owned(),
        terminal_available: [TERMINAL, "/usr/bin/sudo", "/usr/bin/apt-get"]
            .iter()
            .all(|path| Path::new(path).is_file()),
        ros_setup: Path::new("/opt/ros/jazzy/setup.bash").is_file(),
        packages: std::array::from_fn(|i| {
            if can_query {
                probe_package(PACKAGES[i])
            } else {
                PackageState::QueryFailed
            }
        }),
    }
}

impl Snapshot {
    /// A plan contains only missing, cached-candidate packages from the
    /// fixed catalog. Unsupported OS or partial/unknown availability blocks it.
    fn install_plan(&self, entry: usize) -> Option<Vec<&'static str>> {
        if !self.supported {
            return None;
        }
        let mut missing = Vec::new();
        for &index in ENTRIES.get(entry)?.indices {
            match &self.packages[index] {
                PackageState::Installed(_) => {}
                PackageState::Available(_) => missing.push(PACKAGES[index]),
                _ => return None,
            }
        }
        (!missing.is_empty()).then_some(missing)
    }
}

fn terminal_args(packages: &[&'static str]) -> Vec<&'static str> {
    let mut args = vec![
        "-e",
        "/usr/bin/sudo",
        "--",
        "/usr/bin/apt-get",
        "install",
        "--",
    ];
    args.extend_from_slice(packages);
    args
}

fn install_command(packages: &[&'static str]) -> String {
    format!("sudo apt-get install -- {}", packages.join(" "))
}

#[derive(Default)]
pub struct PackageSettings {
    pub open: bool,
    snapshot: Option<Snapshot>,
    worker: Option<Receiver<Snapshot>>,
    review: Option<usize>,
    installer: Option<Child>,
    message: String,
}

impl PackageSettings {
    fn refresh(&mut self) {
        if self.worker.is_some() || self.installer.is_some() {
            return;
        }
        self.review = None;
        let (tx, rx) = mpsc::sync_channel(1);
        match thread::Builder::new()
            .name("package-status".into())
            .spawn(move || {
                let _ = tx.send(probe());
            }) {
            Ok(_) => self.worker = Some(rx),
            Err(error) => self.message = format!("Could not check package status: {error}"),
        }
    }

    fn poll(&mut self, ctx: &egui::Context) {
        if let Some(worker) = &self.worker {
            match worker.try_recv() {
                Ok(snapshot) => {
                    self.snapshot = Some(snapshot);
                    self.worker = None;
                }
                Err(TryRecvError::Disconnected) => {
                    self.worker = None;
                    self.message = "Package status check failed; refresh to retry.".into();
                }
                Err(TryRecvError::Empty) => ctx.request_repaint_after(Duration::from_millis(150)),
            }
        }
        if let Some(installer) = &mut self.installer {
            match installer.try_wait() {
                Ok(None) => ctx.request_repaint_after(Duration::from_millis(400)),
                result => {
                    self.message = match result {
                        Ok(Some(status)) => format!(
                            "Installer terminal exited ({status}). Check APT status below; refresh again if the terminal is still open."
                        ),
                        Err(error) => format!("Could not monitor installer terminal: {error}"),
                        Ok(None) => unreachable!(),
                    };
                    self.installer = None;
                    self.refresh();
                }
            }
        }
    }

    fn launch(&mut self, entry: usize) {
        // Recheck platform on every launch. Never pass text from projects,
        // shell commands, package versions, repositories or user input.
        let now = std::fs::read_to_string("/etc/os-release").unwrap_or_default();
        if self.review != Some(entry)
            || self.worker.is_some()
            || self.installer.is_some()
            || !supported_host(&now, std::env::consts::OS, std::env::consts::ARCH)
        {
            return;
        }
        let Some(snapshot) = self.snapshot.as_ref() else {
            return;
        };
        let Some(packages) = snapshot.install_plan(entry) else {
            return;
        };
        if !snapshot.terminal_available {
            return;
        }
        match Command::new(TERMINAL)
            .args(terminal_args(&packages))
            .env_remove("APT_CONFIG")
            .spawn()
        {
            Ok(child) => {
                self.installer = Some(child);
                self.review = None;
                self.message = "Review the APT download, disk usage and confirmation in your terminal. MechaLab never receives your sudo password.".into();
            }
            Err(error) => {
                self.message =
                    format!("Could not open installer terminal: {error}. Copy the command instead.")
            }
        }
    }

    pub fn draw(&mut self, ctx: &egui::Context) {
        self.poll(ctx);
        if !self.open {
            self.review = None;
            return;
        }
        if self.snapshot.is_none() && self.worker.is_none() && self.message.is_empty() {
            self.refresh();
        }
        let mut open = self.open;
        let mut refresh = false;
        let mut review = None;
        let mut launch = None;
        let busy = self.worker.is_some() || self.installer.is_some();
        egui::Window::new("Settings — Optional packages")
            .open(&mut open)
            .default_width(650.0)
            .vscroll(true)
            .show(ctx, |ui| {
                ui.heading("Bundled core");
                ui.label("MechaLab CAD and native physics work without ROS, MuJoCo or external packages.");
                ui.separator();
                ui.horizontal(|ui| {
                    ui.heading("System packages");
                    if ui.add_enabled(!busy, egui::Button::new("Refresh status")).clicked() {
                        refresh = true;
                    }
                    if self.worker.is_some() { ui.spinner(); ui.label("Checking local APT cache…"); }
                });
                if !self.message.is_empty() { ui.label(&self.message); }
                ui.hyperlink_to("Official ROS 2 Jazzy repository setup", ROS_GUIDE);
                let Some(snapshot) = &self.snapshot else {
                    ui.weak("Package status has not been checked.");
                    return;
                };
                ui.label(format!("Host: {}", snapshot.os_name));
                if !snapshot.supported {
                    ui.colored_label(egui::Color32::YELLOW, "Install controls require Ubuntu 24.04 (Noble) on x86-64 or ARM64. Other distributions: use their official installation method.");
                }
                ui.label(if snapshot.ros_setup {
                    "ROS Jazzy setup file detected. This does not prove the ROS environment is active."
                } else {
                    "No /opt/ros/jazzy/setup.bash found. A source or alternate-prefix installation may still exist."
                });
                ui.weak("APT status is from this computer only. If a package has no candidate, configure the official repository and refresh APT in your terminal, then refresh here.");
                for (index, entry) in ENTRIES.iter().enumerate() {
                    ui.group(|ui| {
                        ui.strong(entry.title);
                        ui.label(entry.description);
                        for &i in entry.indices {
                            let state = match &snapshot.packages[i] {
                                PackageState::Installed(v) => format!("Installed (APT): {v}"),
                                PackageState::Available(v) => format!("Available: {v}"),
                                PackageState::NoCandidate => "Not installed / no cached candidate".into(),
                                PackageState::QueryFailed => "Status unavailable".into(),
                            };
                            ui.horizontal_wrapped(|ui| {
                                ui.monospace(PACKAGES[i]);
                                ui.label(state);
                            });
                        }
                        if ui.add_enabled(!busy && snapshot.install_plan(index).is_some(), egui::Button::new("Install…")).clicked() {
                            review = Some(index);
                        }
                        if self.review == Some(index)
                            && let Some(packages) = snapshot.install_plan(index)
                        {
                            ui.separator();
                            ui.heading("Review installation");
                            ui.label("APT may install or update dependencies and consume disk space. Review its confirmation in the terminal. MechaLab never adds repositories or runs a system-wide upgrade.");
                            let command = install_command(&packages);
                            ui.monospace(&command);
                            ui.horizontal_wrapped(|ui| {
                                if ui.button("Copy command").clicked() { ctx.copy_text(command); }
                                if ui.add_enabled(!busy && snapshot.terminal_available, egui::Button::new("Open installer terminal")).clicked() {
                                    launch = Some(index);
                                }
                                if ui.button("Cancel").clicked() { self.review = None; }
                            });
                            if !snapshot.terminal_available {
                                ui.weak("Compatible terminal or sudo not available. Copy the command and run it yourself if appropriate.");
                            }
                        }
                    });
                }
            });
        self.open = open;
        if !open {
            self.review = None;
            return;
        }
        if refresh {
            self.refresh();
        }
        if let Some(index) = review {
            self.review = Some(index);
        }
        if let Some(index) = launch {
            self.launch(index);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn snapshot() -> Snapshot {
        Snapshot {
            supported: true,
            os_name: "Ubuntu 24.04 LTS".into(),
            terminal_available: true,
            ros_setup: false,
            packages: std::array::from_fn(|_| PackageState::Available("1.0".into())),
        }
    }

    #[test]
    fn installation_is_restricted_to_jazzy_binary_platform() {
        let noble = "ID=ubuntu\nVERSION_ID=\"24.04\"\nVERSION_CODENAME=noble";
        assert!(supported_host(noble, "linux", "x86_64"));
        assert!(supported_host(noble, "linux", "aarch64"));
        assert!(!supported_host(noble, "linux", "riscv64"));
        assert!(!supported_host(noble, "windows", "x86_64"));
        assert!(!supported_host(
            "ID=debian\nID_LIKE=ubuntu\nVERSION_ID=24.04\nVERSION_CODENAME=noble",
            "linux",
            "x86_64"
        ));
        assert!(!supported_host(
            "ID=ubuntu\nVERSION_ID=22.04\nVERSION_CODENAME=jammy",
            "linux",
            "x86_64"
        ));
    }

    #[test]
    fn apt_states_require_exact_status_and_valid_cached_candidate() {
        assert_eq!(
            installed_version("install ok installed\t1.2-3\n"),
            Some("1.2-3")
        );
        assert_eq!(installed_version("deinstall ok config-files\t1.2"), None);
        assert_eq!(installed_version("hold ok installed\t1.2"), Some("1.2"));
        assert_eq!(
            installed_version("install reinstreq half-installed\t1.2"),
            None
        );
        assert_eq!(
            candidate_version("P:\n  Installed: (none)\n  Candidate: 1.2-3\n"),
            Some("1.2-3")
        );
        assert_eq!(candidate_version("  Candidate: (none)\n"), None);
        assert_eq!(candidate_version(""), None);
    }

    #[test]
    fn full_bundle_is_allowlisted_and_skips_installed_packages() {
        let mut s = snapshot();
        assert_eq!(
            s.install_plan(0),
            Some(vec!["ros-jazzy-desktop", "ros-dev-tools"])
        );
        s.packages[2] = PackageState::Installed("1.2".into());
        assert_eq!(s.install_plan(0), Some(vec!["ros-dev-tools"]));
        assert_eq!(s.install_plan(3), None);
        s.packages[3] = PackageState::NoCandidate;
        assert_eq!(s.install_plan(0), None);
        s.packages[3] = PackageState::QueryFailed;
        assert_eq!(s.install_plan(0), None);
        s.supported = false;
        assert_eq!(s.install_plan(5), None);
        assert_eq!(s.install_plan(999), None);
    }

    #[test]
    fn reviewed_install_uses_terminal_and_no_shell_or_auto_yes() {
        let packages = snapshot().install_plan(0).unwrap();
        assert_eq!(
            terminal_args(&packages),
            vec![
                "-e",
                "/usr/bin/sudo",
                "--",
                "/usr/bin/apt-get",
                "install",
                "--",
                "ros-jazzy-desktop",
                "ros-dev-tools"
            ]
        );
        assert_eq!(
            install_command(&packages),
            "sudo apt-get install -- ros-jazzy-desktop ros-dev-tools"
        );
    }

    #[test]
    fn settings_window_renders_review_without_installing_anything() {
        let mut settings = PackageSettings {
            open: true,
            snapshot: Some(snapshot()),
            review: Some(0),
            ..Default::default()
        };
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |root| settings.draw(root.ctx()));
        output.textures_delta.clear();
        assert!(!output.shapes.is_empty());
        assert!(settings.installer.is_none());
        assert!(settings.worker.is_none());
        assert_eq!(settings.review, Some(0));
        settings.open = false;
        settings.draw(&ctx);
        assert!(settings.review.is_none());
    }
}
