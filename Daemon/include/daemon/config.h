#ifndef DAEMON_CONFIG_H
#define DAEMON_CONFIG_H

// Compile-time defaults. Each can be overridden at runtime with the
// matching PIOBC_*_PATH environment variable, which is useful for running
// the daemon unprivileged during development/testing.
#define DAEMON_STATE_PATH_DEFAULT  "/var/lib/piobc/daemon_state.bin"
#define DAEMON_SOCKET_PATH_DEFAULT "/run/piobc/daemond.sock"
#define DAEMON_PID_PATH_DEFAULT    "/run/piobc/daemond.pid"

// File video_uploader (Daemon/src/video_uploader.c) reads and ships to the
// OBC as a bulk Image/Video Data Transfer (APID 0x032) on daemon startup.
// Drop a real video file at this path (or point PIOBC_VIDEO_UPLOAD_PATH at
// one) to exercise a real bulk upload through the real "network" bridge; if
// it's absent, register_video_uploader() just skips supervising the process.
#define DAEMON_VIDEO_UPLOAD_PATH_DEFAULT "/var/lib/piobc/video_upload.bin"

#define DAEMON_NAME_MAX         32
#define DAEMON_MAX_CLIENTS      32
#define DAEMON_MAX_PROCESSES    16
#define DAEMON_MAX_MSG_PAYLOAD  4096

// Process supervision
#define DAEMON_RESTART_MAX_ATTEMPTS  5   // within the window below, per process
#define DAEMON_RESTART_WINDOW_SEC    60
#define DAEMON_RESTART_BACKOFF_MS    500 // multiplied by attempt count

#define DAEMON_SHUTDOWN_GRACE_MS     3000
#define DAEMON_TICK_MS               1000

const char *daemon_state_path(void);
const char *daemon_socket_path(void);
const char *daemon_pid_path(void);
const char *daemon_video_upload_path(void);

// Set PIOBC_DISABLE_PAYLOAD_APP to any non-empty value to skip
// auto-spawning the dummy payload_app (Daemon/src/payload_app.c). Useful
// once a real payload application process is registering under its own
// name and sending real ADCS/bulk traffic - without this, payload_app's
// synthetic traffic interleaves with it on the same link.
int daemon_payload_app_disabled(void);

// Directory PayloadSoftware's experiment scripts live in (so e.g.
// spin_test.py's CWD-relative paths - Logs/, bota_binary_gen0.json -
// resolve correctly when daemond launches it). No compile-time default:
// if PIOBC_PAYLOAD_SOFTWARE_DIR isn't set, register_spin_test() (Daemon/
// src/main.c) just skips registering it, same as register_video_uploader()
// skips when its input file is missing. Returns NULL if unset.
const char *daemon_payload_software_dir(void);

// Interpreter used to launch spin_test.py (Daemon/src/main.c's
// register_spin_test()). Defaults to "python3", PATH-searched via execvp -
// which resolves against daemond's own environment, not a virtualenv you
// source by hand in a login shell. Set PIOBC_SPIN_TEST_PYTHON to an
// absolute interpreter path (e.g. a venv's bin/python3) to sidestep that,
// especially under sudo, which strips PATH on most distros.
const char *daemon_spin_test_python(void);

#endif
