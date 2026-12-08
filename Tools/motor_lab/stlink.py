"""ST's installed GDB server + ARM GDB. No serial or Python USB dependency."""
from pathlib import Path
import os
import shutil
import socket
import subprocess
import time

ROOT = Path(__file__).resolve().parents[2]
HIDDEN = subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0


def discover(name):
    override = os.environ.get({
        "ST-LINK_gdbserver.exe": "MOTOR_LAB_SERVER",
        "arm-none-eabi-gdb.exe": "MOTOR_LAB_GDB",
        "STM32_Programmer_CLI.exe": "MOTOR_LAB_PROGRAMMER",
    }[name])
    if override and Path(override).is_file():
        return Path(override)
    found = shutil.which(name)
    if found:
        return Path(found)
    roots = [
        Path("C:/ST"),
        Path("C:/Program Files/STMicroelectronics"),
        Path("E:/STMicroelectronics"),
        Path("D:/STMicroelectronics"),
        Path("E:/ST"),
        Path("D:/ST"),
    ]
    local_app_data = os.environ.get("LOCALAPPDATA")
    if local_app_data:
        roots.append(Path(local_app_data) / "stm32cube" / "bundles")
    for root in roots:
        if root.exists():
            matches = sorted(root.rglob(name), reverse=True)
            if matches:
                return matches[0]
    raise FileNotFoundError(f"{name} not found. Install STM32CubeCLT, STM32CubeIDE, or VS Code STM32 bundles.")


def run(command, timeout=20, cwd=None):
    result = subprocess.run([str(v) for v in command], capture_output=True,
                            text=True, errors="replace", timeout=timeout,
                            creationflags=HIDDEN, cwd=cwd)
    if result.returncode:
        raise RuntimeError(result.stdout + result.stderr)
    return result.stdout + result.stderr


def probe():
    return run([discover("STM32_Programmer_CLI.exe"), "-l", "st-link"])


def quote(path):
    # GDB string quoting, never invoke a command shell.
    return '"' + Path(path).resolve().as_posix().replace('"', '\\"') + '"'


def capture(folder, mode, duty, duration, log):
    if mode not in ("step", "ramp", "multistep") or not 1 <= duty <= 800 or not 1000 <= duration <= 10000:
        raise ValueError("Use step/ramp/multistep, 0.1..80% duty and 1..10 seconds.")
    if mode == "multistep" and (not 6000 <= duration <= 8000 or duration % 4):
        raise ValueError("Multistep needs four equal stages of 1500..2000 ms.")
    elf = ROOT / "Debug/LineFollower_Project.elf"
    if not elf.exists():
        raise FileNotFoundError("Build the Debug firmware in CubeIDE first.")
    folder = Path(folder).resolve()
    folder.mkdir(parents=True, exist_ok=True)
    server, gdb = discover("ST-LINK_gdbserver.exe"), discover("arm-none-eabi-gdb.exe")
    programmer = discover("STM32_Programmer_CLI.exe")
    # Reserve a currently free port; server starts immediately after release.
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    binary = folder / "capture.bin"
    script = folder / "capture.gdb"
    script.write_text("\n".join([
        "set pagination off", "set confirm off", "set remotetimeout 10",
        f"file {quote(elf)}", f"target extended-remote 127.0.0.1:{port}",
        "monitor reset", "load", "compare-sections", "monitor reset",
        "tbreak main", "continue",
        "set variable app_motor_test_boot = 1",
        "tbreak App_MotorTest_Update", "continue",
        "set variable app_motor_test_config.armed = 0",
        f"set variable app_motor_test_config.mode = {dict(step=0, ramp=1, multistep=2)[mode]}",
        f"set variable app_motor_test_config.duty_permille = {duty}",
        f"set variable app_motor_test_config.duration_ms = {duration}",
        "tbreak App_MotorTest_Complete",
        "set variable app_motor_test_config.armed = 1", "continue",
        'printf "CAPTURE_DONE count=%u full=%u late=%u\\n", app_motor_test_status.log_count, app_motor_test_status.log_full, app_motor_test_status.late_samples',
        "if app_motor_test_status.log_full",
        '  echo ERROR: Capture buffer full\\n', "  quit 2", "end",
        "if app_motor_test_status.log_count == 0", "  quit 3", "end",
        # GDB dump treats quotes as part of its filename on this Windows build.
        # Run GDB in the capture directory and use a simple, unquoted basename.
        "dump binary memory capture.bin &app_motor_step_log[0] &app_motor_step_log[app_motor_test_status.log_count]",
        "set variable app_motor_test_config.armed = 0",
        "detach", "quit",
    ]) + "\n", encoding="utf-8")
    log("Starting ST-LINK server. Close CubeIDE debug sessions first.")
    with (folder / "server.log").open("w") as server_log:
        process = subprocess.Popen(
            [str(server), "-d", "-p", str(port), "-cp", str(programmer.parent),
             "--frequency", "1000", "--halt"],
            stdout=server_log, stderr=subprocess.STDOUT,
            creationflags=HIDDEN, cwd=folder)
        try:
            # Do not test-connect to the GDB socket: a connection can consume
            # the server's single session. GDB retries while the server starts.
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                if process.poll() is not None:
                    raise RuntimeError((folder / "server.log").read_text(errors="replace"))
                text = (folder / "server.log").read_text(errors="replace").lower()
                if "waiting for debugger connection" in text or "listening at" in text:
                    break
                time.sleep(0.1)
            else:
                raise TimeoutError("Server not ready; see server.log.")
            log("Flashing firmware and running both motors. Allow the test to finish.")
            output = run([gdb, "--batch", "-nx", "-x", script],
                         timeout=duration/1000 + 45, cwd=folder)
            (folder / "gdb.log").write_text(output, encoding="utf-8")
            if "CAPTURE_DONE" not in output or not binary.exists():
                raise RuntimeError("Capture did not finish. See gdb.log.")
            log(output[output.index("CAPTURE_DONE"):].splitlines()[0])
            return binary
        except Exception as error:
            if not (folder / "gdb.log").exists():
                (folder / "gdb.log").write_text(str(error), encoding="utf-8")
            log("Capture failed. Disconnect motor power if motion persists; the firmware normally stops itself.")
            raise
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


