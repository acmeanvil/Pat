"""Build the Fusion add-in: bundle the compiled engine and machines, zip it.

    python fusion/build_addin.py [--universal2] [--fusion-python PATH]

1. Builds the ``pat`` Python extension with maturin. The abi3 wheel works with
   any Python >= 3.10. With ``--universal2`` on macOS it builds for Intel and
   Apple Silicon.

   On Windows an abi3 module links ``python3.dll``, which Fusion's embedded
   Python does not ship, so it fails there with "DLL load failed". The script
   therefore also builds a module for Fusion's Python version
   (``FUSION_PYTHON``), which links ``python3XY.dll`` instead. Python prefers
   ``pat.cp3XY-win_amd64.pyd`` over the abi3 ``pat.pyd`` automatically. The
   interpreter used for that build is ``--fusion-python PATH``, else
   ``py -3.XY``, else ``uv python find 3.XY``.
2. Extracts the wheel's module into ``fusion/PatCAM/lib/``.
3. Copies ``machines/*.toml`` into ``fusion/PatCAM/resources/machines/``.
4. Writes ``dist/PatCAM-<platform>.zip``, ready to unzip into Fusion's
   AddIns folder.
"""

import glob
import os
import platform
import shutil
import subprocess
import sys
import zipfile

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ADDIN = os.path.join(REPO, "fusion", "PatCAM")
CRATE = os.path.join(REPO, "crates", "pat-py", "Cargo.toml")
# The Python embedded in Fusion (check Fusion's install folder, Python/python.exe).
FUSION_PYTHON = "3.14"


def arg(name):
    if name in sys.argv:
        i = sys.argv.index(name)
        if i + 1 < len(sys.argv):
            return sys.argv[i + 1]
    return None


def find_python(version):
    """Path of a CPython `version` interpreter, or None."""
    for cmd in (["py", "-" + version], ["uv", "python", "find", version]):
        try:
            if cmd[0] == "py":
                cmd = cmd + ["-c", "import sys; print(sys.executable)"]
            out = subprocess.run(cmd, capture_output=True, text=True, check=True).stdout.strip()
        except (OSError, subprocess.CalledProcessError):
            continue
        if out:
            return out.splitlines()[-1]
    return None


def build_wheel(extra):
    wheels = os.path.join(REPO, "target", "wheels")
    shutil.rmtree(wheels, ignore_errors=True)
    cmd = [sys.executable, "-m", "maturin", "build", "--release", "-m", CRATE] + extra
    subprocess.check_call(cmd, cwd=REPO)
    return sorted(glob.glob(os.path.join(wheels, "*.whl")))[-1]


def main():
    universal = "--universal2" in sys.argv
    extra = ["--target", "universal2-apple-darwin"] if universal and sys.platform == "darwin" else []
    wheel = build_wheel(extra)

    lib = os.path.join(ADDIN, "lib")
    for entry in os.listdir(lib) if os.path.isdir(lib) else []:
        if entry != ".gitkeep":
            p = os.path.join(lib, entry)
            shutil.rmtree(p) if os.path.isdir(p) else os.remove(p)
    os.makedirs(lib, exist_ok=True)
    with zipfile.ZipFile(wheel) as z:
        for name in z.namelist():
            if ".dist-info/" in name:
                continue
            z.extract(name, lib)

    if sys.platform == "win32":
        interp = arg("--fusion-python") or find_python(FUSION_PYTHON)
        if not interp:
            sys.exit(
                "Python %s not found. Fusion's Python needs a module built for it; install it "
                "(uv python install %s) or pass --fusion-python PATH." % (FUSION_PYTHON, FUSION_PYTHON)
            )
        wheel = build_wheel(["--no-default-features", "-i", interp])
        with zipfile.ZipFile(wheel) as z:
            pyds = [n for n in z.namelist() if n.endswith(".pyd")]
            if not pyds or not os.path.basename(pyds[0]).startswith("pat.cp"):
                sys.exit("expected a version-specific pat.cp*.pyd in %s" % wheel)
            for name in pyds:
                z.extract(name, lib)
    print("engine:", ", ".join(sorted(os.listdir(os.path.join(lib, "pat")))))

    machines = os.path.join(ADDIN, "resources", "machines")
    os.makedirs(machines, exist_ok=True)
    for f in glob.glob(os.path.join(REPO, "machines", "*.toml")):
        shutil.copy(f, machines)

    tag = {"darwin": "macos", "win32": "windows"}.get(sys.platform, sys.platform)
    arch = "universal2" if universal and sys.platform == "darwin" else platform.machine().lower()
    dist = os.path.join(REPO, "dist")
    os.makedirs(dist, exist_ok=True)
    out = os.path.join(dist, "PatCAM-%s-%s.zip" % (tag, arch))
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        for root, dirs, files in os.walk(ADDIN):
            dirs[:] = [d for d in dirs if d != "__pycache__"]
            for f in files:
                if f.endswith(".pyc") or f == ".gitkeep":
                    continue
                full = os.path.join(root, f)
                z.write(full, os.path.join("PatCAM", os.path.relpath(full, ADDIN)))
    print("wrote", out)


if __name__ == "__main__":
    main()
