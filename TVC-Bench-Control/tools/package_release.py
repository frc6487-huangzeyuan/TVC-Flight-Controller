"""Package the standalone bench controller, console and existing ESP32 build."""
import argparse
import json
import os
from pathlib import Path
import re
import zipfile


ROOT = Path(__file__).resolve().parents[1]
SKIP_DIRS = {".git", "build", "__pycache__", ".venv", "node_modules"}
SKIP_FILES = {"WifiSettings.h"}
FIRMWARE_FILES = (
    "TVC-Bench-Control.ino.bin",
    "TVC-Bench-Control.ino.bootloader.bin",
    "TVC-Bench-Control.ino.partitions.bin",
    "TVC-Bench-Control.ino.merged.bin",
    "boot_app0.bin",
    "flash_args",
)


def source_files(root):
    for folder, directories, names in os.walk(root):
        directories[:] = sorted(name for name in directories if name not in SKIP_DIRS)
        for name in sorted(names):
            if name in SKIP_FILES or name.endswith(".pyc"):
                continue
            yield Path(folder) / name


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-root", type=Path, default=ROOT)
    parser.add_argument("--firmware-dir", type=Path, default=ROOT / "build/esp32s3")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--commit", required=True)
    args = parser.parse_args()
    source = args.source_root.resolve()
    first_line = (source / "TVC-Bench-Control.ino").read_text(encoding="utf-8").splitlines()[0]
    version = re.fullmatch(r"// tvc-bench-control-(\d+\.\d+\.\d+)", first_line).group(1)
    output = args.output or ROOT / "build/releases" / f"TVC-Bench-Control-{version}.zip"
    output.parent.mkdir(parents=True, exist_ok=True)
    firmware = [(args.firmware_dir / name) for name in FIRMWARE_FILES]
    for path in firmware:
        if not path.is_file():
            raise FileNotFoundError(path)
    if ("tvc-bench-control-" + version).encode() not in firmware[0].read_bytes():
        raise ValueError("Source and existing firmware versions differ")
    metadata = {
        "name": "TVC Bench Control", "version": version,
        "repository": "frc6487-huangzeyuan/TVC-Flight-Controller",
        "branch": "codex/bench-control-" + version,
        "tag": "bench-control-v" + version, "commit": args.commit,
        "fqbn": "esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=cdc,FlashSize=16M,PSRAM=opi",
        "arduino_esp32_core": "3.3.12", "wifi_enabled": False,
        "hardware_validated": False,
        "firmware": [{"file": path.name, "bytes": path.stat().st_size} for path in firmware],
    }
    prefix = "TVC-Bench-Control/"
    with zipfile.ZipFile(output, "x", compression=zipfile.ZIP_DEFLATED, compresslevel=9) as archive:
        for path in source_files(source):
            archive.write(path, prefix + path.relative_to(source).as_posix())
        for path in firmware:
            archive.write(path, prefix + "firmware/esp32s3/" + path.name)
        archive.writestr(prefix + "release.json", json.dumps(metadata, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps({"archive": str(output.resolve()), "bytes": output.stat().st_size,
                      "version": version, "commit": args.commit}))


if __name__ == "__main__":
    main()
