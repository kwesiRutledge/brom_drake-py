"""
Check that the built wheel and sdist contain every license file under src/brom_drake.

Usage (from the repository root, after `python -m build`):
    python .github/scripts/check_license_files.py dist
"""

import sys
import tarfile
import zipfile
from pathlib import Path


def find_license_files(package_dir: Path) -> list[Path]:
    return sorted(
        path
        for pattern in ("LICENSE*", "NOTICE*")
        for path in package_dir.rglob(pattern)
        if path.is_file()
    )


def main(dist_dir: Path) -> int:
    source_dir = Path("src")
    license_files = find_license_files(source_dir / "brom_drake")
    wheels = sorted(dist_dir.glob("*.whl"))
    sdists = sorted(dist_dir.glob("*.tar.gz"))

    if not license_files:
        print("No license files found; run this from the repository root.")
        return 1
    if len(wheels) != 1 or len(sdists) != 1:
        print(f"Expected one wheel and one sdist in {dist_dir}.")
        return 1

    with zipfile.ZipFile(wheels[0]) as wheel:
        wheel_names = set(wheel.namelist())
    with tarfile.open(sdists[0]) as sdist:
        # Drop the leading "brom_drake-<version>/" folder
        sdist_names = {name.partition("/")[2] for name in sdist.getnames()}

    missing = []
    for path in license_files:
        if path.relative_to(source_dir).as_posix() not in wheel_names:
            missing.append(f"{wheels[0].name}: {path.as_posix()}")
        if path.as_posix() not in sdist_names:
            missing.append(f"{sdists[0].name}: {path.as_posix()}")

    if missing:
        print("License files missing from the built packages (see MANIFEST.in):")
        print("\n".join(f"  {entry}" for entry in missing))
        return 1

    print(f"All {len(license_files)} license files are in the wheel and sdist.")
    return 0


if __name__ == "__main__":
    sys.exit(main(Path(sys.argv[1] if len(sys.argv) > 1 else "dist")))
