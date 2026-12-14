"""Validate that the files required by the CR5A task are real assets."""

from __future__ import annotations

from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
ROBOT_ASSET_ROOT = ROOT / "assets" / "robot" / "cr5a_ag95"
REQUIRED = (
    ROBOT_ASSET_ROOT / "usd" / "cr5a_ag95.usd",
    ROBOT_ASSET_ROOT / "urdf" / "xtrainer_cr5a_ag95_mimic.urdf",
    ROOT / "assets" / "scenes" / "kitchen_with_orange" / "scene.usd",
    ROOT / "assets" / "scenes/grasp_tube/cr5a_table.usda",
    ROOT / "assets" / "scenes/grasp_tube/training_env.usd",
    ROOT / "assets" / "scenes/assemble_nut/normalized.usda",
    ROOT / "assets" / "scenes/assemble_nut/training_env.usd",
    ROOT / "assets" / "scenes/sort_parts/cr5a_table.usda",
    ROOT / "assets" / "scenes/sort_parts/training_env.usd",
    ROOT / "assets" / "scenes/sort_package/cr5a_table.usda",
    ROOT / "assets" / "scenes/sort_package/training_env.usd",
    ROOT / "assets" / "scenes/tea_set/cr5a_table.usda",
    ROOT / "assets" / "scenes/tea_set/training_env.usd",
    ROOT / "assets" / "vendor/nvidia/factory_nut_m16.usd",
    ROOT / "assets" / "scenes/tea_set/teaset.usd",
    ROOT / "assets" / "scenes/assemble_nut/bearingset.usd",
)


def main() -> int:
    missing = [path for path in REQUIRED if not path.exists()]
    empty = [path for path in REQUIRED if path.exists() and path.stat().st_size == 0]
    # A non-empty top-level USD is not sufficient: its configuration layers
    # and referenced meshes must also be present. Empty Git/LFS placeholders
    # otherwise make Isaac Sim fail during scene construction with little
    # indication of the real cause.
    dependency_files = [
        *ROBOT_ASSET_ROOT.glob("usd/**/*.usd"),
        *ROBOT_ASSET_ROOT.glob("meshes/**/*.stl"),
        *ROBOT_ASSET_ROOT.glob("meshes/**/*.STL"),
    ]
    # Git can check out symlinks as small text files on some systems.
    invalid = []
    for path in (ROOT / "assets").rglob("*"):
        if path.is_symlink() and not path.is_file():
            invalid.append(path)
            continue
        if path.suffix.lower() not in {".png", ".stl"} or not path.is_file():
            continue
        with path.open("rb") as stream:
            header = stream.read(256)
        if path.suffix.lower() == ".png":
            if not header.startswith(b"\x89PNG\r\n\x1a\n"):
                invalid.append(path)
        elif header.startswith((b"../", b"./")) or header.lower().endswith(b".stl"):
            invalid.append(path)
    empty_dependencies = [path for path in dependency_files if path.is_file() and path.stat().st_size == 0]
    if missing or empty or empty_dependencies or invalid:
        print("CR5A asset check: FAIL")
        for path in invalid:
            print(f"  broken link or invalid asset: {path}")
        for path in missing:
            print(f"  missing: {path}")
        for path in empty:
            print(f"  empty placeholder: {path}")
        for path in empty_dependencies:
            print(f"  empty dependency: {path}")
        print("请从完整的 XTrainer_CR5A_IsaacSim5/Dobot_Sim 资产目录补齐文件后重试。")
        return 1
    print("CR5A asset check: PASS")
    for path in REQUIRED:
        print(f"  {path.relative_to(ROOT)} ({path.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
