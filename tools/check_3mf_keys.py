#!/usr/bin/env python3
import re
import sys
from pathlib import Path

def main():
    if len(sys.argv) < 2:
        print("usage: check_3mf_keys.py project_settings.config")
        return 1
    cfg = Path(sys.argv[1]).read_text(encoding="utf-8", errors="replace")
    keys = set(re.findall(r'"([a-z0-9_]+)"\s*:', cfg))
    preset = Path(__file__).resolve().parents[1] / "src/libslic3r/Preset.cpp"
    text = preset.read_text(encoding="utf-8")
    m = re.search(r"s_Preset_print_options\{(.*?)\};", text, re.S)
    opts = set(re.findall(r'"([^"]+)"', m.group(1))) if m else set()
    skip = {
        "print_settings_id", "printer_settings_id", "filament_settings_id",
        "inherits", "from", "setting_id", "version", "printer_model", "printer_variant",
    }
    unknown = sorted(k for k in keys if k not in opts and k not in skip)
    print(f"keys in 3mf: {len(keys)}")
    print(f"unknown vs Preset print list ({len(unknown)}):")
    for k in unknown[:60]:
        print(f"  {k}")
    if len(unknown) > 60:
        print("  ...")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())