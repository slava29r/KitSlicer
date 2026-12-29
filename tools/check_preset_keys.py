import re
from pathlib import Path

root = Path(r"G:\ORCA_DEV\OrcaSlicer-2.5-mm-wave\src\libslic3r")
pc = (root / "PrintConfig.cpp").read_text(encoding="utf-8", errors="ignore")
defs = set(re.findall(r'this->add\("([^"]+)"', pc))
preset = (root / "Preset.cpp").read_text(encoding="utf-8", errors="ignore")
# Option names listed in Preset bundle invalidation / compat tables (quoted identifiers).
keys = set(re.findall(r'"([a-z][a-z0-9_]*)"\s*,', preset))
keys |= set(re.findall(r'"([a-z][a-z0-9_]*)"\s*\}', preset))
missing = sorted(k for k in keys if k not in defs and len(k) > 2)
print(f"PrintConfig defs: {len(defs)}")
print(f"Preset quoted keys checked: {len(keys)}")
print(f"Missing in PrintConfig: {len(missing)}")
for k in missing:
    print(k)