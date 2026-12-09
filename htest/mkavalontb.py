import json
import pathlib
import sys

out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ".")
out.mkdir(parents=True, exist_ok=True)
k = (json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}).get("knobs", {})

(out / "AvalonCfg.bsv").write_text(
    "package AvalonCfg;\n\n"
    f"typedef {int(k.get('aw', 8))} AW;\n"
    f"typedef {int(k.get('dw', 32))} DW;\n\n"
    "endpackage\n", encoding="utf-8")
