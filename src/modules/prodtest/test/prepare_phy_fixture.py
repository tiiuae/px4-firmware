"""Apply the production patch to disposable fixture sources, never to the checkout."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

root, output = map(Path, sys.argv[1:])
base = root / "platforms/nuttx/NuttX/nuttx"
patch = root / "Tools/prodtest/patches/netc-prodtest.patch"
policy = json.loads(patch.with_suffix(".json").read_text())
assert hashlib.sha256(patch.read_bytes()).hexdigest() == policy["sha256"]
assert subprocess.check_output(["git", "-C", str(base), "rev-parse", "HEAD"], text=True).strip() == policy["nuttx_revision"]
# Reconfiguration rebuilds only this disposable fixture tree.
if output.exists():
    shutil.rmtree(output)
output.mkdir(parents=True)
for name in ("imxrt_netc.c", "imxrt_netc_priv.h", "imxrt_netc_switch.c", "Kconfig"):
    path = Path("arch/arm/src/imxrt") / name
    (output / path).parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(base / path, output / path)
path = Path("drivers/net/phy/rtl8211f.c")
(output / path).parent.mkdir(parents=True, exist_ok=True)
shutil.copy2(base / path, output / path)
subprocess.run(["git", "apply", "--check", str(patch)], cwd=output, check=True)
subprocess.run(["git", "apply", str(patch)], cwd=output, check=True)
source = (output / "arch/arm/src/imxrt/imxrt_netc_switch.c").read_text()
functions = []
for name in ("imxrt_netc_switch_phyaddr", "imxrt_netc_switch_prodtest"):
    start = source.index("int " + name + "(")
    brace = source.index("{", start)
    depth = 1
    end = brace + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    functions.append(source[start:end])
(output / "switch_diagnostic.c").write_text("\n".join(functions) + "\n")
source = (output / "arch/arm/src/imxrt/imxrt_netc.c").read_text()
start = source.index("/* Production diagnostic ownership;")
end = source.index("\n#endif", start)
(output / "netc_diagnostic.c").write_text(source[start:end] + "\n")
# Bind regression fixtures to the actual register definitions, not copied values.
for name in ("imxrt_netc.h", "imxrt_netc_switch.h"):
    (output / "hardware").mkdir(exist_ok=True)
    shutil.copy2(base / "arch/arm/src/imxrt/hardware" / name, output / "hardware" / name)
for name in ("mii.h", "gmii.h", "phy/rtl8211f.h"):
    path = Path("include/nuttx/net") / name
    (output / path).parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(base / path, output / path)
