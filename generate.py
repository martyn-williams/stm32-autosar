"""Load the selected AutoAS generators without importing unrelated GUI dependencies."""
from pathlib import Path
from importlib import import_module
from types import ModuleType
import sys

root = Path(__file__).resolve().parent
package = ModuleType("ecu_generators")
package.__path__ = [str(root / "vendor/autoas/tools/generator")]
sys.modules[package.__name__] = package
for cfg in sorted((root / "config").glob("*.json")):
    name = {"CanTSyn": "CanTSync"}.get(cfg.stem, cfg.stem)
    import_module(f"ecu_generators.{name}").Gen(str(cfg))

# NvM owns its Fee configuration. Generate the independent Ea device table as well.
import json
nvm = import_module("ecu_generators.NvM")
nvm.Gen_Ea(json.loads((root/"config/NvM.json").read_text()), str(root/"config/GEN"))
nvm.GenMemMap("Ea",str(root/"config/GEN"))
