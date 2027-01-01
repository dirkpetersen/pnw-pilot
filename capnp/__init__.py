"""fastcapnp3pnw: `import capnp` gives comma's fastcapnp (../fastcapnp: the API and the messages of pycapnp, less CPU time).

The comma has the root of this repository first in PYTHONPATH, so this folder comes before the pycapnp of AGNOS. If fastcapnp does not load, or if
PNW_PYCAPNP is set (launch_chffrplus.sh does that after a crash in its test), pycapnp is used and stderr says so. Both have the one name `capnp`, so a
process can never mix the two.
"""
import os
import sys
import traceback
from importlib.machinery import PathFinder
from importlib.util import module_from_spec


def _use_fastcapnp() -> None:
  import fastcapnp
  sys.modules |= {"capnp": fastcapnp, "capnp.lib": fastcapnp.lib, "capnp.lib.capnp": fastcapnp.lib.capnp}


def _use_pycapnp() -> None:
  root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
  spec = PathFinder.find_spec("capnp", [p for p in sys.path if os.path.realpath(p) != root])
  if spec is None or spec.loader is None:
    raise ImportError("fastcapnp is not in use, and there is no pycapnp")
  sys.modules["capnp"] = module = module_from_spec(spec)
  spec.loader.exec_module(module)


if os.environ.get("PNW_PYCAPNP"):
  print("!! PNW_PYCAPNP is set: pycapnp in place of fastcapnp, more CPU time", file=sys.stderr, flush=True)
  _use_pycapnp()
else:
  try:
    _use_fastcapnp()
  except Exception:
    traceback.print_exc()
    print("!! fastcapnp does not load: pycapnp in its place, more CPU time", file=sys.stderr, flush=True)
    _use_pycapnp()
