# fastcapnp, comma's message library, in our repository

Comma replaced `pycapnp` with this library in openpilot on 2026-12-29 (commaai/openpilot 47e995718a, #39813). AGNOS 20.8 does not have it, so it is
here. Nothing is downloaded on the comma.

- Package: `comma-deps-fastcapnp` 0.1.0.post124 from PyPI, the version in comma's `uv.lock`. Source: commaai/dependencies e278f44c2b, folder `fastcapnp`.
- SHA-256 of the wheels, the same as in comma's `uv.lock`:
  - manylinux_2_28_aarch64 (the comma): `07af88561c0984adcf90ab49fa4bfb5c772fba984784ffb72f7838082148e04a`
  - manylinux_2_28_x86_64 (the laptop): `f2f52eea6d845ecf8114fdfa3f28b30b8f111f48058212405e25214c5173dc82`
- Every file here is an unchanged file of these wheels. Not copied: the C++ runtime, the code generators, and the extensions for Python 3.13 to 3.15.
  Our C++ code still uses `capnproto` of AGNOS; the messages are the same.
- `../capnp/__init__.py` gives it to all Python code, and uses `pycapnp` when it does not load. An AGNOS with another Python version than 3.12 needs
  the extension of that version here. When comma's own `import fastcapnp` lines come in with an update, delete `capnp/`.
