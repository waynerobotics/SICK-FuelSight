"""Start a Kit app like the `isaacsim` CLI, with a workaround for a Kit 110 import bug.

Usage (from isaac_stream.sh / the isaac-sim task): python tools/kit_launch.py <app.kit> [kit args...]

Kit's fast importer (omni.ext._impl.fast_importer) indexes extension folders once and keeps the
first file it meets per module name, in directory-listing order, regardless of type. Kit's
omni.services.pip_archive bundles charset_normalizer with both md.py and md.cpython-312-*.so;
on this machine's filesystem md.py is listed first, so the pure-Python md gets paired with the
compiled cd.so and the import fails ("MessDetectorPlugin size changed"). numpy.f2py imports
charset_normalizer while scipy loads, so isaacsim.core.experimental.prims (scipy) and everything
built on it (policy runner, objects, materials, ...) fail to start in the full app.

Importing the env's own charset_normalizer before Kit boots puts a consistent copy in
sys.modules, so the broken index entry is never used. Turning the fast importer off instead
(/app/extensions/fastImporter/enabled=false) breaks ~70 other extensions and segfaults.
"""

import sys

import charset_normalizer  # noqa: F401  (must precede Kit startup; see above)
from isaacsim import main

if __name__ == "__main__":
    sys.argv[0] = "isaacsim"
    sys.exit(main())
