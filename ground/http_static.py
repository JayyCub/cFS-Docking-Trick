# SPDX-License-Identifier: Apache-2.0
"""
Static files for the console and 3D-view pages.

Every response carries Last-Modified and answers If-Modified-Since with 304,
so a refresh re-validates the page and its modules without re-sending them.
Page code (HTML, JS, CSS) is "no-cache": always re-validated, so an edit shows
on the next refresh. Vendored libraries and models change only when someone
re-runs the tools that produce them, so they may be cached for a day. Files
are streamed in chunks; the ISS model is 10 MB.
"""

import email.utils
import mimetypes
import shutil
from pathlib import Path

TYPES = {
    ".html": "text/html; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
    ".mjs": "text/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".json": "application/json",
    ".svg": "image/svg+xml",
    ".glb": "model/gltf-binary",
}
CHUNK = 64 * 1024


def serve_file(h, root: Path, rel: str, max_age: int = 0):
    """Send root/rel through BaseHTTPRequestHandler h, or 404 if it is not a
    file under root. max_age 0 means re-validate on every use."""
    root = root.resolve()
    path = (root / rel).resolve()
    if root not in path.parents or not path.is_file():
        h.send_error(404)
        return

    mtime = int(path.stat().st_mtime)
    last_modified = email.utils.formatdate(mtime, usegmt=True)
    cache = f"max-age={max_age}" if max_age else "no-cache"

    since = h.headers.get("If-Modified-Since")
    if since:
        try:
            unchanged = mtime <= email.utils.parsedate_to_datetime(since).timestamp()
        except (TypeError, ValueError):
            unchanged = False
        if unchanged:
            h.send_response(304)
            h.send_header("Last-Modified", last_modified)
            h.send_header("Cache-Control", cache)
            h.end_headers()
            return

    ctype = TYPES.get(path.suffix) or mimetypes.guess_type(path.name)[0] or "application/octet-stream"
    with open(path, "rb") as f:
        size = f.seek(0, 2)
        f.seek(0)
        h.send_response(200)
        h.send_header("Content-Type", ctype)
        h.send_header("Content-Length", str(size))
        h.send_header("Last-Modified", last_modified)
        h.send_header("Cache-Control", cache)
        h.end_headers()
        shutil.copyfileobj(f, h.wfile, CHUNK)
