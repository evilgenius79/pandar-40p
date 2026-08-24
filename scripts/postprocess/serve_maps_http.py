#!/usr/bin/env python3
"""Static file server with HTTP Range support, for the Potree gallery.

    serve_maps_http.py [root] [port]      # default ~/potree_maps :8090

Python's stock http.server ignores Range headers and returns the whole
file. Potree 2.x reads its octree via thousands of small ranged requests
into one large octree.bin -- against a non-Range server every node fetch
downloads the ENTIRE file. The 65 MB playroom map limped along that way;
the 562 MB street map rendered two specks and stalled. This handler adds
single-range support (bytes=start-end), which is all Potree uses.
"""
import os
import sys
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer


class RangeHandler(SimpleHTTPRequestHandler):
    def send_head(self):
        # Clear per-request state up front. A handler instance serves many
        # requests on one keep-alive connection, and a HEAD range request
        # sets _range_remaining without copyfile() ever consuming it -- the
        # stale value would then truncate the next GET on the connection.
        self._range_remaining = None
        path = self.translate_path(self.path)
        if os.path.isdir(path):
            return super().send_head()
        rng = self.headers.get("Range")
        if not rng or not rng.startswith("bytes="):
            return super().send_head()
        try:
            size = os.path.getsize(path)
        except OSError:
            self.send_error(404)
            return None
        spec = rng.split("=", 1)[1].split(",")[0].strip()
        start_s, _, end_s = spec.partition("-")
        try:
            if start_s:
                start = int(start_s)
                end = int(end_s) if end_s else size - 1
            else:                       # suffix form: bytes=-N
                start = size - int(end_s)
                end = size - 1
        except ValueError:
            return super().send_head()
        start = max(0, start)
        end = min(end, size - 1)
        if start > end:
            self.send_error(416)
            return None
        try:
            f = open(path, "rb")
        except OSError:
            self.send_error(404)
            return None
        self.send_response(206)
        self.send_header("Content-Type", self.guess_type(path))
        self.send_header("Accept-Ranges", "bytes")
        self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
        self.send_header("Content-Length", str(end - start + 1))
        self.end_headers()
        f.seek(start)
        self._range_remaining = end - start + 1
        return f

    def copyfile(self, source, outputfile):
        remaining = getattr(self, "_range_remaining", None)
        if remaining is None:
            return super().copyfile(source, outputfile)
        self._range_remaining = None
        while remaining > 0:
            chunk = source.read(min(1 << 16, remaining))
            if not chunk:
                break
            outputfile.write(chunk)
            remaining -= len(chunk)

    def log_message(self, *a):
        pass


def main():
    root = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1
                              else "~/potree_maps")
    port = int(sys.argv[2]) if len(sys.argv) > 2 else 8090
    handler = partial(RangeHandler, directory=root)
    print(f"serving {root} on :{port} with Range support")
    ThreadingHTTPServer(("0.0.0.0", port), handler).serve_forever()


if __name__ == "__main__":
    main()
