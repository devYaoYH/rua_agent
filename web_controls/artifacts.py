"""Same-origin episode media for the operator console's inline rehearsal review."""

import mimetypes
import re
from urllib.parse import unquote, urlsplit

from robotics_tools.operations import episode_path


def artifact_path(app, url):
    parts = unquote(urlsplit(url).path).split("/")
    state = app.snapshot()
    if len(parts) != 4 or parts[:2] != ["", "media"]:
        raise ValueError("Unknown artifact")
    episode, name = parts[2:]
    if episode not in state["allowed_episodes"]:
        raise ValueError("Artifact does not belong to this session")
    folder = episode_path(episode)
    path = folder / name
    if (
        path.resolve().parent != folder
        or not path.is_file()
        or path.suffix
        not in {
            ".jpg",
            ".jpeg",
            ".png",
            ".webp",
            ".mp4",
            ".gif",
            ".json",
            ".txt",
            ".mjb",
        }
    ):
        raise ValueError("Unknown artifact")
    return path


def serve_artifact(handler, app):
    path = artifact_path(app, handler.path)
    size = path.stat().st_size
    start, end = 0, size - 1
    requested = handler.headers.get("Range")
    if requested:
        match = re.fullmatch(r"bytes=(\d*)-(\d*)", requested)
        if not match or not any(match.groups()):
            handler.send_error(416)
            return
        if match[1]:
            start = int(match[1])
            end = min(int(match[2]) if match[2] else end, end)
        else:
            start = max(0, size - int(match[2]))
        if start >= size or end < start:
            handler.send_error(416)
            return
    handler.send_response(206 if requested else 200)
    handler.send_header(
        "Content-Type", mimetypes.guess_type(path.name)[0] or "application/octet-stream"
    )
    handler.send_header("Content-Length", str(end - start + 1))
    handler.send_header("Accept-Ranges", "bytes")
    handler.send_header("Cache-Control", "no-cache")
    handler.send_header("X-Content-Type-Options", "nosniff")
    if requested:
        handler.send_header("Content-Range", f"bytes {start}-{end}/{size}")
    handler.end_headers()
    with path.open("rb") as stream:
        stream.seek(start)
        left = end - start + 1
        while left:
            data = stream.read(min(left, 128 * 1024))
            if not data:
                break
            handler.wfile.write(data)
            left -= len(data)
