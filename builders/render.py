"""Render subassemblies/*.ldr to renders/*.png through the ldraw MCP server's render_ldraw_text tool.

    python -m builders.render [NAME ...]

Needs Blender, the LDraw library and ldraw-mcp (run ldraw-mcp-setup once).
"""

import asyncio
import base64
import os
import shutil
import sys
from pathlib import Path

from fastmcp import Client
from fastmcp.client.transports import StdioTransport

from .kit import ROOT

AZIMUTHS = "-60,60,180"


async def render(names: list[str]) -> None:
    env = {k: v for k, v in os.environ.items() if k.startswith("LDRAW")}
    # Started through a symlink, macOS Blender cannot find its app bundle resources and crashes.
    if "LDRAW_MCP_BLENDER" not in env and (blender := shutil.which("blender")):
        env["LDRAW_MCP_BLENDER"] = os.path.realpath(blender)
    server = Path(sys.executable).with_name("ldraw-mcp")
    async with Client(StdioTransport(str(server), [], env=env), timeout=900) as client:
        for name in names:
            text = (ROOT / "subassemblies" / f"{name}.ldr").read_text()
            result = await client.call_tool(
                "render_ldraw_text", {"ldr": text, "azimuths": AZIMUTHS, "resolution": 800, "samples": 32})
            for block in result.content:
                if block.type != "image":  # The server names any part it had to leave out.
                    raise SystemExit(f"{name}: {block.text}")
                (ROOT / "renders" / f"{name}.png").write_bytes(base64.b64decode(block.data))
                print(f"renders/{name}.png")


if __name__ == "__main__":
    asyncio.run(render(sys.argv[1:] or sorted(p.stem for p in (ROOT / "subassemblies").glob("*.ldr"))))
