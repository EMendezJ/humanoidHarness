"""Egress proxy for the skill sandboxes (docs/BENCHMARK.md): HTTPS CONNECT only, to an allowlist of model APIs.

The sandboxes sit on the internal Docker network hh-bench, which has no route out. This proxy is on hh-bench and on
the default bridge, so an agent reaches its model service and nothing else: not GitHub (this repo is public), not
the web. Every request, allowed or refused, is logged to stdout.

    python egress_proxy.py --port 3128 --allow api.anthropic.com,api.openai.com
"""
import argparse
import asyncio
import datetime


async def pipe(reader, writer):
    try:
        while data := await reader.read(65536):
            writer.write(data)
            await writer.drain()
    except (ConnectionError, asyncio.CancelledError):
        pass
    finally:
        writer.close()


def log(peer, verb, target, ok):
    print(f"{datetime.datetime.now().isoformat(timespec='seconds')} {peer} {verb} {target} "
          f"{'ALLOW' if ok else 'DENY'}", flush=True)


async def handle(reader, writer, allow):
    peer = writer.get_extra_info("peername")[0]
    try:
        head = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), 30)
    except (asyncio.IncompleteReadError, asyncio.LimitOverrunError, asyncio.TimeoutError):
        writer.close()
        return
    verb, target = (head.split(b"\r\n")[0].decode(errors="replace").split(" ") + ["", ""])[:2]
    host, _, port = target.rpartition(":")
    ok = verb == "CONNECT" and port == "443" and host in allow
    log(peer, verb, target, ok)
    if not ok:
        writer.write(b"HTTP/1.1 403 Forbidden\r\nContent-Length: 0\r\n\r\n")
        await writer.drain()
        writer.close()
        return
    try:
        up_r, up_w = await asyncio.wait_for(asyncio.open_connection(host, 443), 30)
    except (OSError, asyncio.TimeoutError):
        writer.write(b"HTTP/1.1 502 Bad Gateway\r\nContent-Length: 0\r\n\r\n")
        await writer.drain()
        writer.close()
        return
    writer.write(b"HTTP/1.1 200 Connection Established\r\n\r\n")
    await writer.drain()
    await asyncio.gather(pipe(reader, up_w), pipe(up_r, writer))


async def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", type=int, default=3128)
    ap.add_argument("--allow", default="api.anthropic.com,api.openai.com")
    a = ap.parse_args()
    allow = set(a.allow.split(","))
    server = await asyncio.start_server(lambda r, w: handle(r, w, allow), "0.0.0.0", a.port)
    print(f"proxy de salida en :{a.port}, permite {sorted(allow)}", flush=True)
    async with server:
        await server.serve_forever()


if __name__ == "__main__":
    asyncio.run(main())
