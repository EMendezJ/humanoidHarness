"""The operator's console: shows the agent's ask_operator requests and sends the operator's answer.

The robot service writes each request to <operator-dir>/request.json and waits for <operator-dir>/reply.json
with the same id (docs/adr/0007). Run this next to the service, with the same --operator-dir:

    python operator_console.py --dir ~/hh_operator

When a request appears, do what it asks, then press Enter to answer "listo", or type another answer.
"""
import argparse
import json
import os
import time


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--dir", required=True, help="la misma carpeta que --operator-dir del servicio")
    a = ap.parse_args()
    d = os.path.expanduser(a.dir)
    req, rep = os.path.join(d, "request.json"), os.path.join(d, "reply.json")
    print(f"Esperando pedidos del agente en {req} (Ctrl+C para salir)", flush=True)
    seen = None
    while True:
        try:
            r = json.load(open(req))
        except (OSError, ValueError):
            time.sleep(0.3)
            continue
        if r.get("id") == seen:
            time.sleep(0.3)
            continue
        print(f"\nEl agente pide: {r.get('message')}")
        text = input("Cuando termines, Enter para responder 'listo' (o escribe otra respuesta): ").strip() or "listo"
        if not os.path.exists(req):
            print("El agente ya no espera esta respuesta (se venció el tiempo o lo detuvieron).")
        else:
            tmp = rep + ".tmp"
            with open(tmp, "w") as f:
                json.dump({"id": r["id"], "text": text}, f, ensure_ascii=False)
            os.replace(tmp, rep)
            print("Respuesta enviada.")
        seen = r.get("id")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
