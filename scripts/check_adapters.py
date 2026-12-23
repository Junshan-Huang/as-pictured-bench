"""Test CLI-to-MCP image and Python transport against a local scripted HTTP endpoint."""
import argparse
import base64
from contextlib import ExitStack
from hashlib import sha256
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import shutil
import subprocess
import threading
from types import SimpleNamespace

from simple_rua.environment import MOTIONS
from simple_rua.tools.bridge import Bridge
from as_pictured.agents import cli_path
from simple_rua.agents import HARNESSES
from simple_rua.agents import Opening
from as_pictured.cli import prepare_sandbox

MODELS = dict(claude="claude-opus-5-5",dsh="deepseek-flash",qwen="qwen3-vl-plus",agy="gemini-4-neon-high",
              opencode="fixture/vision")
STEPS = [
    ("observe_goal", {}),
    ("view_image", {"path": "../obs/start.png"}),
    ("run", {"cmd": "python3 -c \"import numpy, scipy, PIL; print('pilot-python-ok')\""}),
]


class Fixture(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_POST(self):
        data = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        names = [f.get("function", f).get("name", "") for t in data.get("tools", [])
                 for f in t.get("functionDeclarations", t.get("function_declarations",[t]))]
        messages = data.get("messages",data.get("contents",[]))
        msgs = json.dumps(messages)
        idx = len(self.server.requests)
        evidence = dict(route=self.path, model=data.get("model"), tools=names, images=sum(
            msgs.count(part) for part in ('"type": "image"', 'data:image/', '"inlineData"', '"inline_data"', '"type": "input_image"')),
            python_ok='pilot-python-ok' in json.dumps(messages[-1:]))
        if idx == 0:
            evidence["paths"] = all(f"../obs/{name}.png" in msgs for name in ("goal", "start"))
            if "messages" in self.path:
                evidence["png_sha256"] = [sha256(base64.b64decode(b["source"]["data"])).hexdigest()
                                          for m in messages if m["role"] == "user"
                                          for b in m["content"] if isinstance(b, dict) and b["type"] == "image"]
        if data.get("model") == "vision":
            evidence["png_sha256"] = [sha256(base64.b64decode(b["image_url"]["url"].split(",", 1)[1])).hexdigest()
                                      for m in messages if isinstance(m.get("content"), list)
                                      for b in m["content"] if b["type"] == "image_url"]
        self.server.requests.append(evidence)
        print(json.dumps(evidence), flush=True)
        call = None
        if idx < len(STEPS):
            tool, args = STEPS[idx]
            name = next((n for n in names if n.endswith("_"+tool) or n == tool), None)
            if name:
                call = dict(id=f"call_{idx}", name=name, input=args)
        self.send_response(200)
        if "messages" in self.path:
            self.send_header("request-id", f"req_fixture_{idx}")
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Connection","close")
        self.end_headers()

        def send(body, event=None):
            data = json.dumps(body)
            if event:
                data = f"event: {event}\ndata: {data}"
            else:
                data = f"data: {data}"
            self.wfile.write((data+"\n\n").encode())
            self.wfile.flush()

        if "contents" in data:
            if call and call["name"].startswith("mcp_robot_"):
                call["input"]["toolSummary"] = "Check robot tool"
            part = dict(functionCall={"name":call["name"], "args":call["input"]}) if call else dict(text="Fixture complete")
            send(dict(candidates=[dict(content=dict(role="model",parts=[part]), finishReason="STOP",index=0)],
                      usageMetadata=dict(promptTokenCount=1,candidatesTokenCount=1,totalTokenCount=2)))
        elif "messages" in self.path:
            def emit(kind, **fields):
                send(dict(type=kind, **fields), kind)
            emit("message_start", message=dict(id=f"msg_{idx}", type="message", role="assistant",
                 model=data["model"], content=[], usage=dict(input_tokens=1, output_tokens=0)))
            if call:
                args = call.pop("input")
                block = dict(type="tool_use", **call, input={})
                delta = dict(type="input_json_delta", partial_json=json.dumps(args))
            else:
                block = dict(type="text", text="")
                delta = dict(type="text_delta", text="Fixture complete")
            emit("content_block_start", index=0, content_block=block)
            emit("content_block_delta", index=0, delta=delta)
            emit("content_block_stop", index=0)
            emit("message_delta", delta=dict(stop_reason="tool_use" if call else "end_turn",
                 stop_sequence=None), usage=dict(output_tokens=1))
            emit("message_stop")
        else:
            def chunk(delta, reason=None):
                send(dict(id=f"chatcmpl-{idx}", created=1, object="chat.completion.chunk",
                     model=data["model"], choices=[dict(index=0,delta=delta,finish_reason=reason)]))
            chunk(dict(role="assistant"))
            if call:
                chunk(dict(tool_calls=[dict(index=0, id=call["id"], type="function",
                      function=dict(name=call["name"], arguments=json.dumps(call["input"])))]))
            else:
                chunk(dict(content="Fixture complete"))
            chunk({}, "tool_calls" if call else "stop")
            self.wfile.write(b"data: [DONE]\n\n")


def inventory_for(agent, tools):
    prefix = {"agy": "mcp_robot_", "opencode": "robot_"}.get(agent, "mcp__robot__")
    return {prefix + t for t in tools}


def check_opening(agent, folder, first):
    assert first["paths"], "Missing opening paths"
    if agent in ("claude", "opencode"):
        assert first["png_sha256"] == [sha256((folder/"obs"/name).read_bytes()).hexdigest()
                                       for name in ("goal.png", "start.png")]


def check(agent, source, out):
    out.mkdir(parents=True)
    for name in ("obs", "trace", "work"):
        (out/name).mkdir()
    for f in ("goal.png","start.png"):
        shutil.copyfile(source/"obs"/f,out/"obs"/f)
    inv = json.loads((source/"trace/invocation.json").read_text())
    prepare_sandbox(out, inv["robot"].get("camera"))
    spec = SimpleNamespace(tools=(*MOTIONS,"solve_ik"), goal=True, fps=30, metadata={"host_timing": 2})
    events = []
    def log(event, **fields):
        events.append(dict(event=event, **fields))
    bridge = Bridge(out, SimpleNamespace(spec=spec, validate_actions=lambda a:None), log, shell=True)
    with ThreadingHTTPServer(("127.0.0.1",0), Fixture) as server, bridge.serve(), ExitStack() as stack:
        server.requests = []
        threading.Thread(target=server.serve_forever,daemon=True).start()
        url = f"http://127.0.0.1:{server.server_port}"
        model = MODELS[agent]
        harness = HARNESSES[agent](out, model, None, test_url=url, stack=stack, cli_path=cli_path())
        opening = Opening(inv["instruction"], inv["robot"], tuple(sorted(bridge.allowed)),
                          inv["initial_observation"], "../obs/goal.png")
        launch = harness.prepare(opening)
        stdin = stack.enter_context(launch.stdin.open("rb")) if launch.stdin else subprocess.DEVNULL
        try:
            with (out/"stdout.log").open("w") as stdout, (out/"stderr.log").open("w") as stderr:
                done = subprocess.run(launch.argv, env=launch.env, cwd=out/"work", stdin=stdin,
                                      stdout=stdout, stderr=stderr, timeout=55)
        finally:
            server.shutdown()
            (out/"requests.json").write_text(json.dumps(server.requests,indent=2))
            (out/"events.json").write_text(json.dumps(events,indent=2))
        done.check_returncode()
    calls = [e["tool"] for e in events if e["event"]=="tool.begin"]
    if (calls != [s[0] for s in STEPS] or len(server.requests)!=4 or
        server.requests[1]["images"]<1 or server.requests[2]["images"]<2 or
        not server.requests[-1]["python_ok"]):
        raise RuntimeError(f"Missing calls, image transport or sandbox output: {calls}")
    if any(set(req["tools"]) != inventory_for(agent, bridge.allowed) for req in server.requests):
        raise RuntimeError("Tool inventory differs from SimpleRUA")
    check_opening(agent, out, server.requests[0])
    print("MCP fixture passed")


def check_opencode(folder, events, requests):
    messages = [json.loads(line)["event"] for line in (folder/"trace/agent.jsonl").read_text().splitlines()]
    sessions = {m["sessionID"] for m in messages}
    assert len(sessions) == 1 and all(sessions)
    assert sum(m["type"] == "step_finish" for m in messages) == len(requests)
    assert all(r["model"] == "vision" for r in requests)
    assert any(e["event"] == "message" and e["text"] == "Fixture complete" for e in events)
    hashes = requests[0]["png_sha256"].copy()
    results = (e["result"] for e in events if e["event"] == "tool.end")
    for result, request in zip(results, requests[1:], strict=True):
        if "image" in result:
            hashes.append(sha256((folder / result["image"]).read_bytes()).hexdigest())
        assert request["png_sha256"] == hashes
    print("Single OpenCode session", sessions.pop(), len(requests), "turns")


def simulate(agent, out):
    """Drive the real physics and recorder through a CLI, with no live model."""
    from as_pictured.cli import run
    model = MODELS[agent]
    STEPS[2] = ("run", {"cmd": """python3 - <<'PY'
import numpy as np
from camera import project_xyz, pixel_to_xy
uv = project_xyz(0.12, -0.03, 0.1)
np.testing.assert_allclose(pixel_to_xy(*uv, 0.1), [0.12, -0.03], atol=1e-6)
print('pilot-python-ok')
PY"""})
    STEPS.extend([("move_j", {"points":[[.35,-.4,0,-2,0,1.6,.7854]]}),
                  ("gripper", {"width":.04}), ("gripper", {"width":.14}),
                  ("move_j", {"points":[[.68,-.4,0,-2,0,1.6,.7854]]}), ("observe", {})])
    args = SimpleNamespace(agent=agent, model=model, effort=None, task="oi_0610", output=out)
    out.mkdir(parents=True)
    with ThreadingHTTPServer(("127.0.0.1",0), Fixture) as server:
        server.requests = []
        threading.Thread(target=server.serve_forever,daemon=True).start()
        try:
            folder = run(args, test_url=f"http://127.0.0.1:{server.server_port}")
        finally:
            server.shutdown()
            (out/"requests.json").write_text(json.dumps(server.requests,indent=2))
    events = [json.loads(x) for x in (folder/"trace/session.jsonl").read_text().splitlines()]
    tools = json.loads((folder/"trace/invocation.json").read_text())["tools"]
    inventory = inventory_for(agent, tools)
    calls = [e["tool"] for e in events if e["event"]=="tool.begin"]
    assert calls == [x[0] for x in STEPS], calls
    assert all("error" not in e for e in events if e["event"]=="tool.end")
    assert len(server.requests) == len(STEPS)+1
    check_opening(agent, folder, server.requests[0])
    assert all(set(r["tools"]) == inventory for r in server.requests)
    assert server.requests[3]["python_ok"]
    assert server.requests[-1]["images"] >= 7
    if agent == "opencode":
        check_opencode(folder, events, server.requests)
    if agent == "claude":
        trace = folder / "trace"
        argv = json.loads((trace / "invocation.json").read_text())["argv"]
        session_id = argv[argv.index("--session-id")+1]
        messages = [json.loads(line)["event"] for line in (trace / "agent.jsonl").read_text().splitlines()]
        assert {m["session_id"] for m in messages} == {session_id}
        assert messages[-1]["type"] == "result" and messages[-1]["num_turns"] == len(STEPS)+1
        assert all(r["model"] == model for r in server.requests)
        summary = json.loads((trace/"model_usage.json").read_text())
        assert summary["status"] == "verified" and summary["timed"] == len(server.requests), summary
        assert summary["with_output_delta"] == len(server.requests)
        print("Single Claude session", session_id, summary["timed"], "timed requests")
    assert json.loads((folder/"result.json").read_text())["step"] == 4
    print("PASS - scripted provider and real SimpleRUA", agent, folder, flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("agent",choices=MODELS)
    p.add_argument("source", type=Path, nargs="?", help="Existing episode for transport tests. Optional with --simulate.")
    p.add_argument("output",type=Path)
    p.add_argument("--simulate", action="store_true")
    a=p.parse_args()
    if a.simulate:
        simulate(a.agent, a.output.resolve())
    elif a.source:
        check(a.agent, a.source.resolve(), a.output.resolve())
    else:
        p.error("Provide a source episode or use --simulate")
