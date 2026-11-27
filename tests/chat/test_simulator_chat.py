import json
from io import BytesIO, StringIO
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from rich.console import Console

from scripts.python.chat import SimulatorChat, load_agent, run_chat
from heracles_agents.tool_calling.registry import ToolRegistry


@pytest.fixture
def chat_config(tmp_path, monkeypatch):
    monkeypatch.setenv("HERACLES_NEO4J_URI", "bolt://localhost:17688")
    monkeypatch.setenv("HERACLES_NEO4J_USERNAME", "neo4j")
    monkeypatch.setenv("HERACLES_NEO4J_PASSWORD", "test-password")
    monkeypatch.setenv("OPENROUTER_API_KEY", "test-key")
    prompt_dir = tmp_path / "prompts"
    prompt_dir.mkdir()
    (prompt_dir / "scene.yaml").write_text("scene_graph_description: A layered graph\n")
    (prompt_dir / "prompt.yaml").write_text(
        "system: Query the scene graph\nscene_graph_description: scene.yaml\n"
    )
    path = tmp_path / "agent.yaml"
    config = {
        "client": {"client_type": "openrouter", "require_parameters": False},
        "model_info": {"model": "yaml/model", "temperature": 0.3},
        "agent_info": {
            "prompt_settings": {"base_prompt": "prompts/prompt.yaml"},
            "tool_interface": "openrouter",
            "max_iterations": 3,
            "tools": [
                {
                    "name": "run_cypher_query",
                    "bound_args": {
                        "dsgdb_conf": {
                            "dsg_interface_type": "heracles",
                            "uri": "${HERACLES_NEO4J_URI}",
                            "read_only": True,
                        },
                    },
                },
                {"name": "highlight_objects"},
            ],
        },
    }
    path.write_text(yaml.safe_dump(config))
    return path, config


def test_load_agent_uses_yaml_model_tools_and_prompt_includes(chat_config, monkeypatch):
    path, _ = chat_config
    registry = ToolRegistry.tools
    chat = SimulatorChat(stream=None, console=None)
    requests = []

    def request(operation, **fields):
        requests.append((operation, fields))
        return {"message": "Highlighted objects"}

    monkeypatch.setattr(chat, "request", request)
    monkeypatch.chdir(Path(path).parent.parent)
    agent = load_agent(chat, path)

    assert agent.model_info.model == "yaml/model"
    assert agent.model_info.temperature == 0.3
    assert agent.client.require_parameters is False
    assert agent.agent_info.max_iterations == 3
    assert agent.agent_info.prompt_settings.base_prompt.scene_graph_description == "A layered graph"
    assert list(agent.agent_info.tools) == ["run_cypher_query", "highlight_objects"]
    highlight = agent.agent_info.tools["highlight_objects"].function
    assert highlight("O1, O2") == "Highlighted objects"
    assert requests == [("highlight", {"symbols": ["O1", "O2"]})]
    assert ToolRegistry.tools is registry


def test_chat_reaches_terminal_prompt(chat_config, monkeypatch):
    path, _ = chat_config
    output = StringIO()
    console = Console(file=output)
    monkeypatch.setattr(console, "input", lambda prompt: "/quit")
    chat = SimulatorChat(stream=None, console=console)

    run_chat(chat, load_agent(chat, path))

    assert "Chat is ready." in output.getvalue()


def test_chat_keeps_delivery_result_when_a_followup_probe_succeeds():
    delivery = "(object-in-place o77 p194613)"
    probe = "(at-place p194613)"
    wire = BytesIO(b"".join(
        json.dumps({"message": message}).encode() + b"\n"
        for message in ("No candidate (unsolvable).", "The goal is already satisfied.")
    ))
    output = StringIO()
    chat = SimulatorChat(SimpleNamespace(write=lambda _: None, flush=lambda: None, readline=wire.readline),
                         Console(file=output, width=80))

    def run():
        chat.tool_request("propose", goal=delivery)
        chat.tool_request("propose", goal=probe)
        return False, None

    context = SimpleNamespace(history=[], run=run)
    chat.turn(context, "Bring the book here.")

    assert f"Planner › {delivery} — No candidate (unsolvable)." in output.getvalue()
    assert "already satisfied" not in output.getvalue()
    assert context.history == []


def test_chat_renders_long_markdown_answers_at_narrow_width():
    output = StringIO()
    chat = SimulatorChat(None, Console(file=output, width=32))
    heading = "| Object identifier | Class description | Distance from robot |"
    rows = "\n".join(f"| O{i:03} | miscellaneous | 1.5 meters |" for i in range(27))
    chat.render_turn(f"{heading}\n|---|---|---|\n{rows}")

    rendered = output.getvalue()
    assert rendered.count("Agent ›") == 1
    assert "Object identifier  O026" in rendered
    assert "|---|" not in rendered


@pytest.mark.parametrize("table", [False, True])
def test_chat_reply_and_next_prompt_spacing(monkeypatch, table):
    output = StringIO()
    console = Console(file=output, width=80)
    chat = SimulatorChat(None, console)

    def read(prompt):
        console.print(prompt, end="")
        return "/quit"

    monkeypatch.setattr(console, "input", read)
    answer = "**215 objects** in the scene."
    if table:
        answer += "\n\n| Class | Count |\n|---|---|\n| Cabinet | 28 |"
    chat.render_turn(answer)
    assert chat.read_question() == "/quit"

    lines = [line.rstrip() for line in output.getvalue().splitlines()]
    assert lines[0] == "Agent › 215 objects in the scene."
    assert lines[-2:] == ["", "You ›"]
    assert lines[-3].strip()


def test_chat_shows_one_review_panel_and_waits_for_terminal_approval():
    output = StringIO()
    response = {"plan_id": "candidate", "message": "Candidate staged.", "preview": "1. Pick up O380"}
    wire = BytesIO(json.dumps(response).encode() + b"\n")
    requests = []
    chat = SimulatorChat(SimpleNamespace(write=requests.append, flush=lambda: None, readline=wire.readline),
                         Console(file=output, width=80))

    chat.tool_request("propose", goal="(holding o380)")
    chat.render_turn("DISPLAYED")

    rendered = output.getvalue()
    assert rendered.count("Plan ready for review") == 1
    assert rendered.count("1. Pick up O380") == 1
    assert "/accept or /reject" in rendered
    assert "Agent ›" not in rendered
    assert chat.pending == "candidate"
    assert [json.loads(request)["operation"] for request in requests] == ["propose"]


def test_load_agent_refuses_an_unsafe_tool_or_writable_query(chat_config):
    path, config = chat_config
    chat = SimulatorChat(stream=None, console=None)
    tools = config["agent_info"]["tools"]
    tools.append({"name": "send_multirobot_pddl_goal"})
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match="Chat tools must be"):
        load_agent(chat, path)

    tools.pop()
    tools[0]["bound_args"]["dsgdb_conf"]["read_only"] = False
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match="read_only: true"):
        load_agent(chat, path)
