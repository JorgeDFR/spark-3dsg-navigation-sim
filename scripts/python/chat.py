"""Chat terminal client for a simulator-owned planning session."""

import argparse
import json
import logging
import os
import socket
from contextlib import nullcontext
from itertools import dropwhile
from pathlib import Path

import yaml
from pydantic import ValidationError
from rich.console import Console
from rich.markdown import Markdown, TableElement
from rich.measure import Measurement
from rich.panel import Panel
from rich.segment import SegmentLines
from rich.text import Text

from heracles_agents.llm_agent import LlmAgent
from heracles_agents.llm_interface import AgentContext
from heracles_agents.tool_calling.registry import ToolRegistry
from heracles_agents.tool_calling.tool_description import FunctionParameter, ToolDescription
from heracles_agents.tools.cypher_query_tool import bind_query_db, cypher_tool

MAX_MESSAGE = 65536
LOG = logging.getLogger(__name__)


class ChatTable(TableElement):
    def __rich_console__(self, console, options):
        table, = super().__rich_console__(console, options)
        minimum = Measurement.get(console, options.update_width(10000), table).minimum
        if minimum <= options.max_width or not (self.header and self.header.row and self.body):
            yield table
            return
        for index, row in enumerate(self.body.rows):
            if index:
                yield Text()
            for header, cell in zip(self.header.row.cells, row.cells):
                yield Text.assemble((header.content.plain + "  ", "bold"), cell.content)


class ChatMarkdown(Markdown):
    elements = {**Markdown.elements, "table_open": ChatTable}


def blank_line(segments):
    return all(not segment.text.strip() for segment in segments)


def plan_proposal_tool(request):
    def propose_plan(pddl_goal):
        return request("propose", goal=pddl_goal)["message"]

    return ToolDescription(
        name="propose_plan",
        description="Compile a grounded goal with OmniPlanner and preview the candidate in RViz.",
        parameters=[FunctionParameter("pddl_goal", str, "One ground PDDL goal expression.")],
        function=propose_plan,
    )


def object_highlight_tool(request):
    def highlight_objects(symbols):
        if not isinstance(symbols, str):
            return "Provide comma-separated object symbols as text."
        targets = [value.strip() for value in symbols.split(",") if value.strip()]
        return request("highlight", symbols=targets)["message"]

    return ToolDescription(
        name="highlight_objects",
        description="Show the scene graph bounding boxes of objects in RViz.",
        parameters=[FunctionParameter(
            "symbols", str, "Comma-separated object nodeSymbol values. Empty text clears the highlight.",
        )],
        function=highlight_objects,
    )


class SimulatorChat:
    def __init__(self, stream, console):
        self.stream = stream
        self.console = console
        self.pending = None
        self.activity = None
        self.candidate = None
        self.planner_results = {}
        self.highlight_result = None
        self.ends_with_blank_line = False

    def line(self, label, message):
        self.console.print(Text.assemble((label + " › ", "bold cyan"), message))
        self.ends_with_blank_line = False

    def read_question(self):
        if not self.ends_with_blank_line:
            self.console.print()
        self.ends_with_blank_line = False
        return self.console.input(Text("You › ", style="bold cyan")).strip()

    def show_answer(self, answer):
        prefix = Text("Agent › ", style="bold cyan", end="")
        options = self.console.options
        width = max(1, options.max_width - prefix.cell_len)
        lines = self.console.render_lines(
            ChatMarkdown(answer, hyperlinks=False), options.update_width(width), pad=False,
        )
        lines = list(dropwhile(blank_line, lines))
        if not lines:
            return
        lines[0][:0] = self.console.render(prefix, options)
        self.console.print(SegmentLines(lines, new_lines=True))
        self.ends_with_blank_line = blank_line(lines[-1])

    def progress(self, message):
        if self.activity is not None:
            self.activity.update(Text(message))

    def request(self, operation, **fields):
        data = json.dumps({"operation": operation, **fields}).encode()
        if len(data) >= MAX_MESSAGE:
            return {"message": "Request is too large."}
        self.stream.write(data + b"\n")
        self.stream.flush()
        response = self.stream.readline(MAX_MESSAGE)
        if not response or not response.endswith(b"\n"):
            raise ConnectionError("The simulator session closed.")
        result = json.loads(response)
        if operation == "propose":
            if "plan_id" in result:
                self.pending = result["plan_id"]
                self.candidate = result
            elif self.candidate is None:
                goal = result.get("goal", str(fields["goal"]))
                self.planner_results[goal] = result
        elif operation == "highlight":
            self.highlight_result = result["message"]
        return result

    def tool_request(self, operation, **fields):
        self.progress("Compiling plan…" if operation == "propose" else "Updating highlights…")
        try:
            return self.request(operation, **fields)
        finally:
            self.progress("Preparing reply…")

    def turn(self, context, question):
        self.candidate = self.highlight_result = None
        self.planner_results.clear()
        turn_start = len(context.history)
        context.history.append({"role": "user", "content": question})
        activity = self.console.status("Working…") if self.console.is_terminal else nullcontext()
        try:
            with activity as self.activity:
                finished, answer = context.run()
        except OSError:
            raise
        except Exception:
            finished, answer = False, None
        finally:
            self.activity = None

        if finished and not answer:
            answer = getattr(context.history[-1], "content", None)
        if not finished:
            # A tool exception can leave an assistant call without a response.
            del context.history[turn_start:]
        self.render_turn(answer)

    def render_turn(self, answer):
        displayed = []
        if self.highlight_result:
            self.line("RViz", self.highlight_result)
            displayed.append(self.highlight_result)
        if self.candidate is None and self.planner_results:
            # Prefer the first attempted goal over later diagnostic probes.
            goal, result = next(iter(self.planner_results.items()))
            message = f"{goal} — {result['message']}"
            self.line("Planner", message)
            displayed.extend((result["message"], message))
        if self.candidate:
            displayed.extend((self.candidate["message"], self.candidate["preview"]))

        text = answer.strip() if isinstance(answer, str) else ""
        if text and text != "DISPLAYED" and text not in displayed:
            self.show_answer(text)
        elif not displayed:
            self.line("Chat", "Could not finish this turn. You can retry the request.")

        if self.candidate:
            body = Text(self.candidate["preview"])
            body.append("\n\nReview in RViz · /accept or /reject", style="bold")
            self.console.print(Panel(body, title="Plan ready for review", title_align="left",
                                     border_style="cyan", expand=False))
            self.ends_with_blank_line = False

    def decide(self, command):
        if self.pending is None:
            return "There is no plan awaiting approval."
        result = self.request(command, plan_id=self.pending)
        self.pending = None
        return result.get("summary", result["message"])


def read_yaml_mapping(path):
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a YAML mapping")
    return data


def mapping_field(mapping, name):
    value = mapping.get(name)
    if not isinstance(value, dict):
        raise ValueError(f"{name}: expected a YAML mapping")
    return value


def read_agent_config(path):
    path = path.resolve()
    config = read_yaml_mapping(path)
    if mapping_field(config, "client").get("client_type") != "openrouter":
        raise ValueError("Set client.client_type to openrouter for the chat interface")
    model_info = mapping_field(config, "model_info")
    if not isinstance(model_info.get("model"), str) or not model_info["model"].strip():
        raise ValueError("Set model_info.model in the agent YAML")

    info = mapping_field(config, "agent_info")
    settings = mapping_field(info, "prompt_settings")
    prompt = settings.get("base_prompt")
    directory = path.parent
    if isinstance(prompt, str):
        prompt_path = directory / os.path.expandvars(prompt)
        directory = prompt_path.parent
        prompt = read_yaml_mapping(prompt_path)
    if not isinstance(prompt, dict):
        raise ValueError("base_prompt: expected a prompt YAML path or mapping")

    for field in (
        "scene_graph_description", "labelspace_description", "interface_description",
        "domain_description", "in_context_examples",
    ):
        value = prompt.get(field)
        if isinstance(value, str) and value.endswith((".yaml", ".yml")):
            prompt[field] = str(directory / os.path.expandvars(value))
    settings["base_prompt"] = prompt
    return config


def load_agent(chat, path):
    config = read_agent_config(path)
    session_tools = (plan_proposal_tool(chat.tool_request), object_highlight_tool(chat.tool_request))
    tools = {tool.name: tool for tool in (cypher_tool, *session_tools)}
    entries = config["agent_info"].get("tools")
    if not isinstance(entries, list):
        raise ValueError("agent_info.tools: expected a list of tool configurations")
    for entry in entries:
        if not isinstance(entry, dict) or not isinstance(entry.get("name"), str):
            raise ValueError("Each tool configuration must have a name")
        name = entry["name"]
        if name not in tools:
            raise ValueError("Chat tools must be run_cypher_query, propose_plan, or highlight_objects")
        if name != cypher_tool.name and "bound_args" in entry:
            raise ValueError("Simulator tools use the current session and do not accept bound_args")

    # Resolve YAML tool names and bound arguments through the standard agent loader.
    # Limit its registry during construction to tools supported by this simulator session.
    registry = ToolRegistry.tools
    try:
        ToolRegistry.tools = tools
        agent = LlmAgent(**config)
    finally:
        ToolRegistry.tools = registry

    query = agent.agent_info.tools.get(cypher_tool.name)
    if query is not None:
        database = (query._bound_args or {}).get("dsgdb_conf")
        if database is None or not database.read_only or database.uri != os.getenv("HERACLES_NEO4J_URI"):
            raise ValueError("Bind run_cypher_query to the simulator Neo4j URI with read_only: true")
        # Expose only the Cypher string to the model; the configured DB binding stays fixed.
        run_query = bind_query_db(database)

        def query_scene(cypher_string):
            chat.progress("Checking the scene…")
            try:
                result = run_query(cypher_string)
                if getattr(result, "executable", True):
                    return result
                LOG.warning("Scene query failed: %s", result.error)
            except Exception:
                LOG.exception("Scene query failed")
            finally:
                chat.progress("Preparing reply…")
            return "Scene query failed. Try a simpler read-only query."

        query.function = query_scene
    return agent


def run_chat(chat, agent, *, scene=None, robot=None):
    context = AgentContext(agent)
    prompt = agent.agent_info.prompt_settings.base_prompt
    if not prompt.novel_instruction:
        prompt = prompt.model_copy(update={"novel_instruction": "Wait for the operator's first request."})
    context.initialize_agent(prompt)
    if agent.client.client_type == "openrouter":
        context.history[0]["role"] = "system"
    if scene and robot:
        chat.console.print(Text(f"{scene} · {robot} · RViz connected", style="bold cyan"))
    chat.console.print(Text("Chat is ready. /quit exits the session."))
    while True:
        question = chat.read_question()
        if not question:
            continue
        if question == "/quit":
            return
        if question in ("/accept", "/reject"):
            activity = (
                chat.console.status("Executing reviewed plan…")
                if question == "/accept" and chat.pending and chat.console.is_terminal
                else nullcontext()
            )
            with activity:
                message = chat.decide(question[1:])
            chat.line("Simulator", message)
            context.history.append({"role": "user", "content": f"Simulator operator event: {message}"})
            continue
        if question.startswith("/"):
            commands = "/accept, /reject, /quit" if chat.pending else "/quit"
            chat.line("Chat", f"Available commands · {commands}")
            continue
        chat.turn(context, question)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fd", type=int, required=True)
    parser.add_argument("--agent-config", type=Path, required=True)
    parser.add_argument("--scene")
    parser.add_argument("--robot")
    args = parser.parse_args()
    console = Console()
    try:
        with socket.socket(fileno=args.fd) as channel, channel.makefile("rwb") as stream:
            chat = SimulatorChat(stream, console)
            try:
                agent = load_agent(chat, args.agent_config)
            except ValidationError as error:
                issues = error.errors(include_input=False, include_context=False, include_url=False)
                for issue in issues:
                    location = ".".join(map(str, issue["loc"]))
                    console.print(Text(f"{args.agent_config}: {location} — {issue['msg']}"))
                return 2
            except (ValueError, yaml.YAMLError) as error:
                console.print(Text(f"{args.agent_config}: {error}"))
                return 2
            run_chat(chat, agent, scene=args.scene, robot=args.robot)
    except (EOFError, KeyboardInterrupt):
        return 0
    except OSError as error:
        console.print(Text(str(error)))
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
