import argparse
import json
import os
import re
import threading
import time
import urllib.error
import urllib.request
from typing import Literal

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from std_msgs.msg import String
from scene import TARGETS

Target = Literal["bottle", "book", "cup", "chair", "ball", "plant", "desk",
                 "sofa", "umbrella", "laptop", "lamp", "backpack", "keyboard",
                 "monitor", "random"]


def local_plan(text):
    text = text.strip().lower().rstrip(".!?")
    if text == "stop":
        return []
    parts = re.split(r"[,;\s]+(?:then|and)\s+|,\s+", text)
    result = []
    for part in parts:
        part = part.strip(" ,;")
        part = re.sub(r"^find\s+", "", part)
        part = re.sub(r"^(?:a|an|the)\s+", "", part)
        if not part:
            continue
        if re.fullmatch(r"random(?: object)?(?: far away| not near (?:you|the robot|him))?", part):
            result.append("random")
        elif part in TARGETS:
            result.append(part)
        else:
            raise ValueError("Try 'find a random object far away' or 'find a chair'.")
    if not result or len(result) > 8:
        raise ValueError("Use up to eight targets.")
    return result


def llm_plan(text):
    from openai import OpenAI
    from pydantic import BaseModel

    class Plan(BaseModel):
        targets: list[Target]
        supported: bool

    response = OpenAI().responses.parse(
        model=os.environ.get("OPENAI_MODEL", "gpt-4.1-mini"),
        input=[
            {"role": "system", "content":
             "Extract targets in order. Supported targets are bottle, book, cup, "
             "chair, ball, plant, desk, sofa, umbrella, laptop, lamp, backpack, "
             "keyboard, monitor, and random. "
             "Use random for a random distant "
             "object. For stop return an empty list. Set supported false if any "
             "requested action cannot be represented."},
            {"role": "user", "content": text},
        ],
        text_format=Plan,
    )
    plan = response.output_parsed
    if plan is None or not plan.supported or len(plan.targets) > 8:
        raise ValueError("Unsupported instruction.")
    return plan.targets


def _extract_json_object(content):
    cleaned = re.sub(r"^```(?:json)?\s*|\s*```$", "", content.strip()).strip()
    try:
        return json.loads(cleaned)
    except json.JSONDecodeError:
        match = re.search(r"\{.*\}", cleaned, re.DOTALL)
        if not match:
            raise
        return json.loads(match.group(0))


def openrouter_plan(text):
    key = os.environ.get("OPENROUTER_API_KEY")
    if not key:
        raise RuntimeError("Set OPENROUTER_API_KEY first.")

    allowed = (*TARGETS, "random")
    payload = {
        "model": os.environ.get("OPENROUTER_MODEL", "openrouter/free"),
        "messages": [
            {
                "role": "system",
                "content": (
                    'Extract robot targets in order. Return ONLY a JSON object '
                    'such as {"targets":["chair","desk"],"supported":true}. '
                    'Allowed targets: bottle, book, cup, chair, ball, plant, '
                    'desk, sofa, umbrella, laptop, lamp, backpack, keyboard, '
                    'monitor, random. '
                    'Map synonyms: "water bottle" -> "bottle", "potted plant" -> '
                    '"plant", "sports ball" -> "ball", "mug" -> "cup", '
                    '"random object far away" -> "random". '
                    'If any requested action or object is unsupported, return '
                    '{"targets":[],"supported":false}.'
                ),
            },
            {"role": "user", "content": text},
        ],
        "temperature": 0,
        "max_tokens": 400,
    }
    body = json.dumps(payload).encode("utf-8")
    hints = {
        401: "Check your OpenRouter key.",
        402: "Check model availability or account credits.",
        403: "Access denied for this model or key.",
        429: "Free rate limit reached; try again shortly.",
        502: "Upstream provider error.",
        503: "Model temporarily unavailable.",
        504: "Upstream provider timed out.",
    }
    debug = os.environ.get("OPENROUTER_DEBUG") == "1"
    last_error = None

    for attempt in range(2):
        request = urllib.request.Request(
            "https://openrouter.ai/api/v1/chat/completions",
            data=body,
            method="POST",
            headers={
                "Authorization": "Bearer " + key,
                "Content-Type": "application/json",
            },
        )
        print(
            "Waiting for OpenRouter..."
            if attempt == 0 else "Retrying OpenRouter...",
            flush=True,
        )
        try:
            with urllib.request.urlopen(request, timeout=45) as response:
                data = json.load(response)
        except urllib.error.HTTPError as exc:
            hint = hints.get(exc.code, "Try again later.")
            last_error = RuntimeError(f"OpenRouter HTTP {exc.code}. {hint}")
            if exc.code in (429, 502, 503, 504) and attempt == 0:
                time.sleep(1.5)
                continue
            raise last_error from exc
        except urllib.error.URLError as exc:
            raise RuntimeError(
                f"Could not reach OpenRouter ({exc.reason}). Check your connection."
            ) from exc
        except (OSError, ValueError) as exc:
            last_error = RuntimeError(
                f"OpenRouter returned an unreadable response ({type(exc).__name__})."
            )
            if attempt == 0:
                time.sleep(1.0)
                continue
            raise last_error from exc

        try:
            choices = data.get("choices")
            if not isinstance(choices, list) or not choices:
                error_info = data.get("error", {})
                err_msg = error_info.get("message") if isinstance(error_info, dict) else None
                raise ValueError(err_msg or "OpenRouter returned no choices.")
            choice = choices[0]
            message = choice.get("message") or {}
            raw_content = message.get("content")
            finish_reason = choice.get("finish_reason")
            if debug:
                print(
                    f"DEBUG - finish_reason={finish_reason!r} content={raw_content!r}",
                    flush=True,
                )
            if not isinstance(raw_content, str) or not raw_content.strip():
                if finish_reason == "length":
                    raise ValueError(
                        "The free model ran out of tokens before answering."
                    )
                raise ValueError("The free model returned an empty response.")

            plan = _extract_json_object(raw_content)
            if not isinstance(plan, dict):
                raise ValueError("Expected a JSON object from the planner.")
            supported = plan.get("supported")
            if not isinstance(supported, bool):
                raise ValueError("Planner JSON is missing boolean 'supported'.")
            if not supported:
                raise ValueError(
                    "Instruction is not supported by the robot's known objects."
                )
            targets = plan.get("targets")
            if not isinstance(targets, list) or not targets:
                raise ValueError("Planner returned no targets.")
            if len(targets) > 8:
                raise ValueError("Too many targets (maximum is 8).")
            bad = [t for t in targets if not isinstance(t, str) or t not in allowed]
            if bad:
                raise ValueError(f"Unsupported target(s): {', '.join(map(str, bad))}.")
            return targets
        except ValueError as exc:
            # Do not retry clearly unsupported user instructions.
            msg = str(exc)
            if msg.startswith("Instruction is not supported") or msg.startswith(
                "Unsupported target"
            ) or msg.startswith("Too many targets"):
                raise
            last_error = ValueError(f"Invalid OpenRouter plan: {msg}")
            if attempt == 0:
                time.sleep(1.0)
                continue
            raise last_error from exc
        except (KeyError, IndexError, TypeError, AttributeError) as exc:
            last_error = ValueError(f"Invalid OpenRouter plan response: {exc}")
            if attempt == 0:
                time.sleep(1.0)
                continue
            raise last_error from exc

    raise last_error or RuntimeError("OpenRouter planning failed.")

def main():
    parser = argparse.ArgumentParser()
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--llm", action="store_true")
    modes.add_argument("--openrouter", action="store_true")
    args = parser.parse_args()
    if args.llm and not os.environ.get("OPENAI_API_KEY"):
        parser.error("Set OPENAI_API_KEY before using --llm.")
    if args.openrouter and not os.environ.get("OPENROUTER_API_KEY"):
        parser.error("Set OPENROUTER_API_KEY before using --openrouter.")
    rclpy.init()
    node = Node("instruction_console")
    pub = node.create_publisher(String, "/robot/plan", 10)

    def status(msg):
        print(f"\n[robot] {msg.data}\nrobot> ", end="", flush=True)

    node.create_subscription(String, "/robot/status", status, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    def send(targets):
        deadline = time.monotonic() + 15
        while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.1)
        if pub.get_subscription_count() == 0:
            raise RuntimeError("Controller is not connected. Check logs/control.log.")
        pub.publish(String(data=json.dumps(targets)))
        time.sleep(0.2)

    print("Mode:", "OpenRouter free" if args.openrouter else "OpenAI API" if args.llm else "local parser")
    print("Try 'find a random object far away', 'find a chair', 'stop', or 'quit'.")
    try:
        while True:
            text = input("robot> ").strip()
            if not text:
                continue
            if text.lower() == "quit":
                send([])
                break
            try:
                targets = [] if text.lower() == "stop" else (
                    openrouter_plan(text) if args.openrouter else
                    llm_plan(text) if args.llm else local_plan(text))
                print("Plan:", targets)
                send(targets)
            except Exception as exc:
                print("Could not send plan:", exc)
                try:
                    send([])
                except RuntimeError:
                    pass
    except (KeyboardInterrupt, EOFError, ExternalShutdownException):
        if rclpy.ok():
            try:
                send([])
            except RuntimeError:
                pass
    finally:
        executor.shutdown()
        thread.join(timeout=2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
