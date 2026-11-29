"""
ar4_ai.py - natural-language robot control ("pick up the red pen") for the AR4 HMI.

Three interchangeable AI providers, each with one API key:

  * gemini - Google Gemini Robotics-ER (default, aistudio.google.com). Points as
             [y, x] normalized 0-1000; the locator uses code execution to zoom.
  * openai - OpenAI / ChatGPT models (platform.openai.com) through the Responses API.
  * xai    - xAI Grok models (console.x.ai), which accept images natively, through the
             same OpenAI-style Responses API.

  * planner   - function calling: the model plans "pick up the red pen" as
                look -> photo -> find -> hover -> grip -> lift and calls the robot tools.
  * locator   - a separate call on the latest photo that returns points as [y, x]
                normalized to 0-1000 (Gemini: "agentic vision" with code execution).
  * memory    - every attempt is logged to ai_memory.json together with lessons the
                model saves (save_lesson tool, or an automatic reflection after a
                problem). Both go into the next command's prompt, for every provider,
                so the agent learns from its last attempt.
  * voice     - the push-to-talk recording is transcribed by Gemini or OpenAI.
Spoken replies use espeak-ng / espeak when installed.

The AI Assist tab in AR4.py builds an `Assistant` with a *bridge*: a dict of plain
callables that do the real work. This module holds the providers and the loop and
imports nothing beyond the standard library (urllib for HTTPS).

Bridge contract (every function may raise; errors are reported to the model as text):
    state()                       -> dict (joints, tcp pose, gripper, heights, camera mode...)
    go_look()                     -> dict move result: TCP to the configured look pose
    capture()                     -> (jpeg_bytes, width, height)
    point_to_robot(y, x)          -> (X, Y) robot mm on the table for a point [y, x] in
                                     0-1000 coordinates of the LAST capture
    move_to(x, y, z, yaw, rz, ry, rx, linear, speed) -> dict result
    gripper(action)               -> str result ("open" / "close")
    move_joints(joints, speed)    -> dict result: joint move, joints = 6 values (None = keep)
    list_programs()               -> dict {"programs": [{"name", "about"}]}: saved .ar4 programs
    run_program(name, timeout_s)  -> dict result: load and run a saved program, wait for it
    calibrate(joints)             -> dict result: limit-switch calibration ([] = all joints)
    on_found(objects)             -> optional: show located objects (preview overlay)
    log(role, text)               -> show progress in the transcript (thread-safe)
"""

import base64
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
import uuid
from collections import deque

import ar4_trace

GEMINI_URL = "https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent"
DEFAULT_MODEL = "gemini-robotics-er-2-preview"
DEFAULT_THINKING = "medium"       # Google's recommended balance for Robotics-ER
DEFAULT_MAX_STEPS = 30
HTTP_TIMEOUT = 180
MEMORY_PATH = os.path.join(os.path.dirname(sys.executable if getattr(sys, "frozen", False) else os.path.abspath(__file__)), "ai_memory.json")   # exe build: beside AR4.exe

# Provider table. 'models' are suggestions for the model box, most capable first (cheaper,
# faster ones last); any model id can be typed.
PROVIDERS = {
    "gemini": {"label": "Google Gemini", "default": DEFAULT_MODEL,
               "models": [DEFAULT_MODEL, "gemini-4-argon", "gemini-3.8-flash",
                          "gemini-3.6-flash", "gemini-3.5-flash-lite", "gemini-3.1-flash-lite"],
               "site": "aistudio.google.com", "key_hint": "AIza...",
               "env": ("GEMINI_API_KEY", "GOOGLE_API_KEY")},
    "openai": {"label": "OpenAI ChatGPT", "default": "gpt-6.1-sol",
               "models": ["gpt-6-astra", "gpt-6.1-sol", "gpt-6.1-terra", "gpt-6-luna"],
               "url": "https://api.openai.com/v1/responses",
               "site": "platform.openai.com/api-keys", "key_hint": "sk-...",
               "env": ("OPENAI_API_KEY",)},
    "xai": {"label": "xAI Grok", "default": "grok-4.7",
            "models": ["grok-4.7", "grok-4.6", "grok-4.5", "grok-4.3",
                       "grok-4.20-0309-reasoning", "grok-4.20-0309-non-reasoning"],
            "url": "https://api.x.ai/v1/responses",
            "site": "console.x.ai", "key_hint": "xai-...",
            "env": ("XAI_API_KEY",)},
    # Claude: through the official anthropic SDK (py -m pip install anthropic)
    "anthropic": {"label": "Anthropic Claude", "default": "claude-opus-5-5",
                  "models": ["claude-opus-5-5", "claude-sonnet-5-5", "claude-haiku-5-5",
                             "claude-fable-5-2"],
                  "site": "platform.claude.com", "key_hint": "sk-ant-...",
                  "env": ("ANTHROPIC_API_KEY",)},
    # A model running on this PC (or the local network): Ollama or LM Studio. The "key" box
    # holds the server address instead; the model list is read from the server.
    "local": {"label": "Local model (Ollama / LM Studio)", "default": "qwen3-vl:8b",
              "models": ["qwen3-vl:8b", "qwen3-vl:30b", "qwen2.5vl:7b", "gemma3:12b",
                         "llama3.2-vision:11b"],
              "site": "ollama.com or lmstudio.ai", "key_hint": "http://localhost:11434",
              "env": (), "local": True, "default_url": "http://localhost:11434"},
    # The student's own model from the Grip training window: a policy file (3 learned numbers).
    # No language model, no internet: programmed word matching + a colour finder + the learned
    # grip. The "key" is the file's path. See _TrainedChat.
    "trained": {"label": "Trained Model", "default": "", "models": [],
                "site": "the Grip training window (Practice tab)", "key_hint": "",
                "env": (), "trained": True},
}
LOCAL_NUM_CTX = 32768        # context for an Ollama model: our brief + tools + history need ~15-25k
LOCAL_TIMEOUT = 600          # a local model on a modest GPU (or loading) can take minutes
OPENAI_TRANSCRIBE_URL = "https://api.openai.com/v1/audio/transcriptions"
OPENAI_TRANSCRIBE_MODELS = ("gpt-transcribe", "gpt-4o-mini-transcribe", "whisper-1")


class AIError(Exception):
    """Readable error for the transcript (bad key, no mic, network down...)."""

    def __init__(self, message, status=None):
        super().__init__(message)
        self.status = status


def _env_key(provider="gemini"):
    for name in PROVIDERS.get(provider, PROVIDERS["gemini"])["env"]:
        if os.environ.get(name):
            return os.environ[name]
    return ""


_KEY_PATTERNS = (("gemini", r"AIza[0-9A-Za-z_\-]{30,}"),
                 ("xai", r"xai-[0-9A-Za-z_\-]{20,}"),
                 ("anthropic", r"sk-ant-[0-9A-Za-z_\-]{20,}"),     # before OpenAI's plain sk-
                 ("openai", r"sk-[0-9A-Za-z_\-]{20,}"))


def detect_provider(key):
    """Which provider a key belongs to, from its prefix (None if unknown)."""
    for provider, pat in _KEY_PATTERNS:
        if re.fullmatch(pat, key or ""):
            return provider
    return None


def clean_key(text):
    """Accept a pasted/dropped key with quotes, whitespace, 'KEY=...' or a file path."""
    t = (text or "").strip().strip('"').strip("'")
    if re.match(r"https?://", t):                     # a local model server's address
        return t.rstrip("/")
    if t.startswith("{") and t.endswith("}"):
        t = t[1:-1]                                   # Tk drop of a path with spaces
    if os.path.isfile(t):
        try:
            with open(t, "r", encoding="utf-8") as f:
                t = f.read()
        except OSError:
            return ""
    for _provider, pat in _KEY_PATTERNS:              # Google / xAI / OpenAI key shapes
        m = re.search(pat, t)
        if m:
            return m.group(0)
    if "=" in t:
        t = t.split("=", 1)[1]
    return t.strip().strip('"').strip("'")


# ------------------------------------------------------------------ HTTP
def _http_json(url, payload, headers, provider="gemini"):
    data = json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(url, data=data, headers=headers, method="POST")
    return _http_send(req, provider)


def _http_send(req, provider):
    info = PROVIDERS.get(provider, PROVIDERS["gemini"])
    try:
        with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT) as r:
            return json.loads(r.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        body = ""
        try:
            body = e.read().decode("utf-8", "replace")
            err = json.loads(body).get("error", body)
            body = err.get("message", str(err)) if isinstance(err, dict) else str(err)
        except Exception:
            pass
        if e.code in (401, 403):
            raise AIError(f"{info['label']} rejected the API key. Create one at {info['site']} "
                          "and paste it into the key box. " + body[:160], e.code)
        if e.code == 404:
            raise AIError(f"Model not available to this key: {body[:200]}", e.code)
        if e.code == 429:
            raise AIError("Rate limited by the API (quota). Wait a moment and retry.", e.code)
        raise AIError(f"API error {e.code}: {body[:300]}", e.code)
    except urllib.error.URLError as e:
        raise AIError(f"Could not reach the {info['label']} API: {e.reason}")


# ------------------------------------------------------------------ Gemini client
def gemini_generate(api_key, model, system, contents, tools=None, thinking=None,
                    code_execution=False, max_tokens=4096, include_thoughts=True):
    """One generateContent call. Split out so tests can replace it."""
    gen = {"maxOutputTokens": max_tokens, "temperature": 0.5}
    if thinking:
        gen["thinkingConfig"] = {"thinkingLevel": thinking}
        if include_thoughts:
            # the reply carries a short summary of the model's reasoning (parts marked
            # "thought"), shown in the AI trace; it is never taken as the answer
            gen["thinkingConfig"]["includeThoughts"] = True
    payload = {"contents": contents, "generationConfig": gen}
    if system:
        payload["systemInstruction"] = {"parts": [{"text": system}]}
    tool_list = []
    if tools:
        tool_list.append({"functionDeclarations": tools})
    if code_execution:
        tool_list.append({"codeExecution": {}})
    if tool_list:
        payload["tools"] = tool_list
    return _http_json(GEMINI_URL.format(model=model), payload,
                      {"content-type": "application/json", "x-goog-api-key": api_key})


def _generate(api_key, model, system, contents, tools=None, thinking=None, code_execution=False):
    """gemini_generate, retried once without the optional features if the model refuses
    them (older or non-robotics models reject thinkingLevel / code execution)."""
    try:
        return gemini_generate(api_key, model, system, contents, tools, thinking, code_execution)
    except AIError as e:
        if e.status != 400 or not (thinking or code_execution):
            raise
    if thinking:
        try:        # some models take a thinking level but not the thought summary
            return gemini_generate(api_key, model, system, contents, tools, thinking,
                                   code_execution, include_thoughts=False)
        except AIError as e:
            if e.status != 400:
                raise
    return gemini_generate(api_key, model, system, contents, tools, None, False)


def _reply_parts(reply):
    """Parts of the first candidate, with readable errors for blocked/empty replies."""
    if "error" in reply:
        raise AIError(str(reply["error"].get("message", reply["error"]))[:300])
    cands = reply.get("candidates") or []
    if not cands:
        fb = reply.get("promptFeedback", {})
        raise AIError(f"The model returned no reply (blocked: {fb.get('blockReason', 'unknown')}).")
    return cands[0].get("content", {}).get("parts", []) or []


def _final_text(parts):
    return "\n".join(p["text"] for p in parts if p.get("text") and not p.get("thought")).strip()


def _thought_text(parts):
    """Gemini's thought summary (parts marked thought), for the trace."""
    return "\n".join(p["text"] for p in parts if p.get("text") and p.get("thought")).strip()


def _gemini_usage(reply):
    u = reply.get("usageMetadata") or {}
    return {"in": u.get("promptTokenCount", 0), "out": u.get("candidatesTokenCount", 0),
            "thinking": u.get("thoughtsTokenCount", 0)}


def _responses_usage(reply):
    u = reply.get("usage") or {}
    think = (u.get("output_tokens_details") or {}).get("reasoning_tokens", 0)
    return {"in": u.get("input_tokens", 0), "out": max(0, u.get("output_tokens", 0) - think),
            "thinking": think}


def _responses_thoughts(items):
    """Reasoning summaries in a Responses API output (when the model gives them)."""
    out = []
    for it in items:
        if it.get("type") == "reasoning":
            for s in it.get("summary") or []:
                if s.get("text"):
                    out.append(s["text"])
    return "\n".join(out).strip()


# ------------------------------------------------------------------ OpenAI / xAI client
def responses_generate(provider, api_key, model, system, items, tools=None, reasoning=None):
    """One Responses API call (OpenAI and xAI share the format). Stateless: store=false and
    the whole history is sent each time. Split out so tests can replace it."""
    payload = {"model": model, "input": items, "store": False}
    if system:
        payload["instructions"] = system
    if tools:
        payload["tools"] = tools
    if reasoning:
        effort, summary = reasoning if isinstance(reasoning, tuple) else (reasoning, None)
        payload["reasoning"] = {"effort": effort}
        if summary:
            payload["reasoning"]["summary"] = summary      # a readable summary, for the trace
        # reasoning models need their reasoning items back with the tool results
        payload["include"] = ["reasoning.encrypted_content"]
    return _http_json(PROVIDERS[provider]["url"], payload,
                      {"content-type": "application/json",
                       "authorization": f"Bearer {api_key}"}, provider)


# models (or accounts) that refused a reasoning summary: don't ask them again this session
_NO_SUMMARY = set()


def _responses(provider, api_key, model, system, items, tools=None, reasoning=None):
    """responses_generate with a reasoning summary; on a 400 retried without the summary,
    then without reasoning settings at all (models differ in what they accept)."""
    tries = []
    if reasoning and (provider, model) not in _NO_SUMMARY:
        tries.append((reasoning, "auto"))
    if reasoning:
        tries.append(reasoning)
    tries.append(None)
    for n, r in enumerate(tries):
        try:
            return responses_generate(provider, api_key, model, system, items, tools, r)
        except AIError as e:
            if e.status != 400 or n == len(tries) - 1:
                raise
            if isinstance(r, tuple):
                _NO_SUMMARY.add((provider, model))


def _responses_output(reply):
    """(output items, text) of a Responses API reply, with readable errors."""
    if reply.get("error"):
        err = reply["error"]
        raise AIError(str(err.get("message", err) if isinstance(err, dict) else err)[:300])
    items = reply.get("output") or []
    texts = []
    for it in items:
        if it.get("type") == "message":
            for c in it.get("content") or []:
                if c.get("type") == "output_text" and c.get("text"):
                    texts.append(c["text"])
                elif c.get("type") == "refusal" and c.get("refusal"):
                    texts.append(c["refusal"])
    if not items and reply.get("status") == "incomplete":
        why = (reply.get("incomplete_details") or {}).get("reason", "unknown")
        raise AIError(f"The model returned no reply (incomplete: {why}).")
    return items, "\n".join(texts).strip()


def _json_schema(node):
    """Gemini-style schema (type 'OBJECT') -> JSON Schema (type 'object')."""
    if isinstance(node, dict):
        return {k: (v.lower() if k == "type" and isinstance(v, str) else _json_schema(v))
                for k, v in node.items()}
    if isinstance(node, list):
        return [_json_schema(v) for v in node]
    return node


def _responses_tools(tools):
    return [{"type": "function", "name": t["name"], "description": t.get("description", ""),
             "parameters": _json_schema(t.get("parameters") or {"type": "OBJECT", "properties": {}})}
            for t in tools]


def _data_url(jpeg):
    return "data:image/jpeg;base64," + base64.b64encode(jpeg).decode("ascii")


# ------------------------------------------------------------------ chat sessions
class _GeminiChat:
    """Agent conversation on generateContent."""

    def __init__(self, key, model, thinking, system, tools):
        self.key, self.model, self.thinking = key, model, thinking
        self.system, self.tools = system, tools
        self.contents = []

    def add_user(self, text, images=()):
        parts = [{"inlineData": {"mimeType": "image/jpeg",
                                 "data": base64.b64encode(j).decode("ascii")}} for j in images]
        parts.append({"text": text})
        if self.contents and self.contents[-1]["role"] == "user":
            self.contents[-1]["parts"].extend(parts)
        else:
            self.contents.append({"role": "user", "parts": parts})

    def step(self):
        """One model turn -> (text, [{id, name, args}])."""
        reply = _generate(self.key, self.model, self.system, self.contents, self.tools,
                          thinking=self.thinking)
        parts = _reply_parts(reply)
        self.last_usage, self.last_thoughts = _gemini_usage(reply), _thought_text(parts)
        # echo the model's turn back unchanged: thinking models attach
        # thoughtSignature to their parts and require it on the next call
        self.contents.append({"role": "model", "parts": parts})
        calls = [{"id": None, "name": p["functionCall"].get("name", ""),
                  "args": p["functionCall"].get("args") or {}}
                 for p in parts if "functionCall" in p]
        return _final_text(parts), calls

    def add_results(self, results):
        """results: [(call, response dict, [(jpeg, caption)])]"""
        parts = []
        for call, resp, images in results:
            parts.append({"functionResponse": {"name": call["name"], "response": resp}})
            for jpeg, caption in images:
                parts.append({"inlineData": {"mimeType": "image/jpeg",
                                             "data": base64.b64encode(jpeg).decode("ascii")}})
                parts.append({"text": caption})
        self.contents.append({"role": "user", "parts": parts})
        self._strip_old_images()

    def _strip_old_images(self):
        """Keep only the newest camera photo in history (older ones cost tokens, add nothing)."""
        seen = False
        for turn in reversed(self.contents):
            parts = turn.get("parts")
            if not isinstance(parts, list):
                continue
            for i, part in enumerate(parts):
                if "inlineData" in part and str(part["inlineData"].get("mimeType", "")).startswith("image/"):
                    if seen:
                        parts[i] = {"text": "[an earlier photo, removed]"}
                    seen = True


class _ResponsesChat:
    """Agent conversation on the OpenAI-style Responses API (OpenAI and xAI Grok)."""

    def __init__(self, provider, key, model, thinking, system, tools):
        self.provider, self.key, self.model, self.thinking = provider, key, model, thinking
        self.system = system
        self.tools = _responses_tools(tools) if tools else None
        self.items = []

    def add_user(self, text, images=()):
        content = [{"type": "input_image", "image_url": _data_url(j), "detail": "high"}
                   for j in images]
        content.append({"type": "input_text", "text": text})
        self.items.append({"role": "user", "content": content})

    def step(self):
        reply = _responses(self.provider, self.key, self.model, self.system, self.items,
                           self.tools, self.thinking)
        out, text = _responses_output(reply)
        self.last_usage, self.last_thoughts = _responses_usage(reply), _responses_thoughts(out)
        calls = []
        for it in out:
            if it.get("type") == "reasoning" and not it.get("encrypted_content"):
                continue          # with store=false a bare reasoning id cannot be resolved
            self.items.append(it)
            if it.get("type") == "function_call":
                try:
                    args = json.loads(it.get("arguments") or "{}")
                except json.JSONDecodeError:
                    args = {}
                calls.append({"id": it.get("call_id"), "name": it.get("name", ""),
                              "args": args if isinstance(args, dict) else {}})
        return text, calls

    def add_results(self, results):
        photos = []
        for call, resp, images in results:
            self.items.append({"type": "function_call_output", "call_id": call["id"],
                               "output": json.dumps(resp)})
            photos.extend(images)
        if photos:                # images go in a user message right after the tool outputs
            content = []
            for jpeg, caption in photos:
                content.append({"type": "input_image", "image_url": _data_url(jpeg), "detail": "high"})
                content.append({"type": "input_text", "text": caption})
            self.items.append({"role": "user", "content": content})
        self._strip_old_images()

    def _strip_old_images(self):
        seen = False
        for it in reversed(self.items):
            content = it.get("content") if it.get("role") == "user" else None
            if not isinstance(content, list):
                continue
            for i, c in enumerate(content):
                if c.get("type") == "input_image":
                    if seen:
                        content[i] = {"type": "input_text", "text": "[an earlier photo, removed]"}
                    seen = True


# ------------------------------------------------------------------ Anthropic Claude (SDK)
# Models that take the server-side refusal fallback (a declined request is re-run on another
# Claude model inside the same call); Haiku has none.
_CLAUDE_FALLBACK_MODELS = ("claude-fable-5-2", "claude-fable-5-1", "claude-opus-5-5",
                           "claude-opus-5", "claude-sonnet-5-5")


def _anthropic_sdk():
    try:
        import anthropic
        return anthropic
    except ImportError:
        raise AIError("Claude needs the anthropic package. Install it with:  "
                      "py -m pip install anthropic   then restart the program.")


def _claude_error(anthropic, e):
    """SDK exception -> readable AIError (most specific first)."""
    site = PROVIDERS["anthropic"]["site"]
    if isinstance(e, anthropic.AuthenticationError):
        return AIError(f"Anthropic rejected the API key. Create one at {site} and paste it "
                       "into the key box.", 401)
    if isinstance(e, anthropic.PermissionDeniedError):
        return AIError(f"This Anthropic key may not use that model: {e.message}"[:300], 403)
    if isinstance(e, anthropic.NotFoundError):
        return AIError(f"Model not available to this key: {e.message}"[:300], 404)
    if isinstance(e, anthropic.RateLimitError):
        return AIError("Rate limited by the API (quota). Wait a moment and retry.", 429)
    if isinstance(e, anthropic.APIStatusError):
        return AIError(f"API error {e.status_code}: {e.message}"[:300], e.status_code)
    if isinstance(e, anthropic.APIConnectionError):
        return AIError("Could not reach the Anthropic API (network).")
    return AIError(str(e)[:300])


def _claude_image(jpeg):
    return {"type": "image", "source": {"type": "base64", "media_type": "image/jpeg",
                                        "data": base64.b64encode(jpeg).decode("ascii")}}


class _ClaudeChat:
    """Agent conversation on the Claude Messages API (manual tool loop: the program owns the
    loop because every provider shares it). History is append-only: Claude's thinking blocks
    must be sent back unchanged, so old photos are not stripped as for the other providers;
    the system prompt + tools are cached instead."""

    def __init__(self, key, model, thinking, system, tools):
        anthropic = self._sdk = _anthropic_sdk()
        self.client = anthropic.Anthropic(api_key=key, timeout=HTTP_TIMEOUT, max_retries=2)
        self.model, self.effort = model, thinking or "medium"
        self.system = [{"type": "text", "text": system or "", "cache_control": {"type": "ephemeral"}}]
        self.tools = [{"name": t["name"], "description": t.get("description", ""),
                       "input_schema": _json_schema(t.get("parameters") or
                                                    {"type": "OBJECT", "properties": {}})}
                      for t in (tools or [])]
        self.messages = []
        self.last_usage, self.last_thoughts = {}, ""

    def add_user(self, text, images=()):
        content = [_claude_image(j) for j in images] + [{"type": "text", "text": text}]
        if self.messages and self.messages[-1]["role"] == "user":
            self.messages[-1]["content"].extend(content)
        else:
            self.messages.append({"role": "user", "content": content})

    def _create(self):
        kw = dict(model=self.model, max_tokens=16000, system=self.system, messages=self.messages,
                  thinking={"type": "adaptive", "display": "summarized"},
                  output_config={"effort": self.effort})
        if self.tools:
            kw["tools"] = self.tools
        if self.model in _CLAUDE_FALLBACK_MODELS:
            kw.update(betas=["server-side-fallback-2026-07-01"], fallbacks="default")
        try:
            return self.client.beta.messages.create(**kw)
        except self._sdk.APIError as e:
            raise _claude_error(self._sdk, e)

    def step(self):
        resp = self._create()
        if resp.stop_reason == "refusal":
            cat = getattr(getattr(resp, "stop_details", None), "category", None)
            raise AIError("Claude declined this request" + (f" ({cat})." if cat else "."))
        self.messages.append({"role": "assistant", "content": resp.content})
        texts, thoughts, calls = [], [], []
        for b in resp.content:
            if b.type == "text" and b.text:
                texts.append(b.text)
            elif b.type == "thinking" and getattr(b, "thinking", ""):
                thoughts.append(b.thinking)
            elif b.type == "tool_use":
                calls.append({"id": b.id, "name": b.name,
                              "args": b.input if isinstance(b.input, dict) else {}})
        u = resp.usage
        self.last_usage = {"in": (u.input_tokens or 0) + (getattr(u, "cache_read_input_tokens", 0) or 0)
                                 + (getattr(u, "cache_creation_input_tokens", 0) or 0),
                           "out": u.output_tokens or 0}
        self.last_thoughts = "\n".join(thoughts).strip()
        if resp.stop_reason == "max_tokens" and not calls:
            texts.append("(reply cut off: too long)")
        return "\n".join(texts).strip(), calls

    def add_results(self, results):
        """All tool results go back in ONE user message (Claude keeps calling tools in
        parallel only when they are returned together); photos ride inside their result."""
        blocks = []
        for call, resp, images in results:
            content = [{"type": "text", "text": json.dumps(resp)}]
            for jpeg, caption in images:
                content += [_claude_image(jpeg), {"type": "text", "text": caption}]
            blk = {"type": "tool_result", "tool_use_id": call["id"], "content": content}
            if isinstance(resp, dict) and "error" in resp:
                blk["is_error"] = True
            blocks.append(blk)
        self.messages.append({"role": "user", "content": blocks})


# ------------------------------------------------------------------ local model (Ollama / LM Studio)
def _local_base(url):
    return (url or PROVIDERS["local"]["default_url"]).rstrip("/")


def _http_local(url, payload=None, timeout=LOCAL_TIMEOUT):
    """GET (payload None) or POST JSON to a local model server, readable errors."""
    data = None if payload is None else json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(url, data=data, method="GET" if payload is None else "POST",
                                 headers={"content-type": "application/json",
                                          "authorization": "Bearer local"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        body = ""
        try:
            body = e.read().decode("utf-8", "replace")
            err = json.loads(body).get("error", body)
            body = err.get("message", str(err)) if isinstance(err, dict) else str(err)
        except Exception:
            pass
        if e.code == 404 and "model" in body.lower():
            raise AIError(f"The local server does not have that model: {body[:200]}. "
                          "Download it first (e.g.  ollama pull qwen3-vl:8b).", 404)
        raise AIError(f"Local model error {e.code}: {body[:300]}", e.code)
    except urllib.error.URLError as e:
        raise AIError(f"Could not reach the local model server at {url.split('/v1')[0].split('/api')[0]} "
                      f"({e.reason}). Is Ollama / LM Studio running?")
    except TimeoutError:
        raise AIError(f"The local model took longer than {timeout} s to answer.")


def local_dialect(url):
    """'ollama' (native API: lets us set the context size) or 'openai' (LM Studio and other
    OpenAI-compatible servers)."""
    base = _local_base(url)
    if base.endswith("/v1"):
        return "openai"
    try:
        _http_local(base + "/api/version", timeout=5)
        return "ollama"
    except AIError:
        return "openai"


def local_models(url):
    """Model names the local server has, for the model list. [] if it can't be reached."""
    base = _local_base(url)
    try:
        if local_dialect(base) == "ollama":
            return sorted(m.get("name", "") for m in _http_local(base + "/api/tags", timeout=5).get("models", []))
        root = base if base.endswith("/v1") else base + "/v1"
        return sorted(m.get("id", "") for m in _http_local(root + "/models", timeout=5).get("data", []))
    except AIError:
        return []


class _LocalChat:
    """Agent conversation with a local model. Ollama: native /api/chat (context size set to
    LOCAL_NUM_CTX - its default is far too small for our brief). Others: OpenAI-compatible
    /v1/chat/completions."""

    def __init__(self, url, model, thinking, system, tools):
        self.base = _local_base(url)
        self.dialect = local_dialect(self.base)
        self.model, self.think = model, bool(thinking)
        self.messages = [{"role": "system", "content": system or ""}]
        self.tools = [{"type": "function", "function": {
            "name": t["name"], "description": t.get("description", ""),
            "parameters": _json_schema(t.get("parameters") or {"type": "OBJECT", "properties": {}})}}
            for t in (tools or [])] or None
        self.last_usage, self.last_thoughts = {}, ""

    def _user_msg(self, text, images):
        if self.dialect == "ollama":
            m = {"role": "user", "content": text}
            if images:
                m["images"] = [base64.b64encode(j).decode("ascii") for j in images]
            return m
        return {"role": "user", "content": [{"type": "image_url", "image_url": {"url": _data_url(j)}}
                                            for j in images] + [{"type": "text", "text": text}]}

    def add_user(self, text, images=()):
        self.messages.append(self._user_msg(text, images))

    def step(self):
        if self.dialect == "ollama":
            payload = {"model": self.model, "messages": self.messages, "stream": False,
                       "options": {"num_ctx": LOCAL_NUM_CTX}}
            if self.tools:
                payload["tools"] = self.tools
            if self.think:
                payload["think"] = True
            try:
                r = _http_local(self.base + "/api/chat", payload)
            except AIError as e:
                if self.think and e.status == 400 and "think" in str(e).lower():
                    self.think = False                      # this model can't think: plain mode
                    payload.pop("think", None)
                    r = _http_local(self.base + "/api/chat", payload)
                elif e.status == 400 and "tool" in str(e).lower():
                    raise AIError(f"The local model '{self.model}' can't call tools, which the AI "
                                  "needs to drive the robot. Pick a model that supports tools "
                                  "(e.g. qwen3-vl).", 400)
                else:
                    raise
            msg = r.get("message") or {}
            calls = []
            for n, tc in enumerate(msg.get("tool_calls") or []):
                f = tc.get("function") or {}
                args = f.get("arguments") or {}
                if isinstance(args, str):
                    try:
                        args = json.loads(args)
                    except json.JSONDecodeError:
                        args = {}
                calls.append({"id": f"call_{len(self.messages)}_{n}", "name": f.get("name", ""),
                              "args": args if isinstance(args, dict) else {}})
            self.messages.append({k: v for k, v in msg.items() if k in ("role", "content", "tool_calls")}
                                 | {"role": "assistant"})
            self.last_usage = {"in": r.get("prompt_eval_count", 0), "out": r.get("eval_count", 0)}
            self.last_thoughts = (msg.get("thinking") or "").strip()
            return (msg.get("content") or "").strip(), calls
        root = self.base if self.base.endswith("/v1") else self.base + "/v1"
        payload = {"model": self.model, "messages": self.messages, "stream": False}
        if self.tools:
            payload["tools"] = self.tools
        r = _http_local(root + "/chat/completions", payload)
        choice = (r.get("choices") or [{}])[0]
        msg = choice.get("message") or {}
        calls = []
        for tc in msg.get("tool_calls") or []:
            f = tc.get("function") or {}
            try:
                args = json.loads(f.get("arguments") or "{}")
            except json.JSONDecodeError:
                args = {}
            calls.append({"id": tc.get("id") or f"call_{len(self.messages)}", "name": f.get("name", ""),
                          "args": args if isinstance(args, dict) else {}})
        keep = {"role": "assistant", "content": msg.get("content") or ""}
        if msg.get("tool_calls"):
            keep["tool_calls"] = msg["tool_calls"]
        self.messages.append(keep)
        u = r.get("usage") or {}
        self.last_usage = {"in": u.get("prompt_tokens", 0), "out": u.get("completion_tokens", 0)}
        self.last_thoughts = (msg.get("reasoning_content") or msg.get("reasoning") or "").strip()
        return (msg.get("content") or "").strip(), calls

    def add_results(self, results):
        photos = []
        for call, resp, images in results:
            m = {"role": "tool", "content": json.dumps(resp)}
            if self.dialect == "ollama":
                m["tool_name"] = call["name"]
            else:
                m["tool_call_id"] = call["id"]
            self.messages.append(m)
            photos.extend(images)
        if photos:                    # photos follow the tool results as a user message
            self.messages.append(self._user_msg(" ".join(c for _, c in photos), [j for j, _ in photos]))
        self._strip_old_images()

    def _strip_old_images(self):
        """Keep only the newest photo (each one costs a local model real time to read)."""
        seen = False
        for m in reversed(self.messages):
            if m.get("role") != "user":
                continue
            if m.get("images"):
                if seen:
                    m.pop("images")
                    m["content"] = "[an earlier photo, removed] " + m.get("content", "")
                seen = True
            elif isinstance(m.get("content"), list):
                for i, c in enumerate(m["content"]):
                    if c.get("type") == "image_url":
                        if seen:
                            m["content"][i] = {"type": "text", "text": "[an earlier photo, removed]"}
                        seen = True


def _make_chat(provider, key, model, thinking, system, tools):
    if provider == "gemini":
        return _GeminiChat(key, model, thinking, system, tools)
    if provider == "anthropic":
        return _ClaudeChat(key, model, thinking, system, tools)
    if provider == "local":
        return _LocalChat(key, model, thinking, system, tools)
    return _ResponsesChat(provider, key, model, thinking, system, tools)


# ------------------------------------------------------------------ "Trained Model"
_COLOUR_WORDS = ("red", "blue", "green", "yellow", "orange", "purple", "white", "black")


def read_trained_model(path):
    """The policy file from the Grip training window, checked. Returns its data dict."""
    if not path or not os.path.isfile(path):
        raise AIError("Choose your trained model file first (AI page, Trained Model). Make one in "
                      "the Grip training window on the Practice tab: train, then Save.")
    try:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, ValueError) as e:
        raise AIError(f"Could not read {os.path.basename(path)}: {e}")
    if data.get("format") != "ar4-grip-policy" or "grip" not in data:
        raise AIError(f"{os.path.basename(path)} is not a trained grip model (save one from the "
                      "Grip training window).")
    return data


# ------------------------------------------------------------------ trained grips as AI skills
# The AI (ChatGPT, Gemini, ...) plans and finds; a trained model only supplies the grip for its
# own part. The AI calls pick_trained with what find_objects returned; the program applies the
# learned grip (the same maths as Trained Model) - the AI never sees or changes the 3 numbers.
PICK_TRAINED_TOOL = {
    "name": "pick_trained",
    "description": "Pick up a part that has a trained grip (listed under 'Trained grips' in your "
                   "brief) using that learned grip instead of the plain pick. Pass the part's x_mm, "
                   "y_mm and grasp_yaw_deg from find_objects unchanged; the program works out the "
                   "grip position, jaw turn and height from the trained model.",
    "parameters": {"type": "OBJECT",
                   "properties": {"model": {"type": "STRING", "description": "the trained part's name, exactly as listed"},
                                  "x": {"type": "NUMBER", "description": "x_mm from find_objects"},
                                  "y": {"type": "NUMBER", "description": "y_mm from find_objects"},
                                  "grasp_yaw_deg": {"type": "NUMBER", "description": "grasp_yaw_deg from find_objects"},
                                  "long": {"type": "BOOLEAN",
                                           "description": "true if find_objects gave a length_mm for it (a long part)"}},
                   "required": ["model", "x", "y", "grasp_yaw_deg"]}}


def load_skills(paths):
    """Trained grips the AI may use: ({name: data}, [problems]). Names are the parts' names."""
    skills, problems = {}, []
    for p in paths or []:
        try:
            data = read_trained_model(p)
        except AIError as e:
            problems.append(str(e))
            continue
        data["_file"] = os.path.basename(p)
        skills[str(data.get("name") or os.path.splitext(os.path.basename(p))[0]).strip()] = data
    return skills, problems


def skills_prompt(skills):
    """The brief's section that tells the AI which trained grips it has."""
    if not skills:
        return ""
    lines = []
    for name, d in skills.items():
        tr = d.get("training") or {}
        lines.append(f"- {name} (held in {float(d.get('virtual_success', 0)):.0%} of virtual tests"
                     + (", trained for a part laid with its long side pointing away from the robot"
                        if tr.get("where") == "placed" else "") + ")")
    return ("\n\nTrained grips: the user trained these grips by trial and error on the virtual "
            "robot. When the user wants one of these parts picked, find it with find_objects as "
            "usual, then call pick_trained(model=<name>, x, y, grasp_yaw_deg, long) with the "
            "find_objects values instead of pick. Use pick for every other part. Placing works "
            "as usual.\n" + "\n".join(lines))


def skill_axis(data, grasp_yaw_deg, long, off):
    """The part's long side (deg) from find_objects' grasp_yaw_deg, as Trained Model reads it.
    A camera can't tell a long part's two ends apart; a model trained for a part laid pointing
    away from the robot takes the end that points away (+X)."""
    if not long:
        return 0.0
    axis = float(grasp_yaw_deg) - 90.0 - off
    if (data.get("training") or {}).get("where") == "placed":
        axis = _wrap90(axis)
    return axis


def skill_match(skills, name):
    """The skill called `name` (exact, then case/space-insensitive, then contained)."""
    if name in skills:
        return name
    key = " ".join(str(name).lower().split())
    for n in skills:
        if " ".join(n.lower().split()) == key:
            return n
    hits = [n for n in skills if key and (key in n.lower() or n.lower() in key)]
    return hits[0] if len(hits) == 1 else None


def trained_model_summary(data):
    g = data["grip"]
    where = (data.get("training") or {}).get("where", "camera")
    colour = (data.get("part") or {}).get("colour") or "?"
    return (f"{data.get('name', 'part')}: 3 learned numbers - grip {g['along']:+.0f} mm along, jaws "
            f"{g['angle']:+.0f}°, {g['height']:.0f} mm up. "
            + (f"Finds it by colour ({colour})." if where == "camera" else "Picks it from the marked spot."))


class _TrainedChat:
    """Stands in for the language model when "Trained Model" is chosen. It answers every
    command with a short script of tool calls - the very tools an AI model calls - so the
    robot, the log and the trace work exactly as for ChatGPT. Only the grip comes from
    training (the policy file's 3 numbers); the rest is programmed:

        "pick ..."                look -> photo -> find (colour finder; then the side views
                                  if it is not in sight) -> pick with the learned grip
                                  (marked-spot models skip the photo: the part is on the spot)
        "drop it from 250 mm"     over the drop spot, up to that height, open: it falls
        ("... from high up")      (the drop height setting)
        "put it down/back"        place it where it was picked
        "pick ... and drop ..."   both, in that order
        anything else             a reply saying what it can do

    pose_fn(x, y, axis_deg) -> learned pick pose dict (x, y, yaw, z, lines); x None = marked spot.
    memory: a dict kept between commands (where the last pick was, whether it holds the part).
    drop: {'x', 'y', 'height'} - the drop spot and the default drop height (mm above the table).
    failed: set to a sentence when the script gave up (the run then counts as a problem)."""

    PICK_WORDS = r"\b(pick|grab|get|take|lift|grasp|fetch)\b"
    PUT_WORDS = r"\b(put|place|set|release|let go|lay)\b"

    def __init__(self, data, pose_fn, yaw_offset, memory, drop=None):
        self.data = data
        self.name = data.get("name", "part")
        self.colour = (data.get("part") or {}).get("colour") or ""
        self.where = (data.get("training") or {}).get("where", "camera")
        self.pose_fn = pose_fn
        self.off = float(yaw_offset or 0.0)
        self.memory = memory
        self.drop = dict({"x": 300.0, "y": 0.0, "height": 250.0}, **(drop or {}))
        self.plan, self.results, self._gen, self.failed = None, [], None, None
        self.words, self.other, self.drop_h = "", [], None
        self.last_thoughts, self.last_usage, self.last_tag = "", None, "programmed"

    # the agent loop's chat interface
    def add_user(self, text, images=()):
        if self.plan is not None:            # (no second message: nothing to reflect on)
            return
        t = " ".join(text.lower().split())
        self.other = [c for c in _COLOUR_WORDS if re.search(rf"\b{c}\b", t) and c != self.colour]
        pick = bool(re.search(self.PICK_WORDS, t))
        drop = bool(re.search(r"\bdrop\b", t))
        put = bool(re.search(self.PUT_WORDS, t))
        # a drop from a height: "drop it from 250 mm", "from 25 cm", "from high up"
        m = re.search(r"(\d+(?:\.\d+)?)\s*(mm|millimet\w*|cm|centimet\w*)", t)
        if drop and m:
            self.drop_h = float(m.group(1)) * (10.0 if m.group(2).startswith(("cm", "centi")) else 1.0)
        elif drop and re.search(r"\b(high|height|from above)\b", t):
            self.drop_h = float(self.drop["height"])
        if pick and self.other:
            self.plan = ["other"]
        else:
            self.plan = (["pick"] if pick else []) + (["drop"] if self.drop_h else
                                                      (["place"] if (put or drop) else []))
            self.plan = self.plan or ["unknown"]
        said = [w for w in ("pick", "grab", "get", "take", "lift", "grasp", "fetch", "drop", "put",
                            "place", "set", "release", "lay") if re.search(r"\b" + w + r"\b", t)]
        self.words = (f"the command has the word{'s' if len(said) > 1 else ''} "
                      + ", ".join(f"'{w}'" for w in said)) if said else \
            "there is no pick, drop or put word in the command"

    def add_results(self, results):
        self.results = results

    def step(self):
        self.last_tag = "programmed"
        if self._gen is None:
            self._gen = self._script()
        try:
            return next(self._gen)
        except StopIteration:
            return "Done.", []

    def _result(self, name):
        for call, resp, _imgs in self.results:
            if call["name"] == name:
                return resp
        return None

    def _give_up(self, reply):
        self.failed = reply
        return reply, []

    # the scripts: generators - each yield hands the loop some tool calls (or, with no calls,
    # a sentence for the reply); the tools' results are in self.results when they resume
    def _script(self):
        rule = "Programmed rule (word matching, not learned): "
        plan = self.plan
        if plan == ["unknown"]:
            self.last_thoughts = rule + f"{self.words} -> no script for it."
            yield (f"I'm a trained grip model: I only know how to pick up the {self.name} "
                   f"(say \"pick up the {self.name}\"), drop it from a height (\"drop it from 250 mm\") "
                   f"and put it back (\"put it down\")."), []
            return
        if plan == ["other"]:
            self.last_thoughts = rule + f"the command names {', '.join(self.other)}; this model was trained on the {self.name}."
            yield f"I was only trained on the {self.name} - I don't know how to grip anything else.", []
            return
        steps = " then ".join({"pick": "the pick script", "drop": f"drop it from {self.drop_h or 0:.0f} mm",
                               "place": "put it back"}[p] for p in plan)
        intro = rule + f"{self.words} -> {steps}.\n"
        said = []
        for part in plan:
            reply = None
            for text, calls in {"pick": self._pick, "drop": self._drop, "place": self._place}[part](intro):
                intro = ""
                if calls:
                    yield text, calls
                else:
                    reply = text
            if self.failed:
                yield self.failed, []
                return
            if reply:
                said.append(reply)
        self.last_thoughts = "Programmed: report how it went."
        yield " ".join(said) or "Done.", []

    def _pick(self, intro):
        if self.where != "camera":
            # marked spot: no photo, the part is where the student was told to put it
            yield self._pick_call(None, None, 0.0, "Trained for the marked spot: the part lies on the "
                                  "marked spot, long side pointing away from the robot - no photo needed.",
                                  prefix=intro)
        else:
            found = []
            for view in (0, 30, -30):                  # after a bounce it may be off to one side
                self.last_thoughts = (intro + (f"Look pose, photo, find the {self.name} by its colour."
                                               if view == 0 else
                                               f"Not in sight - look to the side (J1 {view:+d}°), photo, find it."))
                intro = ""
                yield "", [{"name": "go_to_look_pose", "args": {"view_deg": view} if view else {}},
                           {"name": "capture_image", "args": {}}]
                self.last_thoughts = (f"Programmed: find the {self.colour} patch in the photo "
                                      "(colour finder, OpenCV) - no AI looks at the photo.")
                yield "", [{"name": "find_objects", "args": {"description": self.name}}]
                found = (self._result("find_objects") or {}).get("objects") or []
                if found:
                    break
            if not found:
                self.last_thoughts = "Programmed: the colour finder found nothing in any of the 3 views -> stop."
                yield self._give_up(f"I could not find the {self.name}: no {self.colour} patch in front or "
                                    "to either side. Is it on the table, within the camera's reach?")
                return
            it = found[0]
            if "length_mm" in it:
                axis = float(it.get("grasp_yaw_deg", 0.0)) - 90.0 - self.off
                seen = f"long side at {(axis + 90.0) % 180.0 - 90.0:.0f}°"
            else:
                axis, seen = 0.0, "no long side seen (round or square): any turn"
            yield self._pick_call(float(it["x_mm"]), float(it["y_mm"]), axis,
                                  f"Found it at X {float(it['x_mm']):.0f} Y {float(it['y_mm']):.0f}, {seen}.")
        res = self._result("pick") or {}
        if not res.get("ok", True):
            yield self._give_up(f"The pick did not finish: {res.get('error', 'failed')}.")
            return
        self.memory["holding"] = True
        extra = f" ({res['result']})" if res.get("result") else ""
        yield f"Picked up the {self.name} with my learned grip{extra}.", []

    def _pick_call(self, x, y, axis, seen, prefix=""):
        p = self.pose_fn(x, y, axis)
        g = self.data["grip"]
        self.last_tag = "learned"
        self.last_thoughts = (prefix + seen + "\n\nLEARNED (the 3 numbers in the model file, found by trial "
                              f"and error on the virtual robot):\n  along {g['along']:+.1f} mm, angle "
                              f"{g['angle']:+.1f}°, height {g['height']:.1f} mm\n\n" + "\n".join(p["lines"]))
        self.memory["last_pick"] = {"x": p["x"], "y": p["y"], "yaw": p["yaw"]}
        return "", [{"name": "pick", "args": {"x": round(p["x"], 1), "y": round(p["y"], 1),
                                              "yaw_deg": round(p["yaw"], 1), "z": round(p["z"], 1)}}]

    def _drop(self, intro):
        if not self.memory.get("holding"):
            self.last_thoughts = intro + "Drop it - but this model is not holding anything."
            yield self._give_up(f"I'm not holding the {self.name} - say \"pick up the {self.name}\" first "
                                f"(or \"pick up the {self.name} and drop it from 250 mm\").")
            return
        d = self.drop
        self.last_thoughts = (intro + f"Programmed: go over the drop spot X {d['x']:.0f} Y {d['y']:.0f}, up to "
                              f"{self.drop_h:.0f} mm above the table, and open the gripper - it falls.")
        yield "", [{"name": "place", "args": {"x": round(d["x"], 1), "y": round(d["y"], 1), "into": "table",
                                              "height_mm": round(self.drop_h, 1)}}]
        res = self._result("place") or {}
        if not res.get("ok", True):
            yield self._give_up(f"The drop did not finish: {res.get('error', 'failed')}.")
            return
        self.memory.pop("holding", None)
        self.memory.pop("last_pick", None)
        yield f"Dropped the {self.name} from {self.drop_h:.0f} mm.", []

    def _place(self, intro):
        last = self.memory.get("last_pick")
        if not last:
            self.last_thoughts = intro + "Put it back - but this model has not picked anything yet."
            yield self._give_up(f"I haven't picked up the {self.name} yet - say \"pick up the {self.name}\" first.")
            return
        self.last_thoughts = (intro + f"Put it back where it was picked: X {last['x']:.0f} "
                              f"Y {last['y']:.0f}, gripper turned {last['yaw']:.0f}°.")
        yield "", [{"name": "place", "args": {"x": round(last["x"], 1), "y": round(last["y"], 1),
                                              "into": "table", "yaw_deg": round(last["yaw"], 1)}}]
        res = self._result("place") or {}
        if not res.get("ok", True):
            yield self._give_up(f"Putting it down did not finish: {res.get('error', 'failed')}.")
            return
        self.memory.pop("last_pick", None)
        self.memory.pop("holding", None)
        yield f"Put the {self.name} back down.", []


def _parse_json_list(text):
    """First JSON array in a reply (tolerates ``` fences and prose around it)."""
    t = re.sub(r"```(?:json)?", "", text or "")
    start, end = t.find("["), t.rfind("]")
    if start < 0 or end <= start:
        return []
    try:
        data = json.loads(t[start:end + 1])
    except json.JSONDecodeError:
        return []
    return data if isinstance(data, list) else []


# ------------------------------------------------------------------ object locator
LOCATE_PROMPT = """\
Find: {query}

Point to every item in the image that matches (at most 16). Be precise{zoom}.
Points are [y, x] normalized to 0-1000: [0, 0] is the top-left corner of the image,
[1000, 1000] the bottom-right; y goes down, x goes right.
For each item give:
  "label": short name (e.g. "red pen"),
  "point": [y, x] at the CENTER of the item (for long items such as tools: the middle
           of its whole length, not one end),
  "box_2d": [ymin, xmin, ymax, xmax] around it,
  "ends": [[y, x], [y, x]] at the two ends of THAT SAME item's long axis (both inside its
          box_2d, e.g. the top and bottom of one hanging tool - never a neighbour's end),
          for any item longer than it is wide (pens, tools, bricks, rectangular blocks, bars);
          for a square item, the midpoints of two opposite sides. Omit for round items.
Reply with ONLY the JSON array (no preface, no code fence). If nothing matches, reply [].
"""
LOCATE_SYSTEM = "Be precise. When JSON is requested, reply with ONLY that JSON (no preface, no code block)."


def locate_objects(api_key, model, jpeg, query, thinking=DEFAULT_THINKING, provider="gemini",
                   info=None):
    """Point at objects in one photo. Returns the parsed list (normalized coords).
    info: optional dict, filled with what was asked and answered (prompt, raw reply text,
    thought summary, tokens, model) for the AI trace."""
    if provider == "gemini":
        prompt = LOCATE_PROMPT.format(query=query, zoom=": zoom or crop the image with code "
                                                        "if the items are small")
        contents = [{"role": "user", "parts": [
            {"inlineData": {"mimeType": "image/jpeg", "data": base64.b64encode(jpeg).decode("ascii")}},
            {"text": prompt},
        ]}]
        reply = _generate(api_key, model, LOCATE_SYSTEM, contents,
                          thinking=thinking, code_execution=True)
        parts = _reply_parts(reply)
        text = _final_text(parts)
        usage, thoughts = _gemini_usage(reply), _thought_text(parts)
        code = "\n\n".join(p["executableCode"].get("code", "") for p in parts if "executableCode" in p)
    elif provider in ("anthropic", "local"):
        prompt = LOCATE_PROMPT.format(query=query, zoom="")
        chat = _make_chat(provider, api_key, model, thinking, LOCATE_SYSTEM, None)
        chat.add_user(prompt, [jpeg])
        text, _calls = chat.step()
        usage, thoughts, code = chat.last_usage, chat.last_thoughts, ""
    else:
        prompt = LOCATE_PROMPT.format(query=query, zoom="")
        items = [{"role": "user", "content": [
            {"type": "input_image", "image_url": _data_url(jpeg), "detail": "high"},
            {"type": "input_text", "text": prompt},
        ]}]
        reply = _responses(provider, api_key, model, LOCATE_SYSTEM, items, reasoning=thinking)
        out, text = _responses_output(reply)
        usage, thoughts, code = _responses_usage(reply), _responses_thoughts(out), ""
    if info is not None:
        info.update(prompt=prompt, system=LOCATE_SYSTEM, reply=text, usage=usage,
                    thoughts=thoughts, code=code, model=model, provider=provider)
    found = []
    for it in _parse_json_list(text):
        if not isinstance(it, dict):
            continue
        pt = it.get("point")
        if not (isinstance(pt, (list, tuple)) and len(pt) == 2):
            continue
        try:
            item = {"label": str(it.get("label", query)),
                    "point": [float(pt[0]), float(pt[1])]}
            box = it.get("box_2d")
            if isinstance(box, (list, tuple)) and len(box) == 4:
                item["box_2d"] = [float(v) for v in box]
            ends = it.get("ends")
            if (isinstance(ends, (list, tuple)) and len(ends) == 2
                    and all(isinstance(e, (list, tuple)) and len(e) == 2 for e in ends)):
                item["ends"] = [[float(e[0]), float(e[1])] for e in ends]
        except (TypeError, ValueError):
            continue
        found.append(item)
    return found


def _check_ends(it, w, h):
    """The model's two 'ends' of a long item must belong to the item in its own box: for a
    long thin part they span the box corner to corner (or end to end), centred on it. Ends
    that don't (e.g. top of one wrench to the bottom of the next) are replaced: along the
    box's long side when the box is clearly elongated, otherwise dropped (no angle known).
    w, h: photo size in pixels (points are 0-1000 on each axis)."""
    box = it.get("box_2d")
    if not box:
        return
    bw, bh = (box[3] - box[1]) / 1000.0 * w, (box[2] - box[0]) / 1000.0 * h
    cy, cx = (box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0
    ends = it.get("ends")
    if ends:
        (ya, xa), (yb, xb) = ends
        seg = math.hypot((xb - xa) / 1000.0 * w, (yb - ya) / 1000.0 * h)
        diag = math.hypot(bw, bh)
        mid_off = math.hypot(((xa + xb) / 2.0 - cx) / 1000.0 * w, ((ya + yb) / 2.0 - cy) / 1000.0 * h)
        my, mx = 0.1 * (box[2] - box[0]) + 5, 0.1 * (box[3] - box[1]) + 5   # margin, 0-1000 units
        inside = all(box[0] - my <= ey <= box[2] + my and box[1] - mx <= ex <= box[3] + mx
                     for ey, ex in ends)
        if inside and 0.6 * diag <= seg <= 1.25 * diag and mid_off <= 0.2 * diag:
            return                                     # consistent with its box: keep
    if max(bw, bh) >= 1.8 * max(min(bw, bh), 1.0):     # clearly long: axis along the box
        if bh >= bw:
            it["ends"] = [[box[0], cx], [box[2], cx]]
        else:
            it["ends"] = [[cy, box[1]], [cy, box[3]]]
    else:
        it.pop("ends", None)


def _wrap90(deg):
    while deg > 90.0:
        deg -= 180.0
    while deg <= -90.0:
        deg += 180.0
    return deg


# ------------------------------------------------------------------ voice in
def _openai_transcribe(wav_bytes, api_key):
    """OpenAI speech-to-text endpoint (multipart upload)."""
    last = None
    for model in OPENAI_TRANSCRIBE_MODELS:
        boundary = uuid.uuid4().hex
        body = (f"--{boundary}\r\nContent-Disposition: form-data; name=\"model\"\r\n\r\n{model}\r\n"
                f"--{boundary}\r\nContent-Disposition: form-data; name=\"file\"; filename=\"voice.wav\"\r\n"
                f"Content-Type: audio/wav\r\n\r\n").encode("ascii") + wav_bytes + \
               f"\r\n--{boundary}--\r\n".encode("ascii")
        req = urllib.request.Request(OPENAI_TRANSCRIBE_URL, data=body, method="POST", headers={
            "authorization": f"Bearer {api_key}",
            "content-type": f"multipart/form-data; boundary={boundary}"})
        try:
            return str(_http_send(req, "openai").get("text", "")).strip()
        except AIError as e:
            last = e
            if e.status not in (400, 404):            # model retired -> try the next one
                raise
    raise last


def transcribe_wav(wav_bytes, keys, gemini_model=DEFAULT_MODEL, prefer="gemini"):
    """Speech-to-text with whichever key is available: Gemini (send the recording, get the
    words back) or OpenAI's transcription endpoint. xAI keys cannot transcribe.
    keys: {provider: api key}."""
    gkey = clean_key(keys.get("gemini") or _env_key("gemini"))
    okey = clean_key(keys.get("openai") or _env_key("openai"))
    if okey and (prefer == "openai" or not gkey):
        return _openai_transcribe(wav_bytes, okey)
    if not gkey:
        raise AIError("Voice needs a Google AI key (aistudio.google.com) or an OpenAI key "
                      "(saved under that provider in the model box).")
    contents = [{"role": "user", "parts": [
        {"text": "Transcribe this recording exactly. Reply with only the spoken words, "
                 "no quotes, no commentary. If there is no speech, reply with NOTHING."},
        {"inlineData": {"mimeType": "audio/wav",
                        "data": base64.b64encode(wav_bytes).decode("ascii")}},
    ]}]
    reply = _generate(gkey, gemini_model or DEFAULT_MODEL,
                      "You transcribe audio for a robot control panel.", contents)
    text = _final_text(_reply_parts(reply))
    return "" if text.strip().upper().strip(".") == "NOTHING" else text


# ------------------------------------------------------------------ microphone
class Recorder:
    """Push-to-talk recorder: start(), then stop() -> WAV bytes (16 kHz mono 16-bit).
    Uses the sounddevice package when importable, otherwise the `arecord` command."""

    MAX_SECONDS = 25
    _SKIP = ("sound mapper", "primary sound capture", "stereo mix")

    def __init__(self, device=None):
        self.device = (device or "").strip()   # input device name; "" = system default
        self.level = 0.0                       # 0-1 loudness of the latest audio block
        self._sd_frames = None
        self._sd_stream = None
        self._proc = None
        self._path = None

    @staticmethod
    def input_devices():
        """Names of the microphones, one entry each (from the platform's default audio API,
        so Windows does not list every mic three times). [] when sounddevice is missing."""
        try:
            import sounddevice as sd
            api = sd.default.hostapi
            names = []
            for d in sd.query_devices():
                n = d["name"].strip()
                if (d["max_input_channels"] > 0 and d["hostapi"] == api and n not in names
                        and not any(s in n.lower() for s in Recorder._SKIP)):
                    names.append(n)
            return names
        except Exception:
            return []

    def _device_index(self, sd):
        if not self.device:
            return None
        for i, d in enumerate(sd.query_devices()):
            if (d["name"].strip() == self.device and d["max_input_channels"] > 0
                    and d["hostapi"] == sd.default.hostapi):
                return i
        return None                            # unplugged: fall back to the default mic

    def _on_audio(self, data, *_):
        self._sd_frames.append(bytes(data))
        try:
            import array
            a = array.array("h", bytes(data))
            peak = max(abs(min(a)), abs(max(a))) if a else 0
            # decibel scale: -60 dBFS (silence) -> 0, 0 dBFS (clipping) -> 1
            db = 20.0 * math.log10(max(peak, 1) / 32768.0)
            self.level = max(0.0, min(1.0, (db + 60.0) / 60.0))
        except Exception:
            pass

    @staticmethod
    def available():
        try:
            import sounddevice  # noqa: F401
            return True
        except Exception:
            return shutil.which("arecord") is not None

    def start(self):
        try:
            import sounddevice as sd
        except Exception:
            sd = None
        if sd is not None:
            self._sd_frames = []
            try:
                self._sd_stream = sd.InputStream(
                    samplerate=16000, channels=1, dtype="int16",
                    device=self._device_index(sd), callback=self._on_audio)
                self._sd_stream.start()
                return
            except Exception as e:
                self._sd_stream = None
                if shutil.which("arecord") is None:
                    raise AIError(f"Could not open the microphone ({self.device or 'system default'}): {e}")
        if shutil.which("arecord") is None:
            raise AIError("No microphone backend: pip install sounddevice (or install alsa-utils for arecord).")
        fd, self._path = tempfile.mkstemp(suffix=".wav", prefix="ar4_voice_")
        os.close(fd)
        self._proc = subprocess.Popen(
            ["arecord", "-q", "-f", "S16_LE", "-r", "16000", "-c", "1",
             "-d", str(self.MAX_SECONDS), self._path],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def stop(self):
        if self._sd_stream is not None:
            self._sd_stream.stop()
            self._sd_stream.close()
            self._sd_stream = None
            pcm = b"".join(self._sd_frames or [])
            self._sd_frames = None
            if len(pcm) < 16000:            # under ~0.5 s: a slip of the button
                return None
            return _wav_from_pcm(pcm)
        if self._proc is not None:
            try:
                self._proc.terminate()
                self._proc.wait(timeout=2)
            except Exception:
                self._proc.kill()
            self._proc = None
            try:
                with open(self._path, "rb") as f:
                    wav = f.read()
            except OSError:
                return None
            finally:
                try:
                    os.unlink(self._path)
                except OSError:
                    pass
            return wav if len(wav) > 16000 else None
        return None


# ------------------------------------------------------------------ live mode (wake word)
WAKE_MODEL_DIR = os.path.join(os.path.dirname(sys.executable if getattr(sys, "frozen", False) else os.path.abspath(__file__)), "wakeword_models")
# Phrases with a trained openWakeWord model: model name -> phrase. A trained model is the most
# reliable detector, so these (and any custom name.onnx in wakeword_models/) use it. Any other
# typed phrase is spotted with Vosk speech recognition limited to that phrase - no training.
# (The ready-made openWakeWord models are, as far as we know, licensed for non-commercial use.)
WAKE_WORDS = {"hey_jarvis": "Hey Jarvis", "alexa": "Alexa", "hey_mycroft": "Hey Mycroft",
              "hey_rhasspy": "Hey Rhasspy"}


def normalize_wake(text):
    """'Hey, Jarvis!' -> 'hey jarvis' (also accepts the old model ids such as 'hey_jarvis')."""
    text = str(text or "").lower().replace("_", " ")
    return " ".join(re.sub(r"[^a-z' ]+", " ", text).split())


def resolve_wake(text):
    """('owake', model path or ready-made model name) when the phrase has a trained model,
    otherwise ('vosk', phrase)."""
    phrase = normalize_wake(text)
    for name, said in WAKE_WORDS.items():
        if normalize_wake(said) == phrase:
            return "owake", name
    custom = os.path.join(WAKE_MODEL_DIR, phrase.replace(" ", "_") + ".onnx")
    if phrase and os.path.isfile(custom):
        return "owake", custom
    return "vosk", phrase


class WakeListener:
    """Hands-free voice. Listens on this PC for the wake phrase, then records the command until
    the speaker stops and hands the WAV to on_command. Everything runs offline: no audio leaves
    the PC until the wake phrase is heard.

    Detector: openWakeWord when the phrase has a trained model (see resolve_wake), otherwise
    Vosk speech recognition restricted to the phrase. End of speech: Silero voice detector
    (comes with openWakeWord), or a loudness threshold when that is not installed.

    Callbacks run on background threads and must not touch the GUI:
        on_wake() -> bool        wake phrase heard; return True if it was used to STOP a task
                                 (then no command is recorded)
        on_command(wav_bytes)    the spoken command (its own thread)
        on_status(text)          short state for the screen: listening / recording / ...
    """
    RATE = 16000
    FRAME = 1280                      # 80 ms, the frame size openWakeWord works in
    SILENCE_END_S = 1.5               # default quiet after speech that ends the command
    NO_SPEECH_S = 6.0                 # nothing said after the wake phrase: give up
    MAX_COMMAND_S = 30.0
    REARM_S = 1.5                     # ignore the wake phrase this long after one is heard

    def __init__(self, device="", wake_word="hey jarvis", threshold=0.5,
                 on_wake=None, on_command=None, on_status=None, pause_s=None):
        self.device = (device or "").strip()
        if pause_s is not None:          # how long a pause ends the command (user setting)
            self.SILENCE_END_S = max(0.6, min(5.0, float(pause_s)))
        self.wake_word = wake_word
        self.threshold = float(threshold)
        self.on_wake = on_wake or (lambda: False)
        self.on_command = on_command or (lambda wav: None)
        self.on_status = on_status or (lambda s: None)
        self.engine = ""                  # "trained model" / "any phrase", once started
        self._stream = None
        self._thread = None
        self._frames = None
        self._running = False
        self._mute_until = 0.0
        self._pending_tail = None         # audio said after the phrase (any-phrase mode)

    # -- setup ----------------------------------------------------------------------------
    @staticmethod
    def _have(module):
        try:
            __import__(module)
            return True
        except Exception:
            return False

    @staticmethod
    def available():
        """(True, '') or (False, what to install)."""
        if not WakeListener._have("sounddevice"):
            return False, "Live mode needs  pip install sounddevice"
        if not (WakeListener._have("vosk") or WakeListener._have("openwakeword")):
            return False, "Live mode needs  pip install vosk  (any wake phrase) or openwakeword"
        return True, ""

    @staticmethod
    def check_phrase(text):
        """'' if the phrase can be used, else why not (empty, or a word the recogniser lacks).
        Loads the Vosk model, so call it from a background thread."""
        kind, ref = resolve_wake(text)
        if not ref:
            return "Type a wake phrase, e.g. \"hey robot\"."
        if kind == "owake" and WakeListener._have("openwakeword"):
            return ""
        model = WakeListener._vosk_model(lambda s: None)
        unknown = [w for w in ref.split() if model.vosk_model_find_word(w) < 0]
        if unknown:
            return (f"The speech recogniser does not know {', '.join(repr(w) for w in unknown)}. "
                    "Pick a common word (e.g. \"hey robot\", \"okay max\").")
        return ""

    _VOSK_MODEL = None

    @staticmethod
    def _vosk_model(on_status):
        if WakeListener._VOSK_MODEL is None:
            import vosk
            vosk.SetLogLevel(-1)
            if not any(d and os.path.isdir(d) and any(n.startswith("vosk-model") for n in os.listdir(d))
                       for d in map(str, filter(None, vosk.MODEL_DIRS))):
                on_status("downloading the speech model (40 MB, first time only)…")
            WakeListener._VOSK_MODEL = vosk.Model(lang="en-us")
        return WakeListener._VOSK_MODEL

    def _owake_files(self, ref):
        """openWakeWord model files, downloading missing ones once (a few MB)."""
        os.makedirs(WAKE_MODEL_DIR, exist_ok=True)
        word = ref if ref.endswith(".onnx") else os.path.join(WAKE_MODEL_DIR, f"{ref}_v0.1.onnx")
        files = {"word": word,
                 "mel": os.path.join(WAKE_MODEL_DIR, "melspectrogram.onnx"),
                 "emb": os.path.join(WAKE_MODEL_DIR, "embedding_model.onnx"),
                 "vad": os.path.join(WAKE_MODEL_DIR, "silero_vad.onnx")}
        if not all(os.path.isfile(p) for p in files.values()):
            # a ready-made word downloads its model; a custom path matches no official model,
            # so this fetches only the shared feature + voice-detector models
            self.on_status("downloading the wake word model…")
            from openwakeword.utils import download_models
            download_models([os.path.basename(ref)], target_directory=WAKE_MODEL_DIR)
        missing = [os.path.basename(p) for p in files.values() if not os.path.isfile(p)]
        if missing:
            raise AIError(f"Wake word model files missing: {', '.join(missing)}")
        return files

    def _vad_file(self):
        """Silero voice detector for end-of-speech (comes with openWakeWord), or None."""
        if not self._have("openwakeword"):
            return None
        path = os.path.join(WAKE_MODEL_DIR, "silero_vad.onnx")
        if not os.path.isfile(path):
            try:
                os.makedirs(WAKE_MODEL_DIR, exist_ok=True)
                from openwakeword.utils import download_models
                download_models(["vad_only"], target_directory=WAKE_MODEL_DIR)
            except Exception:
                return None
        return path if os.path.isfile(path) else None

    def start(self):
        ok, why = self.available()
        if not ok:
            raise AIError(why)
        import json
        import queue
        import numpy as np
        import sounddevice as sd
        self._np = np
        kind, ref = resolve_wake(self.wake_word)
        if kind == "owake" and not self._have("openwakeword"):
            kind, ref = "vosk", normalize_wake(self.wake_word)
        if kind == "vosk" and not self._have("vosk"):
            raise AIError("This wake phrase needs  pip install vosk  (or pick Hey Jarvis).")

        if kind == "owake":
            import openwakeword
            f = self._owake_files(ref)
            model = openwakeword.Model(wakeword_models=[f["word"]], inference_framework="onnx",
                                       melspec_model_path=f["mel"], embedding_model_path=f["emb"])
            key = next(iter(model.models.keys()))
            self._detect = lambda pcm, raw: float(model.predict(pcm)[key]) >= self.threshold
            self._reset_detector = model.reset
            self.engine = "trained model"
        else:
            problem = self.check_phrase(ref)
            if problem:
                raise AIError(problem)
            import vosk
            grammar = json.dumps([ref, "[unk]"])
            rec = vosk.KaldiRecognizer(self._vosk_model(self.on_status), self.RATE, grammar)
            rec.SetWords(True)
            words = ref.split()
            # Only a FINAL result counts, and every word of the phrase must be recognised
            # with high confidence. Partial results (Vosk's running guess) are not used: with
            # the vocabulary limited to the phrase, noise and other speech often show up as
            # the phrase there for a moment - those were the false "stop requested"s.
            conf_min = min(0.97, max(0.7, 0.6 + 0.4 * self.threshold))
            buf = bytearray()                 # audio since the recogniser was last reset

            def reset():
                rec.Reset()
                buf.clear()

            def detect(pcm, raw):
                buf.extend(raw)
                if not rec.AcceptWaveform(raw):
                    if len(buf) > self.RATE * 2 * 60:     # a minute without a pause: start over
                        reset()
                    return False
                seq = json.loads(rec.Result()).get("result", [])
                hit = None
                for k in range(len(seq) - len(words) + 1):
                    span = seq[k:k + len(words)]
                    if ([w.get("word") for w in span] == words
                            and min(float(w.get("conf", 0.0)) for w in span) >= conf_min):
                        hit = span[-1]
                        break
                if hit is not None:
                    # a final result only comes after a pause, so whatever was said after the
                    # phrase ("hey robot, pick up the pen") is already in the buffer: keep it
                    # as the start of the command (timestamps count from the last reset)
                    start = int(float(hit.get("end", 0.0)) * self.RATE) * 2
                    self._pending_tail = bytes(buf[start:])
                reset()
                return hit is not None
            self._detect = detect
            self._reset_detector = reset
            self.engine = "any phrase"

        vad_path = self._vad_file()
        if vad_path:
            import openwakeword
            vad = openwakeword.VAD(model_path=vad_path)
            self._is_speech = lambda pcm: float(vad.predict(pcm, frame_size=640)) >= 0.5
            self._reset_vad = vad.reset_states
        else:                             # loudness above the room's noise floor
            self._floor = -50.0

            def loud(pcm):
                db = 20.0 * math.log10(max(float(np.sqrt(np.mean(pcm.astype(np.float32) ** 2))), 1.0) / 32768.0)
                return db > self._floor + 12.0
            self._is_speech = loud
            self._reset_vad = lambda: None

        self._frames = queue.Queue(maxsize=200)
        try:
            self._stream = sd.InputStream(samplerate=self.RATE, channels=1, dtype="int16",
                                          blocksize=self.FRAME,
                                          device=Recorder(self.device)._device_index(sd),
                                          callback=self._on_audio)
            self._stream.start()
        except Exception as e:
            self._stream = None
            raise AIError(f"Could not open the microphone ({self.device or 'system default'}): {e}")
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        if self._stream is not None:
            try:
                self._stream.stop()
                self._stream.close()
            except Exception:
                pass
            self._stream = None
        if self._frames is not None:
            self._frames.put(None)           # wake the loop so it can exit

    def mute(self, seconds):
        """Ignore the microphone for a while (e.g. while the robot speaks its reply)."""
        self._mute_until = max(self._mute_until, time.monotonic() + float(seconds))

    def _on_audio(self, data, *_):
        try:
            self._frames.put_nowait(bytes(data))
        except Exception:
            pass                             # loop fell behind: drop a frame rather than block audio

    # -- the listening loop -----------------------------------------------------------------
    def _loop(self):
        np = self._np
        last_wake = 0.0
        recording = None                     # list of PCM frames while a command is recorded
        t0 = last_speech = 0.0
        heard_speech = False
        self.on_status("listening")
        while self._running:
            raw = self._frames.get()
            if raw is None or not self._running:
                break
            now = time.monotonic()
            pcm = np.frombuffer(raw, dtype=np.int16)
            if len(pcm) != self.FRAME:
                continue

            if recording is None:            # waiting for the wake phrase
                if hasattr(self, "_floor"):  # track the room's noise floor for the loudness VAD
                    db = 20.0 * math.log10(max(float(np.sqrt(np.mean(pcm.astype(np.float32) ** 2))), 1.0) / 32768.0)
                    self._floor = 0.98 * self._floor + 0.02 * db
                hit = self._detect(pcm, raw)
                if (now < self._mute_until or now < SPEAKING_UNTIL
                        or now - last_wake < self.REARM_S):
                    if hit:
                        self._pending_tail = None
                        self._reset_detector()
                    continue
                if not hit:
                    continue
                last_wake = now
                tail, self._pending_tail = self._pending_tail, None
                self._reset_detector()
                try:
                    stopped = bool(self.on_wake())
                except Exception:
                    stopped = False
                if stopped:
                    self.on_status("listening")
                    continue
                recording, t0, last_speech, heard_speech = [], now, now, False
                self._reset_vad()
                if tail:
                    # words already said after the phrase (any-phrase mode): they start the
                    # command; note when the speech in them stopped
                    recording.append(tail)
                    n = len(tail) // (self.FRAME * 2)
                    last = -1
                    for i in range(n):
                        chunk = np.frombuffer(tail[i * self.FRAME * 2:(i + 1) * self.FRAME * 2], dtype=np.int16)
                        if self._is_speech(chunk):
                            last = i
                    if last >= 0:
                        heard_speech = True
                        last_speech = now - (n - 1 - last) * self.FRAME / self.RATE
                self.on_status("recording")
                continue

            recording.append(raw)            # recording the command
            if self._is_speech(pcm):
                heard_speech, last_speech = True, now
            done = ((heard_speech and now - last_speech >= self.SILENCE_END_S)
                    or now - t0 >= self.MAX_COMMAND_S)
            if not heard_speech and now - t0 >= self.NO_SPEECH_S:
                recording = None
                self._reset_detector()
                self.on_status("listening (nothing said)")
                continue
            if done:
                wav = _wav_from_pcm(b"".join(recording), self.RATE)
                recording = None
                self._reset_detector()
                last_wake = now              # the command's tail must not re-trigger
                self.on_status("listening")
                threading.Thread(target=self.on_command, args=(wav,), daemon=True).start()
        self.on_status("off")


def strip_wake_words(text, phrase=""):
    """Drop a leading wake phrase ('hey Jarvis,' or the user's own) from a transcription."""
    names = [normalize_wake(w) for w in WAKE_WORDS.values()] + ["jarvis", "mycroft", "rhasspy"]
    if normalize_wake(phrase):
        names.append(normalize_wake(phrase))
    pat = "|".join(r"[\s,.!:-]*".join(map(re.escape, n.split())) for n in names if n)
    return re.sub(rf"^\s*(?:(?:{pat})[\s,.!:-]*)+", "", text, flags=re.I).strip()


# ------------------------------------------------------------------ offline speech-to-text
# The Trained Model brain must work with no internet: its voice commands are transcribed on
# this PC by Vosk (the same recogniser live mode uses for the wake phrase), limited to the
# few words the trained model's word matching understands - a small vocabulary is what makes
# the small offline model accurate. Spoken numbers come back as words ("two hundred fifty"),
# so they are turned into digits for the "250 mm" rule.
_ONES = {w: i for i, w in enumerate(
    "zero one two three four five six seven eight nine ten eleven twelve thirteen fourteen "
    "fifteen sixteen seventeen eighteen nineteen".split())}
_TENS = {w: 10 * i for i, w in enumerate("twenty thirty forty fifty sixty seventy eighty ninety".split(), 2)}
TRAINED_WORDS = (
    "pick up grab get take lift grasp fetch drop put place set release let go lay down back "
    "it the a an and then from high higher height above over to of on please now again robot "
    "millimeter millimeters millimetre millimetres centimeter centimeters centimetre centimetres "
    "hundred thousand point stop hello"
).split()


def words_to_numbers(text):
    """'drop it from two hundred and fifty millimeters' -> 'drop it from 250 millimeters'.
    Also 'two fifty' -> 250 (the short way of saying it) and 'thirty centimeters' -> '30 centimeters'."""
    out = []
    st = {"total": 0, "cur": 0, "last": None, "and": False}   # last: ones/teen/tens/hundred/thousand

    def flush():
        if st["last"]:
            out.append(str(st["total"] + st["cur"]))
        st.update(total=0, cur=0, last=None)

    def start(v, kind):
        flush()
        st.update(cur=v, last=kind)

    for word in text.split():
        w = word.lower().strip(",.!?")
        last = st["last"]
        if w in _ONES:
            v = _ONES[w]
            kind = "teen" if v >= 10 else "ones"
            if last in ("tens", "hundred", "thousand") and not (last == "tens" and kind == "teen"):
                st.update(cur=st["cur"] + v, last=kind)          # fifty FIVE, two hundred FIVE
            else:
                start(v, kind)
        elif w in _TENS:
            v = _TENS[w]
            if last in ("hundred", "thousand"):
                st.update(cur=st["cur"] + v, last="tens")        # two hundred FIFTY
            elif last == "ones" and st["cur"] < 10 and not st["and"]:
                st.update(cur=st["cur"] * 100 + v, last="tens")  # two FIFTY = 250
            else:
                start(v, "tens")
        elif w == "hundred":
            if last in ("ones", "teen", "tens"):
                st.update(cur=st["cur"] * 100, last="hundred")
            else:
                start(100, "hundred")                            # (a) hundred
        elif w == "thousand" and last:
            st.update(total=st["total"] + (st["cur"] or 1) * 1000, cur=0, last="thousand")
        elif w == "and" and last in ("hundred", "thousand") and not st["and"]:
            st["and"] = True                                     # two hundred AND fifty
            continue
        else:
            flush()
            if st["and"]:
                out.append("and")
            st["and"] = False
            out.append(word)
            continue
        st["and"] = False
    flush()
    if st["and"]:
        out.append("and")
    return " ".join(out)


def trained_vocabulary(data=None, wake_phrase=""):
    """The words the offline recogniser may hear for a Trained Model: the command words, numbers,
    colours, the part's own name and the wake phrases (stripped off afterwards)."""
    words = list(TRAINED_WORDS) + list(_ONES) + list(_TENS) + list(_COLOUR_WORDS)
    if data:
        words += re.findall(r"[a-z']+", str(data.get("name", "")).lower())
    for phrase in list(WAKE_WORDS.values()) + [wake_phrase or ""]:
        words += normalize_wake(phrase).split()
    seen = []
    for w in words:
        if w and w not in seen:
            seen.append(w)
    return seen


def transcribe_offline(wav_bytes, vocabulary=None):
    """Speech-to-text on this PC with Vosk - no internet, no key. vocabulary: the only words it
    may hear (anything else comes back as nothing); None = any English word."""
    try:
        import vosk
    except Exception:
        raise AIError("Offline voice needs the Vosk speech recogniser:  pip install vosk")
    import io
    import wave
    try:
        model = WakeListener._vosk_model(lambda s: None)
    except Exception as e:
        raise AIError("The offline speech model is not on this PC yet. Connect to the internet "
                      "once (it downloads 40 MB, then works offline), or install it into "
                      f"%USERPROFILE%\\.cache\\vosk. ({e})")
    try:
        wf = wave.open(io.BytesIO(wav_bytes), "rb")
        rate, pcm = wf.getframerate(), wf.readframes(wf.getnframes())
    except Exception as e:
        raise AIError(f"Could not read the recording: {e}")
    if vocabulary:
        known = [w for w in vocabulary if model.vosk_model_find_word(w) >= 0]
        rec = vosk.KaldiRecognizer(model, rate, json.dumps(known + ["[unk]"]))
    else:
        rec = vosk.KaldiRecognizer(model, rate)
    rec.AcceptWaveform(pcm)
    text = json.loads(rec.FinalResult()).get("text", "")
    text = " ".join(w for w in text.split() if w != "[unk]")
    return words_to_numbers(text)


def _wav_from_pcm(pcm, rate=16000):
    import struct
    hdr = struct.pack("<4sI4s4sIHHIIHH4sI", b"RIFF", 36 + len(pcm), b"WAVE",
                      b"fmt ", 16, 1, 1, rate, rate * 2, 2, 16, b"data", len(pcm))
    return hdr + pcm


# ------------------------------------------------------------------ spoken replies
SPEAKING_UNTIL = 0.0      # time.monotonic() when the current spoken reply ends (roughly)


_SPEECH_QUEUE = None

# Where Windows keeps its voices. SAPI programs normally only see the first; the voices added
# in Settings > Time & language > Speech (and e.g. "Mark") are in the second ("OneCore"),
# which SAPI can still use when asked. Voice adapters for other engines add to the first.
_VOICE_CATEGORIES = (r"HKEY_LOCAL_MACHINE\SOFTWARE\Microsoft\Speech\Voices",
                     r"HKEY_LOCAL_MACHINE\SOFTWARE\Microsoft\Speech_OneCore\Voices",
                     r"HKEY_CURRENT_USER\SOFTWARE\Microsoft\Speech\Voices")


def _voice_label(desc):
    """'Microsoft David Desktop - English (United States)' -> 'David - English (United States)'."""
    d = str(desc or "").strip()
    if d.startswith("Microsoft "):
        d = d[len("Microsoft "):]
    return d.replace(" Desktop - ", " - ")


def _sapi_voice_tokens():
    """[(name, SAPI token)] for every installed Windows voice, each listed once (calling thread
    must have COM initialised; the tokens belong to that thread)."""
    import win32com.client
    out, seen = [], set()
    for path in _VOICE_CATEGORIES:
        try:
            cat = win32com.client.Dispatch("SAPI.SpObjectTokenCategory")
            cat.SetId(path, False)
            toks = cat.EnumerateTokens()
        except Exception:
            continue
        for i in range(toks.Count):
            try:
                t = toks.Item(i)
                name = _voice_label(t.GetDescription())
            except Exception:
                continue
            if name.lower() not in seen:
                seen.add(name.lower())
                out.append((name, t))
    return out


def windows_voices():
    """Names of the voices speak() can use on this PC ([] when not on Windows / no pywin32)."""
    if not sys.platform.startswith("win"):
        return []
    box = []

    def run():                       # own thread: its own COM apartment, whatever the caller's
        try:
            import pythoncom
            pythoncom.CoInitialize()
            box.extend(n for n, _ in _sapi_voice_tokens())
        except Exception:
            pass

    th = threading.Thread(target=run, daemon=True)
    th.start()
    th.join(5.0)
    return list(box)


def _windows_speech_worker(q):
    """One thread owns the Windows voice (SAPI, built into Windows; reached through pywin32).
    Replies are spoken in order; live mode ignores the mic while one is playing."""
    global SPEAKING_UNTIL
    try:
        import pythoncom
        import win32com.client
        pythoncom.CoInitialize()
        voice = win32com.client.Dispatch("SAPI.SpVoice")
    except Exception:
        return
    current = None
    while True:
        text, want, rate = q.get()
        if want and want != current:
            tokens = dict(_sapi_voice_tokens())        # fresh: picks up newly installed voices
            if want in tokens:
                try:
                    voice.Voice = tokens[want]
                    current = want
                except Exception:
                    pass
        try:
            voice.Rate = max(-10, min(10, int(rate or 0)))
        except Exception:
            pass
        SPEAKING_UNTIL = float("inf")
        try:
            voice.Speak(text)
        except Exception:
            pass
        SPEAKING_UNTIL = time.monotonic() + 0.5


def speak(text, voice="", rate=0):
    """Say a short reply out loud: Windows' built-in voice, macOS 'say', or espeak-ng/espeak on
    Linux. No-op when none is available. Live mode ignores the mic while it speaks, so the
    robot saying its own name can't wake or stop it. voice: a name from windows_voices()
    ('' = Windows default); rate: -10 (slow) .. 10 (fast), 0 = normal."""
    global SPEAKING_UNTIL, _SPEECH_QUEUE
    text = str(text or "").strip()[:400]
    if not text:
        return
    if sys.platform.startswith("win"):
        if _SPEECH_QUEUE is None:
            import queue
            _SPEECH_QUEUE = queue.Queue()
            threading.Thread(target=_windows_speech_worker, args=(_SPEECH_QUEUE,), daemon=True).start()
        SPEAKING_UNTIL = time.monotonic() + 1.0   # until the worker marks the real duration
        _SPEECH_QUEUE.put((text, str(voice or ""), rate))
        return
    exe = shutil.which("say") if sys.platform == "darwin" else (
        shutil.which("espeak-ng") or shutil.which("espeak"))
    if not exe:
        return
    try:
        args = [exe, text] if exe.endswith("say") else [exe, "-s", "165", text]
        subprocess.Popen(args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        # ~2.75 words/s, plus a margin
        SPEAKING_UNTIL = time.monotonic() + len(text.split()) / 2.75 + 1.0
    except OSError:
        pass


# ------------------------------------------------------------------ memory
class Memory:
    """Lessons + a log of recent attempts, kept in a JSON file and shared by all providers.
    Both are written into the system prompt so the next command learns from the last."""

    MAX_LESSONS = 30
    MAX_ATTEMPTS = 20
    PROMPT_ATTEMPTS = 3

    def __init__(self, path=MEMORY_PATH):
        self.path = path
        self.lock = threading.Lock()
        self.lessons = []          # {"time", "text", "model", "command"}
        self.attempts = []         # {"time", "command", "model", "outcome", "steps", "problems", "reply"}
        self._mtime = None
        self._load()

    def _load(self):
        try:
            self._mtime = os.path.getmtime(self.path)
            with open(self.path, "r", encoding="utf-8") as f:
                data = json.load(f)
            self.lessons = list(data.get("lessons") or [])[-self.MAX_LESSONS:]
            self.attempts = list(data.get("attempts") or [])[-self.MAX_ATTEMPTS:]
        except (OSError, ValueError, AttributeError):
            pass

    def _sync(self):
        """Pick up edits made to the file outside this program (e.g. deleting a lesson by
        hand) before reading or changing memory - otherwise the next save would undo them."""
        try:
            if os.path.getmtime(self.path) != self._mtime:
                self._load()
        except OSError:
            pass

    def _save(self):
        tmp = self.path + ".tmp"
        try:
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump({"lessons": self.lessons, "attempts": self.attempts}, f, indent=1)
            os.replace(tmp, self.path)
            self._mtime = os.path.getmtime(self.path)
        except OSError:
            pass

    def add_lesson(self, text, model="", command=""):
        """Returns False when the same lesson is already known."""
        text = " ".join(str(text or "").split())[:300]
        if not text:
            return False
        with self.lock:
            self._sync()
            if any(l.get("text", "").lower() == text.lower() for l in self.lessons):
                return False
            self.lessons.append({"time": time.strftime("%Y-%m-%d %H:%M"), "text": text,
                                 "model": model, "command": command[:120]})
            self.lessons = self.lessons[-self.MAX_LESSONS:]
            self._save()
        return True

    def add_attempt(self, record):
        with self.lock:
            self._sync()
            self.attempts.append(record)
            self.attempts = self.attempts[-self.MAX_ATTEMPTS:]
            self._save()

    def clear(self):
        with self.lock:
            self.lessons, self.attempts = [], []
            self._save()

    def replace_lesson(self, number, text, model="", command=""):
        """Replace lesson `number` (1-based, as listed to the model) with new text, or delete
        it when text is empty. Returns the old text, or None if there is no such lesson."""
        with self.lock:
            self._sync()
            i = int(number) - 1
            if not 0 <= i < len(self.lessons):
                return None
            old = self.lessons[i]["text"]
            text = " ".join(str(text or "").split())[:300]
            if text:
                self.lessons[i] = {"time": time.strftime("%Y-%m-%d %H:%M"), "text": text,
                                   "model": model, "command": command[:120]}
            else:
                del self.lessons[i]
            self._save()
            return old

    def instructions_block(self):
        """The user's standing instructions + learned lessons, numbered, for the REQUEST
        itself (the model follows what is next to the request far better than notes at the
        end of a long system prompt)."""
        with self.lock:
            self._sync()
            lessons = list(self.lessons)
        if not lessons:
            return ""
        out = ["[Standing instructions and lessons - from the user and from earlier attempts. "
               "FOLLOW them unless the user says otherwise in this request; when two conflict, "
               "the higher number (newer) wins. Use update_lesson to fix or remove one that is "
               "wrong or out of date:"]
        out += [f"{n}. {l['text']}" for n, l in enumerate(lessons, 1)]
        return "\n".join(out) + "]"

    def prompt_section(self):
        with self.lock:
            self._sync()
            attempts = list(self.attempts[-self.PROMPT_ATTEMPTS:])
        if not attempts:
            return ""
        out = ["", "Recent attempts (the setup or object positions may have changed since, so "
                   "trust new photos over coordinates from these):"]
        if attempts:
            for n, a in enumerate(reversed(attempts)):
                out.append(f"{n + 1}. {a.get('time', '')} \"{a.get('command', '')}\" "
                           f"({a.get('model', '')}) -> {a.get('outcome', '?')}")
                if a.get("problems"):
                    out.append("   problems: " + "; ".join(a["problems"])[:600])
                if n == 0 and a.get("steps"):             # full step log of the last attempt
                    out += [f"   - {s}" for s in a["steps"][-40:]]
                if a.get("reply"):
                    out.append(f"   reply: {a['reply'][:200]}")
        return "\n".join(out)


# ------------------------------------------------------------------ the agent
SYSTEM_PROMPT = """\
You control an Annin Robotics AR4, a 6-axis desktop robot arm with a gripper, through
tools. The user speaks or types a request such as "pick up the red pen"; you look with
the camera, plan, and move the robot. Your replies appear in the robot's control
software and may be read aloud, so keep them short and plain.

Facts:
- Units are mm and degrees, robot base frame (Z up, table surface at table_z).
- The robot's state when the request was made is attached to it (table_z, hover_z = safe
  travel height, pick_z = grip height, place_z = release height on the table, drop_z =
  release height over a container, look pose, gripper, camera mode). Call get_state only
  if you need it again later.
- The camera may be mounted on the robot, so ALWAYS call go_to_look_pose before
  capture_image unless the state says camera_mode is "fixed".
- find_objects locates things in the LAST photo and already returns robot X/Y in mm
  on the table plane plus grasp_yaw_deg (gripper rotation for long items). Never
  estimate robot coordinates from the photo yourself.
- move_to keeps the gripper pointing straight down; pass yaw_deg to turn it.
- move_joints sets joint angles directly (get_state reports joints_deg and
  joint_limits_deg). Use it when the user gives joint angles.
- Saved robot programs (list_programs / run_program) are the user's own routines. When
  the user names a position such as "home" or "rest", or a routine, run the matching
  program instead of guessing its joint angles. Check list_programs if unsure of the
  name. Running a program replaces nothing permanently: the user's program is put back.
- grasp_yaw_deg already includes the gripper's jaw offset: pass it to move_to unchanged.
  Change it only when the user asks for a different grip on that part.
- calibrate_joints drives joints to their limit switches. Use it only when the user
  explicitly asks to calibrate, never on your own initiative.

Searching: if find_objects finds nothing (or not the container you need) in the normal view,
look to the sides before giving up: go_to_look_pose(view_deg=30), capture_image,
find_objects; if still nothing, go_to_look_pose(view_deg=-30), capture_image, find_objects.
Each find_objects uses the last photo, and its positions are in robot coordinates, so you
can move straight from a side view to the object. Only if all three views come up empty,
say so and ask where it is. Do not turn further than 30.

Speed: every reply you make costs time, so do as much per reply as you can. When steps
do not depend on each other's results, request them together in ONE reply (e.g.
go_to_look_pose and capture_image together; several find_objects on the same photo
together). Use pick and place rather than separate move_to/gripper calls.

Pick sequence:
1. go_to_look_pose + capture_image, then find_objects with a specific description
   (search the side views if it is not in this one).
2. pick(x, y, yaw_deg=grasp_yaw_deg). The result says what was gripped; if it gripped
   nothing, look again and retry once. Report what you did.
Placing on the table ("put it down", "place it at...", "give it to me"):
place(x, y, into="table").
Pick and place in one command ("put the blue pen in the bin", "move the cube to the
bowl"): after capture_image, call find_objects for the part AND for the container on that
same photo (in one reply), before moving. Positions are already in robot coordinates, so
they stay valid after the arm moves. If the container is not found (or two match), ask the
user before picking anything up. Then pick, then place(container x, y, into="container").
Take a new photo only if the container was not in the first one or the user says it moved.
Dropping into a container when you are already holding the part ("drop it in the bowl",
"put it in the bin", "into the cup"): go_to_look_pose + capture_image, find_objects for
the container (if it is not found, or two match, ask the user; do not drop it anywhere),
then place(x, y, into="container").
Anything going INTO a bowl, bin, box, cup or other vessel uses place(into="container"),
which always releases at drop_z (the camera cannot measure a container's height, so never
guess one). Anything put ON the table uses place(into="table"), which releases at place_z;
pass height_mm only when the user says a height for it.
Pointing ("point to", "show me", "go above", "touch"): do pick step 1, then move_to(x, y,
z=hover_z, yaw_deg=grasp_yaw_deg) and stop there. Do not use the gripper. Go lower only
if the user asks you to get closer or touch it, and never below pick_z + 10.

Tool stations (vertical tool racks): the state lists the stations (their rules and known
slots) and the tool list (name, colour tag, station, slot, where it is now, holding_tool).
- A listed tool is identified by its POSITION on the rack first, its colour tag second.
  Positions are numbered along the rack from the station's slot_1_end. Once the rack is
  surveyed (known_slots covers the tool's slot), find_objects on a station photo reports
  the "slot" each tool hangs in: the requested tool is the one in its listed slot. Search
  for all of that kind at once, e.g. find_objects("wrenches"), and pick the result whose
  slot matches. Use the tag only to confirm: shades are unreliable on camera (dark green
  looks black, white looks grey), so a rough match is fine; if the colour is clearly
  different, say what you see and ask before fetching. If its slot is empty, look for its
  tag elsewhere on the rack.
- If known_slots does not cover the tool's slot, or the user says you got the position
  wrong, run survey_rack (all tools must be hanging). It counts every tool and saves each
  position. Report the result briefly: if it was not saved (count or spacing doesn't fit
  the tool list), tell the user what you counted and ask; save with save_anyway=true only
  once they confirm the numbering.
- If the request fits several listed tools ("a wrench"), ask which one. A tool that is not
  in the list: look for it by the user's description.
- The user can see the robot and the rack; you can't always. When they correct a fact -
  the gripper is empty, a tool is back in its slot, a tool is in another position, a tag
  colour - update the record at once (set_holding, set_tool with where / slot / tag),
  say so in a few words, and use it from then on. Never argue with the record or ask them
  to confirm again. When they correct what you did ("that's position 8, not 2"), work out
  what went wrong (usually the survey/numbering): survey again rather than guess.
- Teaching the list: "the red 10 mm wrench goes in position 1" -> set_tool(name="10 mm
  wrench", tag="red", slot="1", station=...). Confirm in one sentence. If that slot belongs
  to another tool, ask before set_tool(replace=true).
- Rules: before the first fetch from a station whose rules_confirmed is false, do not move:
  tell the user the current rules in one or two plain sentences and ask how to take tools
  off (how far out from the face to grip, and the removal moves, e.g. "pull straight out 80
  mm" or "lift 15 mm off the hook, then out 80"). Save the answer with set_station_rules,
  then carry on with the request if the user asked for a tool. The user may also change
  the rules any time ("pull it out slower", "lift it 20 mm first").
- Fetching ("get / bring / hand me the 10 mm wrench"): go_to_station + capture_image, then
  find_objects for that kind of tool and take the one in the tool's slot (see above). If it
  is in another position, fetch it from there and say so. If it is not on the rack, say
  where the tool list last had it and ask. Then fetch_tool(station, x_mm, y_mm, z_mm,
  roll_deg, tool=name). The robot is then holding it at the station photo pose.
- Then: "hand me / give me" -> hand_over (if hand_over_pose_taught) and tell the user to
  take it and say "let go"; open the gripper only when they do. Otherwise put it where
  asked (place on the table). If unsure, hand_over if taught, else ask.
- Returning ("put it back", "put the wrench away"): if holding it, call return_tool(tool=
  name) straight away - NO photo (the held tool blocks the camera; return_tool goes to the
  slot's saved position by itself). If it is lying on the table: go_to_look_pose +
  capture_image + find_objects, pick(..., tool=name), then return_tool - still no rack photo.
  Which tool it is: holding_tool, or the listed tool whose "where" is on the table / in the
  gripper; ask only if that leaves more than one. If the user has it ("handed to the user"):
  hand_over, open the gripper, ask them to put it in the jaws held the way it hangs and say
  "ready"; on "ready" gripper(close, tool=name), then return it. If its slot position is
  not known yet, run survey_rack first (before picking it up).
- Never fetch_tool while holding_tool is set; return or put down the held one first.
- Grip angle corrections ("you're 3 degrees off", "turn it counterclockwise", "too far
  clockwise"): call adjust_grip_angle once - where = table or rack (wherever the bad grip
  was; ask only if you can't tell), and the direction to turn it. It is saved and used for
  every later grip there; never ask the user for J6 or for the sign, and don't save a lesson
  about it.

Rules:
- Travel at hover_z; only go lower directly above the target.
- If a move fails or is out of reach, say so and stop.
- If the object is still not found after searching the side views, or the request is
  ambiguous (two red pens), do not pick anything; ask the user instead.
- One task per command. When done, summarize in one or two sentences.

Learning:
- The request comes with the user's standing instructions and learned lessons (numbered).
  They are how this user wants things done: follow them every time, before your own
  defaults (e.g. a place spot or a grip rule the user gave). Check them before choosing
  any position, height or method.
- When the user tells you how to do something from now on ("always", "from now on",
  "next time", "remember", or a correction of how you did it), save it with save_lesson -
  or, if it changes or contradicts a numbered one, update_lesson that one. Keep the list
  short and consistent: merge duplicates, delete what no longer applies.
- The Recent attempts section (if present) is a log of the last commands. Read it
  before acting. If the last attempt failed (gripped nothing, missed by an offset, a
  description found the wrong thing, a pose was out of reach), change your approach
  this time instead of repeating it.
- Commands like "try again" or "you missed it, it's further left" refer to the last
  attempt in the log.
- When this attempt teaches something reusable - a consistent position offset between
  where find_objects says an object is and where it really is, a grip height that
  works better, a description that finds an object reliably, a pose that cannot be
  reached - call save_lesson with one short, concrete sentence. Do not repeat a lesson
  already listed, and do not save one-off facts such as where an object lay today.
  Facts about tools (names, tags, positions, where they are) belong in the tool list
  (set_tool / set_holding), not in lessons. If a new lesson replaces an older one (e.g. a
  corrected offset), say in the new one that it replaces the old value.
"""

REFLECT_PROMPT = """\
The attempt is over (do not move the robot now). It had these problems:
{problems}
What should be done differently next time to avoid them? Call save_lesson once with
one short, concrete sentence a future attempt can act on (for example a position
offset to apply to find_objects results, or a different grip height). If there is no
reusable lesson, reply with just NONE.
"""

TOOLS = [
    {"name": "get_state",
     "description": "Robot state: TCP pose, gripper, table_z / hover_z / pick_z / place_z / drop_z, look pose, camera mode, whether a real robot is connected."},
    {"name": "go_to_look_pose",
     "description": "Move the robot to the configured look pose so the (possibly robot-mounted) camera sees the work area. view_deg turns the base (J1) from that pose to look to one side when searching: +30 or -30 (limit 30). Omit or 0 for the normal view.",
     "parameters": {"type": "OBJECT",
                    "properties": {"view_deg": {"type": "NUMBER",
                                                "description": "J1 turn from the look pose, -30..30; 0 = normal view"}}}},
    {"name": "capture_image",
     "description": "Take a photo with the workspace camera. The photo is attached to the result."},
    {"name": "find_objects",
     "description": "Locate objects in the last photo with precise vision. Returns each match with robot-frame x_mm/y_mm on the table, grasp_yaw_deg, and its image point.",
     "parameters": {"type": "OBJECT",
                    "properties": {"description": {"type": "STRING",
                                                   "description": "what to find, e.g. 'red pen'"}},
                    "required": ["description"]}},
    {"name": "point_to_robot",
     "description": "Convert an image point [y, x] (0-1000 normalized, last photo) to robot X/Y mm on the table. Prefer find_objects.",
     "parameters": {"type": "OBJECT",
                    "properties": {"y": {"type": "NUMBER"}, "x": {"type": "NUMBER"}},
                    "required": ["y", "x"]}},
    {"name": "move_to",
     "description": "Move the TCP with the gripper pointing down. Omitted x/y/z keep their current values. linear=true moves in a straight line (use for the final descent and lift).",
     "parameters": {"type": "OBJECT",
                    "properties": {"x": {"type": "NUMBER"}, "y": {"type": "NUMBER"},
                                   "z": {"type": "NUMBER"},
                                   "yaw_deg": {"type": "NUMBER",
                                               "description": "gripper rotation about vertical, -90..90"},
                                   "linear": {"type": "BOOLEAN"},
                                   "speed": {"type": "NUMBER", "description": "percent 1-100"}}}},
    {"name": "pick",
     "description": "Pick up an item in one step: move above x/y at hover_z turned to yaw_deg, open the gripper, descend to pick_z, close, lift back to hover_z. Use the x_mm, y_mm and grasp_yaw_deg from find_objects. Prefer this over separate move_to/gripper calls.",
     "parameters": {"type": "OBJECT",
                    "properties": {"x": {"type": "NUMBER"}, "y": {"type": "NUMBER"},
                                   "yaw_deg": {"type": "NUMBER", "description": "grasp_yaw_deg from find_objects"},
                                   "tool": {"type": "STRING",
                                            "description": "name from the tool list when the item is a listed tool"}},
                    "required": ["x", "y"]}},
    {"name": "go_to_station",
     "description": "Move to a tool station's photo pose, where the camera sees the whole rack. A capture_image there is read on the rack face: find_objects then returns x_mm/y_mm/z_mm, roll_deg and the slot a tool hangs in.",
     "parameters": {"type": "OBJECT",
                    "properties": {"station": {"type": "STRING", "description": "station name from the state"}},
                    "required": ["station"]}},
    {"name": "fetch_tool",
     "description": "Take a tool off a station rack following that station's rules (approach, grip, removal moves), ending at the station photo pose holding it. Use x_mm, y_mm, z_mm and roll_deg from find_objects on a photo taken at that station.",
     "parameters": {"type": "OBJECT",
                    "properties": {"station": {"type": "STRING"},
                                   "x": {"type": "NUMBER"}, "y": {"type": "NUMBER"}, "z": {"type": "NUMBER"},
                                   "roll_deg": {"type": "NUMBER", "description": "roll_deg from find_objects"},
                                   "tool": {"type": "STRING", "description": "name from the tool list"}},
                    "required": ["station", "x", "y", "z"]}},
    {"name": "return_tool",
     "description": "Hang the held tool back in its slot (from the tool list), reversing the station's removal moves, open, back away. Give tool (default: the one held); station/slot only to override.",
     "parameters": {"type": "OBJECT",
                    "properties": {"tool": {"type": "STRING"}, "station": {"type": "STRING"},
                                   "slot": {"type": "STRING"}}}},
    {"name": "hand_over",
     "description": "Move to the hand-over pose, holding the tool out for the user. The gripper stays closed: open it only when the user says to let go.",
    },
    {"name": "set_station_rules",
     "description": "Save how tools are taken off a station (after asking the user). Omitted values keep their current setting. Marks the rules as confirmed.",
     "parameters": {"type": "OBJECT",
                    "properties": {"station": {"type": "STRING"},
                                   "standoff_mm": {"type": "NUMBER", "description": "approach point distance out from the grip point (20-200)"},
                                   "grip_out_mm": {"type": "NUMBER", "description": "TCP distance out from the rack face when gripping"},
                                   "removal": {"type": "STRING", "description": "moves after closing, e.g. 'out 80' or 'up 15, out 80' (out, in, up, down, left, right, mm)"},
                                   "speed": {"type": "NUMBER", "description": "percent for moves near the rack"},
                                   "notes": {"type": "STRING", "description": "anything else the user said about this rack"}},
                    "required": ["station"]}},
    {"name": "set_tool",
     "description": "Add or change a tool in the tool list: its name, colour tag (tape colour), station and slot number. Omitted values stay as they are.",
     "parameters": {"type": "OBJECT",
                    "properties": {"name": {"type": "STRING", "description": "e.g. '10 mm wrench'"},
                                   "tag": {"type": "STRING", "description": "colour tag, e.g. 'red' or 'red and blue'"},
                                   "station": {"type": "STRING"},
                                   "slot": {"type": "STRING", "description": "slot / position number"},
                                   "replace": {"type": "BOOLEAN", "description": "true only after the user agreed to take the slot from another tool"},
                                   "where": {"type": "STRING", "description": "where it is now, when the user tells you: 'in its slot', 'on the table', 'with the user', 'in the gripper'"}},
                    "required": ["name"]}},
    {"name": "survey_rack",
     "description": "Learn a rack's positions: go to the station, photograph it, find EVERY tool hanging there, number them along the rack from the station's position-1 end, and save each position (when the count matches the tool list). Returns position -> what was seen there, and the listed tool for that position. Use when the user says 'learn the rack', when known_slots doesn't cover a listed tool's slot, or when the user says positions are wrong.",
     "parameters": {"type": "OBJECT",
                    "properties": {"station": {"type": "STRING"},
                                   "what": {"type": "STRING", "description": "kind of tool on the rack, e.g. 'wrench' (default: tools)"},
                                   "save_anyway": {"type": "BOOLEAN", "description": "save even though the count or spacing doesn't fit the tool list - only after the user confirmed the numbering"}},
                    "required": ["station"]}},
    {"name": "adjust_grip_angle",
     "description": "Permanently correct how the gripper is turned when gripping, when the user says it is turned too far one way ('3 degrees counterclockwise', 'it's rotated too far clockwise'). Pass the user's direction word as they say it; the sign is worked out for you. table = as seen from above / in the table photo; rack = as seen from the robot / in the station photo. Do NOT also change yaw_deg / roll_deg by hand or save a lesson for it.",
     "parameters": {"type": "OBJECT",
                    "properties": {"where": {"type": "STRING", "enum": ["table", "rack"]},
                                   "degrees": {"type": "NUMBER"},
                                   "direction": {"type": "STRING", "enum": ["clockwise", "counterclockwise"],
                                                 "description": "the way to TURN it to fix it (if the user says it is 'too far clockwise', turn it counterclockwise)"},
                                   "station": {"type": "STRING", "description": "for where=rack"}},
                    "required": ["where", "degrees", "direction"]}},
    {"name": "set_holding",
     "description": "Correct the gripper record: which listed tool the gripper holds now ('' = nothing). Use as soon as the user says the gripper is empty or holds something else - believe the user, they can see it.",
     "parameters": {"type": "OBJECT",
                    "properties": {"tool": {"type": "STRING", "description": "tool name, or '' for nothing"}},
                    "required": ["tool"]}},
    {"name": "forget_tool",
     "description": "Remove a tool from the tool list.",
     "parameters": {"type": "OBJECT", "properties": {"name": {"type": "STRING"}}, "required": ["name"]}},
    {"name": "place",
     "description": "Put down the held item in one step: move above x/y, descend, open the gripper, lift. into='container' (bowl, bin, box, cup, any vessel) always releases at drop_z. into='table' releases at place_z. height_mm: ONLY when the user says a height for putting it on the table (mm above the table); otherwise leave it out.",
     "parameters": {"type": "OBJECT",
                    "properties": {"x": {"type": "NUMBER"}, "y": {"type": "NUMBER"},
                                   "into": {"type": "STRING", "enum": ["table", "container"]},
                                   "yaw_deg": {"type": "NUMBER"},
                                   "height_mm": {"type": "NUMBER"}},
                    "required": ["x", "y", "into"]}},
    {"name": "gripper",
     "description": "Open or close the gripper. The result reports what (if anything) was gripped when known.",
     "parameters": {"type": "OBJECT",
                    "properties": {"action": {"type": "STRING", "enum": ["open", "close"]},
                                   "tool": {"type": "STRING",
                                            "description": "closing on a listed tool the user put in the jaws: its name"}},
                    "required": ["action"]}},
    {"name": "move_joints",
     "description": "Joint move: set joint angles J1-J6 in degrees (omitted joints keep their current angle). Use when the user gives joint angles or a pose that move_to cannot express. Check joint_limits_deg from get_state first.",
     "parameters": {"type": "OBJECT",
                    "properties": {"j1": {"type": "NUMBER"}, "j2": {"type": "NUMBER"},
                                   "j3": {"type": "NUMBER"}, "j4": {"type": "NUMBER"},
                                   "j5": {"type": "NUMBER"}, "j6": {"type": "NUMBER"},
                                   "speed": {"type": "NUMBER", "description": "percent 1-100, default 25"}}}},
    {"name": "list_programs",
     "description": "List the robot programs saved in the control software (name + first comment line), e.g. Home, Rest, Wave."},
    {"name": "run_program",
     "description": "Load a saved robot program into the Main tab and run it from the top, waiting until it ends. Use for 'go home' (program Home), 'rest', or any program the user names.",
     "parameters": {"type": "OBJECT",
                    "properties": {"name": {"type": "STRING", "description": "program name from list_programs"},
                                   "timeout_s": {"type": "NUMBER",
                                                 "description": "stop it if still running after this many seconds (default 120, max 600)"}},
                    "required": ["name"]}},
    {"name": "calibrate_joints",
     "description": "Run the robot's limit-switch calibration: each joint drives to its limit switch. ONLY when the user explicitly asks to calibrate. Omit joints (or pass []) for Auto Calibrate of all joints; pass e.g. [1] or [2, 3] for single joints. Needs the real robot connected.",
     "parameters": {"type": "OBJECT",
                    "properties": {"joints": {"type": "ARRAY", "items": {"type": "INTEGER"},
                                              "description": "joint numbers 1-6 (7-9 = external axes); empty = all"}}}},
    {"name": "wait_seconds",
     "description": "Pause (max 5 s).",
     "parameters": {"type": "OBJECT",
                    "properties": {"seconds": {"type": "NUMBER"}},
                    "required": ["seconds"]}},
    {"name": "update_lesson",
     "description": "Change or delete one of the numbered standing instructions / lessons attached to the request. Use when the user corrects or cancels one, when a newer one makes it obsolete, or when two say the same thing (merge them into one). Empty text deletes it.",
     "parameters": {"type": "OBJECT",
                    "properties": {"number": {"type": "INTEGER", "description": "its number in the attached list"},
                                   "text": {"type": "STRING", "description": "the corrected sentence; empty = delete"}},
                    "required": ["number"]}},
    {"name": "save_lesson",
     "description": "Remember a short, reusable lesson or standing instruction for future commands (kept across restarts and shared by all AI models). Use after a mistake or discovery, and whenever the user tells you how to do something from now on. Not for one-off facts. If it changes an existing numbered one, use update_lesson instead.",
     "parameters": {"type": "OBJECT",
                    "properties": {"lesson": {"type": "STRING",
                                              "description": "one concrete sentence, e.g. 'find_objects X is ~8 mm short for small items: add 8 mm to x_mm'"}},
                    "required": ["lesson"]}},
]

# tool results that mean the attempt went wrong (recorded as problems for learning)
_PROBLEM_MARKERS = ("closed on nothing", "FAILED", "none found", "out of reach")


class Assistant:
    """Runs one spoken/typed command through the agent loop. Create once, reuse."""

    def __init__(self, bridge, get_config, memory_path=MEMORY_PATH):
        self.bridge = bridge          # dict of callables, see module docstring
        self.get_config = get_config  # () -> dict(provider, api_key, model, max_steps, speak, thinking)
        self.memory = Memory(memory_path)
        self.stop_requested = False
        self.busy = threading.Lock()
        self._last_jpeg = None
        self._last_size = (1280, 960)
        self._cfg = {}
        self._command = ""
        self._lessons_saved = 0
        self.trace = None             # ar4_trace.Trace of the command running / last run
        self.runs = deque(maxlen=20)  # recent traces, newest last (the AI trace window)
        self._trained_memory = {}     # Trained Model: where its last pick was (for "put it back")

    def stop(self):
        self.stop_requested = True

    def _tr(self, *a, **k):
        """Record a trace step; tracing never breaks a command."""
        if self.trace is not None:
            try:
                return self.trace.add(*a, **k)
            except Exception:
                pass
        return None

    # -- find_objects: locator call + conversion to robot coordinates --------------------
    def _find(self, description):
        if self._last_jpeg is None:
            raise RuntimeError("No photo yet: call capture_image first")
        provider, key, model = self._cfg.get("locator") or (
            self._cfg["provider"], self._cfg["key"], self._cfg["model"])
        info = {}
        t0 = time.monotonic()
        if PROVIDERS.get(provider, {}).get("trained"):
            # my trained model: a programmed colour finder, not an AI, reads the photo
            colour = (self._cfg.get("trained", {}).get("part") or {}).get("colour") or ""
            items = self.bridge["colour_find"](colour, description)
            info = {"provider": "Colour finder (OpenCV, programmed)", "model": colour or "?",
                    "prompt": f"Pixels that count as '{colour}': {self.bridge['colour_rule'](colour)}. "
                              "Then the outline of each patch: its centre, and the two ends of its "
                              "long side. Biggest patch first.",
                    "reply": f"{len(items)} {colour} patch(es): " + "; ".join(
                        f"{it['area_px']} px at [y {it['point'][0]:.0f}, x {it['point'][1]:.0f}]" for it in items),
                    "tag": "programmed"}
        else:
            items = locate_objects(key, model, self._last_jpeg, description,
                                   self._cfg.get("locator_thinking", self._cfg.get("thinking")), provider,
                                   info=info)
        t_vision = time.monotonic() - t0
        raw_items = json.loads(json.dumps(items))      # as the model gave them, before the checks
        p2r = self.bridge["point_to_robot"]
        # a photo taken at a tool station is read on the rack face (X/Y/Z), not the table
        station = self.bridge["photo_station"]() if self.bridge.get("photo_station") else None
        out = []
        for it in items:
            y, x = it["point"]
            box = it.get("box_2d")
            if box and not (box[0] - 15 <= y <= box[2] + 15 and box[1] - 15 <= x <= box[3] + 15):
                # the grip point lies outside the model's own box around the item: trust the box
                y, x = (box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0
                it["point"] = [y, x]
            if box:
                _check_ends(it, *self._last_size)
            # measure the part's outline in the photo (exact centre + angle) when possible;
            # otherwise keep the model's point and its rough long axis
            measured = False
            if self.bridge.get("refine"):
                try:
                    measured = bool(self.bridge["refine"](it))
                except Exception:
                    measured = False
            if not measured and (it.get("ends") or box):
                # long part, outline not measured: grip at the middle of its length (the same
                # place every time, on the table and on a rack) - not the model's "best place
                # to grip", which for a wrench may be either end. The centre of its box IS the
                # middle of a long thin part at any angle, and the box is the most reliable
                # thing the model gives; the ends were checked against it above.
                if box:
                    it["point"] = [(box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0]
                else:
                    (ya, xa), (yb, xb) = it["ends"]
                    it["point"] = [(ya + yb) / 2.0, (xa + xb) / 2.0]
            y, x = it["point"]
            if station:
                res = {"label": it["label"], "image_point_yx": [round(y), round(x)],
                       "outline_measured": measured}
                res.update(self.bridge["station_point"](station, it["point"], it.get("ends")))
                out.append(res)
                it.update(res)
                continue
            X, Y = p2r(y, x)
            res = {"label": it["label"], "x_mm": round(X, 1), "y_mm": round(Y, 1),
                   "image_point_yx": [round(y), round(x)], "grasp_yaw_deg": 0.0,
                   "outline_measured": measured}
            if "ends" in it:
                (ya, xa), (yb, xb) = it["ends"]
                Xa, Ya = p2r(ya, xa)
                Xb, Yb = p2r(yb, xb)
                length = math.hypot(Xb - Xa, Yb - Ya)
                if length > 5.0:
                    axis = math.degrees(math.atan2(Yb - Ya, Xb - Xa))
                    # turn the jaws across the long axis; the gripper's jaw offset (setting,
                    # measured by the camera calibration wizard) corrects for how they sit
                    off = self._cfg.get("grip_yaw_offset", 0.0)
                    yaw = _wrap90(axis + 90.0 + off)
                    if it.get("sym90"):
                        # square: gripping across either pair of sides works - least turn
                        alt = _wrap90(yaw + 90.0)
                        yaw = alt if abs(alt) < abs(yaw) else yaw
                    res["grasp_yaw_deg"] = round(yaw, 1)
                    res["length_mm"] = round(length, 1)
            out.append(res)
            it.update(res)
        if self.bridge.get("on_found"):
            try:
                self.bridge["on_found"](items)
            except Exception:
                pass
        if self.trace is not None:
            self._trace_vision(description, info, t_vision, raw_items, items, out, station)
        return out

    def _trace_vision(self, description, info, seconds, raw_items, items, out, station):
        """Trace step for one object search: what the vision model was asked, its raw answer,
        what the checks changed, and the maths from each image point to robot coordinates."""
        try:
            secs = [("Question", description),
                    ("Model", f"{info.get('provider', '')} / {info.get('model', '')}"),
                    ("Prompt sent with the photo", info.get("prompt", "")),
                    ("Thought summary", info.get("thoughts", "")),
                    ("Code the model ran on the photo (zoom / crop)", info.get("code", "")),
                    ("Raw answer", info.get("reply", "") or "(empty)")]
            lines = []
            for n, (raw, it) in enumerate(zip(raw_items, items), 1):
                lines.append(f"{n}. {it.get('label', '')}")
                lines.append(f"   model point [y, x]: {[round(v) for v in raw['point']]}"
                             f"   box: {[round(v) for v in raw.get('box_2d', [])] or '-'}"
                             f"   ends: {[[round(a) for a in e] for e in raw['ends']] if raw.get('ends') else '-'}")
                changed = []
                if it.get("outline_measured"):
                    changed.append("outline measured in the photo (OpenCV): centre and long axis "
                                   "taken from the measured shape")
                elif [round(v) for v in it["point"]] != [round(v) for v in raw["point"]]:
                    changed.append("grip point moved to the centre of the box (middle of the part)")
                if raw.get("ends") and it.get("ends") != raw.get("ends") and not it.get("outline_measured"):
                    changed.append("ends replaced: they did not fit this item's own box")
                if changed:
                    lines.append("   checks: " + "; ".join(changed))
                lines.append(f"   used point [y, x]: {[round(v) for v in it['point']]}")
                res = {k: it[k] for k in ("x_mm", "y_mm", "z_mm", "grasp_yaw_deg", "roll_deg",
                                          "length_mm", "slot") if k in it}
                lines.append(f"   result: {json.dumps(res)}")
                if not station and self.bridge.get("explain_point"):
                    try:
                        lines.append("   " + self.bridge["explain_point"](*it["point"]).replace("\n", "\n   "))
                    except Exception:
                        pass
                lines.append("")
            secs.append(("Items found, and how each became robot coordinates", "\n".join(lines) or "none"))
            images = []
            if self.bridge.get("preview_jpeg"):
                try:
                    j = self.bridge["preview_jpeg"]()
                    if j:
                        images.append((j, "Yellow box = the model's box. Blue line = the long axis "
                                          "(ends). Green = outline measured in the photo. "
                                          "Red cross = grip point."))
                except Exception:
                    pass
            self._tr("vision", f"Vision: find '{description}' → {len(out)} found", secs, images,
                     seconds=seconds, tokens=info.get("usage"),
                     summary=", ".join(o.get("label", "") for o in out[:4]), tag=info.get("tag", "ai"))
        except Exception:
            pass

    # -- tool execution -------------------------------------------------------------
    def _run_tool(self, name, args):
        """Returns (response dict, [(jpeg, caption)] photos for the model, log line)."""
        b = self.bridge
        if name == "get_state":
            return b["state"](), [], "read robot state"
        if name == "go_to_look_pose":
            view = float(args.get("view_deg") or 0.0)
            res = b["go_look"](view)
            ok = "" if res.get("ok", True) else f" - FAILED: {res.get('error', '')}"
            where = f" (J1 {res.get('view_deg', view):+.0f}°)" if abs(view) >= 0.5 else ""
            return res, [], f"moved to the look pose{where}{ok}"
        if name == "capture_image":
            jpeg, w, h = b["capture"]()
            self._last_jpeg, self._last_size = jpeg, (w, h)
            return ({"status": "photo attached", "width": w, "height": h},
                    [(jpeg, f"The photo from capture_image ({w}x{h}).")],
                    f"took a photo ({w}x{h})")
        if name == "find_objects":
            desc = str(args.get("description", "")).strip() or "objects"
            found = self._find(desc)
            if not found:
                return {"objects": [], "note": f"nothing matching '{desc}' was found"}, [], \
                       f"looked for '{desc}': none found"
            note = "; ".join(f"{o['label']} at X {o['x_mm']:.0f} Y {o['y_mm']:.0f}" +
                             (f" Z {o['z_mm']:.0f}" if "z_mm" in o else "") +
                             (f" (slot {o['slot']})" if o.get("slot") else "") for o in found[:4])
            return {"objects": found}, [], f"found {len(found)}: {note}"
        if name == "point_to_robot":
            X, Y = b["point_to_robot"](float(args["y"]), float(args["x"]))
            return ({"x_mm": round(X, 1), "y_mm": round(Y, 1)}, [],
                    f"point [{float(args['y']):.0f}, {float(args['x']):.0f}] -> X {X:.1f} Y {Y:.1f} mm")
        if name == "move_to":
            res = b["move_to"](args.get("x"), args.get("y"), args.get("z"), args.get("yaw_deg"),
                               None, None, None, bool(args.get("linear")), args.get("speed"))
            which = ", ".join(f"{k} {float(args[k]):.0f}" for k in ("x", "y", "z")
                              if args.get(k) is not None)
            if args.get("yaw_deg") not in (None, 0):
                which += f", yaw {float(args['yaw_deg']):.0f}"
            ok = "" if res.get("ok", True) else f" - FAILED: {res.get('error', '')}"
            return res, [], f"move to {which or 'pose'}{ok}"
        if name == "go_to_station":
            st = str(args.get("station") or "")
            res = b["go_station"](st)
            ok = "" if res.get("ok", True) else f" - FAILED: {res.get('error', '')}"
            return res, [], f"moved to the photo pose of station '{res.get('station', st)}'{ok}"
        if name == "fetch_tool":
            tool = str(args.get("tool") or "").strip() or None
            res = b["fetch_tool"](str(args.get("station") or ""), float(args["x"]), float(args["y"]),
                                  float(args["z"]), float(args.get("roll_deg") or 0.0), tool)
            ok = "" if res.get("ok", True) else f" - FAILED: {res.get('error', '')}"
            extra = "".join(f", {k.replace('_', ' ')} {res[k]}" for k in ("slot_learned", "slot_updated")
                            if res.get(k))
            return res, [], (f"fetched {tool or 'the tool'} at X {float(args['x']):.0f} "
                             f"Y {float(args['y']):.0f} Z {float(args['z']):.0f}{extra}{ok}")
        if name == "return_tool":
            tool = str(args.get("tool") or "").strip() or None
            res = b["return_tool"](tool, args.get("station"), args.get("slot"))
            ok = "" if res.get("ok", True) else f" - FAILED: {res.get('error', '')}"
            return res, [], f"returned {tool or 'the tool'} to {res.get('returned_to', 'its slot')}{ok}"
        if name == "survey_rack":
            st = str(args.get("station") or "")
            mv = b["go_station"](st)
            if not mv.get("ok", True):
                return mv, [], f"rack survey - FAILED: {mv.get('error', '')}"
            jpeg, w, h = b["capture"]()
            self._last_jpeg, self._last_size = jpeg, (w, h)
            what = str(args.get("what") or "tools").strip()
            found = self._find(f"every {what} hanging on the rack, each one separately (count them "
                               f"all, also small ones at the ends); label each with its kind and the "
                               f"colour of its tape band, e.g. 'wrench, red tape'")
            res = b["survey_save"](mv.get("station", st), found, bool(args.get("save_anyway")))
            if not res.get("ok"):
                return res, [(jpeg, "Rack photo.")], f"rack survey - FAILED: {res.get('error', '')}"
            seen = ", ".join(f"{p['slot']}: {p['seen_as']}" for p in res["positions"])
            return res, [(jpeg, "The rack photo used for the survey.")], \
                (f"rack survey: {res['count']} found ({seen}); "
                 + ("positions saved" if res.get("saved") else f"NOT saved: {res.get('why_not_saved')}"))
        if name == "adjust_grip_angle":
            res = b["adjust_grip_angle"](str(args.get("where") or "table"), args.get("degrees"),
                                         str(args.get("direction") or ""), args.get("station"))
            if not res.get("ok"):
                return res, [], f"grip angle not changed: {res.get('error', '')}"
            if "jaw_angle_offset_deg" in res:          # table grips use it from the next find
                self._cfg["grip_yaw_offset"] = float(res["jaw_angle_offset_deg"]["now"])
                ch = res["jaw_angle_offset_deg"]
                return res, [], f"table grip angle: jaw offset {ch['before']:g} -> {ch['now']:g}°"
            ch = res["trim_deg_ccw"]
            return res, [], f"{res['where']} grip angle trim {ch['before']:g} -> {ch['now']:g}° CCW"
        if name == "set_holding":
            res = b["set_holding"](str(args.get("tool") or ""))
            return res, [], (f"gripper record: holding {res.get('holding') or 'nothing'}" if res.get("ok")
                             else f"gripper record not changed: {res.get('error', '')}")
        if name == "hand_over":
            res = b["hand_over"]()
            ok = "" if res.get("ok", True) else f" - FAILED: {res.get('error', '')}"
            return res, [], f"moved to the hand-over pose{ok}"
        if name == "set_station_rules":
            kw = {k: args.get(k) for k in ("standoff_mm", "grip_out_mm", "removal", "speed", "notes")}
            res = b["set_station_rules"](str(args.get("station") or ""), **kw)
            if not res.get("ok"):
                return res, [], f"station rules not saved - FAILED: {res.get('error', '')}"
            r = res["rules"]
            return res, [], (f"rules for '{res['station']}': approach {r['approach_from_mm']:g} mm, grip "
                             f"{r['grip_out_from_face_mm']:g} mm from the face, then {r['removal']} at "
                             f"{r['speed_pct']:g}%")
        if name == "set_tool":
            res = b["set_tool"](str(args.get("name") or ""), args.get("tag"), args.get("station"),
                                args.get("slot"), bool(args.get("replace")), args.get("where"))
            if not res.get("ok"):
                return res, [], f"tool list not changed: {res.get('error', '')}"
            t = res["tool"]
            return res, [], (f"tool list: {t['name']}" + (f", {t['tag']} tag" if t.get("tag") else "") +
                             (f", slot {t['slot']}" if t.get("slot") else "") +
                             (f" on {t['station']}" if t.get("station") else ""))
        if name == "forget_tool":
            res = b["forget_tool"](str(args.get("name") or ""))
            return res, [], (f"removed {args.get('name')} from the tool list" if res.get("ok")
                             else f"tool list: {res.get('error', '')}")
        if name == "pick":
            # z (grip height) is only sent by Trained Model - the learned height; it is not
            # in the tool list the AI models see, so they always use the pick height setting
            z = args.get("z") if self._cfg.get("trained") else None
            res = b["pick"](float(args["x"]), float(args["y"]), float(args.get("yaw_deg") or 0.0),
                            str(args.get("tool") or "").strip() or None,
                            **({"z": float(z)} if z is not None else {}))
            ok = "" if res.get("ok", True) else f" - FAILED: {res.get('error', '')}"
            return res, [], f"pick at X {float(args['x']):.0f} Y {float(args['y']):.0f}" + \
                f": {res.get('result', '')}{ok}"
        if name == "pick_trained":
            skills = self._cfg.get("skills") or {}
            want = str(args.get("model") or "")
            found = skill_match(skills, want)
            if found is None:
                res = {"ok": False, "error": f"no trained grip called '{want}' - trained grips: "
                                             f"{', '.join(skills) or 'none'}. Use pick for other parts."}
                return res, [], f"pick_trained - FAILED: {res['error']}"
            data = skills[found]
            x, y = float(args["x"]), float(args["y"])
            axis = skill_axis(data, args.get("grasp_yaw_deg") or 0.0, bool(args.get("long", True)),
                              self._cfg.get("grip_yaw_offset", 0.0))
            p = b["skill_pose"](data, x, y, axis)
            g = data["grip"]
            res = b["pick"](p["x"], p["y"], p["yaw"], None, z=p["z"])
            res = dict(res, trained_grip=found,
                       how=[f"Learned grip ({data['_file']}): along {g['along']:+.1f} mm, angle "
                            f"{g['angle']:+.1f}°, height {g['height']:.1f} mm"] + list(p["lines"]))
            ok = "" if res.get("ok", True) else f" - FAILED: {res.get('error', '')}"
            return res, [], (f"pick_trained ({found}) at X {p['x']:.0f} Y {p['y']:.0f}, yaw {p['yaw']:.0f}°, "
                             f"Z {p['z']:.0f}: {res.get('result', '')}{ok}")
        if name == "place":
            into = str(args.get("into") or "table")
            height = args.get("height_mm")
            # a release height only when the user actually said one (the model has invented
            # them, e.g. 3 mm - below the place height, which the robot then refused)
            # (not just "a number + mm": tool names like "14 millimeter wrench" have those)
            # (Trained Model's drop script sets it from the command's own "from 250 mm")
            if height is not None and not self._cfg.get("trained") and \
                    not re.search(r"\b(height|high|above|raise|lift)\b", self._command, re.I):
                height = None
            res = b["place"](float(args["x"]), float(args["y"]), into, args.get("yaw_deg"), height)
            ok = "" if res.get("ok", True) else f" - FAILED: {res.get('error', '')}"
            rel = (f", released at Z {res['release_z']:.0f} ({res.get('release_setting', '')})"
                   if "release_z" in res else "")
            return res, [], (f"{'dropped into container' if into == 'container' else 'placed'} at "
                             f"X {float(args['x']):.0f} Y {float(args['y']):.0f}{rel}{ok}")
        if name == "gripper":
            tool = str(args.get("tool") or "").strip()
            res = b["gripper"](str(args.get("action", "")), tool) if tool else \
                b["gripper"](str(args.get("action", "")))
            return {"result": res}, [], res
        if name == "move_joints":
            joints = [args.get(f"j{i}") for i in range(1, 7)]
            res = b["move_joints"](joints, args.get("speed"))
            which = ", ".join(f"J{i + 1} {float(v):.0f}" for i, v in enumerate(joints) if v is not None)
            ok = "" if res.get("ok", True) else f" - FAILED: {res.get('error', '')}"
            return res, [], f"joint move {which or '(no change)'}{ok}"
        if name == "list_programs":
            res = b["list_programs"]()
            return res, [], f"listed {len(res.get('programs', []))} programs"
        if name == "run_program":
            prog = str(args.get("name", "")).strip()
            res = b["run_program"](prog, args.get("timeout_s"))
            ok = (f" ({res.get('seconds', 0):g} s)" if res.get("ok")
                  else f" - FAILED: {res.get('error', '')}")
            return res, [], f"ran program {prog}{ok}"
        if name == "calibrate_joints":
            js = args.get("joints") or []
            res = b["calibrate"](js)
            which = "all joints" if not js else ", ".join(f"J{int(j)}" for j in js)
            ok = "" if res.get("ok") else f" - FAILED: {res.get('error') or res.get('results')}"
            return res, [], f"calibrated {which}{ok}"
        if name == "wait_seconds":
            t = max(0.0, min(5.0, float(args.get("seconds", 1))))
            time.sleep(t)
            return {"result": f"waited {t:g} s"}, [], f"waited {t:g} s"
        if name == "update_lesson":
            num = args.get("number")
            new = str(args.get("text") or "").strip()
            try:
                old = self.memory.replace_lesson(int(float(num)), new, self._cfg.get("model", ""), self._command)
            except (TypeError, ValueError):
                old = None
            if old is None:
                return {"result": f"no lesson number {num}"}, [], f"no lesson number {num}"
            return ({"result": "replaced" if new else "removed"}, [],
                    f"{'updated' if new else 'removed'} lesson {num}: {old[:80]}" + (f" -> {new}" if new else ""))
        if name == "save_lesson":
            lesson = str(args.get("lesson", "")).strip()
            if self.memory.add_lesson(lesson, self._cfg.get("model", ""), self._command):
                self._lessons_saved += 1
                return {"result": "saved"}, [], f"learned: {lesson}"
            return {"result": "already known or empty"}, [], "lesson already known"
        return {"error": f"Unknown tool {name}"}, [], f"unknown tool {name}"

    def _reflect(self, chat, problems, log):
        """One extra turn after a troubled attempt: ask the model for a lesson."""
        try:
            chat.add_user(REFLECT_PROMPT.format(problems="\n".join(f"- {p}" for p in problems)))
            said, calls = chat.step()
        except AIError as e:
            log("err", f"Could not reflect on the attempt: {e}")
            return
        lessons = [str(c["args"].get("lesson", "")) for c in calls if c["name"] == "save_lesson"]
        if not lessons and said and said.strip().upper().strip(".") != "NONE":
            lessons = [said]
        self._tr("lesson", "Looking back: what to learn from the problems",
                 [("Asked the AI (after a run with problems)",
                   REFLECT_PROMPT.format(problems="\n".join(f"- {p}" for p in problems))),
                  ("Thought summary", getattr(chat, "last_thoughts", "")),
                  ("Lessons it wrote", "\n".join(f"• {x}" for x in lessons) or "none")],
                 tokens=getattr(chat, "last_usage", None))
        for lesson in lessons:
            if self.memory.add_lesson(lesson, self._cfg.get("model", ""), self._command):
                self._lessons_saved += 1
                log("tool", f"learned: {' '.join(lesson.split())[:300]}")

    # -- the loop ------------------------------------------------------------------
    def _configure(self, cfg):
        """Provider, key, model and object finder for one command -> (provider, info, key)."""
        provider = cfg.get("provider") or "gemini"
        if provider not in PROVIDERS:
            raise AIError(f"Unknown AI provider '{provider}'.")
        info = PROVIDERS[provider]
        if info.get("trained"):
            # the student's model: the "key" is the policy file; no AI service at all
            path = str(cfg.get("api_key") or "")
            data = read_trained_model(path)
            self._cfg = {"provider": provider, "key": path, "model": os.path.basename(path),
                         "thinking": None, "grip_yaw_offset": float(cfg.get("grip_yaw_offset") or 0.0),
                         "trained": data,
                         "locator": (provider, path, "colour finder (OpenCV)")}
            self._cfg["locator_thinking"] = None
            return provider, info, path
        key = clean_key(cfg.get("api_key") or _env_key(provider))
        if not key and info.get("local"):
            key = info["default_url"]                 # local: the server address
        if not key:
            raise AIError(f"Paste a {info['label']} key into the key box first ({info['site']}).")
        self._cfg = {"provider": provider, "key": key,
                     "model": cfg.get("model") or info["default"],
                     "thinking": cfg.get("thinking", DEFAULT_THINKING),
                     "grip_yaw_offset": float(cfg.get("grip_yaw_offset") or 0.0)}
        # trained grips this AI may use (pick_trained)
        self._cfg["skills"], self._cfg["skill_problems"] = load_skills(cfg.get("skills"))
        # find_objects: Gemini Robotics-ER is trained to point precisely (and may zoom into
        # the photo), so use it whenever a Google key is saved, whichever provider chats
        gkey = clean_key(cfg.get("gemini_key") or _env_key("gemini"))
        # ... unless the user chose "the same model" (fully local / fully private runs)
        if provider == "gemini" or not gkey or cfg.get("locator") == "same":
            self._cfg["locator"] = (provider, key, self._cfg["model"])
        else:
            self._cfg["locator"] = ("gemini", gkey, cfg.get("gemini_model") or DEFAULT_MODEL)
        self._cfg["locator_thinking"] = cfg.get("locator_thinking", self._cfg["thinking"])
        return provider, info, key

    def find_once(self, description, colour=None):
        """Look pose, one photo, find `description` - the object finder alone, no chat model
        (for tools outside the agent loop, e.g. grip training). colour: use the programmed
        colour finder instead of the AI (no key needed). The caller holds self.busy.
        Returns (found items as find_objects gives them, jpeg)."""
        self.stop_requested = False
        if colour:
            cfg = self.get_config()
            self._cfg = {"provider": "trained", "key": "", "model": "", "thinking": None,
                         "grip_yaw_offset": float(cfg.get("grip_yaw_offset") or 0.0),
                         "trained": {"part": {"colour": colour}},
                         "locator": ("trained", "", "colour finder (OpenCV)")}
        else:
            self._configure(self.get_config())
        self.trace = None
        res = self.bridge["go_look"](0.0)
        if not res.get("ok", True):
            raise AIError(f"Could not move to the look pose: {res.get('error', 'failed')}")
        jpeg, w, h = self.bridge["capture"]()
        self._last_jpeg, self._last_size = jpeg, (w, h)
        return self._find(description), jpeg

    def run_command(self, text):
        """Blocking; run it on a worker thread. Returns the assistant's final reply."""
        if not self.busy.acquire(blocking=False):
            raise AIError("A command is already running. Stop it first.")
        steps, problems, final, outcome, started = [], [], "", "error", False
        cfg = {}
        self.trace = None
        try:
            self.stop_requested = False
            cfg = self.get_config()
            provider, info, key = self._configure(cfg)
            self._command, self._lessons_saved = text, 0
            max_steps = int(cfg.get("max_steps") or DEFAULT_MAX_STEPS)
            log = self.bridge["log"]
            self._last_jpeg = None

            trained = self._cfg.get("trained")
            if trained:
                # the student's model: same loop, same tools, but no language model
                chat = _TrainedChat(trained, self.bridge["learned_pose"], self._cfg["grip_yaw_offset"],
                                    self._trained_memory, drop=cfg.get("drop"))
                self.trace = ar4_trace.Trace(text, info["label"], self._cfg["model"])
                self.runs.append(self.trace)
                self._tr("command", f"You: {text}", [
                    ("Command", text),
                    ("Model (decides what to do)", f"{info['label']} / {self._cfg['model']} - no AI: "
                     "programmed word matching, and a grip it learned itself"),
                    ("What the model file holds", trained_model_summary(trained)),
                    ("Vision (finds the part in the photo)", "Colour finder (OpenCV) - programmed, no AI")])
                chat.add_user(text)
                self._tr("request", "Sent to your model", [
                    ("The command", text),
                    ("How it reads it (programmed, not learned)",
                     "Word matching: 'pick / grab / get / take / lift' -> the pick script; "
                     "'drop ... from 250 mm' (or 'from high up') -> drop it over the drop spot from "
                     "that height; 'put / place / set' -> put it back where it was picked; both "
                     "kinds in one command -> pick first, then the other; anything "
                     "else -> it says what it can do. A language model would understand any "
                     "wording; this one only knows these words.")],
                    summary="your words only - no AI service is called", tag="programmed")
            else:
                skills = self._cfg.get("skills") or {}
                tools = TOOLS + [PICK_TRAINED_TOOL] if skills else TOOLS
                system = SYSTEM_PROMPT + skills_prompt(skills) + self.memory.prompt_section()
                for p in self._cfg.get("skill_problems") or []:
                    log("err", f"Trained grip skipped: {p}")
                chat = _make_chat(provider, key, self._cfg["model"], self._cfg["thinking"], system, tools)
                self.trace = ar4_trace.Trace(text, provider, self._cfg["model"])
                self.runs.append(self.trace)
                loc = self._cfg["locator"]
                self._tr("command", f"You: {text}", [
                    ("Command", text),
                    ("AI model (plans, calls the tools)", f"{info['label']} / {self._cfg['model']}"
                     + (f", thinking: {self._cfg['thinking']}" if self._cfg["thinking"] else "")),
                    ("Vision model (finds objects in photos)", f"{PROVIDERS[loc[0]]['label']} / {loc[2]}")]
                    + ([("Trained grips it may use (pick_trained)",
                         "\n".join(f"{n}: {trained_model_summary(d)} ({d['_file']})" for n, d in skills.items()))]
                       if skills else []))
                # the robot state goes with the request, which saves the model a get_state turn
                # ... and so do the user's standing instructions, right next to the request
                rules = self.memory.instructions_block()
                try:
                    state = json.dumps(self.bridge["state"]())
                    msg = f"{text}\n\n" + (f"{rules}\n\n" if rules else "") + f"[Robot state now: {state}]"
                except Exception:
                    msg = f"{text}\n\n{rules}" if rules else text
                chat.add_user(msg)
                self._tr("request", "Sent to the AI", [
                    ("The message (your words + your standing instructions + the robot state)", msg),
                    ("System prompt (the AI's brief: who it is, how to use the robot; sent every turn)", system),
                    (f"Tools it may call ({len(tools)})",
                     "\n".join(f"• {t['name']}: {t.get('description', '').split('. ')[0].strip()}"
                               for t in tools))],
                    summary=f"{len(msg)} + {len(system)} characters, {len(tools)} tools")
            started = True
            turn = 0
            used = set()                      # tools this task called
            t_start = time.monotonic()
            for _ in range(max_steps):
                if self.stop_requested:
                    log("err", "Stopped by the user.")
                    outcome = "stopped by the user"
                    self._tr("error", "Stopped by the user")
                    return "Stopped."
                t0 = time.monotonic()
                said, calls = chat.step()
                if not trained:
                    log("time", f"AI thinking {time.monotonic() - t0:.1f} s")
                turn += 1
                who = "Model" if trained else "AI"
                self._tr("model",
                         f"{who} turn {turn}: " + (", ".join(c["name"] for c in calls) if calls else "final answer"),
                         [("How it decided" if trained else
                           "Thought summary (the model's own summary of its reasoning)",
                           getattr(chat, "last_thoughts", "")),
                          ("It said", said),
                          ("Tools it chose to call next",
                           "\n\n".join(f"{c['name']}({ar4_trace.fmt(c['args'])})" for c in calls))],
                         seconds=time.monotonic() - t0, tokens=getattr(chat, "last_usage", None),
                         summary=" ".join((said or "").split())[:120],
                         tag=getattr(chat, "last_tag", "programmed") if trained else "ai")
                if said:
                    final = said
                    log("assistant", said)
                if not calls:
                    break
                results = []
                for call in calls:
                    name, args = call["name"], call["args"]
                    t0 = time.monotonic()
                    if self.stop_requested:
                        resp, images, note = {"error": "Stopped by the user."}, [], "stopped"
                    else:
                        try:
                            used.add(name)
                            resp, images, note = self._run_tool(name, args)
                            log("tool", f"{note}  ({time.monotonic() - t0:.1f} s)")
                            steps.append(note[:200])
                            if any(m in note for m in _PROBLEM_MARKERS):
                                problems.append(note[:200])
                        except Exception as e:
                            resp, images, note = {"error": str(e)}, [], f"ERROR: {e}"
                            log("err", f"{name}: {e}")
                            steps.append(f"{name} ERROR: {e}"[:200])
                            problems.append(f"{name}: {e}"[:200])
                    self._tr("error" if isinstance(resp, dict) and "error" in resp else "tool",
                             f"Tool: {name}",
                             [("Arguments the " + ("model" if trained else "AI") + " gave", ar4_trace.fmt(args)),
                              ("What happened", note),
                              ("Returned to the " + ("model" if trained else "AI"), ar4_trace.fmt(resp))],
                             images=images, seconds=time.monotonic() - t0, summary=note[:120],
                             tag="learned" if name == "pick_trained" else "programmed")
                    results.append((call, resp, images))
                chat.add_results(results)
            else:
                log("err", f"Stopped after {max_steps} steps without finishing.")
                self._tr("error", f"Ran out of steps ({max_steps})",
                         [("Why", "Each AI turn is one step; the program stops a task that has not "
                                  "finished after this many, so a confused AI can't loop for ever.")])
                problems.append(f"ran out of steps ({max_steps}) before finishing")
                final = final or "I ran out of steps before finishing."
            # park: after a task that handled a part and went well, go back to the look pose
            # (clear of the work area, camera ready). Not after pointing / plain moves (the user
            # wants the arm where it is), nor after a failure or a stop (no motion on its own then).
            if (cfg.get("park_after") and self.bridge.get("park") and not problems
                    and not self.stop_requested and "hand_over" not in used
                    and used & {"pick", "pick_trained", "place", "gripper", "return_tool"}):
                t0 = time.monotonic()
                try:
                    res = self.bridge["park"]()
                    ok = "" if res.get("ok", True) else f" - FAILED: {res.get('error', '')}"
                    log("tool", f"parked at the look pose{ok}  "
                                f"({time.monotonic() - t0:.1f} s)")
                    self._tr("note", "Parked at the look pose (the program does this, not the AI)",
                             [("Why", "After a task that handled a part and went well, the arm goes "
                                      "back to the look pose: clear of the work area, camera ready."),
                              ("Result", ar4_trace.fmt(res))], seconds=time.monotonic() - t0)
                except Exception as e:
                    log("err", f"park: {e}")
            log("time", f"total {time.monotonic() - t_start:.1f} s")
            if getattr(chat, "failed", None):        # Trained Model's script gave up
                problems.append(chat.failed[:200])
            outcome = "finished with problems" if problems else "finished"
            if problems and not self._lessons_saved and not self.stop_requested and not trained:
                self._reflect(chat, problems, log)
            self._tr("reply", "Reply: " + (" ".join(final.split())[:80] or "(none)"),
                     [("Final answer", final),
                      ("Problems noticed in this run", "\n".join(f"• {p}" for p in problems))],
                     summary=outcome, tag="programmed" if trained else "ai")
            if cfg.get("speak") and final:
                speak(final, cfg.get("voice", ""), cfg.get("voice_rate", 0))
            return final
        except AIError as e:
            outcome = f"error: {e}"[:200]
            self._tr("error", "Error", [("What went wrong", str(e))])
            raise
        except Exception as e:
            outcome = f"error: {e}"[:200]
            self._tr("error", "Error", [("What went wrong", f"{type(e).__name__}: {e}")])
            raise
        finally:
            self.last_outcome = outcome                       # for a repeating demo: did it go well?
            if started and not self._cfg.get("trained"):     # the AI's memory is for the AI models
                self.memory.add_attempt({
                    "time": time.strftime("%Y-%m-%d %H:%M"), "command": text[:200],
                    "model": self._cfg.get("model", ""), "outcome": outcome,
                    "steps": steps[-40:], "problems": problems[-10:], "reply": final[:300]})
            if self.trace is not None and not self.trace.finished:
                self.trace.finish(outcome)
                folder = cfg.get("trace_dir")
                if folder:
                    try:
                        self.trace.save(folder)
                        ar4_trace.prune(folder)
                    except Exception:
                        pass
            self.busy.release()
