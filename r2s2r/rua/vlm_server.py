"""OpenAI-compatible local server for Fast-RUA-4B-SFT."""

from __future__ import annotations

import argparse
import base64
import io
import json
import os
from pathlib import Path
import re
import subprocess
import threading
import time
import uuid
from typing import Any, AsyncIterator

import torch
import uvicorn
from fastapi import FastAPI, Request
from fastapi.responses import JSONResponse, StreamingResponse
from PIL import Image
from transformers import AutoProcessor, BitsAndBytesConfig, Qwen3_5ForConditionalGeneration

MODEL_ID = "fast-rua-4b"
MB = 2**20


def process_gpu_mb(pid: int) -> int | None:
    try:
        out = subprocess.run(
            ["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
            capture_output=True, text=True, timeout=5).stdout
        for line in out.splitlines():
            p, mem = [x.strip() for x in line.split(",")[:2]]
            if p == str(pid):
                return int(mem)
    except Exception:
        pass
    return None


def decode_image_url(url: str) -> Image.Image:
    if not isinstance(url, str) or not url.startswith("data:") or "," not in url:
        raise ValueError("image_url must be a data URI")
    data = base64.b64decode(url.split(",", 1)[1])
    return Image.open(io.BytesIO(data)).convert("RGB")


def content_to_parts(content: Any, images: list[Image.Image]) -> Any:
    if not isinstance(content, list):
        return "" if content is None else str(content)
    parts = []
    for part in content:
        if not isinstance(part, dict):
            parts.append({"type": "text", "text": str(part)})
        elif part.get("type") == "text":
            parts.append({"type": "text", "text": str(part.get("text", ""))})
        elif part.get("type") == "image_url":
            image = decode_image_url((part.get("image_url") or {}).get("url", ""))
            images.append(image)
            parts.append({"type": "image"})
        elif part.get("type") == "image":
            # Already in Qwen-style form; harness traffic uses image_url, but accept both.
            images.append(Image.new("RGB", (1, 1)))
            parts.append({"type": "image"})
    return parts or [{"type": "text", "text": ""}]


def normalize_messages(messages: list[dict[str, Any]]) -> tuple[list[dict[str, Any]], list[Image.Image]]:
    images: list[Image.Image] = []
    out: list[dict[str, Any]] = []
    for message in messages:
        role = message.get("role")
        item: dict[str, Any] = {"role": role}
        content = message.get("content")
        if role == "tool":
            if isinstance(content, str):
                item["content"] = content
            else:
                item["content"] = json.dumps(content, ensure_ascii=False) if content is not None else ""
        else:
            item["content"] = content_to_parts(content, images)
        if role == "assistant":
            calls = []
            for call in message.get("tool_calls") or []:
                fn = call.get("function") or {}
                args = fn.get("arguments", {})
                if isinstance(args, str):
                    try:
                        parsed = json.loads(args or "{}")
                    except ValueError:
                        parsed = {"code": args} if fn.get("name") == "python" else {}
                    args = parsed if isinstance(parsed, dict) else {"value": parsed}
                calls.append({"function": {"name": str(fn.get("name", "")), "arguments": args}})
            if calls:
                item["tool_calls"] = calls
            if isinstance(message.get("reasoning_content"), str):
                item["reasoning_content"] = message["reasoning_content"]
        out.append(item)
    return out, images


def strip_think(text: str) -> str:
    return re.sub(r"^\s*<think>.*?</think>\s*", "", text, flags=re.S)


def parse_tool_calls(text: str) -> tuple[str, list[dict[str, Any]]]:
    """Parse Qwen3 XML tool calls without breaking multiline parameter values."""
    calls: list[dict[str, Any]] = []
    spans = []
    outer = re.compile(r"<tool_call>\s*<function=([^>\n]+)>\s*(.*?)\s*</function>\s*</tool_call>", re.S)
    for match in outer.finditer(text):
        spans.append(match.span())
        name = match.group(1).strip()
        inner = match.group(2)
        args: dict[str, Any] = {}
        params = re.compile(r"<parameter=([^>\n]+)>\n?(.*?)\n?</parameter>", re.S)
        for pm in params.finditer(inner):
            key = pm.group(1).strip()
            value = pm.group(2)
            args[key] = value
        calls.append({"id": f"call_{uuid.uuid4().hex[:24]}", "type": "function",
                      "function": {"name": name, "arguments": json.dumps(args, ensure_ascii=False)}})
    if not calls:
        return strip_think(text).strip(), []
    first = spans[0][0]
    plain = strip_think(text[:first]).strip()
    return plain, calls


class VLMService:
    def __init__(self, checkpoint: str, quantize: bool = True):
        if not torch.cuda.is_available():
            raise RuntimeError("no CUDA device is visible")
        kwargs: dict[str, Any] = {"device_map": "cuda", "dtype": torch.bfloat16}
        if quantize:
            kwargs["quantization_config"] = BitsAndBytesConfig(
                load_in_4bit=True, bnb_4bit_quant_type="nf4",
                bnb_4bit_compute_dtype=torch.bfloat16, bnb_4bit_use_double_quant=True)
            kwargs.pop("dtype")
        self.model = Qwen3_5ForConditionalGeneration.from_pretrained(checkpoint, **kwargs)
        self.model.eval()
        self.processor = AutoProcessor.from_pretrained(checkpoint)
        self.lock = threading.Lock()
        self.started = time.time()
        self.busy = False
        self.checkpoint = checkpoint
        self.requests = 0

    def generate(self, body: dict[str, Any]) -> dict[str, Any]:
        messages, images = normalize_messages(body.get("messages") or [])
        tools = body.get("tools") or None
        prompt = self.processor.apply_chat_template(
            messages, tools=tools, tokenize=False, add_generation_prompt=True,
            enable_thinking=False)
        max_new = int(body.get("max_tokens") or body.get("max_new_tokens") or 1024)
        temperature = float(body.get("temperature", 0.0) or 0.0)
        inputs = self.processor(text=[prompt], images=images or None, return_tensors="pt", padding=True)
        inputs = inputs.to(self.model.device)
        prompt_len = int(inputs["input_ids"].shape[-1])
        gen_kwargs = {"max_new_tokens": max_new, "do_sample": temperature > 0.0}
        if temperature > 0.0:
            gen_kwargs["temperature"] = temperature
            if body.get("top_p") is not None:
                gen_kwargs["top_p"] = float(body["top_p"])
        with self.lock:
            self.busy = True
            t0 = time.perf_counter()
            try:
                with torch.inference_mode():
                    output = self.model.generate(**inputs, **gen_kwargs)
                del inputs
            finally:
                self.busy = False
                if torch.cuda.is_available():
                    torch.cuda.empty_cache()
        generated = output[0, prompt_len:]
        completion = int(generated.numel())
        raw = self.processor.batch_decode(generated.unsqueeze(0), skip_special_tokens=True,
                                          clean_up_tokenization_spaces=False)[0]
        text, calls = parse_tool_calls(raw)
        usage = {"prompt_tokens": prompt_len, "completion_tokens": completion,
                 "total_tokens": prompt_len + completion}
        message: dict[str, Any] = {"role": "assistant", "content": text or None}
        if calls:
            message["tool_calls"] = calls
        finish = "tool_calls" if calls else ("length" if completion >= max_new else "stop")
        return {"id": f"chatcmpl-{uuid.uuid4().hex[:24]}", "object": "chat.completion",
                "created": int(time.time()), "model": body.get("model") or MODEL_ID,
                "choices": [{"index": 0, "message": message, "finish_reason": finish}],
                "usage": usage, "first_s": round(time.perf_counter() - t0, 3), "raw_text": raw}

    def memory(self) -> dict:
        c = torch.cuda
        return {"torch_alloc_mb": round(c.memory_allocated() / MB),
                "torch_reserved_mb": round(c.memory_reserved() / MB),
                "torch_peak_mb": round(c.max_memory_allocated() / MB)}


service: VLMService | None = None
app = FastAPI(title="Fast-RUA local VLM")


def err(status: int, message: str) -> JSONResponse:
    return JSONResponse({"error": {"message": message, "type": "server_error" if status >= 500 else "invalid_request_error"}},
                        status_code=status)


@app.get("/health")
def health():
    if service is None:
        return JSONResponse({"ok": False, "error": "not initialized"}, status_code=503)
    return {"ok": True, "model": MODEL_ID, "mem_mb": process_gpu_mb(os.getpid()),
            **service.memory(), "busy": service.busy, "pid": os.getpid(),
            "uptime_s": round(time.time() - service.started), "requests": service.requests}


@app.get("/v1/models")
def models():
    return {"object": "list", "data": [{"id": MODEL_ID, "object": "model", "created": int(time.time()),
                                        "owned_by": "local"}]}


def sse(obj: dict[str, Any] | str) -> str:
    data = obj if isinstance(obj, str) else json.dumps(obj, ensure_ascii=False, separators=(",", ":"))
    return f"data: {data}\n\n"


def stream_response(answer: dict[str, Any], include_usage: bool) -> StreamingResponse:
    async def events() -> AsyncIterator[str]:
        choice = answer["choices"][0]
        message = choice["message"]
        base = {"id": answer["id"], "object": "chat.completion.chunk", "created": answer["created"],
                "model": answer["model"]}
        yield sse({**base, "choices": [{"index": 0, "delta": {"role": "assistant"}, "finish_reason": None}]})
        if message.get("content"):
            yield sse({**base, "choices": [{"index": 0, "delta": {"content": message["content"]}, "finish_reason": None}]})
        for i, call in enumerate(message.get("tool_calls") or []):
            piece = {"index": i, "id": call["id"], "type": "function",
                     "function": {"name": call["function"]["name"], "arguments": call["function"]["arguments"]}}
            yield sse({**base, "choices": [{"index": 0, "delta": {"tool_calls": [piece]}, "finish_reason": None}]})
        yield sse({**base, "choices": [{"index": 0, "delta": {}, "finish_reason": choice["finish_reason"]}]})
        if include_usage:
            yield sse({**base, "choices": [], "usage": answer["usage"]})
        yield sse("[DONE]")
    return StreamingResponse(events(), media_type="text/event-stream",
                             headers={"Cache-Control": "no-cache", "Connection": "keep-alive"})


@app.post("/v1/chat/completions")
async def chat_completions(request: Request):
    if service is None:
        return err(503, "model is not initialized")
    try:
        body = await request.json()
        if not isinstance(body.get("messages"), list):
            return err(400, "messages must be a list")
        service.requests += 1
        answer = service.generate(body)
        answer.pop("raw_text", None)
        if body.get("stream"):
            include_usage = bool((body.get("stream_options") or {}).get("include_usage"))
            return stream_response(answer, include_usage)
        return answer
    except torch.cuda.OutOfMemoryError:
        torch.cuda.empty_cache()
        return err(503, "GPU out of memory; try again")
    except Exception as exc:
        return err(500, f"{type(exc).__name__}: {exc}")


def _default_vlm_checkpoint() -> str:
    if os.environ.get("RUA_VLM_CHECKPOINT"):
        return os.environ["RUA_VLM_CHECKPOINT"]
    name = "Fast-RUA-4B-SFT"
    candidates = [
        Path(__file__).resolve().parents[2] / "models" / name,
        Path.home() / "models" / name,
    ]
    for candidate in candidates:
        if (candidate / "config.json").is_file() and list(candidate.glob("*.safetensors")):
            return str(candidate)
    return str(candidates[-1])


def main() -> None:
    global service
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=18080)
    parser.add_argument("--checkpoint", default=_default_vlm_checkpoint())
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--no-quantize", action="store_true")
    args = parser.parse_args()
    os.environ.setdefault("PYTORCH_CUDA_ALLOC_CONF", "expandable_segments:True")
    service = VLMService(args.checkpoint, quantize=not args.no_quantize)
    uvicorn.run(app, host=args.host, port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
