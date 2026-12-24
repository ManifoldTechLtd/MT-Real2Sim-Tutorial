"""Local HuggingFace SAM3 service with the Fast-RUA SAM3 wire contract."""

from __future__ import annotations

import argparse
import base64
import binascii
import hashlib
import io
import math
import os
from pathlib import Path
import subprocess
import threading
import time
from collections import OrderedDict
from typing import Any

import numpy as np
import torch
import uvicorn
from fastapi import FastAPI, Request
from fastapi.responses import JSONResponse
from PIL import Image
from transformers import Sam3Model, Sam3Processor

MAX_SIDE = 4096
MAX_POINTS = 64
MAX_TEXT = 300
MB = 2**20


def image_id(rgb: np.ndarray) -> str:
    h, w = rgb.shape[:2]
    digest = hashlib.sha256(b"%dx%d:" % (h, w))
    digest.update(memoryview(np.ascontiguousarray(rgb)).cast("B"))
    return digest.hexdigest()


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


class HttpError(Exception):
    def __init__(self, status: int, message: str):
        super().__init__(message)
        self.status = status
        self.message = message


def bad(message: str) -> HttpError:
    return HttpError(400, message)


def number(value: Any, what: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise bad(f"{what} must be a finite number, got {value!r}")
    return float(value)


def decode_picture(body: dict) -> np.ndarray:
    keys = [k for k in ("png_b64", "jpeg_b64", "rgb_b64") if k in body]
    if len(keys) != 1:
        raise bad("give the picture as exactly one of png_b64, jpeg_b64 or rgb_b64 (with shape)")
    data = body[keys[0]]
    if not isinstance(data, str) or not data:
        raise bad(f"{keys[0]} must be a non-empty base64 string")
    try:
        raw = base64.b64decode(data, validate=True)
    except (binascii.Error, ValueError):
        raise bad(f"{keys[0]} is not valid base64") from None
    if keys[0] == "rgb_b64":
        shape = body.get("shape")
        if not (isinstance(shape, list) and len(shape) in (2, 3) and shape[2:] in ([], [3])):
            raise bad('rgb_b64 needs "shape": [h, w]')
        h, w = int(shape[0]), int(shape[1])
        if not (8 <= w <= MAX_SIDE and 8 <= h <= MAX_SIDE):
            raise bad(f"picture size {w}x{h} is outside 8..{MAX_SIDE} pixels")
        if len(raw) != h * w * 3:
            raise bad(f"rgb_b64 holds {len(raw)} bytes; a {w}x{h} RGB picture has {h*w*3}")
        return np.frombuffer(raw, dtype=np.uint8).reshape(h, w, 3).copy()
    try:
        with Image.open(io.BytesIO(raw)) as im:
            w, h = im.size
            if not (8 <= w <= MAX_SIDE and 8 <= h <= MAX_SIDE):
                raise bad(f"picture size {w}x{h} is outside 8..{MAX_SIDE} pixels")
            return np.ascontiguousarray(np.asarray(im.convert("RGB"), dtype=np.uint8))
    except HttpError:
        raise
    except Exception as exc:
        raise bad(f"cannot decode the picture: {exc}") from None


class Prompt:
    def __init__(self, body: dict):
        self.max_masks = body.get("max_masks", 8)
        if isinstance(self.max_masks, bool) or not isinstance(self.max_masks, int) or not 1 <= self.max_masks <= 64:
            raise bad("max_masks must be an integer from 1 to 64")
        self.min_score = number(body.get("min_score", 0.0), "min_score")
        if not 0.0 <= self.min_score <= 1.0:
            raise bad("min_score must be between 0 and 1")
        self.multimask = body.get("multimask")
        if self.multimask is not None and not isinstance(self.multimask, bool):
            raise bad("multimask must be true, false or left out")
        self.text, self.points, self.labels, self.box = (body.get(k) for k in ("text", "points", "labels", "box"))
        if self.text is not None:
            if self.points is not None or self.labels is not None or self.box is not None:
                raise bad("give either text, or points and/or box - not both")
            if not isinstance(self.text, str) or not self.text.strip():
                raise bad("text must be a non-empty string")
            if len(self.text) > MAX_TEXT:
                raise bad(f"text is longer than {MAX_TEXT} characters")
            self.text = self.text.strip()
            self.kind = "text"
            return
        if self.points is None and self.box is None:
            raise bad("give a prompt: text, points (with labels), or box")
        if self.points is not None:
            if not isinstance(self.points, list) or not self.points or len(self.points) > MAX_POINTS:
                raise bad(f"points must be a list of 1 to {MAX_POINTS} [x, y] pairs")
            parsed = []
            for p in self.points:
                if not isinstance(p, list) or len(p) != 2:
                    raise bad(f"each point must be [x, y], got {p!r}")
                parsed.append([number(p[0], "point x"), number(p[1], "point y")])
            self.points = parsed
            if self.labels is None:
                self.labels = [1] * len(self.points)
            if not isinstance(self.labels, list) or len(self.labels) != len(self.points) or any(v not in (0, 1) for v in self.labels):
                raise bad("labels must be a list of 1 (on the object) or 0 (not on it), one per point")
            self.labels = [int(v) for v in self.labels]
            if self.box is None and 1 not in self.labels:
                raise bad("at least one point must be positive (label 1) when there is no box")
        elif self.labels is not None:
            raise bad("labels were given without points")
        if self.box is not None:
            if not isinstance(self.box, list) or len(self.box) != 4:
                raise bad("box must be [x0, y0, x1, y1]")
            self.box = [number(v, "box coordinate") for v in self.box]
            if self.box[2] <= self.box[0] or self.box[3] <= self.box[1]:
                raise bad("box must have x1 > x0 and y1 > y0")
        self.kind = "points+box" if self.points is not None and self.box is not None else ("points" if self.points is not None else "box")


class Sam3HFEngine:
    def __init__(self, checkpoint: str):
        if not torch.cuda.is_available():
            raise RuntimeError("no CUDA device is visible")
        self.device = torch.device("cuda")
        self.model = Sam3Model.from_pretrained(checkpoint, dtype=torch.bfloat16).to(self.device)
        self.model.eval()
        self.processor = Sam3Processor.from_pretrained(checkpoint)
        self.gpu_name = torch.cuda.get_device_name(0)

    def infer(self, rgb: np.ndarray, prompt: Prompt) -> list[tuple[np.ndarray, float]]:
        h, w = rgb.shape[:2]
        image = Image.fromarray(rgb)
        kwargs: dict[str, Any] = {"images": image, "return_tensors": "pt"}
        positive = None
        if prompt.kind == "text":
            kwargs["text"] = prompt.text
        else:
            if prompt.box is not None:
                box = list(prompt.box)
            else:
                positive = [p for p, lab in zip(prompt.points or [], prompt.labels or []) if lab == 1]
                xs = [p[0] for p in positive]
                ys = [p[1] for p in positive]
                box = [max(0.0, min(xs) - 16.0), max(0.0, min(ys) - 16.0),
                       min(w - 1.0, max(xs) + 16.0), min(h - 1.0, max(ys) + 16.0)]
                if box[2] <= box[0]:
                    box[0], box[2] = max(0.0, box[0] - 1.0), min(w - 1.0, box[2] + 1.0)
                if box[3] <= box[1]:
                    box[1], box[3] = max(0.0, box[1] - 1.0), min(h - 1.0, box[3] + 1.0)
            kwargs["input_boxes"] = [[box]]
            kwargs["input_boxes_labels"] = [[1]]
        inputs = self.processor(**kwargs)
        inputs = {k: (v.to(self.device, dtype=torch.bfloat16) if torch.is_tensor(v) and v.is_floating_point() else v.to(self.device) if torch.is_tensor(v) else v) for k, v in inputs.items()}
        try:
            with torch.inference_mode():
                outputs = self.model(**inputs)
                results = self.processor.post_process_instance_segmentation(
                    outputs, threshold=max(0.0, min(prompt.min_score, 1.0)), mask_threshold=0.5,
                    target_sizes=[(h, w)])[0]
            del inputs, outputs
        finally:
            if torch.cuda.is_available():
                torch.cuda.empty_cache()
        scores = results["scores"].detach().float().cpu().numpy()
        masks = results["masks"].detach().cpu().numpy().astype(bool)
        order = np.argsort(-scores, kind="stable")[:prompt.max_masks]
        found = []
        for i in order:
            mask = masks[i]
            if not mask.any():
                continue
            if positive and not all(mask[int(round(y)), int(round(x))] for x, y in positive):
                # Geometric HF SAM3 cannot consume point labels directly; prefer candidates that cover them.
                covered = [j for j in order if masks[j].any() and all(
                    masks[j][int(round(y)), int(round(x))] for x, y in positive)]
                if covered:
                    i = covered[0]
                    mask = masks[i]
                # If none covers every point, keep the best geometric answer rather than returning nothing.
            found.append((mask, float(scores[i])))
        return found

    def memory(self) -> dict:
        c = torch.cuda
        return {"torch_alloc_mb": round(c.memory_allocated() / MB),
                "torch_reserved_mb": round(c.memory_reserved() / MB),
                "torch_peak_mb": round(c.max_memory_allocated() / MB)}


def mask_json(mask: np.ndarray, score: float) -> dict:
    rows = np.flatnonzero(mask.any(axis=1))
    cols = np.flatnonzero(mask.any(axis=0))
    buf = io.BytesIO()
    Image.fromarray(mask).save(buf, format="PNG")
    return {"score": round(float(score), 4),
            "box": [int(cols[0]), int(rows[0]), int(cols[-1]), int(rows[-1])],
            "area": int(mask.sum()), "png_b64": base64.b64encode(buf.getvalue()).decode("ascii")}


class Service:
    def __init__(self, checkpoint: str, cache_images: int):
        self.engine = Sam3HFEngine(checkpoint)
        self.cache_images = cache_images
        self.images: OrderedDict[str, tuple[np.ndarray, int, int]] = OrderedDict()
        self.lock = threading.Lock()
        self.started = time.time()
        self.counts = {"image": 0, "segment": 0, "health": 0, "errors": 0}
        self.checkpoint = checkpoint

    def put_image(self, key: str, rgb: np.ndarray) -> None:
        h, w = rgb.shape[:2]
        self.images[key] = (rgb, h, w)
        self.images.move_to_end(key)
        while len(self.images) > self.cache_images:
            self.images.popitem(last=False)

    def get_image(self, key: str):
        item = self.images.get(key)
        if item is not None:
            self.images.move_to_end(key)
        return item


service: Service | None = None
app = FastAPI(title="Fast-RUA HF SAM3")


def error_response(exc: Exception) -> JSONResponse:
    if service is not None:
        service.counts["errors"] += 1
    if isinstance(exc, HttpError):
        return JSONResponse({"error": exc.message}, status_code=exc.status)
    if isinstance(exc, torch.cuda.OutOfMemoryError) or "out of memory" in str(exc).lower():
        torch.cuda.empty_cache()
        return JSONResponse({"error": "GPU out of memory; try again"}, status_code=503)
    return JSONResponse({"error": f"{type(exc).__name__}: {exc}"}, status_code=500)


@app.get("/health")
def health():
    if service is None:
        return JSONResponse({"ok": False, "error": "not initialized"}, status_code=503)
    service.counts["health"] += 1
    mem = service.engine.memory()
    return {"ok": True, "model": "sam3-hf", "gpu_name": service.engine.gpu_name,
            "mem_mb": process_gpu_mb(os.getpid()), **mem, "images_cached": len(service.images),
            "cache_capacity": service.cache_images, "requests": service.counts["image"] + service.counts["segment"],
            "counts": dict(service.counts), "checkpoint": service.checkpoint,
            "pid": os.getpid(), "uptime_s": round(time.time() - service.started)}


@app.post("/image")
async def post_image(request: Request):
    t0 = time.perf_counter()
    try:
        body = await request.json()
        rgb = decode_picture(body)
        key = image_id(rgb)
        h, w = rgb.shape[:2]
        assert service is not None
        cached = service.get_image(key) is not None
        if not cached:
            service.put_image(key, rgb.copy())
        service.counts["image"] += 1
        return {"image_id": key, "cached": cached, "h": h, "w": w,
                "ms": round((time.perf_counter() - t0) * 1000, 1)}
    except Exception as exc:
        return error_response(exc)


@app.post("/segment")
async def post_segment(request: Request):
    t0 = time.perf_counter()
    try:
        body = await request.json()
        key = body.get("image_id")
        if not isinstance(key, str) or not key:
            raise bad("image_id must be the string that /image returned")
        assert service is not None
        item = service.get_image(key)
        if item is None:
            raise HttpError(404, "unknown image")
        rgb, h, w = item
        prompt = Prompt(body)
        for x, y in prompt.points or []:
            if not (0 <= x < w and 0 <= y < h):
                raise bad(f"point ({x:g}, {y:g}) is outside the {w}x{h} picture; points are (x=column, y=row)")
        if prompt.box is not None:
            x0, y0, x1, y1 = prompt.box
            if x1 < 0 or y1 < 0 or x0 >= w or y0 >= h:
                raise bad(f"box {prompt.box} does not overlap the {w}x{h} picture")
            prompt.box = [max(0.0, x0), max(0.0, y0), min(w - 1.0, x1), min(h - 1.0, y1)]
        wait0 = time.perf_counter()
        with service.lock:
            wait_ms = (time.perf_counter() - wait0) * 1000
            found = service.engine.infer(rgb, prompt)
        masks = [mask_json(m, s) for m, s in found if m.any()]
        service.counts["segment"] += 1
        return {"masks": masks, "kind": prompt.kind, "h": h, "w": w,
                "ms": round((time.perf_counter() - t0) * 1000, 1), "wait_ms": round(wait_ms, 1)}
    except Exception as exc:
        return error_response(exc)


def _default_sam3_checkpoint() -> str:
    if os.environ.get("SAM3_CHECKPOINT"):
        return os.environ["SAM3_CHECKPOINT"]
    bases = [
        Path(__file__).resolve().parents[2] / "models" / "sam3",
        Path.home() / "models" / "sam3",
    ]
    for base in bases:
        for candidate in (base / "sam3", base):
            if (candidate / "config.json").is_file() and (
                (candidate / "model.safetensors").is_file() or (candidate / "sam3.pt").is_file()
            ):
                return str(candidate)
    return str(bases[-1] / "sam3")


def main() -> None:
    global service
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=18300)
    parser.add_argument("--checkpoint", default=_default_sam3_checkpoint())
    parser.add_argument("--cache-images", type=int, default=64)
    parser.add_argument("--host", default="127.0.0.1")
    args = parser.parse_args()
    os.environ.setdefault("PYTORCH_CUDA_ALLOC_CONF", "expandable_segments:True")
    service = Service(args.checkpoint, args.cache_images)
    uvicorn.run(app, host=args.host, port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
