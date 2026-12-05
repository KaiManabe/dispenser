import asyncio
import hashlib
import itertools
import json
import os
import re
import tempfile
import threading
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Annotated, Literal

import uvicorn
from fastapi import FastAPI, File, HTTPException, UploadFile
from fastapi.responses import FileResponse, Response
from pydantic import BaseModel, Field, field_validator

ROOT = Path(__file__).resolve().parent
OTA_ROOT = ROOT / "ota"
MANIFEST = OTA_ROOT / "version.json"
IMAGES = OTA_ROOT / "images"
WEB_HOST = os.environ.get("WEB_HOST", "0.0.0.0")
WEB_PORT = int(os.environ.get("WEB_PORT", "9000"))
SOCKET_HOST = os.environ.get("SOCKET_HOST", "0.0.0.0")
SOCKET_PORT = int(os.environ.get("SOCKET_PORT", "8000"))
FRAME_LIMIT = 1024
LED_MAX_STEPS = 32  # ファームウェアの Config::Led に揃える。
LED_MAX_PHASE_MS = 86400000
PEER_TIMEOUT = 4
COMMAND_TIMEOUT = 2
OTA_SLOT_SIZE = 0x140000  # Arduino ESP32-C3 default.csv に揃える。
COPY_CHUNK = 64 * 1024
ESP32_C3_CHIP_ID = 5
ESP_APP_DESC_MAGIC = 0xABCD5432
HASH_PATTERN = re.compile("[0-9a-f]{64}")
publish_lock = threading.Lock()

PositiveNumber = Annotated[float, Field(gt=0, allow_inf_nan=False, strict=True)]
Percent = Annotated[float, Field(ge=0, le=100, allow_inf_nan=False, strict=True)]
PhaseMs = Annotated[int, Field(ge=0, le=LED_MAX_PHASE_MS, strict=True)]


class Move(BaseModel, extra="forbid"):
    op: Literal["move"]
    unit: Literal["deg", "ml"]
    speed: Annotated[float, Field(allow_inf_nan=False, strict=True)]
    amount: PositiveNumber | None

    @field_validator("speed")
    @classmethod
    def nonzero_speed(cls, speed: float) -> float:
        if speed == 0:
            raise ValueError("speed must be non-zero")
        return speed


class Led(BaseModel, extra="forbid"):
    op: Literal["led"]
    steps: Annotated[
        list[tuple[Percent, PhaseMs, PhaseMs]],
        Field(min_length=1, max_length=LED_MAX_STEPS),
    ]


class Action(BaseModel, extra="forbid"):
    op: Literal["stop", "ota"]


Command = Annotated[Move | Led | Action, Field(discriminator="op")]


class Dispenser:
    """1 台の TCP 接続と、対応する指令・応答を管理する。"""

    def __init__(self):
        self.writer: asyncio.StreamWriter | None = None
        self.status: dict | None = None
        self._ids = itertools.count(1)
        self._pending: dict[int, asyncio.Future] = {}

    @staticmethod
    async def _send(writer: asyncio.StreamWriter, message: dict):
        line = (json.dumps(message, separators=(",", ":"), allow_nan=False) + "\n").encode()
        writer.write(line)
        await asyncio.wait_for(writer.drain(), COMMAND_TIMEOUT)

    async def _ping(self, writer: asyncio.StreamWriter):
        try:
            while True:
                await self._send(writer, {"op": "ping", "id": 0})
                await asyncio.sleep(1)
        except (OSError, asyncio.TimeoutError):
            writer.close()

    async def serve(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        if self.writer is not None:
            writer.close()
            await writer.wait_closed()
            return
        self.writer = writer
        self.status = None
        ping = asyncio.create_task(self._ping(writer))
        try:
            while line := await asyncio.wait_for(reader.readline(), PEER_TIMEOUT):
                if len(line) > FRAME_LIMIT or not line.endswith(b"\n"):
                    break
                message = json.loads(line)
                if not isinstance(message, dict):
                    break
                kind = message.get("type")
                if kind == "status":
                    self.status = message
                elif kind == "reply" and type(message.get("id")) is int:
                    future = self._pending.get(message["id"])
                    if future is not None and not future.done():
                        future.set_result(message)
                else:
                    break
        except (OSError, asyncio.TimeoutError, ValueError):
            pass
        finally:
            ping.cancel()
            self.writer = None
            self.status = None
            for future in self._pending.values():
                if not future.done():
                    future.set_result(None)
            self._pending.clear()
            writer.close()
            await asyncio.gather(ping, writer.wait_closed(), return_exceptions=True)

    async def command(self, message: dict) -> dict:
        writer = self.writer
        if writer is None or self.status is None:
            raise HTTPException(503, "firmware_disconnected")
        request_id = (next(self._ids) - 1) % (2**31 - 1) + 1
        future = asyncio.get_running_loop().create_future()
        self._pending[request_id] = future
        try:
            await self._send(writer, {"id": request_id, **message})
            reply = await asyncio.wait_for(future, COMMAND_TIMEOUT)
        except OSError as error:
            raise HTTPException(503, "firmware_disconnected") from error
        except asyncio.TimeoutError as error:
            raise HTTPException(504, "firmware_reply_timeout") from error
        finally:
            self._pending.pop(request_id, None)
        if reply is None:
            raise HTTPException(503, "firmware_disconnected")
        if reply.get("ok") is not True:
            raise HTTPException(409, reply.get("error") or "command_rejected")
        return {"ok": True}


dispenser = Dispenser()


@asynccontextmanager
async def lifespan(_app: FastAPI):
    peers = {}
    stopping = False

    async def serve_peer(reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        if stopping:
            writer.transport.abort()
            return
        peers[writer] = asyncio.current_task()
        try:
            await dispenser.serve(reader, writer)
        finally:
            del peers[writer]

    tcp = await asyncio.start_server(serve_peer, SOCKET_HOST, SOCKET_PORT, limit=FRAME_LIMIT)
    try:
        yield
    finally:
        stopping = True
        tcp.close()
        # wait_closed() は接続終了も待つため、先に接続と保留中の書き込みを打ち切る。
        for writer in peers:
            writer.transport.abort()
        await asyncio.gather(*peers.values(), return_exceptions=True)
        await tcp.wait_closed()


app = FastAPI(lifespan=lifespan)


@app.get("/")
def index():
    return FileResponse(ROOT / "index.html")


@app.get("/api/status")
def status(response: Response):
    response.headers["Cache-Control"] = "no-store"
    snapshot = dispenser.status
    return {"connected": snapshot is not None, "firmware": snapshot}


@app.post("/api/command")
async def command(request: Command):
    return await dispenser.command(request.model_dump())


@app.get("/ota/version.json")
def ota_manifest():
    try:
        with publish_lock:
            document = MANIFEST.read_bytes()
    except FileNotFoundError as error:
        raise HTTPException(404, "no_firmware_published") from error
    return Response(document, media_type="application/json", headers={"Cache-Control": "no-store"})


@app.get("/ota/images/{digest}.bin")
def ota_image(digest: str):
    if HASH_PATTERN.fullmatch(digest):
        image = IMAGES / (digest + ".bin")
        if image.is_file():
            return FileResponse(image, media_type="application/octet-stream")
    raise HTTPException(404, "image_not_found")


def validate_image_header(header: bytes):
    app_header_size = 36
    if (
        len(header) < app_header_size
        or header[0] != 0xE9
        or int.from_bytes(header[12:14], "little") != ESP32_C3_CHIP_ID
        or int.from_bytes(header[32:36], "little") != ESP_APP_DESC_MAGIC
    ):
        raise HTTPException(422, "expected_esp32c3_application")


def publish_image(upload: UploadFile) -> dict:
    if upload.size is not None and upload.size > OTA_SLOT_SIZE:
        raise HTTPException(413, "image_too_large")
    header = upload.file.read(36)
    validate_image_header(header)
    upload.file.seek(0)
    IMAGES.mkdir(parents=True, exist_ok=True)
    temporary_image = None
    temporary_manifest = None
    try:
        size = 0
        digest = hashlib.sha256()
        with tempfile.NamedTemporaryFile(dir=IMAGES, delete=False) as output:
            temporary_image = Path(output.name)
            while chunk := upload.file.read(COPY_CHUNK):
                size += len(chunk)
                if size > OTA_SLOT_SIZE:
                    raise HTTPException(413, "image_too_large")
                digest.update(chunk)
                output.write(chunk)
        sha256 = digest.hexdigest()
        image = IMAGES / (sha256 + ".bin")
        manifest = {
            "size": size,
            "sha256": sha256,
            "path": f"/ota/images/{sha256}.bin",
        }
        # 公開済みのバイナリは上書きせず、マニフェストだけを切り替える。
        with publish_lock:
            if not image.exists():
                temporary_image.replace(image)
            with tempfile.NamedTemporaryFile(dir=OTA_ROOT, delete=False) as output:
                temporary_manifest = Path(output.name)
                output.write(json.dumps(manifest, separators=(",", ":")).encode())
            temporary_manifest.replace(MANIFEST)
        return manifest
    finally:
        if temporary_image is not None:
            temporary_image.unlink(missing_ok=True)
        if temporary_manifest is not None:
            temporary_manifest.unlink(missing_ok=True)


@app.post("/api/firmware")
def upload_firmware(image: Annotated[UploadFile, File()]):
    return publish_image(image)


if __name__ == "__main__":
    uvicorn.run(app, host=WEB_HOST, port=WEB_PORT)
