"""Fetch exact licensed Humanoid-v5 artifacts. Extract only inert numeric tensor data."""

import argparse
import base64
import hashlib
import io
import json
import pickletools
import urllib.request
import zipfile
from pathlib import Path

import numpy as np
from policies import REVISIONS, Actor

TQC = "https://raw.githubusercontent.com/Cloud-Hanh/humanoid-tqc/" + REVISIONS["tqc"] + "/"
PPO = (
    "https://huggingface.co/hwihwalab/neuromotion-humanoid-v5-ppo/resolve/" + REVISIONS["ppo"] + "/"
)
FILES = {
    "tqc": (
        TQC,
        {
            "models/best_model.zip": "297e03b3f28bcc7a1d01062ec3e894f31ceb60a39d42cb183d3af818768e2f57",
            "models/best_vecnormalize.pkl": "d67851fadad816993b60e0735b8db0d70ad83ff1c278f4d16d4fd84069199962",
            "LICENSE": "044d59c4033e05f47dd6aa746ae2f64d7774c8ce0f493b0b60f11cf5b3982824",
        },
    ),
    "ppo": (
        PPO,
        {
            "humanoid_ppo_model.zip": "904fb5fbf69b14cc73aa4c72f4cd778d69a6ebc4b9fd09eaee4504e340125e93",
            "LICENSE": "482332ce9e40f3614c83225a20cb1f5b2a19fb9d1568b1ec88ead4bc61446b8e",
        },
    ),
}


def checked(path: Path, url: str, digest: str) -> bytes:
    if path.exists():
        raw = path.read_bytes()
    else:
        with urllib.request.urlopen(url, timeout=90) as response:
            raw = response.read(60_000_001)
    if hashlib.sha256(raw).hexdigest() != digest:
        raise ValueError(f"Checksum mismatch for {path.name}")
    if not path.exists():
        path.write_bytes(raw)
    return raw


def buffers(blob: bytes, positions: tuple[int, ...]) -> list[bytes]:
    # Offsets are specific to the pinned artifacts, verified before parsing.
    # Inspect byte literals only. Never call pickle.load or execute a model.
    chunks = {
        pos: bytes(value)
        for op, value, pos in pickletools.genops(blob)
        if pos in positions and isinstance(value, (bytes, bytearray))
    }
    return [chunks[i] for i in positions]


def tqc(files: dict[str, bytes]) -> dict[str, np.ndarray]:
    with zipfile.ZipFile(io.BytesIO(files["best_model.zip"])) as archive:
        state = json.loads(archive.read("data"))
    actor = base64.b64decode(state["actor"][":serialized:"], validate=True)
    # Flax Dense_0 and Dense_1 hidden layers and Dense_2 mean head.
    parts = buffers(actor, (17335, 19457, 732251, 734369, 1783034, 1783168))
    b1, w1, b2, w2, b3, w3 = [np.frombuffer(b, "<f4") for b in parts]
    mean, var = [
        np.frombuffer(b, "<f8") for b in buffers(files["best_vecnormalize.pkl"], (8018, 10842))
    ]
    return dict(
        mean=mean,
        var=var,
        w1=w1.reshape(348, 512),
        b1=b1,
        w2=w2.reshape(512, 512),
        b2=b2,
        w3=w3.reshape(512, 17),
        b3=b3,
    )


def ppo(files: dict[str, bytes]) -> dict[str, np.ndarray]:
    with zipfile.ZipFile(io.BytesIO(files["humanoid_ppo_model.zip"])) as archive:
        policy = archive.read("policy.pth")
    with zipfile.ZipFile(io.BytesIO(policy)) as tensors:
        # SB3 policy_net layers 0 and 2, followed by action_net. Skip the critic and log_std.
        w1, b1, w2, b2, w3, b3 = [
            np.frombuffer(tensors.read("archive/data/" + str(i)), "<f4")
            for i in (1, 2, 3, 4, 9, 10)
        ]
    return dict(
        w1=w1.reshape(64, 348).T,
        b1=b1,
        w2=w2.reshape(64, 64).T,
        b2=b2,
        w3=w3.reshape(17, 64).T,
        b3=b3,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    args = parser.parse_args()
    for key, (base, items) in FILES.items():
        folder = args.root / ("humanoid-" + key)
        folder.mkdir(mode=0o700, parents=True, exist_ok=True)
        raw = {
            Path(name).name: checked(folder / Path(name).name, base + name, digest)
            for name, digest in items.items()
        }
        weights = tqc(raw) if key == "tqc" else ppo(raw)
        dest = folder / "actor.npz"
        tmp = folder / "actor.tmp.npz"
        np.savez(tmp, **weights)
        tmp.replace(dest)
        print(key, Actor(key, args.root).digest)
