"""LeRobot π0.5 LIBERO inference for simulation. Gemma terms apply to the model.

Run prepare() explicitly for online provisioning. Rollouts use only local verified files.
The tokenizer source and BOS/padding convention follow Physical Intelligence's OpenPI
https://github.com/Physical-Intelligence/openpi/blob/main/src/openpi/models/tokenizer.py
"""

from __future__ import annotations

import hashlib
import tempfile
import urllib.request
from collections.abc import Mapping
from pathlib import Path
from typing import TYPE_CHECKING, Any

import numpy as np
from huggingface_hub import snapshot_download
from huggingface_hub.constants import HF_HOME

if TYPE_CHECKING:
    import torch
    from lerobot.policies.pi05.configuration_pi05 import PI05Config

POLICY = "lerobot/pi05_libero_finetuned_v044"
REVISION = "7152f13e34c6c115d808aea0e5d08aca74eac14b"
STATS = "a002c0df7f79c5b169c5a899ad151d4ea1bed246c7d82bd93ed1556558d517a9"
FILES = {
    "config.json": "2f6d4b96b032593e1de65b391ee7252a70227bff398ef1b94658fea17818142f",
    "model.safetensors": "877b3ec1130548b69af7f8aeef3ec9d3fc7738040f0b9beb490857ec970997ae",
    "policy_preprocessor.json": "3d669ffc18d0364536735d8203076dcc69d3a6523aa5956ccaada3f9e1e6b748",
    "policy_postprocessor.json": "37d719a6584600988e6c343306d2eaee0575109f235ad500313577f73e47e8a1",
    "policy_preprocessor_step_2_normalizer_processor.safetensors": STATS,
    "policy_postprocessor_step_0_unnormalizer_processor.safetensors": STATS,
}
TOKENIZER_URL = "https://storage.googleapis.com/big_vision/paligemma_tokenizer.model?generation=1711547605575873"
TOKENIZER_SHA = "8986bb4f423f07f8c7f70d0dbe3526fb2316056c17bae71b1ea975e77a168fc6"
TOKENIZER = Path(HF_HOME) / "robolab-pi05" / f"{TOKENIZER_SHA}.model"


def _verify(path: Path, expected: str) -> None:
    with path.open("rb") as source:
        if hashlib.file_digest(source, "sha256").hexdigest() != expected:
            raise ValueError(f"Unexpected digest for {path.name}")


def _assets(*, offline: bool) -> Path:
    if not offline and not TOKENIZER.exists():
        TOKENIZER.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=TOKENIZER.parent) as tmp:
            staged = Path(tmp) / "paligemma_tokenizer.model"
            with urllib.request.urlopen(TOKENIZER_URL, timeout=45) as response:
                staged.write_bytes(response.read(4_264_024))
            _verify(staged, TOKENIZER_SHA)
            staged.replace(TOKENIZER)
    _verify(TOKENIZER, TOKENIZER_SHA)
    root = Path(
        snapshot_download(
            POLICY,
            revision=REVISION,
            allow_patterns=list(FILES),
            local_files_only=offline,
            token=False,
        )
    )
    for name, expected in FILES.items():
        _verify(root / name, expected)
    return root


def prepare() -> None:
    """Cache the approved checkpoint, both normalization files and the Big Vision tokenizer."""
    _assets(offline=False)


class _SentencePiece:
    """Accept LeRobot's prepared task + discretized state and apply OpenPI tokenization."""

    def __init__(self) -> None:
        from sentencepiece import SentencePieceProcessor

        self.codec = SentencePieceProcessor(model_proto=TOKENIZER.read_bytes())

    def __call__(
        self,
        text: list[str],
        *,
        max_length: int,
        truncation: bool,
        padding: str,
        padding_side: str,
        return_tensors: str,
    ) -> dict[str, torch.Tensor]:
        import torch

        if (truncation, padding, padding_side, return_tensors) != (
            True,
            "max_length",
            "right",
            "pt",
        ):
            raise ValueError("Unexpected π0.5 tokenizer settings")
        ids = torch.zeros((len(text), max_length), dtype=torch.long)
        mask = torch.zeros_like(ids, dtype=torch.bool)
        for i, prompt in enumerate(text):
            pieces = self.codec.encode(prompt, add_bos=True)[:max_length]
            ids[i, : len(pieces)] = torch.tensor(pieces, dtype=torch.long)
            mask[i, : len(pieces)] = True
        return {"input_ids": ids, "attention_mask": mask}


def _prepare_inputs(obs: Mapping[str, np.ndarray], text: str) -> dict[str, object]:
    import torch

    if not text.strip() or not text.isprintable() or len(text) > 180:
        raise ValueError("Supply a short printable instruction")
    features: dict[str, object] = {"task": text}
    for source, target, shape in (
        ("observation.state", "observation.state", (8,)),
        ("observation.images.camera1", "observation.images.image", (3, 256, 256)),
        ("observation.images.camera2", "observation.images.image2", (3, 256, 256)),
    ):
        value = np.asarray(obs[source], dtype=np.float32)
        if value.shape != shape or not np.isfinite(value).all():
            raise ValueError(f"Invalid simulated observation {source}")
        if "images" in source and (value.min() < 0 or value.max() > 1):
            raise ValueError("Expected normalized RGB")
        features[target] = torch.from_numpy(value.copy())
    return features


def _processors(root: Path, device: str) -> tuple[PI05Config, Any, Any]:
    from lerobot.policies.factory import make_pre_post_processors
    from lerobot.policies.pi05.configuration_pi05 import PI05Config

    cfg = PI05Config.from_pretrained(root, local_files_only=True)
    cfg.device = device
    cfg.push_to_hub = False
    cfg.compile_model = False
    cfg.gradient_checkpointing = False
    cfg.n_action_steps = Policy.horizon
    pre, post = make_pre_post_processors(
        cfg,
        pretrained_path=root,
        preprocessor_overrides={
            "device_processor": {"device": device},
            "tokenizer_processor": {"tokenizer": _SentencePiece(), "tokenizer_name": None},
        },
    )
    return cfg, pre, post


class Policy:
    """Run the first 10 of 50 predicted actions before the next simulated observation."""

    horizon = 10

    def __init__(self, seed: int, device: str = "cuda") -> None:
        from lerobot.policies.pi05.modeling_pi05 import PI05Policy
        from safetensors.torch import load_file

        root = _assets(offline=True)
        cfg, self.pre, self.post = _processors(root, device)
        self.model = PI05Policy(cfg)
        # LeRobot 0.7.1's PI05Policy.from_pretrained catches even strict load errors.
        # Reuse its key conversion, but never proceed with partly initialized weights.
        state = load_file(str(root / "model.safetensors"))
        self.model.load_state_dict(self.model._convert_openpi_state_dict(state), strict=True)
        self.model.eval()
        self.reset(seed)

    def reset(self, seed: int) -> None:
        import torch

        torch.manual_seed(seed)
        self.model.reset()
        self.pre.reset()
        self.post.reset()

    def chunk(self, obs: Mapping[str, np.ndarray], text: str) -> np.ndarray:
        import torch

        with torch.inference_mode():
            batch = self.pre(_prepare_inputs(obs, text))
            predicted = self.model.predict_action_chunk(batch)
            actions = self.post(predicted[0, : self.horizon]).float().cpu().numpy()
        if actions.shape != (self.horizon, 7) or not np.isfinite(actions).all():
            raise ValueError("Invalid π0.5 output")
        return actions.clip(-1, 1)


def check_cpu() -> None:
    """Verify pinned assets, processor outputs and strict tensor compatibility without inference."""
    import torch
    from lerobot.policies.pi05.modeling_pi05 import PI05Policy
    from safetensors import safe_open

    root = _assets(offline=True)
    cfg, pre, post = _processors(root, "cpu")
    obs = {
        "observation.state": np.array([-0.2, 0, 1.17, 3.14, 0, -0.08, 0.038, -0.038]),
        "observation.images.camera1": np.ones((3, 256, 256)),
        "observation.images.camera2": np.zeros((3, 256, 256)),
    }
    text = "pick up the black bowl on the stove and place it on the plate"
    data = pre(_prepare_inputs(obs, text))
    assert data["observation.images.image"].min() == 1
    assert data["observation.images.image2"].max() == 0
    ids = data["observation.language.tokens"]
    mask = data["observation.language.attention_mask"]
    assert ids.shape == mask.shape == (1, 200)
    codec = _SentencePiece().codec
    assert ids[0, 0].item() == codec.bos_id()
    prompt = codec.decode(ids[mask].tolist())
    assert prompt == f"Task: {text}, State: -1 98 255 190 159 145 228 29;\nAction: "
    output = post(torch.zeros(Policy.horizon, 7))
    assert output.shape == (Policy.horizon, 7) and torch.isfinite(output).all()

    # Build empty tensors from shape metadata so this check never allocates model storage.
    with torch.device("meta"):
        cfg.device = "meta"
        model = PI05Policy(cfg)
    with safe_open(root / "model.safetensors", framework="pt", device="cpu") as weights:
        shapes = {
            key: torch.empty(weights.get_slice(key).get_shape(), device="meta")
            for key in weights.keys()
        }
    model.load_state_dict(model._convert_openpi_state_dict(shapes), strict=True)
    print(f"Verified π0.5 processors and {len(model.state_dict())} state entries at {REVISION}")


if __name__ == "__main__":
    check_cpu()
