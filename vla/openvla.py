"""Local OpenVLA-7B adapter for simulated LIBERO Spatial, relative control.

Implements the public OpenVLA inference format with local timm and Transformers
classes. No model-provided Python or pickled weights are loaded. Review upstream
OpenVLA and Llama 2 licensing before using the optional checkpoint.

References:
https://github.com/openvla/openvla/tree/main/prismatic/extern/hf
https://github.com/openvla/openvla/tree/main/experiments/robot/libero
"""

from __future__ import annotations

import io
import json
from collections.abc import Mapping, Sequence
from hashlib import file_digest, sha1
from pathlib import Path
from typing import TYPE_CHECKING, Any, cast

import numpy as np
import torch
from huggingface_hub import snapshot_download
from PIL import Image
from safetensors.torch import load_file
from tokenizers import Tokenizer
from torch import nn
from torch.nn import functional as F

if TYPE_CHECKING:
    from timm.models.vision_transformer import VisionTransformer

POLICY = "openvla/openvla-7b-finetuned-libero-spatial"
REVISION = "962318cec55ac10993ff0f5f43eda9a270b4c873"
# The three small Hub files are identified by Git blob IDs. Weight shards use SHA-256.
BLOBS = {
    "config.json": "a526dfba05192d51edae48b070fbad7c8fd00236",
    "preprocessor_config.json": "c804c0dfcb9655fe2933d2fe20ec3a210068bb82",
    "tokenizer.json": "591f1fc6ff695d967513100f707e66d5bf731414",
}
SHARDS = {
    "model-00001-of-00004.safetensors": "094ba8d798d0e13152230897e893d4d12ca3fe11ddb218f27545b1e6e7536134",
    "model-00002-of-00004.safetensors": "086780bb21b61eee9fb54acc0b938017c599e9d741bcdda18da23c4617fa36d7",
    "model-00003-of-00004.safetensors": "d696e042cf49abd0b5846e73cbd4931d75a5467ae44857bf8e54a90ed6588308",
    "model-00004-of-00004.safetensors": "234f92229d4055749c17e904e4d3f1c9a9af3eb13f96f14eaaa4530c0c376473",
}


def _assets(offline: bool) -> Path:
    root = Path(
        snapshot_download(
            POLICY,
            revision=REVISION,
            allow_patterns=[*BLOBS, *SHARDS],
            local_files_only=offline,
            token=False,
            max_workers=2,
        )
    )
    for name, expected in BLOBS.items():
        data = (root / name).read_bytes()
        if (
            sha1(f"blob {len(data)}\0".encode() + data, usedforsecurity=False).hexdigest()
            != expected
        ):
            raise ValueError(f"Incorrect OpenVLA metadata: {name}")
    for name, expected in SHARDS.items():
        with (root / name).open("rb") as source:
            if file_digest(source, "sha256").hexdigest() != expected:
                raise ValueError(f"Incorrect OpenVLA weights: {name}")
    return root


def prepare() -> Path:
    """Download only the pinned public arrays and JSON, then validate each digest."""
    return _assets(False)


def _image(chw: np.ndarray, normalization: Sequence[dict[str, Any]]) -> torch.Tensor:
    """Approximate the reference JPEG/Lanczos/crop pipeline without TensorFlow."""
    if chw.shape != (3, 256, 256) or not np.isfinite(chw).all() or chw.min() < 0 or chw.max() > 1:
        raise ValueError("Expected normalized CHW agent-view RGB")
    # The canonical LIBERO adapter has already rotated the raw agent view.
    rgb = np.rint(chw.transpose(1, 2, 0) * 255).astype(np.uint8)
    buf = io.BytesIO()
    Image.fromarray(rgb).save(buf, format="JPEG", quality=95)
    with Image.open(buf) as image:
        resized = np.array(image.resize((224, 224), Image.Resampling.LANCZOS))
    x = torch.from_numpy(resized).permute(2, 0, 1)[None].float() / 255
    transform = torch.eye(2, 3)[None] * (0.9**0.5)
    grid = F.affine_grid(transform, list(x.shape), align_corners=True)
    x = F.grid_sample(x, grid, align_corners=True)
    x = (x.clamp(0, 1) * 255.5).floor() / 255
    views = []
    for entry in normalization:
        mean = x.new_tensor(entry["mean"]).view(1, 3, 1, 1)
        std = x.new_tensor(entry["std"]).view(1, 3, 1, 1)
        views.append((x - mean) / std)
    return torch.cat(views, dim=1)


def _prompt(tokenizer: Tokenizer, text: str) -> list[int]:
    if not text.strip() or not text.isprintable() or len(text) > 180:
        raise ValueError("Supply a short printable instruction")
    prompt = f"In: What action should the robot take to {text.strip().lower()}?\nOut:"
    tokens = tokenizer.encode(prompt, add_special_tokens=False).ids
    # Llama 2 BOS and the trailing whitespace token used during action training.
    return [1, *tokens, 29871]


def _decode(ids: np.ndarray, stats: dict[str, Any]) -> np.ndarray:
    """Decode 7 reverse-ordered action tokens to 6 pose deltas plus grip."""
    if ids.shape != (7,) or np.any((ids < 31744) | (ids >= 32000)):
        raise ValueError("Expected seven OpenVLA action tokens")
    index = np.minimum(31999 - ids, 254)
    normalized = -1.0 + (2 * index + 1) / 255
    lo, hi = np.asarray(stats["q01"]), np.asarray(stats["q99"])
    action = np.where(stats["mask"], lo + (normalized + 1) * (hi - lo) / 2, normalized)
    # OpenVLA's gripper channel uses 0 closed and 1 open. LIBERO uses +1 closed.
    action[6] = -np.sign(2 * action[6] - 1)
    if not np.isfinite(action).all():
        raise ValueError("Invalid simulated control")
    return action.clip(-1, 1).astype(np.float32)[None]


class _OpenVLA(nn.Module):
    def __init__(self, config: dict[str, Any]) -> None:
        super().__init__()
        from timm import create_model
        from transformers import LlamaConfig, LlamaForCausalLM

        self.vision_backbone = nn.ModuleDict(
            {
                name: create_model(model_id, pretrained=False, num_classes=0, img_size=224)
                for name, model_id in zip(
                    ("featurizer", "fused_featurizer"), config["timm_model_ids"], strict=True
                )
            }
        )
        dim = sum(model.embed_dim for model in self._towers())
        cfg = LlamaConfig(
            vocab_size=32064,
            pad_token_id=32000,
            hidden_size=4096,
            intermediate_size=11008,
            num_hidden_layers=32,
            num_attention_heads=32,
            num_key_value_heads=32,
            max_position_embeddings=2048,
            rms_norm_eps=1e-6,
            tie_word_embeddings=False,
        )
        self.projector = nn.ModuleDict(
            {
                "fc1": nn.Linear(dim, 4 * dim),
                "fc2": nn.Linear(4 * dim, cfg.hidden_size),
                "fc3": nn.Linear(cfg.hidden_size, cfg.hidden_size),
            }
        )
        self.language_model = LlamaForCausalLM(cfg)

    def _towers(self) -> Sequence[VisionTransformer]:
        return cast("Sequence[VisionTransformer]", tuple(self.vision_backbone.values()))

    def visual(self, image: torch.Tensor) -> torch.Tensor:
        # Penultimate blocks, removing all class and register tokens.
        patches = [
            model.get_intermediate_layers(view, n=[len(model.blocks) - 2], norm=False)[0]
            for model, view in zip(self._towers(), image.chunk(2, dim=1), strict=True)
        ]
        x = F.gelu(self.projector["fc1"](torch.cat(patches, dim=-1)))
        return self.projector["fc3"](F.gelu(self.projector["fc2"](x)))

    def tokens(self, image: torch.Tensor, prompt: torch.Tensor) -> np.ndarray:
        model = self.language_model
        text = model.get_input_embeddings()(prompt)
        inputs = torch.cat([text[:, :1], self.visual(image), text[:, 1:]], dim=1)
        output = model(inputs_embeds=inputs, use_cache=True, logits_to_keep=1)
        generated = []
        for i in range(7):
            token = output.logits[:, -1].argmax(dim=-1, keepdim=True)
            generated.append(token)
            if i < 6:
                output = model(
                    input_ids=token,
                    past_key_values=output.past_key_values,
                    use_cache=True,
                    logits_to_keep=1,
                )
        return torch.cat(generated, dim=-1)[0].cpu().numpy()


def _model(root: Path, config: dict[str, Any], device: torch.device) -> _OpenVLA:
    from accelerate import init_empty_weights

    with init_empty_weights(include_buffers=False):
        model = _OpenVLA(config)
    # Bind verified mmap-backed CPU arrays before a single transfer to the device.
    # Older OpenVLA renamed timm LayerScale.gamma to avoid a Transformers name rewrite.
    state = {}
    for name in SHARDS:
        for key, value in load_file(root / name).items():
            key = key.replace(".scale_factor", ".gamma")
            if key in state:
                raise ValueError("Duplicate OpenVLA parameter")
            state[key] = value
    if any(value.dtype != torch.bfloat16 for value in state.values()):
        raise ValueError("Expected the BF16 checkpoint")
    model.load_state_dict(state, strict=True, assign=True)
    del state
    # Retain the original FP32 rotary-frequency buffers.
    return model.eval().to(device=device)


class Policy:
    """Single-step greedy OpenVLA for the simulated relative OSC interface."""

    horizon = 1

    def __init__(self, seed: int, device: str = "cuda") -> None:
        self.device = torch.device(device)
        self.reset(seed)
        root = _assets(True)
        config = json.loads((root / "config.json").read_bytes())
        pre = json.loads((root / "preprocessor_config.json").read_bytes())
        self.stats = config["norm_stats"]["libero_spatial"]["action"]
        self.norm = pre["tvf_normalize_params"]
        self.tokenizer = Tokenizer.from_file(str(root / "tokenizer.json"))
        self.model = _model(root, config, self.device)

    def reset(self, seed: int) -> None:
        torch.manual_seed(seed)

    @torch.inference_mode()
    def chunk(self, obs: Mapping[str, np.ndarray], text: str) -> np.ndarray:
        # This checkpoint only conditions on the agent-view camera and instruction.
        ids = torch.tensor([_prompt(self.tokenizer, text)], device=self.device)
        image = _image(np.asarray(obs["observation.images.camera1"], dtype=np.float32), self.norm)
        tokens = self.model.tokens(image.to(device=self.device, dtype=torch.bfloat16), ids)
        return _decode(tokens, self.stats)
