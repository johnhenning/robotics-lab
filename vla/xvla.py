"""Pinned LeRobot X-VLA for the simulated LIBERO absolute pose controller."""

from collections.abc import Mapping
from hashlib import file_digest
from pathlib import Path

import numpy as np
import torch
from huggingface_hub import snapshot_download
from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.xvla.configuration_xvla import XVLAConfig
from lerobot.policies.xvla.modeling_xvla import XVLAPolicy
from lerobot.policies.xvla.processor_xvla import make_xvla_libero_pre_post_processors

POLICY = "lerobot/xvla-libero"
REVISION = "8e6aeef01f634f5d3b5be4340328f19cc2c25a65"
TOKENIZER = "facebook/bart-large"
PROCESSOR = "cb48c1365bd826bd521f650dc2e0940aee54720c"
WEIGHTS = {
    "config.json": "2fb7f30bf3892e882997e77af2defdbc29d3c29981c3c4a563820a0178fe0816",
    "model.safetensors": "2a0e29448111df56b9485cb1f964db799205794c49baeda48ef960589ce649ab",
    "policy_preprocessor.json": "442ac4352dce2547f7fec60a89034f14bff5240bd8d52395e14eaef5a3d6c2a6",
    "policy_postprocessor.json": "d1d73a18f14aca0e9db7cdbb3eb536adadf4960947347cb1645c9a246ea0acb4",
}
VOCAB = {
    "config.json": "1ef73a85a141b1c46315c3c0f72c4dc678842c5d198f939510e6543ac847b17b",
    "merges.txt": "1ce1664773c50f3e0cc8842619a93edc4624525b728b188a9e0be33b7726adc5",
    "tokenizer.json": "847bbeab6174d66a88898f729d52fa8d355fafe1bea101cf960dd404581df70e",
    "tokenizer_config.json": "5e04eb606e3a1583530a42e36c2a6b6615c86f34fe77e44d9ddeb43ff940931f",
    "vocab.json": "06b4d46c8e752d410213d9548eb27a54db70fda0319b6271fb8d59dead5e1cab",
}


def _snapshot(repo: str, revision: str, files: dict[str, str], *, offline: bool) -> Path:
    root = Path(
        snapshot_download(
            repo,
            revision=revision,
            allow_patterns=list(files),
            local_files_only=offline,
            token=False,
        )
    )
    for name, expected in files.items():
        with (root / name).open("rb") as f:
            if file_digest(f, "sha256").hexdigest() != expected:
                raise ValueError(f"Unexpected digest for {repo}/{name}")
    return root


def prepare() -> None:
    """Cache only the Apache-2.0 policy and its tokenizer. No BART model weights."""
    _snapshot(TOKENIZER, PROCESSOR, VOCAB, offline=False)
    _snapshot(POLICY, REVISION, WEIGHTS, offline=False)


class Policy:
    """Offline inference. Returns absolute xyz, axis-angle and gripper commands."""

    def __init__(self, seed: int, device: str = "cuda") -> None:
        root = _snapshot(POLICY, REVISION, WEIGHTS, offline=True)
        tokenizer = _snapshot(TOKENIZER, PROCESSOR, VOCAB, offline=True)
        cfg = XVLAConfig.from_pretrained(root, local_files_only=True)
        cfg.device = device
        cfg.push_to_hub = False
        cfg.tokenizer_name = str(tokenizer)
        self.model = XVLAPolicy.from_pretrained(
            root, config=cfg, local_files_only=True, strict=True
        ).eval()
        self.env_pre, self.env_post = make_xvla_libero_pre_post_processors()
        self.pre, self.post = make_pre_post_processors(
            cfg,
            pretrained_path=root,
            preprocessor_overrides={
                "device_processor": {"device": device},
                "tokenizer_processor": {"tokenizer_name": str(tokenizer)},
            },
        )
        self.horizon = cfg.n_action_steps
        self.reset(seed)

    def reset(self, seed: int) -> None:
        torch.manual_seed(seed)
        self.model.reset()
        for processor in (self.env_pre, self.pre, self.post, self.env_post):
            processor.reset()

    @torch.inference_mode()
    def chunk(self, obs: Mapping[str, np.ndarray], text: str) -> np.ndarray:
        if not text.strip() or not text.isprintable() or len(text) > 180:
            raise ValueError("Supply a short printable instruction")
        features = {}
        for key, name, shape in (
            ("observation.state", "observation.state", (8,)),
            ("observation.images.camera1", "observation.images.image", (3, 256, 256)),
            ("observation.images.camera2", "observation.images.image2", (3, 256, 256)),
        ):
            x = np.asarray(obs[key], dtype=np.float32)
            if x.shape != shape or not np.isfinite(x).all():
                raise ValueError("Invalid simulated observation")
            features[name] = torch.from_numpy(x.copy()).unsqueeze(0)
        # LIBERO rotates the wrist image back, normalizes both RGB streams, and
        # converts the observed wrist pose into the controller's 6D rotation.
        batch = self.pre(self.env_pre({**features, "task": [text]}))
        prediction = self.model.predict_action_chunk(batch)
        poses = self.post(prediction[0, : self.horizon])
        # Keep absolute coordinates and radians. Clipping to the relative
        # controller's [-1, 1] interval would corrupt the rotation targets.
        actions = self.env_post({"action": poses})["action"].float().cpu().numpy()
        if actions.shape != (self.horizon, 7) or not np.isfinite(actions).all():
            raise ValueError("Invalid X-VLA output")
        # The LIBERO processor converts the sigmoid to open (-1) or close (+1).
        if not np.isin(actions[:, 6], (-1.0, 1.0)).all():
            raise ValueError("Expected signed X-VLA gripper commands")
        return actions


if __name__ == "__main__":
    prepare()
    print(f"Ready for offline inference with {POLICY} at {REVISION}")
