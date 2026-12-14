"""Offline LeRobot SmolVLA inference for the two simulated LIBERO cameras only."""

from collections.abc import Mapping

import numpy as np
import torch
from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.smolvla.configuration_smolvla import SmolVLAConfig
from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
from prepare import assets

SHAPES = {
    "observation.state": (8,),
    "observation.images.camera1": (3, 256, 256),
    "observation.images.camera2": (3, 256, 256),
}


class Policy:
    def __init__(self, seed: int, device: str = "cpu") -> None:
        root, vlm = assets()
        torch.manual_seed(seed)
        torch.set_num_threads(4)
        cfg = SmolVLAConfig.from_pretrained(root, local_files_only=True)
        cfg.device = device
        cfg.vlm_model_name = str(vlm)
        # The fine-tuned safetensors file includes the vision and language backbone.
        cfg.load_vlm_weights = False
        cfg.push_to_hub = False
        self.model = SmolVLAPolicy.from_pretrained(
            root, config=cfg, local_files_only=True, strict=True
        ).eval()
        self.pre, self.post = make_pre_post_processors(
            cfg,
            pretrained_path=root,
            preprocessor_overrides={
                "device_processor": {"device": device},
                "tokenizer_processor": {"tokenizer_name": str(vlm)},
            },
        )
        self.horizon = cfg.n_action_steps
        self.model.reset()

    def reset(self, seed: int) -> None:
        torch.manual_seed(seed)
        self.model.reset()
        self.pre.reset()
        self.post.reset()

    @torch.inference_mode()
    def chunk(self, obs: Mapping[str, np.ndarray], text: str) -> np.ndarray:
        if not text.strip() or not text.isprintable() or len(text) > 180:
            raise ValueError("Supply a short printable instruction")
        features = {}
        for name, shape in SHAPES.items():
            x = np.asarray(obs[name], dtype=np.float32)
            if x.shape != shape or not np.isfinite(x).all():
                raise ValueError("Invalid simulated observation")
            if "images" in name and (x.min() < 0 or x.max() > 1):
                raise ValueError("Expected normalized RGB")
            features[name] = torch.from_numpy(x.copy())
        batch = self.pre({**features, "task": text})
        prediction = self.model.predict_action_chunk(batch)
        actions = self.post(prediction[0, : self.horizon]).float().cpu().numpy()
        if actions.shape != (self.horizon, 7) or not np.isfinite(actions).all():
            raise ValueError("Invalid SmolVLA output")
        return actions.clip(-1, 1)
