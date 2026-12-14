"""Seeded LIBERO Spatial for VLA policies. No devices or recorded initial states."""

from __future__ import annotations

import base64
import hashlib
import io
import os
import random
import sys
import time
from collections.abc import Generator
from contextlib import contextmanager, redirect_stdout
from pathlib import Path
from typing import Any

import numpy as np
from huggingface_hub import snapshot_download
from huggingface_hub.constants import HF_HOME
from PIL import Image

SCENE = "0b3ea86be5fe169d0fd036ae63d1070ec09e90f6"
SCENE_DIGEST = "f55982bf9e33860d3e5e5e759295719f0ac8af46eb6074d6560f0977b2ee7241"
CACHE = Path(HF_HOME) / "robolab-libero"
SUITE = "libero_spatial"
HZ = 20
CAMERAS = {"agentview_image": "camera1", "robot0_eye_in_hand_image": "camera2"}


def prepare_scene(*, offline: bool = True) -> Path:
    """Resolve only the pinned Spatial scene and verify all 34 XML, mesh and texture files."""
    root = CACHE / SCENE
    if not offline:
        objects = (
            "stable_scanned_objects/akita_black_bowl",
            "stable_scanned_objects/glazed_rim_porcelain_ramekin",
            "stable_scanned_objects/plate",
            "stable_hope_objects/cookies",
        )
        snapshot_download(
            "lerobot/libero-assets",
            repo_type="dataset",
            revision=SCENE,
            token=False,
            local_dir=root,
            allow_patterns=[
                "scenes/libero_tabletop_base_style.xml",
                "textures/light-gray-floor-tile.png",
                "textures/light-gray-plaster.png",
                "textures/martin_novak_wood_table.png",
                "textures/smooth_light_gray_plaster.png",
                "textures/tile_grigia_caldera_porcelain_floor.png",
                "articulated_objects/flat_stove.xml",
                "articulated_objects/wooden_cabinet.xml",
                "articulated_objects/flat_stove/stove_burner/burnerplate.stl",
                "articulated_objects/flat_stove/button_dark_texture.png",
                "articulated_objects/flat_stove/metal.png",
                "articulated_objects/flat_stove/*/visual/*.msh",
                "articulated_objects/wooden_cabinet/dark_fine_wood.png",
                "articulated_objects/wooden_cabinet/metal.png",
                "articulated_objects/wooden_cabinet/*/visual/*.msh",
                *(f"{obj}/*.{ext}" for obj in objects for ext in ("png", "xml", "msh")),
            ],
        )
    digest = hashlib.sha256()
    for file in sorted(root.rglob("*")):
        if file.suffix in {".xml", ".png", ".msh", ".stl"}:
            digest.update(file.relative_to(root).as_posix().encode())
            with file.open("rb") as source:
                digest.update(hashlib.file_digest(source, "sha256").digest())
    if digest.hexdigest() != SCENE_DIGEST:
        raise ValueError(
            "Missing or invalid LIBERO scene. Run prepare.py to cache the Spatial assets."
        )
    return root


@contextmanager
def _offscreen() -> Generator[None, None, None]:
    """Use native headless CGL on macOS. Robosuite 1.4 normally opens a hidden GLFW window."""
    if sys.platform != "darwin":
        yield
        return
    from mujoco.cgl import GLContext, cgl
    from robosuite.utils import binding_utils

    class Offscreen(GLContext):
        def __init__(self, max_width: int, max_height: int, device_id: int) -> None:
            self._locked = False
            super().__init__(max_width, max_height)

        def make_current(self) -> None:
            # Robosuite rebinds the same context on every frame. Acquire its lock only once.
            if self._locked:
                cgl.CGLSetCurrentContext(self._context)
            else:
                super().make_current()
                self._locked = True

    original = binding_utils.GLContext
    try:
        setattr(binding_utils, "GLContext", Offscreen)
        yield
    finally:
        setattr(binding_utils, "GLContext", original)


def _thumbnail(rgb: np.ndarray) -> str:
    buffer = io.BytesIO()
    Image.fromarray(rgb).resize((160, 160), Image.Resampling.BILINEAR).save(
        buffer, format="PNG", compress_level=1
    )
    return base64.b64encode(buffer.getvalue()).decode("ascii")


class Simulator:
    """One simulated arm in an isolated process, with 20 Hz OSC pose control."""

    def __init__(self, task_id: int = 0, seed: int = 41, control_mode: str = "relative") -> None:
        if control_mode not in ("absolute", "relative"):
            raise ValueError("Invalid OSC mode")
        self.control_mode = control_mode
        if (
            type(task_id) is not int
            or type(seed) is not int
            or not 0 <= task_id <= 9
            or not 0 <= seed < 2**32
        ):
            raise ValueError("Expected a Spatial task 0–9 and a uint32 seed")
        scene = prepare_scene()
        # hf-libero persists absolute paths to the installed package in its configuration.
        version = hashlib.sha256(sys.prefix.encode()).hexdigest()[:16]
        os.environ.setdefault("LIBERO_CONFIG_PATH", str(CACHE / f"config-{version}"))
        os.environ["LEROBOT_SIM_REQUIRE_NUMPY"] = "1"
        with redirect_stdout(io.StringIO()):
            import libero.libero as libero

            # hf-libero otherwise downloads the complete unpinned collection on first reset.
            setattr(libero, "_assets_path_cache", str(scene))
            from lerobot.sim.integrations.libero import TASK_SUITE_MAX_STEPS, env_fns

            factory = env_fns(
                SUITE,
                n_envs=1,
                init_states=False,
                control_mode=control_mode,
                camera_name_mapping=CAMERAS,
                gym_kwargs={
                    "task_ids": [task_id],
                    "obs_type": "pixels_agent_pos",
                    "observation_width": 256,
                    "observation_height": 256,
                    "control_freq": HZ,
                },
            )[SUITE][task_id][0]
            self.env = factory()
        self.task = self.env.task_description
        self.limit = TASK_SUITE_MAX_STEPS[SUITE]
        self.seed = seed
        self._raw: dict[str, np.ndarray] = {}
        self.done = False
        self.success = False

    def _observation(self, raw: dict[str, Any]) -> dict[str, np.ndarray]:
        from lerobot.sim.integrations.libero import canonical_observation

        self._raw = canonical_observation(raw)
        obs = {"observation.state": self._raw["observation.state"].copy()}
        for camera in CAMERAS.values():
            key = f"observation.images.{camera}"
            rgb = self._raw[key]
            obs[key] = np.ascontiguousarray(rgb.transpose(2, 0, 1), dtype=np.float32) / 255
        return obs

    def reset(self) -> dict[str, np.ndarray]:
        start = time.perf_counter()
        self._raw = {}
        # LIBERO also uses global RNGs for object placement.
        rng, numpy_rng = random.getstate(), np.random.get_state()
        try:
            random.seed(self.seed)
            np.random.seed(self.seed)
            with _offscreen():
                raw, _ = self.env.reset(seed=self.seed)
        finally:
            random.setstate(rng)
            np.random.set_state(numpy_rng)
        self.tick = 0
        self.done = self.success = False
        self.action = np.zeros(7, dtype=np.float32)
        obs = self._observation(raw)
        self.ms = (time.perf_counter() - start) * 1000
        return obs

    def step(self, action: np.ndarray) -> dict[str, np.ndarray]:
        if self.done or not self._raw:
            raise RuntimeError("Reset the simulator before stepping")
        start = time.perf_counter()
        action = np.asarray(action, dtype=np.float32)
        if action.shape != (7,) or not np.isfinite(action).all():
            raise ValueError("Expected seven finite simulated action values")
        if self.control_mode == "absolute":
            # LIBERO absolute OSC takes metres and a rotation vector in radians.
            if np.any(np.abs(action) > [2, 2, 2, 3.15, 3.15, 3.15, 1]):
                raise ValueError("Out of range absolute OSC action")
            self.action = action.copy()
        else:
            self.action = np.clip(action, -1, 1)
        raw, _, terminated, truncated, info = self.env.step(self.action)
        self.tick += 1
        self.success = bool(info["is_success"])
        self.done = bool(self.success or terminated or truncated or self.tick >= self.limit)
        obs = self._observation(raw)
        self.ms = (time.perf_counter() - start) * 1000
        return obs

    def frame(self) -> dict[str, Any]:
        """Report state at tick t and the action that brought the simulated arm there."""
        if not self._raw:
            raise RuntimeError("Reset the simulator before capturing frames")
        return {
            "tick": self.tick,
            "t": self.tick / HZ,
            "dt": 1 / HZ,
            "done": "goal" if self.success else "timeout" if self.done else None,
            "decision": "SmolVLA" if self.tick else "Observe",
            "ms": self.ms,
            "backend": "LIBERO + MuJoCo",
            "limit": self.limit,
            "libero": {
                "task": self.task,
                "control_mode": self.control_mode,
                "overhead": _thumbnail(self._raw["observation.images.camera1"]),
                "wrist": _thumbnail(self._raw["observation.images.camera2"]),
                "state": self._raw["observation.state"].tolist(),
                "action": self.action.tolist(),
                "success": self.success,
            },
        }

    def close(self) -> None:
        self.env.close()
        self._raw = {}
