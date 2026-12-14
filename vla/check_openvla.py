"""CPU checks for the local OpenVLA adapter. No downloads or simulator actions.

Run uv run check_openvla.py in the Linux worker project. Add --cached
after model preparation to bind all pinned weights and check the actual decoder.
"""

import argparse
from typing import Any

import numpy as np
import torch
from openvla import Policy, _decode, _image, _OpenVLA, _prompt
from timm.models.vision_transformer import VisionTransformer
from torch import nn
from transformers import LlamaConfig, LlamaForCausalLM


def check_image() -> torch.Tensor:
    rgb = np.zeros((3, 256, 256), np.float32)
    rgb[0, :128, :128] = 1
    views = _image(
        rgb, [dict(mean=[0, 0, 0], std=[1, 1, 1]), dict(mean=[0.5, 0.5, 0.5], std=[0.5, 0.5, 0.5])]
    )
    assert views.shape == (1, 6, 224, 224)
    assert views[0, 0, 10, 10] > 0.9 and views[0, 0, -10, -10] < 0.1
    torch.testing.assert_close(views[:, 3:], 2 * views[:, :3] - 1)
    rgb[0, 0, 0] = np.nan
    try:
        _image(rgb, [])
    except ValueError:
        return views
    raise AssertionError("Nonfinite image accepted")


def check_bins() -> None:
    stats = dict(mask=[True] * 6 + [False], q01=[-0.5] * 7, q99=[0.5] * 7)
    ids = np.array([31999, 31872, 31744] * 2 + [31744])
    out = _decode(ids, stats)
    assert out.shape == (1, 7) and out.dtype == np.float32
    np.testing.assert_allclose(out[0], [-127 / 255, 0, 127 / 255] * 2 + [-1], atol=1e-7)
    ids[-1] = 31872
    assert _decode(ids, stats)[0, -1] == 1
    # The gripper is binarized around 0.5 before sign reversal for LIBERO.
    for token, command in ((31809, 1), (31808, -1)):
        ids[-1] = token
        assert _decode(ids, stats)[0, -1] == command
    ids[3] = 2
    try:
        _decode(ids, stats)
    except ValueError:
        return
    raise AssertionError("Text token accepted")


def check_spatial_decoder(stats: dict[str, Any]) -> None:
    """Compare every valid token to independent quantile interpolation."""
    assert stats["mask"] == [True] * 6 + [False]
    assert stats["q01"][-1] == 0 and stats["q99"][-1] == 1
    ids = np.arange(31999, 31743, -1)
    observed = np.concatenate([_decode(np.full(7, token), stats) for token in ids])
    edges = np.linspace(stats["q01"][:6], stats["q99"][:6], 256)
    centers = (edges[1:] + edges[:-1]) / 2
    np.testing.assert_allclose(observed[:, :6], np.vstack([centers, centers[-1]]), atol=1e-7)
    np.testing.assert_array_equal(observed[:, 6], np.where(ids > 31808, 1, -1))


@torch.inference_mode()
def check_tiny(image: torch.Tensor) -> None:
    """Verify real timm/Transformers APIs against a reduced random network."""
    model = _OpenVLA.__new__(_OpenVLA)
    nn.Module.__init__(model)
    model.vision_backbone = nn.ModuleDict(
        {
            str(i): VisionTransformer(
                img_size=224,
                patch_size=14,
                embed_dim=16,
                depth=3,
                num_heads=2,
                num_classes=0,
                reg_tokens=i,
            )
            for i in (0, 4)
        }
    )
    model.projector = nn.ModuleDict({f"fc{i}": nn.Linear(32, 32) for i in (1, 2, 3)})
    model.language_model = LlamaForCausalLM(
        LlamaConfig(
            vocab_size=128,
            hidden_size=32,
            intermediate_size=64,
            num_attention_heads=2,
            num_hidden_layers=2,
            num_key_value_heads=2,
        )
    )
    model.eval()
    ids = torch.tensor([[1, 5, 12, 7]])
    # Capture penultimate activations directly, independent of timm's feature API.
    raw: list[torch.Tensor] = []

    def record(module: nn.Module, inputs: tuple[torch.Tensor, ...], output: torch.Tensor) -> None:
        raw.append(output)

    towers = model._towers()
    with (
        towers[0].blocks[-2].register_forward_hook(record),
        towers[1].blocks[-2].register_forward_hook(record),
    ):
        patches = model.visual(image)
    assert patches.shape == (1, 256, 32)
    unnormalized = torch.cat(
        [x[:, tower.num_prefix_tokens :] for x, tower in zip(raw, towers, strict=True)], dim=2
    )
    proj = model.projector
    h = torch.nn.functional.gelu(proj["fc1"](unnormalized))
    torch.testing.assert_close(patches, proj["fc3"](torch.nn.functional.gelu(proj["fc2"](h))))
    cached = model.tokens(image, ids)
    assert cached.shape == (7,)
    # Compare each cached next token to a full pass through the same network.
    lm = model.language_model
    for token in cached:
        x = lm.get_input_embeddings()(ids)
        output = lm(inputs_embeds=torch.cat((x[:, :1], patches, x[:, 1:]), dim=1), use_cache=False)
        assert output.logits[0, -1].argmax().item() == token
        ids = torch.cat((ids, torch.tensor([[token]])), dim=1)


def check_cached() -> None:
    """Check all four CPU memory maps and the real tokenizer without model execution."""
    policy = Policy(41, device="cpu")
    check_spatial_decoder(policy.stats)
    model = policy.model
    assert not any(p.is_meta for p in model.parameters())
    assert all(p.device.type == "cpu" for p in model.buffers())
    assert sum(p.numel() for p in model.parameters()) == 7541237184
    ids = _prompt(policy.tokenizer, "Pick up the black bowl")
    assert ids[:2] == [1, 512] and ids[-1] == 29871
    print(f"Verified {len(model.state_dict())} checkpoint tensors, {len(ids)} prompt tokens")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cached", action="store_true", help="Also validate existing local files")
    args = parser.parse_args()
    torch.manual_seed(41)
    torch.set_num_threads(1)
    check_bins()
    check_tiny(check_image())
    if args.cached:
        check_cached()
    print("OpenVLA preprocessing, token decoding and tiny cached transformer checks passed")
