"""Cache pinned public SmolVLA weights and tokenizer locally. No credentials or Hub writes."""

from hashlib import file_digest
from pathlib import Path

from huggingface_hub import snapshot_download

POLICY = "lerobot/smolvla_libero"
REVISION = "1611e7bf8e0769ca05e39c7604fdee32a96dd82d"
TOKENIZER = "HuggingFaceTB/SmolVLM2-500M-Video-Instruct"
PROCESSOR = "4cde9d208e19519c36917aa170fffc7e381aa0ad"
WEIGHTS = "9a9f6413e42c0f332fccbce9a0dc796af2790f82cf002f791cdbf7e01e1afca8"
STATS = "b0cdde6e8a6f49a8e19eefb376728e47c09d3b3cc20ce3a97c45619fe7a732d9"


def assets(*, offline: bool = True) -> tuple[Path, Path]:
    """Resolve immutable safetensors and processor resources without a second base model."""
    vlm = snapshot_download(
        TOKENIZER,
        revision=PROCESSOR,
        allow_patterns=["*.json", "*.txt", "*.jinja"],
        local_files_only=offline,
        token=False,
    )
    root = Path(
        snapshot_download(
            POLICY,
            revision=REVISION,
            allow_patterns=["config.json", "policy_*.json", "*.safetensors"],
            local_files_only=offline,
            token=False,
        )
    )
    for name, expected in (
        ("model.safetensors", WEIGHTS),
        ("policy_preprocessor_step_5_normalizer_processor.safetensors", STATS),
        ("policy_postprocessor_step_0_unnormalizer_processor.safetensors", STATS),
    ):
        with (root / name).open("rb") as f:
            if file_digest(f, "sha256").hexdigest() != expected:
                raise ValueError(f"Unexpected digest for {name}")
    return root, Path(vlm)


if __name__ == "__main__":
    from simulator import prepare_scene

    assets(offline=False)
    prepare_scene(offline=False)
    print(f"Ready for offline inference with {POLICY} at {REVISION}")
