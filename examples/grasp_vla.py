"""Compact action-chunk imitation for the simulated tabletop.

The neural policy reads one calibrated RGB image, six measured joint positions
and one of six instructions. It predicts an entire sequence of joint targets.
Only the demonstration collector calls the procedural controller. Inference
has no target pose, detector, inverse kinematics, action lookup or phase clock.

The action chunk is open loop at the task level. MuJoCo closes the individual
joint servo loops. Use only for the fixed simulated tabletop, with empty bins
and no occlusion or disturbances. This model has a small fixed vocabulary.
"""

from argparse import ArgumentParser
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
from time import perf_counter
from zipfile import ZIP_STORED, ZipFile

import numpy as np
from grasp import HEIGHT, WIDTH, Grasp

COLORS = ("red", "blue", "green")
SIDES = ("left", "right")
TRAIN_SEED = 32100
DEMONSTRATIONS = 192
CHUNK = 151
WIDTH_HIDDEN = 96


def instruction(color: str, side: str) -> str:
    return f"put the {color} block on the {side}"


def _tokens(text: str) -> tuple[int, int]:
    tokens = text.lower().split()
    if len(tokens) != 7 or " ".join(tokens) != instruction(tokens[2], tokens[6]):
        raise ValueError("Use 'put the <color> block on the <side>'")
    return COLORS.index(tokens[2]), SIDES.index(tokens[6])


def _positions() -> np.ndarray:
    rows, cols = np.mgrid[:HEIGHT, :WIDTH]
    uv = np.stack(((cols + 0.5) / WIDTH - 0.5, (rows + 0.5) / HEIGHT - 0.5), axis=-1).reshape(-1, 2)
    angles = uv[:, :, None] * np.array([2.0, 4.0, 7.0])
    return (
        np.concatenate([np.sin(angles), np.cos(angles)], axis=-1)
        .reshape(len(uv), -1)
        .astype(np.float32)
    )


POSITION = _positions()


def _pixels(image: bytes) -> np.ndarray:
    if len(image) != HEIGHT * WIDTH * 3:
        raise ValueError("Expected one 96 by 64 RGB frame")
    return np.frombuffer(image, dtype=np.uint8).reshape(-1, 3).astype(np.float32) / 32.0


def _attend(pixels: np.ndarray, query: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    scores = np.einsum("bpc,bc->bp", pixels, query)
    attention = np.exp(scores - scores.max(axis=1, keepdims=True))
    attention /= attention.sum(axis=1, keepdims=True)
    return attention, attention @ POSITION


def start_pose(sim: Grasp, seed: int) -> list[float]:
    """Perturb the initial raised joint configuration before collecting one episode."""
    state = sim.step()["grasp"]["state"]
    shoulder, elbow = np.random.default_rng(seed + 991).uniform(-0.15, 0.15, 2)
    target = np.array(state)
    target[[0, 1, 3]] += (shoulder, elbow, -shoulder - elbow)
    for _ in range(9):
        state = sim.step_action(target.tolist())["grasp"]["state"]
    return state


def _demonstration(seed: int, text: str) -> tuple[np.ndarray, list[float], list[list[float]]]:
    color, side = _tokens(text)
    sim = Grasp(seed)
    try:
        state = start_pose(sim, seed)
        image = _pixels(sim.image)
        ctrl = []
        for command in (("pick", COLORS[color], ""), ("place", "", SIDES[side])):
            sim.command(*command)
            while sim.status == "running":
                ctrl.append(sim.step()["grasp"]["control"])
            if sim.status != "complete":
                raise RuntimeError(f"Teacher failed for seed {seed}: {sim.error}")
        return image, state, ctrl
    finally:
        sim.close()


def demonstrations(count: int) -> tuple[np.ndarray, ...]:
    """Balanced independent procedural episodes. No object coordinates in the labels."""
    data = []
    for i in range(count):
        text = instruction(COLORS[i % 3], SIDES[i % 2])
        data.append((*_demonstration(TRAIN_SEED + i, text), *_tokens(text)))
    return tuple(np.array(values) for values in zip(*data, strict=True))


def _input(embedding: np.ndarray, state: np.ndarray, side: np.ndarray) -> np.ndarray:
    return np.column_stack((embedding, state, np.eye(2)[side], np.ones(len(state))))


def _hidden(x: np.ndarray, weights: np.ndarray) -> np.ndarray:
    return np.column_stack((x, np.tanh(x @ weights)))


@dataclass
class Policy:
    query: np.ndarray
    mean: np.ndarray
    scale: np.ndarray
    hidden: np.ndarray
    output: np.ndarray
    bias: np.ndarray

    def save(self, path: str | Path) -> None:
        """Write a new array-only checkpoint, refusing to overwrite any existing file."""
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("xb") as out:
            np.savez(out, schema=np.array([1]), allow_pickle=False, **vars(self))

    @classmethod
    def load(cls, path: str | Path) -> "Policy":
        """Load only the fixed-size model tensors. No object deserialization."""
        dim = POSITION.shape[1] + 9
        shapes = {
            "query": (3, 3),
            "mean": (6,),
            "scale": (6,),
            "hidden": (dim, WIDTH_HIDDEN),
            "output": (dim + WIDTH_HIDDEN, CHUNK * 6),
            "bias": (CHUNK * 6,),
        }
        names = sorted(f"{key}.npy" for key in (*shapes, "schema"))
        with Path(path).open("rb") as src:
            if src.seek(0, 2) > 2_000_000:
                raise ValueError("Oversized tabletop policy")
            src.seek(0)
            with ZipFile(src) as archive:
                if sorted(archive.namelist()) != names or any(
                    f.compress_type != ZIP_STORED or f.file_size > 1_000_000
                    for f in archive.infolist()
                ):
                    raise ValueError("Invalid tabletop policy archive")
            src.seek(0)
            with np.load(src, allow_pickle=False) as params:
                if not np.array_equal(params["schema"], [1]):
                    raise ValueError("Unsupported tabletop policy schema")
                values = {name: params[name] for name in shapes}
        for name, expected in shapes.items():
            array = values[name]
            if (
                array.shape != expected
                or array.dtype not in (np.float32, np.float64)
                or not np.isfinite(array).all()
            ):
                raise ValueError(f"Invalid policy tensor: {name}")
        if np.any(values["scale"] <= 0):
            raise ValueError("Invalid joint normalization")
        return cls(**values)

    def __call__(self, image: bytes, state: list[float], text: str) -> np.ndarray:
        color, side = _tokens(text)
        proprio = np.asarray(state)
        if proprio.shape != (6,) or not np.isfinite(proprio).all():
            raise ValueError("Expected six measured joints")
        _, pooled = _attend(_pixels(image)[None], self.query[[color]])
        inputs = _input(pooled, ((proprio - self.mean) / self.scale)[None], np.array([side]))
        return (_hidden(inputs, self.hidden) @ self.output + self.bias).reshape(-1, 6)


def _initialize(
    pixels: np.ndarray, color: np.ndarray, side: np.ndarray, state: np.ndarray, y: np.ndarray
) -> np.ndarray:
    """Avoid collapsed softmax heads by action-loss selection of random initial queries."""
    samples = np.random.default_rng(495).normal(size=(36, 3))
    samples = (samples / np.linalg.norm(samples, axis=1, keepdims=True) * 6).astype(np.float32)
    selected = []
    for token in range(len(COLORS)):
        rows = np.flatnonzero(color == token)
        split = len(rows) * 2 // 3
        batch = pixels[rows]
        best, index = float("inf"), 0
        for i, candidate in enumerate(samples):
            _, pooled = _attend(batch, np.broadcast_to(candidate, (len(rows), 3)))
            x = _input(pooled, state[rows], side[rows])
            a, b = x[:split], y[rows[:split]]
            linear = np.linalg.solve(a.T @ a + 0.02 * np.eye(a.shape[1]), a.T @ b)
            loss = float(np.mean((x[split:] @ linear - y[rows[split:]]) ** 2))
            if loss < best:
                index, best = i, loss
        selected.append(samples[index])
    return np.array(selected)


def train(data: tuple[np.ndarray, ...]) -> Policy:
    """Train attention and a residual MLP by action loss, then refit its readout."""
    pixels, state, ctrl, color, side = data
    mean, scale = state.mean(axis=0), state.std(axis=0).clip(min=0.05)
    state = (state - mean) / scale
    n = len(color)
    target = ctrl.reshape(n, -1)
    bias = target.mean(axis=0)
    target = target - bias
    # A low-rank factorization compresses the supervised action loss for training.
    # The final readout below produces all time steps and all joints directly.
    u, s, _ = np.linalg.svd(target, full_matrices=False)
    y = u[:, s > 1e-4] * np.sqrt(n)
    rng = np.random.default_rng(913)
    width = WIDTH_HIDDEN
    dim = POSITION.shape[1] + 9
    query = _initialize(pixels, color, side, state, y)
    hidden = rng.normal(0, 0.3, (dim, width))
    head = rng.normal(0, 0.05, (dim + width, y.shape[1]))
    params = [query, hidden, head]
    moments = [np.zeros_like(p) for p in params]
    squares = [np.zeros_like(p) for p in params]
    attn_steps = 180
    indices = np.arange(n)
    weights, pooled = _attend(pixels, query[color])
    x = _input(pooled, state, side)
    for t in range(1, 801):
        if t <= attn_steps:
            indices = rng.choice(n, min(n, 48), replace=False)
            weights, pooled = _attend(pixels[indices], query[color[indices]])
            x = _input(pooled, state[indices], side[indices])
        elif t == attn_steps + 1:
            indices = np.arange(n)
            _, pooled = _attend(pixels, query[color])
            x = _input(pooled, state, side)
        h = _hidden(x, hidden)
        error = (h @ head - y[indices]) / len(indices)
        dh = error @ head.T
        dz = dh[:, dim:] * (1 - h[:, dim:] ** 2)
        dq = np.zeros_like(query)
        if t <= attn_steps:
            de = (dh[:, :dim] + dz @ hidden.T)[:, : POSITION.shape[1]].astype(np.float32)
            da = de @ POSITION.T
            ds = weights * (da - (de * pooled).sum(axis=1, keepdims=True))
            np.add.at(dq, color[indices], np.einsum("bp,bpc->bc", ds, pixels[indices]))
        gradients = [dq, x.T @ dz, h.T @ error]
        for i, (param, grad) in enumerate(zip(params, gradients, strict=True)):
            if i == 0 and t >= attn_steps:
                continue
            moments[i] = 0.9 * moments[i] + 0.1 * grad
            squares[i] = 0.999 * squares[i] + 0.001 * grad**2
            lr = 0.035 if i == 0 else 0.008
            param -= (
                lr * (moments[i] / (1 - 0.9**t)) / (np.sqrt(squares[i] / (1 - 0.999**t)) + 1e-8)
            )
    h = _hidden(x, hidden)
    output = np.linalg.solve(h.T @ h + 1e-5 * np.eye(h.shape[1]), h.T @ target)
    return Policy(query, mean, scale, hidden, output, bias)


def main() -> None:
    parser = ArgumentParser(description="Train the small simulated tabletop imitation policy.")
    parser.add_argument("--output", required=True, type=Path, help="Fresh .npz model path")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new checkpoint path")
    started = perf_counter()
    data = demonstrations(DEMONSTRATIONS)
    fit = perf_counter()
    policy = train(data)
    ended = perf_counter()
    policy.save(args.output)
    Policy.load(args.output)
    print(
        f"Recorded {DEMONSTRATIONS} demonstrations in {fit - started:.2f}s. Fit in {ended - fit:.2f}s."
    )
    print(f"{args.output} sha256={sha256(args.output.read_bytes()).hexdigest()}")


if __name__ == "__main__":
    main()
