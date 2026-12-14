# robotics-bench

Manage datasets and compare deadline measurements.

[All packages](index.md) · [Source at `c3fb5eaf72`](https://github.com/johnhenning/robotics-bench/tree/c3fb5eaf72410c4e9332f74ef60a039f700e7aa1/src)

## `robotics_bench`

Deadline metrics for scheduled replay.

### `deadlines`

```python
def deadlines(
    ages_ms: Iterable[float | None],
    budget_ms: float,
) -> dict[str, int]: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/c3fb5eaf72410c4e9332f74ef60a039f700e7aa1/src/robotics_bench/__init__.py#L7)

## `robotics_bench.datasets`

Verify trusted lake manifests. Retrieval is explicit, one sequence per call.

### `Archive`

```python
@dataclass(frozen=True)
class Archive:
    dataset: str
    sequence_id: str
    release_id: str
    relative_path: str
    size_bytes: int
    sha256: str
    source_url: str
    @property
    def key(self) -> str: ...
    def check(self, source: BinaryIO, dest: IO[bytes] | None=None) -> None: ...
    def verify(self, path: Path) -> Path: ...
    # Atomically cache verified bytes. Never overwrite an existing entry.
    def install(
        self,
        root: Path,
        local: Path | None=None,
        *,
        fetch: bool=False,
    ) -> Path: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/c3fb5eaf72410c4e9332f74ef60a039f700e7aa1/src/robotics_bench/datasets.py#L21)

### `load`

```python
def load(path: Path) -> dict[str, Archive]: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/c3fb5eaf72410c4e9332f74ef60a039f700e7aa1/src/robotics_bench/datasets.py#L118)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/c3fb5eaf72410c4e9332f74ef60a039f700e7aa1/src/robotics_bench/datasets.py#L144)

## `robotics_bench.timing`

Score host timestamps, without mixing device and scheduler clock epochs.

### `summarize`

Ordered release, start, completion in seconds. Deadline is next release, exclusive.

```python
def summarize(rows: Iterable[tuple[float, float, float]]) -> dict[str, float]: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/c3fb5eaf72410c4e9332f74ef60a039f700e7aa1/src/robotics_bench/timing.py#L16)

### `read_slam`

```python
def read_slam(path: Path) -> dict[str, float]: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/c3fb5eaf72410c4e9332f74ef60a039f700e7aa1/src/robotics_bench/timing.py#L49)

## `robotics_bench.trace_tail`

Inspect deadline misses and callback overruns in paced navigation.py logs.

### `analyze`

Return every miss/overrun, or the top N smallest deadline margins across all ticks.

```python
def analyze(path: Path, *, top: int | None=None) -> Row: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/c3fb5eaf72410c4e9332f74ef60a039f700e7aa1/src/robotics_bench/trace_tail.py#L75)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/c3fb5eaf72410c4e9332f74ef60a039f700e7aa1/src/robotics_bench/trace_tail.py#L104)

## `robotics_bench.tracking`

Compare navigation.py trials offline. SDK exports run only on request.

### `summarize`

Validate navigation trials and export only a fixed set of scalar fields.

```python
def summarize(path: Path) -> dict[str, Any]: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/c3fb5eaf72410c4e9332f74ef60a039f700e7aa1/src/robotics_bench/tracking.py#L19)

### `load_trial`

Validate and identify the same input bytes used for detailed trace inspection.

```python
def load_trial(path: Path) -> tuple[dict[str, Any], dict[str, Any]]: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/c3fb5eaf72410c4e9332f74ef60a039f700e7aa1/src/robotics_bench/tracking.py#L24)

### `export`

```python
def export(
    paths: list[Path],
    output: Path,
    *,
    wandb: bool=False,
    mlflow: bool=False,
) -> Path: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/c3fb5eaf72410c4e9332f74ef60a039f700e7aa1/src/robotics_bench/tracking.py#L96)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/c3fb5eaf72410c4e9332f74ef60a039f700e7aa1/src/robotics_bench/tracking.py#L128)
