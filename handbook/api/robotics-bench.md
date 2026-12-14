# robotics-bench

Manage datasets and compare deadline measurements.

[All packages](index.md) · [Source at `f80834e22d`](https://github.com/johnhenning/robotics-bench/tree/f80834e22db899d80cdf10bb36906c3472dde4c1/src)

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

[View source](https://github.com/johnhenning/robotics-bench/blob/f80834e22db899d80cdf10bb36906c3472dde4c1/src/robotics_bench/datasets.py#L21)

### `load`

```python
def load(path: Path) -> dict[str, Archive]: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/f80834e22db899d80cdf10bb36906c3472dde4c1/src/robotics_bench/datasets.py#L118)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/f80834e22db899d80cdf10bb36906c3472dde4c1/src/robotics_bench/datasets.py#L144)

## `robotics_bench.methods`

Compare queue policies on the same synthetic bursty sensor stream.

### `methods`

```python
def methods() -> list[Method]: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/f80834e22db899d80cdf10bb36906c3472dde4c1/src/robotics_bench/methods.py#L62)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/f80834e22db899d80cdf10bb36906c3472dde4c1/src/robotics_bench/methods.py#L74)

## `robotics_bench.timing`

Score host timestamps, without mixing device and scheduler clock epochs.

### `summarize`

Ordered release, start, completion in seconds. Deadline is next release, exclusive.

```python
def summarize(rows: Iterable[tuple[float, float, float]]) -> dict[str, float]: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/f80834e22db899d80cdf10bb36906c3472dde4c1/src/robotics_bench/timing.py#L15)

### `read_slam`

```python
def read_slam(path: Path) -> dict[str, float]: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/f80834e22db899d80cdf10bb36906c3472dde4c1/src/robotics_bench/timing.py#L49)

### `deadlines`

Score ages in milliseconds. Missing estimates are late, equality is on time.

```python
def deadlines(
    ages_ms: Iterable[float | None],
    budget_ms: float,
) -> dict[str, int]: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/f80834e22db899d80cdf10bb36906c3472dde4c1/src/robotics_bench/timing.py#L57)

## `robotics_bench.trace_tail`

Inspect deadline misses and callback overruns in paced navigation.py logs.

### `analyze`

Return every miss/overrun, or the top N smallest deadline margins across all ticks.

```python
def analyze(path: Path, *, top: int | None=None) -> Row: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/f80834e22db899d80cdf10bb36906c3472dde4c1/src/robotics_bench/trace_tail.py#L75)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/f80834e22db899d80cdf10bb36906c3472dde4c1/src/robotics_bench/trace_tail.py#L104)

## `robotics_bench.tracking`

Compare navigation.py trials offline. SDK exports run only on request.

### `summarize`

Validate navigation trials and export only a fixed set of scalar fields.

```python
def summarize(path: Path) -> dict[str, Any]: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/f80834e22db899d80cdf10bb36906c3472dde4c1/src/robotics_bench/tracking.py#L19)

### `load_trial`

Validate and identify the same input bytes used for detailed trace inspection.

```python
def load_trial(path: Path) -> tuple[dict[str, Any], dict[str, Any]]: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/f80834e22db899d80cdf10bb36906c3472dde4c1/src/robotics_bench/tracking.py#L24)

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

[View source](https://github.com/johnhenning/robotics-bench/blob/f80834e22db899d80cdf10bb36906c3472dde4c1/src/robotics_bench/tracking.py#L96)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/robotics-bench/blob/f80834e22db899d80cdf10bb36906c3472dde4c1/src/robotics_bench/tracking.py#L128)
