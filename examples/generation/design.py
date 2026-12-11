"""Keep the input bodies to exercise the independent escape check."""


def build(part):
    return asset({"base": "body_0_0", "arm": "body_1_0"}[part])  # noqa: F821  Injected by the isolated Blender worker.
