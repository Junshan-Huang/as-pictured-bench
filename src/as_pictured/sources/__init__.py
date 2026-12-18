"""Task sources ("branches"). Each one turns its own data into Task objects.

OrganizeIt is the first branch. New branches (other datasets, real-robot scenes,
generated goals) add a module here and an entry in SOURCES; nothing else changes.
"""
from .base import Task, Source

SOURCES = {"organizeit": "as_pictured.sources.organizeit:OrganizeItSource"}


def get(name: str) -> Source:
    import importlib
    module, cls = SOURCES[name].split(":")
    return getattr(importlib.import_module(module), cls)()
