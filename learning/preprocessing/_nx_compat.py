"""Load pickles that may embed networkx graphs written by a newer networkx.

The planning pipeline runs in an environment with networkx 3.x. A 3.x
``DiGraph`` pickle stores its cached-property views (``nodes``, ``edges``,
``adj``, ``succ`` ...) inside the graph ``__dict__``. networkx 2.6.3 -- the
version pinned in this Isaac env by ``urdfpy`` / ``isaacgym`` -- cannot restore
those view objects and raises

    AttributeError: 'DiGraph' object has no attribute '_adj'

from ``pickle.load`` (via ``reportviews.__setstate__``).

``compat_pickle_load`` swaps every ``networkx.classes.reportviews`` class for a
no-op stub while unpickling, then drops the stale cached views so the local
networkx rebuilds them lazily on first access.
"""

import pickle

import networkx as nx

_CACHED_VIEW_KEYS = (
    'nodes', 'edges', 'adj', 'degree',
    'pred', 'succ',
    'in_edges', 'out_edges', 'in_degree', 'out_degree',
)


class _ViewStub:
    """Absorbs a pickled networkx cached view from a newer networkx version."""

    def __setstate__(self, state):  # noqa: D401 - discard the newer-version state
        pass

    def __reduce__(self):
        return (_ViewStub, ())


class _CompatUnpickler(pickle.Unpickler):
    def find_class(self, module, name):
        if module == 'networkx.classes.reportviews':
            return _ViewStub
        return super().find_class(module, name)


def _purge_cached_views(obj):
    if isinstance(obj, nx.Graph):
        for key in _CACHED_VIEW_KEYS:
            obj.__dict__.pop(key, None)
        obj.__dict__.pop('__networkx_cache__', None)
    return obj


def compat_pickle_load(path):
    """``pickle.load`` ``path``, tolerating networkx graphs from a newer networkx."""
    with open(path, 'rb') as fp:
        obj = _CompatUnpickler(fp).load()

    if isinstance(obj, dict):
        for value in obj.values():
            _purge_cached_views(value)
    else:
        _purge_cached_views(obj)
    return obj
