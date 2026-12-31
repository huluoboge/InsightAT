"""Pure helpers for selecting missing temporal constraints between keyframes."""


def _track_views(tracks):
    """Yield observation collections from either a track mapping or a sequence."""
    return tracks.values() if isinstance(tracks, dict) else tracks


def connected_track_pairs(keys, tracks, neighbors):
    """Return nearby keyframe pairs that already share a verified landmark track."""
    positions = {key: i for i, key in enumerate(keys)}
    connected = set()
    for track in _track_views(tracks):
        indices = sorted({positions[observation[0]] for observation in track
                          if observation[0] in positions})
        for i, left in enumerate(indices):
            for right in indices[i+1:i+1+neighbors]:
                connected.add((keys[left], keys[right]))
    return connected


def shared_window_pairs(keys, groups, neighbors):
    """Return nearby keyframe pairs that were extracted together in one source window."""
    shared = set()
    for i, left in enumerate(keys):
        for right in keys[i+1:i+1+neighbors]:
            if any(left in group and right in group for group in groups):
                shared.add((left, right))
    return shared


def bridge_candidates(keys, connected_pairs, neighbors, shared_pairs=()):
    """Select pairs that still need matching.

    Cross-window neighbors are rematched even when a merged track already exists,
    because native tracks from different windows only join on identical pixels.
    Same-window neighbors are rematched only when no verified track connects them.
    """
    connected = set(connected_pairs)
    shared = set(shared_pairs)
    return [(left, right) for i, left in enumerate(keys)
            for right in keys[i+1:i+1+neighbors]
            if (left, right) not in shared or (left, right) not in connected]
