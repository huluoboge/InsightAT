"""Pure helpers for selecting missing temporal constraints between keyframes."""


def connected_track_pairs(keys, tracks, neighbors):
    """Return nearby keyframe pairs that already share a verified landmark track."""
    positions = {key: i for i, key in enumerate(keys)}
    connected = set()
    for track in tracks:
        indices = sorted({positions[observation[0]] for observation in track
                          if observation[0] in positions})
        for i, left in enumerate(indices):
            for right in indices[i+1:i+1+neighbors]:
                connected.add((keys[left], keys[right]))
    return connected


def bridge_candidates(keys, connected_pairs, neighbors):
    """Select temporal pairs without a shared track, even if they share a source window."""
    return [(left, right) for i, left in enumerate(keys)
            for right in keys[i+1:i+1+neighbors]
            if (left, right) not in connected_pairs]
