import unittest

from video_track_graph import bridge_candidates, connected_track_pairs


class VideoTrackGraphTest(unittest.TestCase):
    def test_missing_pair_is_matched_even_if_frames_share_a_window(self):
        keys = [10, 11, 12]
        tracks = [[(10, 20., 30.), (12, 21., 30.)]]

        connected = connected_track_pairs(keys, tracks, neighbors=2)

        self.assertEqual(connected, {(10, 12)})
        self.assertEqual(bridge_candidates(keys, connected, neighbors=2),
                         [(10, 11), (11, 12)])

    def test_only_pairs_with_existing_shared_tracks_are_skipped(self):
        keys = [0, 1, 2, 3]
        tracks = [
            [(0, 10., 10.), (1, 11., 10.), (2, 12., 10.)],
            [(2, 20., 20.), (3, 21., 20.)],
        ]

        connected = connected_track_pairs(keys, tracks, neighbors=2)

        self.assertEqual(bridge_candidates(keys, connected, neighbors=2),
                         [(1, 3)])


if __name__ == "__main__":
    unittest.main()
