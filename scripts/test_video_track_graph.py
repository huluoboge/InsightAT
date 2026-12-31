import unittest

from video_track_graph import bridge_candidates, connected_track_pairs, shared_window_pairs


class VideoTrackGraphTest(unittest.TestCase):
    def test_missing_pair_is_matched_even_if_frames_share_a_window(self):
        keys = [10, 11, 12]
        tracks = [[(10, 20., 30.), (12, 21., 30.)]]
        groups = [{10, 11, 12}]

        connected = connected_track_pairs(keys, tracks, neighbors=2)
        shared = shared_window_pairs(keys, groups, neighbors=2)

        self.assertEqual(connected, {(10, 12)})
        self.assertEqual(bridge_candidates(keys, connected, neighbors=2, shared_pairs=shared),
                         [(10, 11), (11, 12)])

    def test_cross_window_pairs_are_rematched_even_with_existing_tracks(self):
        keys = [0, 1, 2, 3]
        tracks = {
            0: [(0, 10., 10.), (1, 11., 10.), (2, 12., 10.)],
            1: [(1, 30., 30.), (3, 31., 30.)],
            2: [(2, 20., 20.), (3, 21., 20.)],
        }
        groups = [{0, 1, 2}, {2, 3}]

        connected = connected_track_pairs(keys, tracks, neighbors=2)
        shared = shared_window_pairs(keys, groups, neighbors=2)

        self.assertIn((1, 3), connected)
        self.assertNotIn((1, 3), shared)
        self.assertEqual(bridge_candidates(keys, connected, neighbors=2, shared_pairs=shared),
                         [(1, 3)])

    def test_connected_track_pairs_accept_mapping_and_sequence(self):
        keys = [0, 1, 2]
        track = [(0, 1., 1.), (1, 2., 1.), (2, 3., 1.)]
        self.assertEqual(connected_track_pairs(keys, [track], neighbors=2),
                         connected_track_pairs(keys, {7: track}, neighbors=2))


if __name__ == "__main__":
    unittest.main()
