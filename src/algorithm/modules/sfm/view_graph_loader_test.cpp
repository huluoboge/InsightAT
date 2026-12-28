#include "view_graph_loader.h"

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

namespace insight::sfm {

TEST(ViewGraphGeometry, RadialFMetadataDoesNotRequireE) {
  nlohmann::json meta = {{"geometry",
                          {{"F",
                            {{"estimated", true},
                             {"num_inliers", 42},
                             {"radial", true},
                             {"calibrated", false},
                             {"geometry_type", "division_radial_f"},
                             {"residual_domain", "radial_tangent_pixel_equivalent"}}},
                           {"E", {{"estimated", false}, {"num_inliers", 0}}}}}};

  PairGeoInfo info;
  pair_geo_info_from_isat_geo_metadata(meta, &info);
  EXPECT_TRUE(info.F_ok);
  EXPECT_TRUE(info.F_radial);
  EXPECT_FALSE(info.F_calibrated);
  EXPECT_FALSE(info.E_ok);
  EXPECT_EQ(info.geometry_type, GeometryType::kDivisionRadialFundamental);
}

TEST(ViewGraphGeometry, CalibratedVirtualPinholeMetadataRoundTrips) {
  PairGeoInfo original;
  original.image1_index = 3;
  original.image2_index = 7;
  original.F_ok = true;
  original.F_calibrated = true;
  original.geometry_type = GeometryType::kCalibratedVirtualPinholeFundamental;
  original.F_inliers = 38;
  original.E_ok = false;

  ViewGraph graph;
  graph.add_pair(original);
  const nlohmann::json serialized = view_graph_pairs_to_json_array(graph);

  ViewGraph restored;
  ASSERT_TRUE(view_graph_from_json_array(serialized, &restored));
  ASSERT_EQ(restored.num_pairs(), 1u);
  const PairGeoInfo& copy = restored.pair_at(0);
  EXPECT_TRUE(copy.F_ok);
  EXPECT_TRUE(copy.F_calibrated);
  EXPECT_EQ(copy.geometry_type, GeometryType::kCalibratedVirtualPinholeFundamental);
  EXPECT_FALSE(copy.E_ok);
  EXPECT_EQ(copy.F_inliers, 38);
}

TEST(ViewGraphGeometry, FIsSufficientForInitialPairSelection) {
  PairGeoInfo p;
  p.image1_index = 0;
  p.image2_index = 1;
  p.F_ok = true;
  p.F_radial = true;
  p.geometry_type = GeometryType::kDivisionRadialFundamental;
  p.F_inliers = 80;

  ViewGraph graph;
  graph.add_pair(p);
  EXPECT_EQ(graph.get_candidate_pair_indices_sorted({}).size(), 1u);
  EXPECT_TRUE(graph.get_second_image_candidates_sorted(0, std::set<uint32_t>{}).empty());
}

TEST(ViewGraphGeometry, CalibratedEOnlyEdgeBypassesPixelFDegeneracy) {
  PairGeoInfo p;
  p.image1_index = 0;
  p.image2_index = 1;
  p.F_ok = false;
  p.F_inliers = 0;
  p.is_degenerate = true; // Derived from the raw pixel-domain F/H comparison.
  p.E_ok = true;
  p.E_inliers = 73;

  ViewGraph graph;
  graph.add_pair(p);
  EXPECT_FALSE(graph.choose_initial_pair({}).has_value());
  EXPECT_TRUE(graph.get_second_image_candidates_sorted(0, std::set<uint32_t>{}).empty());
  graph.set_prefer_essential(true);
  const auto candidates = graph.get_second_image_candidates_sorted(0, std::set<uint32_t>{});
  ASSERT_EQ(candidates.size(), 1u);
  EXPECT_EQ(candidates[0].image_index, 1u);
  // The legacy field carries the selected primary-geometry count.
  EXPECT_EQ(candidates[0].F_inliers, 73);
  EXPECT_TRUE(candidates[0].E_ok);
}

TEST(ViewGraphGeometry, SphericalEOnlyMetadataKeepsItsGeometryType) {
  nlohmann::json meta = {
      {"geometry",
       {{"F", {{"estimated", false}, {"num_inliers", 0}, {"geometry_type", "spherical_e"}}},
        {"E", {{"estimated", true}, {"num_inliers", 73}}}}},
      {"twoview", {{"stable", true}, {"num_valid_points", 70}}}};

  PairGeoInfo info;
  pair_geo_info_from_isat_geo_metadata(meta, &info);
  EXPECT_FALSE(info.F_ok);
  EXPECT_TRUE(info.E_ok);
  EXPECT_EQ(info.E_inliers, 73);
  EXPECT_EQ(info.geometry_type, GeometryType::kSphericalEssential);

  ViewGraph graph;
  graph.add_pair(info);
  const auto serialized = view_graph_pairs_to_json_array(graph);
  ASSERT_EQ(serialized.size(), 1u);
  EXPECT_EQ(serialized[0]["geometry_type"], "spherical_e");
  EXPECT_FALSE(serialized[0]["F_ok"].get<bool>());
  EXPECT_TRUE(serialized[0]["E_ok"].get<bool>());
}

TEST(ViewGraphGeometry, CalibratedFisheyeRejectsPixelFWithoutModelGeometry) {
  PairGeoInfo p;
  p.image1_index = 0;
  p.image2_index = 1;
  p.F_ok = true;
  p.F_inliers = 88;
  p.E_ok = false;
  p.geometry_type = GeometryType::kCalibratedFisheyeEssential;

  ViewGraph graph;
  graph.add_pair(p);
  EXPECT_TRUE(graph.get_second_image_candidates_sorted(0, std::set<uint32_t>{}).empty());
}

TEST(ViewGraphGeometry, CalibratedMixedEOnlyEdgeIsAdmitted) {
  PairGeoInfo p;
  p.image1_index = 0;
  p.image2_index = 1;
  p.F_ok = false;
  p.F_inliers = 0;
  p.is_degenerate = true;
  p.E_ok = true;
  p.E_inliers = 58;
  p.geometry_type = GeometryType::kCalibratedMixedEssential;

  ViewGraph graph;
  graph.add_pair(p);
  const auto candidates = graph.get_second_image_candidates_sorted(0, std::set<uint32_t>{});
  ASSERT_EQ(candidates.size(), 1u);
  EXPECT_EQ(candidates[0].F_inliers, 58);
  EXPECT_TRUE(candidates[0].E_ok);

  GeometryType parsed = GeometryType::kUnknown;
  EXPECT_TRUE(geometry_type_from_name("calibrated_mixed_e", &parsed));
  EXPECT_EQ(parsed, GeometryType::kCalibratedMixedEssential);
}

TEST(ViewGraphGeometry, CalibratedFisheyeEOnlyEdgeIsAdmitted) {
  PairGeoInfo p;
  p.image1_index = 0;
  p.image2_index = 1;
  p.F_ok = false;
  p.F_inliers = 0;
  p.is_degenerate = true;
  p.E_ok = true;
  p.E_inliers = 64;
  p.geometry_type = GeometryType::kCalibratedFisheyeEssential;

  ViewGraph graph;
  graph.add_pair(p);
  const auto candidates = graph.get_second_image_candidates_sorted(0, std::set<uint32_t>{});
  ASSERT_EQ(candidates.size(), 1u);
  EXPECT_EQ(candidates[0].F_inliers, 64);
  EXPECT_TRUE(candidates[0].E_ok);
}

TEST(ViewGraphGeometry, EInliersDrivePairRankingWhenAvailable) {
  PairGeoInfo e_pair;
  e_pair.image1_index = 0;
  e_pair.image2_index = 1;
  e_pair.F_ok = true;
  e_pair.F_inliers = 4;
  e_pair.E_ok = true;
  e_pair.E_inliers = 100;

  PairGeoInfo f_pair;
  f_pair.image1_index = 0;
  f_pair.image2_index = 2;
  f_pair.F_ok = true;
  f_pair.F_inliers = 20;

  e_pair.twoview_ok = e_pair.stable = true;
  f_pair.E_ok = f_pair.twoview_ok = f_pair.stable = true;
  e_pair.stability.median_parallax_deg = 5.0;
  f_pair.stability.median_parallax_deg = 5.0;

  ViewGraph graph;
  graph.add_pair(e_pair);
  graph.add_pair(f_pair);
  auto candidates = graph.get_second_image_candidates_sorted(0, std::set<uint32_t>{});
  ASSERT_EQ(candidates.size(), 2u);
  EXPECT_EQ(candidates[0].image_index, 2u);
  EXPECT_EQ(candidates[0].F_inliers, 20);
  EXPECT_GT(graph.get_pair_score(1, 1, 0, 0, 0, 0), graph.get_pair_score(0, 1, 0, 0, 0, 0));

  graph.set_prefer_essential(true);
  candidates = graph.get_second_image_candidates_sorted(0, std::set<uint32_t>{});
  ASSERT_EQ(candidates.size(), 2u);
  EXPECT_EQ(candidates[0].image_index, 1u);
  EXPECT_EQ(candidates[0].F_inliers, 100);
}

TEST(ViewGraphGeometry, DefaultBrownRequiresStableTwoViewAndParallax) {
  PairGeoInfo p;
  p.image1_index = 0;
  p.image2_index = 1;
  p.F_ok = true;
  p.F_inliers = 80;
  p.E_ok = true;
  p.E_inliers = 60;
  p.twoview_ok = true;
  p.stable = true;
  p.stability.median_parallax_deg = 4.0;
  p.geometry_type = GeometryType::kBrownFundamental;

  auto second_count = [](const PairGeoInfo& pair) {
    ViewGraph graph;
    graph.add_pair(pair);
    return graph.get_second_image_candidates_sorted(0, {}).size();
  };
  EXPECT_EQ(second_count(p), 1u);
  PairGeoInfo q = p;
  q.twoview_ok = false;
  EXPECT_EQ(second_count(q), 0u);
  q = p;
  q.stable = false;
  EXPECT_EQ(second_count(q), 0u);
  q = p;
  q.E_ok = false;
  EXPECT_EQ(second_count(q), 0u);
  q = p;
  q.stability.median_parallax_deg = 0.0;
  EXPECT_EQ(second_count(q), 0u);
  q = p;
  q.is_degenerate = true;
  EXPECT_EQ(second_count(q), 0u);
  ViewGraph graph;
  graph.add_pair(q);
  EXPECT_FALSE(graph.choose_initial_pair({}).has_value());
  EXPECT_TRUE(graph.get_candidate_pair_indices_sorted({}).empty());
}

} // namespace insight::sfm
