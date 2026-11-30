#include "sfm_cpu_postprocess.h"
#include "incremental_triangulation.h"
#include "../camera/camera_utils.h"

#include <omp.h>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>
#include <vector>

#ifndef _OPENMP
#error This regression test must exercise real OpenMP execution.
#endif

using namespace insight;

namespace {

struct Scene {
  sfm::TrackStore store;
  std::vector<Eigen::Matrix3d> R;
  std::vector<Eigen::Vector3d> C;
  std::vector<bool> registered;
  std::vector<camera::Intrinsics> cameras;
  std::vector<int> cam_index;
};

Scene make_scene() {
  constexpr int kImages = 24;
  constexpr int kTracks = 12500; // Several chunks for both angle and full-scan loops.
  Scene s;
  s.store.set_num_images(kImages);
  s.R.assign(kImages, Eigen::Matrix3d::Identity());
  s.C.resize(kImages);
  s.registered.assign(kImages, true);
  s.registered.back() = false;
  s.cam_index.assign(kImages, 0);
  camera::Intrinsics K;
  K.fx = K.fy = 800.0;
  K.cx = 600.0;
  K.cy = 400.0;
  K.width = 1200;
  K.height = 800;
  K.k1 = -0.03;
  K.k2 = 0.001;
  s.cameras.push_back(K);
  for (int im = 0; im < kImages; ++im)
    s.C[im] = Eigen::Vector3d(0.1 * im, 0.04 * (im % 3), 0.0);
  for (int t = 0; t < kTracks; ++t) {
    double z = 8.0 + 0.2 * (t % 31);
    if (t % 29 == 0)
      z = 1000.0; // Positive, but too far and with weak parallax.
    else if (t % 37 == 0)
      z = -10.0; // Cheirality failure.
    const Eigen::Vector3f X(static_cast<float>(0.07 * (t % 43)),
                            static_cast<float>(0.09 * (t % 23)), static_cast<float>(z));
    const int tid = s.store.add_track(X.x(), X.y(), X.z());
    if (t % 17 != 0)
      s.store.set_track_xyz(tid, X.x(), X.y(), X.z());
    for (int im = 0; im < kImages; ++im) {
      // Some tracks have only one registered supporting image.
      if (t % 41 == 0 && im != 0 && im != kImages - 1)
        continue;
      const Eigen::Vector3d p = X.cast<double>() - s.C[im];
      double xd, yd;
      camera::apply_distortion(p.x() / p.z(), p.y() / p.z(), K, &xd, &yd);
      double u = K.fx * xd + K.cx;
      const double v = K.fy * yd + K.cy;
      if (t % 13 == 0 && im % 5 == 0)
        u += 80.0; // Reprojection rejection, with plenty of surviving support.
      const int oid = s.store.add_observation(tid, im, t, static_cast<float>(u),
                                              static_cast<float>(v));
      if (t % 19 == 0 && im == 1)
        s.store.mark_observation_deleted_restorable(oid);
    }
    if (t % 53 == 0)
      s.store.mark_track_deleted(tid);
    if (t % 7 == 0)
      s.store.set_track_retriangulation_flag(tid, true);
  }
  s.store.clear_dirty_sets();
  return s;
}

void sort_ids(std::vector<int>* ids) { std::sort(ids->begin(), ids->end()); }

bool same_state(sfm::TrackStore a, sfm::TrackStore b) {
  if (a.num_valid_observations() != b.num_valid_observations() ||
      a.num_triangulated_tracks() != b.num_triangulated_tracks() ||
      a.obs_epoch() != b.obs_epoch() || a.xyz_epoch() != b.xyz_epoch() ||
      a.registration_epoch() != b.registration_epoch() ||
      a.tri_status_epoch() != b.tri_status_epoch())
    return false;
  for (size_t i = 0; i < a.num_observations(); ++i)
    if (a.is_obs_valid(i) != b.is_obs_valid(i) ||
        a.is_obs_restorable(i) != b.is_obs_restorable(i))
      return false;
  for (size_t t = 0; t < a.num_tracks(); ++t) {
    if (a.is_track_valid(t) != b.is_track_valid(t) ||
        a.track_has_triangulated_xyz(t) != b.track_has_triangulated_xyz(t) ||
        a.track_needs_retriangulation(t) != b.track_needs_retriangulation(t))
      return false;
    float ax, ay, az, bx, by, bz;
    a.get_track_xyz(t, &ax, &ay, &az);
    b.get_track_xyz(t, &bx, &by, &bz);
    if (ax != bx || ay != by || az != bz)
      return false;
  }
  for (int im = 0; im < a.num_images(); ++im)
    if (a.image_tri_count(im) != b.image_tri_count(im))
      return false;
  std::vector<int> ai, bi;
  a.consume_dirty_images(&ai);
  b.consume_dirty_images(&bi);
  sort_ids(&ai);
  sort_ids(&bi);
  if (ai != bi)
    return false;
  a.consume_dirty_tracks(&ai);
  b.consume_dirty_tracks(&bi);
  sort_ids(&ai);
  sort_ids(&bi);
  if (ai != bi)
    return false;
  a.drain_retriangulation_pending(&ai);
  b.drain_retriangulation_pending(&bi);
  sort_ids(&ai);
  sort_ids(&bi);
  return ai == bi;
}

} // namespace

int main() {
  std::vector<std::vector<double>> error_cases = {
      {}, {0.0}, {1.0, 4.0}, {9.0, 2.0, 3.0}, {0.0, 0.0, 0.0, 1000.0},
      {8.0, 2.0, 2.0, 8.0, 2.0, 100.0}};
  std::mt19937 rng(42);
  std::vector<double> large_errors(100001);
  for (double& value : large_errors)
    value = static_cast<double>(rng() % 100000) / 37.0;
  error_cases.push_back(std::move(large_errors));
  std::vector<double> scratch;
  for (const auto& errors : error_cases) {
    auto sorted = errors;
    std::sort(sorted.begin(), sorted.end());
    const double median = sorted.empty() ? 0.0 : sorted[sorted.size() / 2];
    for (double& value : sorted)
      value = std::abs(value - median);
    std::sort(sorted.begin(), sorted.end());
    const double mad = sorted.empty() ? 0.0 : sorted[sorted.size() / 2];
    const auto stats = sfm::compute_reproj_error_statistics(errors, &scratch);
    if (stats.count != errors.size() || stats.median != median || stats.mad != mad) {
      std::cerr << "Median/MAD differs from the full-sort reference\n";
      return 1;
    }
  }

  omp_set_dynamic(0);
  int observed_workers = 0;
#pragma omp parallel num_threads(4) reduction(+ : observed_workers)
  observed_workers += 1;
  if (observed_workers < 2) {
    std::cerr << "OpenMP did not start multiple workers\n";
    return 1;
  }

  const Scene scene = make_scene();
  omp_set_num_threads(1);
  auto serial_errors = sfm::collect_reproj_errors(scene.store, scene.R, scene.C, scene.registered,
                                                  scene.cameras, scene.cam_index);
  omp_set_num_threads(4);
  auto parallel_errors = sfm::collect_reproj_errors(scene.store, scene.R, scene.C, scene.registered,
                                                    scene.cameras, scene.cam_index);
  std::sort(serial_errors.begin(), serial_errors.end());
  std::sort(parallel_errors.begin(), parallel_errors.end());
  if (serial_errors.empty() || serial_errors != parallel_errors) {
    std::cerr << "Reprojection errors differ\n";
    return 1;
  }

  // Cached squared errors must preserve threshold and cheirality decisions exactly.
  sfm::ReprojectionEvaluationCache cache;
  for (int workers : {1,4}) {
    omp_set_num_threads(workers);
    auto cached = scene.store;
    auto reference = scene.store;
    auto errors=sfm::collect_reproj_errors(cached,scene.R,scene.C,scene.registered,
                                           scene.cameras,scene.cam_index,&cache);
    std::sort(errors.begin(),errors.end());
    if (errors!=serial_errors || !cache.matches(cached,scene.R,scene.C,scene.registered,
                                                 scene.cameras,scene.cam_index)) return 1;
    const int actual=sfm::reject_outliers_multiview(&cached,scene.R,scene.C,scene.registered,
                                                   scene.cameras,scene.cam_index,4.0,&cache);
    const int expected=sfm::reject_outliers_multiview(&reference,scene.R,scene.C,scene.registered,
                                                     scene.cameras,scene.cam_index,4.0);
    if (actual!=expected || !same_state(cached,reference) ||
        cache.matches(cached,scene.R,scene.C,scene.registered,scene.cameras,scene.cam_index)) {
      std::cerr<<"Cached rejection differs from direct evaluation\n"; return 1;
    }
    // The subsequent angle/depth passes must see exactly the same surviving graph.
    sfm::reject_outliers_angle_multiview(&cached,scene.R,scene.C,scene.registered,0.5,120.0);
    sfm::reject_outliers_angle_multiview(&reference,scene.R,scene.C,scene.registered,0.5,120.0);
    sfm::reject_outliers_depth(&cached,scene.R,scene.C,scene.registered,20.0);
    sfm::reject_outliers_depth(&reference,scene.R,scene.C,scene.registered,20.0);
    if (!same_state(cached,reference)) return 1;
  }
  const double boundary=serial_errors[serial_errors.size()/2];
  for (double threshold : {0.0,std::nextafter(boundary,0.0),boundary,
                            std::nextafter(boundary,1.0),10000.0}) {
    auto cached=scene.store; auto reference=scene.store;
    sfm::collect_reproj_errors(cached,scene.R,scene.C,scene.registered,
                                scene.cameras,scene.cam_index,&cache);
    const int actual=sfm::reject_outliers_multiview(&cached,scene.R,scene.C,scene.registered,
                                                   scene.cameras,scene.cam_index,threshold,&cache);
    const int expected=sfm::reject_outliers_multiview(&reference,scene.R,scene.C,scene.registered,
                                                     scene.cameras,scene.cam_index,threshold);
    if (actual!=expected || !same_state(cached,reference)) {
      std::cerr<<"Cached rejection differs at a threshold boundary\n"; return 1;
    }
  }
  // Any input mutation invalidates reuse. The rejection API must then evaluate afresh.
  for (int mutation=0;mutation<12;++mutation) {
    Scene changed=scene;
    sfm::collect_reproj_errors(changed.store,changed.R,changed.C,changed.registered,
                                changed.cameras,changed.cam_index,&cache);
    if (mutation==0) changed.C[0].x()+=0.5;
    if (mutation==1) changed.R[0](0,0)=0.9;
    if (mutation==2) changed.cameras[0].fx+=100;
    if (mutation==3) changed.cameras[0].k2+=0.1;
    if (mutation==4) changed.registered[0]=false;
    if (mutation==5) {
      changed.cameras.push_back(changed.cameras[0]); changed.cameras.back().cx+=100;
      changed.cam_index[0]=1;
    }
    if (mutation==6) changed.store.set_track_xyz(1,0.0f,0.0f,-1.0f);
    if (mutation==7) changed.store.mark_observation_deleted_restorable(24);
    if (mutation==8) changed.store.mark_track_deleted(1);
    if (mutation==9) changed.store.add_observation(1,0,99999,1.0f,1.0f);
    if (mutation==10) changed.store.clear_track_xyz(1);
    if (mutation==11) {
      for (int oid : changed.store.track_all_obs_ids_view(19))
        if (changed.store.obs_image_index(oid)==1) changed.store.mark_observation_restored(oid);
    }
    if (cache.matches(changed.store,changed.R,changed.C,changed.registered,
                        changed.cameras,changed.cam_index)) {
      std::cerr<<"Stale reprojection cache after mutation "<<mutation<<'\n'; return 1;
    }
    auto reference=changed.store;
    const int expected=sfm::reject_outliers_multiview(&reference,changed.R,changed.C,changed.registered,
                                                     changed.cameras,changed.cam_index,4.0);
    const int actual=sfm::reject_outliers_multiview(&changed.store,changed.R,changed.C,changed.registered,
                                                   changed.cameras,changed.cam_index,4.0,&cache);
    if (actual!=expected || !same_state(reference,changed.store)) return 1;
  }

  const auto process = [&](int step, sfm::TrackStore* store) {
    if (step == 0)
      return sfm::reject_outliers_multiview(store, scene.R, scene.C, scene.registered,
                                            scene.cameras, scene.cam_index, 4.0);
    if (step == 1)
      return sfm::reject_outliers_angle_multiview(store, scene.R, scene.C, scene.registered,
                                                  0.5, 120.0);
    if (step == 2)
      return sfm::reject_outliers_depth(store, scene.R, scene.C, scene.registered, 20.0);
    sfm::IncrementalRetriangulationOptions opts;
    opts.scope = sfm::RetriangulationScope::kFullScan;
    opts.robust.ransac_max_pair_samples = 8;
    return sfm::run_retriangulation(store, scene.R, scene.C, scene.registered,
                                     scene.cameras, scene.cam_index, opts);
  };
  for (int repeat = 0; repeat < 3; ++repeat) {
    auto serial_chain = scene.store;
    auto parallel_chain = scene.store;
    for (int step = 0; step < 4; ++step) {
      auto serial = scene.store;
      auto parallel = scene.store;
      omp_set_num_threads(1);
      const int n_serial = process(step, &serial);
      const int chain_serial = process(step, &serial_chain);
      omp_set_num_threads(4);
      const int n_parallel = process(step, &parallel);
      const int chain_parallel = process(step, &parallel_chain);
      if (n_serial <= 0 || n_serial != n_parallel || chain_serial != chain_parallel ||
          !same_state(serial, parallel) || !same_state(serial_chain, parallel_chain)) {
        std::cerr << "Serial/parallel state mismatch at step " << step << '\n';
        return 1;
      }
    }
  }
  std::cout << "PASS: reprojection errors and all rejection/full-scan states agree with 1/4 threads\n";
  return 0;
}
